// goto's path check: the caller's synchronous verdict on each path before the bot walks it.
import type { Goal } from './goals.js'
import type { Movements } from './movements.js'
import type { Move } from './move.js'
import { normalizeVolumes } from './volumes.js'
import type { CostVolume, CostVolumes, XYZ } from './volumes.js'

/** What the check is told about the path it sees. */
export interface PathCheckInfo {
  goal: Goal
  /** The profile the path was planned with (the goal's own, else the installed one). */
  movements: Movements
  /** The search's start cell. */
  from: XYZ
  /** False: a streamed part of a search still running. */
  final: boolean
  status: 'success' | 'partial' | 'noPath'
  /** Replans with `avoid` so far. */
  round: number
  boundaryLimited: boolean
  unloadedLimited: boolean
  radiusLimited: boolean
}

export type PathVerdict =
  | { action: 'accept' }
  /** `keep` (final paths only): walk the first `keep` nodes, then end the goal. */
  | { action: 'reject', reason: string, detail?: unknown, keep?: number }
  | { action: 'replan', avoid: CostVolumes, reason: string, detail?: unknown }

export type PathCheck = (path: ReadonlyArray<Readonly<Move>>, info: PathCheckInfo) => PathVerdict

export type PathRejectedCode = 'path_rejected' | 'path_replan_limit' | 'path_check_failed' | 'invalid_path_check_result'

/** The error `goto` rejects with when its path check ends the goal. */
export interface PathRejectedError extends Error {
  name: 'PathRejected'
  code: PathRejectedCode
  reason: string
  detail?: unknown
  /** With `path_check_failed`: what the check threw. With `invalid_path_check_result`: why the verdict is invalid, if
   * reading it threw or its avoid list is invalid. */
  cause?: unknown
  /** The path the check saw last. */
  path: Move[]
  /** Replans with `avoid` so far. */
  rounds: number
}

/** A verdict as the executor acts on it. `keep` 0 is a plain reject. */
export type CheckedVerdict =
  | { action: 'accept' }
  | { action: 'reject', reason: string, detail: unknown, keep: number }
  | { action: 'replan', avoid: CostVolume[], reason: string, detail: unknown }
  | { action: 'fail', code: 'path_check_failed' | 'invalid_path_check_result', reason: string, cause: unknown }

const invalid = (reason: string, cause?: unknown): CheckedVerdict =>
  ({ action: 'fail', code: 'invalid_path_check_result', reason, cause })

/** Calls `check` and validates its verdict; never throws. Anything but a well-formed verdict fails closed. */
export function runPathCheck (check: PathCheck, path: ReadonlyArray<Readonly<Move>>, info: PathCheckInfo): CheckedVerdict {
  let v: unknown
  try {
    v = check(path, info)
  } catch (error) {
    return { action: 'fail', code: 'path_check_failed', reason: 'the path check threw', cause: error }
  }
  try {
    // A thenable (a callable one too) first: its rejection is nobody's to handle, so it is swallowed.
    const then = (typeof v === 'object' && v !== null) || typeof v === 'function' ? (v as { then?: unknown }).then : undefined
    if (typeof then === 'function') {
      // Callable handlers: a thenable that settles later must not throw calling them.
      try { then.call(v, () => {}, () => {}) } catch {}
      return invalid('the path check returned a promise; it must decide synchronously')
    }
    if (typeof v !== 'object' || v === null) return invalid('the path check returned no verdict')
    const r = v as Record<string, unknown>
    const action = r.action
    if (action === 'accept') return { action: 'accept' }
    if (action !== 'reject' && action !== 'replan') return invalid(`the path check returned an unknown action: ${String(action)}`)
    const reason = r.reason
    if (typeof reason !== 'string') return invalid(`a ${action} verdict needs a reason string`)
    const detail = r.detail
    if (action === 'reject') {
      const keep = r.keep === undefined ? 0 : r.keep
      if (typeof keep !== 'number' || !Number.isInteger(keep) || keep < 0) return invalid('keep must be a whole number of nodes, 0 or more')
      return { action: 'reject', reason, detail, keep }
    }
    const avoid = r.avoid
    if (!Array.isArray(avoid) || avoid.length === 0) return invalid('a replan verdict needs a non-empty avoid list')
    let list: CostVolume[]
    try {
      list = normalizeVolumes(avoid as CostVolumes)
    } catch (error) {
      return invalid('the replan verdict\'s avoid list is invalid', error)
    }
    return { action: 'replan', avoid: list, reason, detail }
  } catch (error) {
    // A getter or a Proxy trap of the verdict threw.
    return invalid('reading the path check\'s verdict threw', error)
  }
}

export function pathRejectedError (code: PathRejectedCode, reason: string, path: ReadonlyArray<Move>, rounds: number,
  detail?: unknown, cause?: unknown): PathRejectedError {
  const what = code === 'path_replan_limit' ? 'The path check asked for more replans than maxPathReplans allows'
    : code === 'path_check_failed' ? 'The path check threw'
      : code === 'invalid_path_check_result' ? 'The path check returned an invalid verdict'
        : 'The path check rejected the path'
  const err = new Error(`${what}: ${reason}`) as PathRejectedError
  err.name = 'PathRejected'
  err.code = code
  err.reason = reason
  if (detail !== undefined) err.detail = detail
  if (cause !== undefined) err.cause = cause
  err.path = path.map(snapshotMove)
  err.rounds = rounds
  return err
}

/** A copy of `m` the executor does not touch: it consumes a walked node's toBreak and toPlace. */
export function snapshotMove (m: Move): Move {
  const copy = Object.assign(Object.create(Object.getPrototypeOf(m) as object) as Move, m)
  copy.toBreak = m.toBreak.slice()
  copy.toPlace = m.toPlace.map(e => ({ ...e }))
  return copy
}

/** Validates goto's check options before any goal state changes. */
export function checkPathOptions (checkPath: unknown, maxPathReplans: unknown): void {
  if (checkPath !== undefined && typeof checkPath !== 'function') throw new TypeError('goto needs a function as its checkPath')
  if (maxPathReplans !== undefined &&
      (typeof maxPathReplans !== 'number' || !(Number.isInteger(maxPathReplans) || maxPathReplans === Infinity) || maxPathReplans < 0)) {
    throw new RangeError('maxPathReplans must be a whole number, 0 or more')
  }
}
