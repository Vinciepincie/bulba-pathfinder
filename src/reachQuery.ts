// pf.reachable: many goals, one snapshot over their hull, one search (worker when it can, else this thread in slices).
// Verdicts per target from the search's flags; the plugin supplies its state through ReachHost.
import { Vec3 } from 'vec3'
import type { Bot } from 'mineflayer'
import { Goal, GoalBlock, GoalCompositeAll, GoalCompositeAny, GoalInvert } from './goals.js'
import { Solver } from './solver.js'
import { ReachEvaluator, targetLeaves } from './reachEval.js'
import type { RawReachResult } from './reachEval.js'
import { serializeGoal, goalNeedsRaycast, descriptorTargets } from './goalSerde.js'
import { buildSnapshot, computeBox, bakeEntityIndex, nextSnapshotGeneration } from './snapshot.js'
import { SnapshotRaycastWorld } from './raycast.js'
import type { Snapshot } from './snapshot.js'
import { getLut } from './lut.js'
import type { BlockLut } from './lut.js'
import { InvalidCostVolumeError, normalizeVolumes, rasterizeVolumes } from './volumes.js'
import type { CostVolume, CostVolumes } from './volumes.js'
import type { Movements } from './movements.js'
import type { SolverWorkerHost } from './worker/host.js'
import type { DigData, GoalDescriptor, MovementsConfig, ReachableOptions, ReachableResult, ReachTarget, SnapshotMeta, XYZ } from './types.js'
import type { InvalidReachabilityError } from './api.js'

/** Leaf goals one call may carry (the wasm goal-spec cap). */
export const MAX_REACH_GOALS = 4096

/** What pf.reachable needs from the plugin. */
export interface ReachHost {
  bot: Bot
  baseMovements: () => Movements
  thinkTimeout: () => number
  tickTimeout: () => number
  maxSnapshotCells: number
  useWorkerThreads: boolean
  core: 'wasm' | 'js' | undefined
  workerHost: SolverWorkerHost
  warn: (message: string) => void
  computeStartMove: (from: Vec3, profile: Movements) => XYZ
  applyBans: (snap: Snapshot) => void
  ironDoors: (snap: Snapshot, lut: BlockLut, movements: Movements, from: Vec3) => void
  solveConfig: (movements: Movements) => MovementsConfig
  digData: (movements: Movements) => DigData
  touchedMissing: (raw: { touchedChunks: Array<[number, number]> }, missing: Set<string>) => boolean
  refuseInRoute: (what: string, since?: number) => void
  routeEpoch: () => number
  searchWork: <T>(fn: () => T) => T
  abortReason: (signal: AbortSignal) => Error
  abortable: <T>(promise: Promise<T>, signal: AbortSignal | undefined, onAbort: () => void) => Promise<T>
}

function invalidReachability (code: InvalidReachabilityError['code'], message: string, index?: number): InvalidReachabilityError {
  const err = new RangeError(message) as InvalidReachabilityError
  err.name = 'InvalidReachability'
  err.code = code
  if (index !== undefined) err.index = index
  return err
}

const finite = (v: unknown): v is number => typeof v === 'number' && Number.isFinite(v)

/** A Goal as is; a position as GoalBlock of its cell. Throws InvalidReachability otherwise. */
function toGoal (t: unknown, index: number): Goal {
  if (t instanceof Goal) return t
  if (typeof t === 'object' && t !== null) {
    const o = t as { x?: unknown, y?: unknown, z?: unknown, isEnd?: unknown, heuristic?: unknown }
    if (typeof o.isEnd === 'function' && typeof o.heuristic === 'function') return t as Goal
    if (finite(o.x) && finite(o.y) && finite(o.z)) return new GoalBlock(o.x, o.y, o.z)
  }
  throw invalidReachability('invalid_target', `reachable target ${index} is neither a goal nor a position`, index)
}

/** Whether no cell of the box can meet the descriptor (unknown kinds: false). */
function outsideBox (d: GoalDescriptor | null, m: SnapshotMeta): boolean {
  if (d === null) return false
  const inX = (x: number, r: number): boolean => x + r >= m.x0 && x - r <= m.x0 + m.w - 1
  const inY = (y: number, r: number): boolean => y + r >= m.y0 && y - r <= m.y0 + m.h - 1
  const inZ = (z: number, r: number): boolean => z + r >= m.z0 && z - r <= m.z0 + m.l - 1
  const n = (k: string): number => d[k] as number
  switch (d.type) {
    case 'block': return !(inX(n('x'), 0) && inY(n('y'), 0) && inZ(n('z'), 0))
    case 'getToBlock': return !(inX(n('x'), 1) && inY(n('y'), 1) && inZ(n('z'), 1))
    case 'near':
    case 'follow': {
      const r = Math.sqrt(n('rangeSq'))
      return !(inX(n('x'), r) && inY(n('y'), r) && inZ(n('z'), r))
    }
    case 'xz': return !(inX(n('x'), 0) && inZ(n('z'), 0))
    case 'nearxz': {
      const r = Math.sqrt(n('rangeSq'))
      return !(inX(n('x'), r) && inZ(n('z'), r))
    }
    case 'y': return !inY(n('y'), 0)
    // A raycast goal sees only the box's blocks.
    case 'lookAt':
    case 'placeBlock': return !(inX(Math.floor(n('x')), 0) && inY(Math.floor(n('y')), 0) && inZ(Math.floor(n('z')), 0))
    case 'compositeAny': return (d.goals as GoalDescriptor[]).every(c => outsideBox(c, m))
    case 'compositeAll': return (d.goals as GoalDescriptor[]).some(c => outsideBox(c, m))
    default: return false
  }
}

/** Raycast leaves under a GoalInvert whose block the box may hide from a cell in reach: their miss would read as a hit. */
function blindInverted (d: GoalDescriptor, m: SnapshotMeta, inverted: boolean): boolean {
  switch (d.type) {
    case 'invert': return blindInverted(d.goal as GoalDescriptor, m, !inverted)
    case 'compositeAny':
    case 'compositeAll': return (d.goals as GoalDescriptor[]).some(c => blindInverted(c, m, inverted))
    case 'lookAt':
    case 'placeBlock': {
      if (!inverted) return false
      // The cells a ray must hit: the block, or each face's reference block. Eye and hit in the box: the ray is too.
      const hits: XYZ[] = d.type === 'lookAt'
        ? [{ x: d.x as number, y: d.y as number, z: d.z as number }]
        : d.LOS === false ? [] : (d.facesPos as Array<{ ref: XYZ }>).map(f => f.ref)
      const r = d.type === 'lookAt' ? d.reach : d.range
      const range = finite(r) ? r + 3 : Infinity
      const gap = (v: number, lo: number, n: number): number => Math.max(lo - Math.floor(v), 0, Math.floor(v) - (lo + n - 1))
      // A hit cell outside the box but within reach of it.
      return hits.some(c => {
        const g = Math.hypot(gap(c.x, m.x0, m.w), gap(c.y, m.y0, m.h), gap(c.z, m.z0, m.l))
        return g > 0 && g <= range
      })
    }
    default: return false
  }
}

/** Points a descriptor puts in the box's hull: every child's, inverted ones too; GoalY at the start's column. */
function hullPoints (d: GoalDescriptor, start: XYZ, out: Array<{ x: number, y?: number, z: number }>): void {
  switch (d.type) {
    case 'y': out.push({ x: start.x, y: d.y as number, z: start.z }); return
    case 'invert': hullPoints(d.goal as GoalDescriptor, start, out); return
    case 'compositeAny':
    case 'compositeAll':
      for (const c of d.goals as GoalDescriptor[]) hullPoints(c, start, out)
      return
    default: out.push(...descriptorTargets(d))
  }
}

/** Leaves a target counts toward MAX_REACH_GOALS, through every composite and inversion; stops once past `limit`. */
function leafCount (goal: Goal, limit: number): number {
  const children = goal instanceof GoalCompositeAny || goal instanceof GoalCompositeAll
    ? goal.goals
    : goal instanceof GoalInvert ? [goal.goal] : null
  if (children === null) return 1
  let n = 0
  for (const c of children) {
    n += leafCount(c, limit - n)
    if (n > limit) return n
  }
  return Math.max(1, n)
}

interface Prepared {
  goals: Goal[]
  descriptors: Array<GoalDescriptor | null>
  /** Targets the search answers; the others are unknown (outside) without one. */
  live: number[]
  movements: Movements
  cfg: MovementsConfig
  dig: DigData | null
  lut: BlockLut
  snapshot: Snapshot
  start: XYZ
  maxCost: number
  exact: boolean
  deadline: number
  epoch: number
}

export async function runReachable (host: ReachHost, targets: ReadonlyArray<Goal | XYZ>, options: ReachableOptions = {}): Promise<ReachableResult> {
  const startedAt = performance.now()
  // Options read once, as search work: a getter of theirs can open no route after the last epoch check.
  let opts: ReachableOptions = {}
  const prep = host.searchWork(() => {
    // Each option by name: a getter or a prototype property counts, read once.
    const o = options
    opts = { from: o.from, movements: o.movements, costVolumes: o.costVolumes, timeout: o.timeout, maxCost: o.maxCost, exact: o.exact, signal: o.signal }
    return prepare(host, targets, opts, startedAt)
  })
  if (prep === null) {
    return { targets: [], status: 'complete', time: performance.now() - startedAt, visitedNodes: 0, generatedNodes: 0, boundaryLimited: false, unloadedLimited: false, engine: 'js' }
  }
  const signal = opts.signal
  const raw = prep.live.length > 0 ? await search(host, prep, signal) : noSearch()
  host.refuseInRoute('reachable', prep.epoch)
  // A goal callback of the last slice may have aborted it.
  if (signal?.aborted === true) throw host.abortReason(signal)
  return verdicts(host, prep, raw, startedAt)
}

function prepare (host: ReachHost, targets: ReadonlyArray<Goal | XYZ>, options: ReachableOptions, startedAt: number): Prepared | null {
  host.refuseInRoute('reachable')
  const epoch = host.routeEpoch()
  const signal = options.signal
  if (signal?.aborted === true) throw host.abortReason(signal)
  if (!Array.isArray(targets)) throw invalidReachability('invalid_target', 'reachable needs an array of goals or positions')
  const maxCost = options.maxCost
  if (maxCost !== undefined && !(finite(maxCost) && maxCost >= 0)) {
    throw invalidReachability('invalid_max_cost', `reachable maxCost must be a finite number >= 0, got ${String(maxCost)}`)
  }
  const goals: Goal[] = []
  const descriptors: Array<GoalDescriptor | null> = []
  let leaves = 0
  for (let i = 0; i < targets.length; i++) {
    const goal = toGoal(targets[i], i)
    const d = serializeGoal(goal)
    leaves += leafCount(goal, MAX_REACH_GOALS - leaves)
    if (leaves > MAX_REACH_GOALS) throw invalidReachability('invalid_target', `reachable takes at most ${MAX_REACH_GOALS} goals`, i)
    if (d !== null) {
      const pts: Array<{ x: number, y?: number, z: number }> = []
      hullPoints(d, { x: 0, y: 0, z: 0 }, pts)
      if (!pts.every(p => finite(p.x) && finite(p.z) && (p.y === undefined || finite(p.y)))) {
        throw invalidReachability('invalid_target', `reachable target ${i} has a coordinate that is not a finite number`, i)
      }
    }
    goals.push(goal)
    descriptors.push(d)
  }
  // Validate before any snapshot work; an own list must be an array, as for computePath.
  const ownList: unknown = options.costVolumes
  if (ownList !== undefined && !Array.isArray(ownList)) throw new InvalidCostVolumeError('cost volumes must be an array', 0, undefined)
  const own = normalizeVolumes(ownList as CostVolumes | undefined)
  const movements = options.movements ?? host.baseMovements()
  if (goals.length > 0) movements.assertSupported(host.warn)
  // The profile's list first, validated as computePath and goto do (an empty call too).
  const volumes: CostVolume[] = [...normalizeVolumes(movements.costVolumes as CostVolumes | undefined), ...own]
  if (goals.length === 0) return null

  const from = (options.from ?? host.bot.entity.position).clone()
  if (!(finite(from.x) && finite(from.y) && finite(from.z))) {
    throw invalidReachability('invalid_from', `reachable needs a finite start, got ${String(from)}`)
  }
  const start = host.computeStartMove(from, host.baseMovements())
  if (movements.allowEntityDetection) {
    movements.clearCollisionIndex()
    movements.updateCollisionIndex()
  }
  const hull: Array<{ x: number, y?: number, z: number }> = []
  for (const d of descriptors) if (d !== null) hullPoints(d, start, hull)
  const needStates = movements.canDig || descriptors.some(d => d === null || goalNeedsRaycast(d))
  const lut = getLut(host.bot, movements)
  // One box over the hull, never grown: 'boundary' tells the caller instead.
  const box = computeBox(host.bot, from, hull, maxCost ?? -1, 1, host.maxSnapshotCells)
  const snapshot = buildSnapshot(host.bot, lut, box, needStates, nextSnapshotGeneration())
  bakeEntityIndex(snapshot, movements)
  host.applyBans(snapshot)
  host.ironDoors(snapshot, lut, movements, from)
  const grid = rasterizeVolumes(snapshot.meta, volumes, { start })
  snapshot.volume = grid?.data ?? null
  snapshot.volumeKey = grid?.key ?? ''
  const timeout = options.timeout ?? host.thinkTimeout()
  // Config and dig tables too: a callback of the profile's runs as search work.
  const cfg = host.solveConfig(movements)
  const dig = movements.canDig ? host.digData(movements) : null
  const live = descriptors.flatMap((d, i) => d !== null && blindInverted(d, snapshot.meta, false) ? [] : [i])
  return { goals, descriptors, live, movements, cfg, dig, lut, snapshot, start, maxCost: maxCost ?? -1, exact: options.exact === true, deadline: startedAt + timeout, epoch }
}

/** The raw result when no target is left to search. */
function noSearch (): RawReachResult {
  return { status: 'complete', cancelled: false, time: 0, visitedNodes: 0, generatedNodes: 0, touchedChunks: [], boundaryLimited: false, costLimited: false, targets: [] }
}

/** Searches the live targets; raw.targets follows p.live. */
async function search (host: ReachHost, p: Prepared, signal: AbortSignal | undefined): Promise<RawReachResult> {
  const { movements, snapshot, cfg, dig } = p
  const descriptors = p.live.map(i => p.descriptors[i])
  const goals = p.live.map(i => p.goals[i])
  const useWorker = host.useWorkerThreads && descriptors.every(d => d !== null) && movements.exclusionAreasStep.length === 0 &&
    (!movements.canDig || movements.exclusionAreasBreak.length === 0) && !host.workerHost.unavailable
  if (useWorker) {
    const handle = await host.workerHost.reach({
      snapshot,
      lut: p.lut,
      cfg,
      targets: descriptors as GoalDescriptor[],
      start: p.start,
      deadline: p.deadline,
      exact: p.exact,
      maxCost: p.maxCost,
      dig,
      core: host.core
    }).catch(() => null)
    if (handle !== null) {
      try {
        return await host.abortable(handle.promise, signal, handle.cancel)
      } catch (error) {
        if (signal?.aborted === true) throw error
        // The worker died mid-search: this thread takes over.
      }
    }
  }
  const blockAt = (x: number, y: number, z: number): never => host.bot.blockAt(new Vec3(x, y, z), false) as never
  const solver = host.searchWork(() => {
    // Built-in raycast goals read the snapshot, as on the worker; custom goals keep their own world.
    const world = snapshot.states !== null ? new SnapshotRaycastWorld(snapshot.meta, snapshot.states, p.lut) : null
    const leaves = goals.map((g, i) => {
      const d = descriptors[i]
      return d !== null && world !== null && goalNeedsRaycast(d) ? targetLeaves(null, d, world) : targetLeaves(g, d, null)
    })
    const reach = new ReachEvaluator(leaves, { exact: p.exact, maxCost: p.maxCost })
    return new Solver(snapshot, cfg, reach, p.start, { timeout: Math.max(0, p.deadline - performance.now()), searchRadius: -1 },
      movements.exclusionAreasStep.length > 0
        ? (x, y, z) => { const b = blockAt(x, y, z); return b !== null ? movements.exclusionStep(b) : 0 }
        : null,
      dig !== null
        ? {
            data: dig,
            states: snapshot.allocStates(),
            breakExclusion: movements.exclusionAreasBreak.length > 0
              ? (x, y, z) => { const b = blockAt(x, y, z); return b !== null ? movements.exclusionBreak(b) : 0 }
              : null
          }
        : null)
  })
  for (;;) {
    const raw = host.searchWork(() => {
      host.refuseInRoute('reachable', p.epoch)
      if (signal?.aborted === true) throw host.abortReason(signal)
      return solver.computeReach(host.tickTimeout())
    })
    if (raw.status !== 'partial') {
      raw.engine = 'js'
      return raw
    }
    await new Promise(resolve => setImmediate(resolve))
  }
}

function verdicts (host: ReachHost, p: Prepared, raw: RawReachResult, startedAt: number): ReachableResult {
  const missing = p.snapshot.missingColumns
  const unloadedLimited = missing.size > 0 && host.touchedMissing(raw, missing)
  const searched = new Map(p.live.map((t, k) => [t, raw.targets[k]]))
  const out: ReachTarget[] = p.goals.map((_g, i) => {
    const t = searched.get(i)
    if (t?.reached === true) return { state: 'reached', cost: t.cost, end: { x: t.x, y: t.y, z: t.z } }
    const why: ReachTarget['why'] = raw.status === 'timeout'
      ? 'timeout'
      : t === undefined || outsideBox(p.descriptors[i], p.snapshot.meta)
        ? 'outside'
        : raw.boundaryLimited ? 'boundary' : unloadedLimited ? 'unloaded' : raw.costLimited ? 'cost' : undefined
    return why === undefined ? { state: 'unreachable' } : { state: 'unknown', why }
  })
  return {
    targets: out,
    status: raw.status === 'timeout' ? 'timeout' : 'complete',
    time: performance.now() - startedAt,
    visitedNodes: raw.visitedNodes,
    generatedNodes: raw.generatedNodes,
    boundaryLimited: raw.boundaryLimited,
    unloadedLimited,
    engine: raw.engine ?? 'js'
  }
}
