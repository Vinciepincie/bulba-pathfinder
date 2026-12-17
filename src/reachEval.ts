// Many targets in one search (pf.reachable): the heuristic is the minimum over unresolved targets,
// and a target resolves when a node meeting it is popped. rust/src/reach.rs mirrors this.
import { GoalAdapter } from './goalAdapter.js'
import { fastEvaluator } from './fastEvaluator.js'
import { instantiateGoal } from './goalSerde.js'
import type { Goal, RaycastWorld } from './goals.js'
import type { GoalEvaluator } from './solver.js'
import type { GoalDescriptor } from './types.js'

export interface RawReachTarget {
  reached: boolean
  /** Path cost to the first settled node that met the target (0 when not reached). */
  cost: number
  x: number
  y: number
  z: number
}

export interface RawReachResult {
  /** complete: every target resolved or the reachable graph exhausted. */
  status: 'complete' | 'partial' | 'timeout'
  cancelled: boolean
  time: number
  visitedNodes: number
  generatedNodes: number
  touchedChunks: Array<[number, number]>
  boundaryLimited: boolean
  /** A move was dropped by maxCost. */
  costLimited: boolean
  targets: RawReachTarget[]
  engine?: 'js' | 'wasm'
}

/** One target's evaluators: compositeAny of coordinate goals is split as wasm's flattenGoalSpecs does. */
export function targetLeaves (goal: Goal | null, d: GoalDescriptor | null, world: RaycastWorld | null): GoalEvaluator[] {
  if (d !== null) {
    const flat = flatLeaves(d)
    if (flat !== null) return flat
    return [new GoalAdapter(goal ?? instantiateGoal(d, world))]
  }
  if (goal === null) throw new Error('a reach target needs a goal or a descriptor')
  return [new GoalAdapter(goal)]
}

function flatLeaves (d: GoalDescriptor): GoalEvaluator[] | null {
  const ev = fastEvaluator(d)
  if (ev !== null) return [ev]
  if (d.type !== 'compositeAny') return null
  const children = d.goals as GoalDescriptor[]
  if (!Array.isArray(children) || children.length === 0) return null
  const out: GoalEvaluator[] = []
  for (const c of children) {
    const s = flatLeaves(c)
    if (s === null) return null
    out.push(...s)
  }
  return out
}

/** The goal of a reach search; Solver.computeReach drives it. */
export class ReachEvaluator implements GoalEvaluator {
  readonly exact: boolean
  /** Moves whose path cost exceeds this are not searched; -1 = no limit. */
  readonly maxCost: number
  readonly count: number
  /** Unresolved targets still in the search. */
  remaining: number
  /** Bumped whenever a target resolves: open entries may then hold a stale heuristic. */
  version = 0
  private leafEv: GoalEvaluator[]
  private leafTarget: number[]
  private readonly reached: Uint8Array
  private readonly cost: Float64Array
  private readonly end: Int32Array

  constructor (targets: ReadonlyArray<ReadonlyArray<GoalEvaluator>>, opts: { exact?: boolean, maxCost?: number } = {}) {
    this.exact = opts.exact === true
    this.maxCost = opts.maxCost !== undefined && opts.maxCost >= 0 ? opts.maxCost : -1
    this.count = targets.length
    this.remaining = targets.length
    this.leafEv = []
    this.leafTarget = []
    targets.forEach((leaves, t) => {
      if (leaves.length === 0) throw new Error(`reach target ${t} has no goal`)
      for (const ev of leaves) {
        this.leafEv.push(ev)
        this.leafTarget.push(t)
      }
    })
    this.reached = new Uint8Array(this.count)
    this.cost = new Float64Array(this.count)
    this.end = new Int32Array(this.count * 3)
  }

  /** Minimum over unresolved targets; 0 for the exact (Dijkstra) search. */
  heuristic (x: number, y: number, z: number): number {
    if (this.exact) return 0
    const evs = this.leafEv
    if (evs.length === 1) return evs[0].heuristic(x, y, z)
    let min = Number.MAX_VALUE
    for (let i = 0; i < evs.length; i++) {
      const h = evs[i].heuristic(x, y, z)
      if (h < min) min = h
    }
    return min
  }

  /** Reach searches never end on a node; computeReach resolves targets instead. */
  isEnd (): boolean {
    return false
  }

  /** Resolve every unresolved target this settled node meets. True when any did. */
  resolve (x: number, y: number, z: number, g: number): boolean {
    const evs = this.leafEv
    const tg = this.leafTarget
    let hit = false
    for (let i = 0; i < evs.length; i++) {
      const t = tg[i]
      if (this.reached[t] !== 0 || !evs[i].isEnd(x, y, z)) continue
      this.reached[t] = 1
      this.cost[t] = g
      this.end[t * 3] = x
      this.end[t * 3 + 1] = y
      this.end[t * 3 + 2] = z
      this.remaining--
      hit = true
    }
    if (hit) {
      // Drop resolved targets' leaves, order kept (rust reach.rs retain).
      const ev2: GoalEvaluator[] = []
      const tg2: number[] = []
      for (let i = 0; i < evs.length; i++) {
        if (this.reached[tg[i]] !== 0) continue
        ev2.push(evs[i])
        tg2.push(tg[i])
      }
      this.leafEv = ev2
      this.leafTarget = tg2
      this.version++
    }
    return hit
  }

  results (): RawReachTarget[] {
    const out: RawReachTarget[] = []
    for (let t = 0; t < this.count; t++) {
      const r = this.reached[t] !== 0
      out.push({
        reached: r,
        cost: r ? this.cost[t] : 0,
        x: this.end[t * 3],
        y: this.end[t * 3 + 1],
        z: this.end[t * 3 + 2]
      })
    }
    return out
  }
}
