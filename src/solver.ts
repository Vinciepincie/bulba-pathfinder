// A* stores snapshot cell IDs in reusable epoch-stamped arrays and a lazy-delete heap.
// Momentum states use sparse secondary slots linked per cell, avoiding a full state grid.
import { performance } from 'node:perf_hooks'
import { MinHeap } from './heap.js'
import { MoveGen, META_PARKOUR, META_USEONE, META_BOUNCE, META_CHAIN, META_RUN, META_AIM, META_DEEP, META_CLUTCH, MOM_NONE } from './moveGen.js'
import type { SnapshotView, StepExclusionFn, DigContext } from './moveGen.js'
import type { MovementsConfig, RawPathNode, SolveStatus } from './types.js'
import { ReachEvaluator } from './reachEval.js'
import type { RawReachResult } from './reachEval.js'

export interface GoalEvaluator {
  heuristic (x: number, y: number, z: number): number
  isEnd (x: number, y: number, z: number): boolean
}

export interface SolveOptions {
  /** Total think budget in wall-clock ms since solver construction. */
  timeout: number
  /** searchRadius cost slack; -1 = unbounded. */
  searchRadius: number
  /** Optional shared cancel flag (worker mode); non-zero aborts the solve. */
  cancelFlag?: Int32Array | null
}

export interface RawSolveResult {
  status: SolveStatus
  cancelled: boolean
  cost: number
  time: number
  visitedNodes: number
  generatedNodes: number
  path: RawPathNode[]
  touchedChunks: Array<[number, number]>
  boundaryLimited: boolean
  /** Moves were pruned by searchRadius, so a noPath is not proof. Set by both cores. */
  radiusLimited?: boolean
  /** Which engine produced this result ('js' when absent). */
  engine?: 'js' | 'wasm'
  /** Physics-verified hops stitched into the path (hopPipeline.ts, allowParkourPhysics). */
  hops?: number
}

/** Secondary (momentum) slots reserved beyond the cell region per solve. */
function momentumReserve (n: number): number {
  return n >> 3 > 4096 ? n >> 3 : 4096
}

// Concurrent solvers need separate arrays so live searches cannot overwrite each other.
class Arena {
  size = 0
  g = new Float64Array(0)
  parent = new Int32Array(0)
  meta = new Uint8Array(0)
  stamp = new Int32Array(0)
  closed = new Uint8Array(0)
  epoch = 0
  inUse = false
  /** First momentum entry per cell; trust it only when secCell points back to that cell. */
  momHead = new Int32Array(0)
  momHeadSize = 0
  secCell = new Int32Array(0)
  secDir = new Int32Array(0)
  secNext = new Int32Array(0)
  secCap = 0

  ensure (n: number, momentum: boolean): void {
    const need = momentum ? n + momentumReserve(n) : n
    if (need > this.size) {
      const cap = Math.ceil(need * 1.2)
      this.g = new Float64Array(cap)
      this.parent = new Int32Array(cap)
      this.meta = new Uint8Array(cap)
      this.stamp = new Int32Array(cap)
      this.closed = new Uint8Array(cap)
      this.size = cap
      // Keep epochs monotonic across growth so finished solvers cannot read a later solve's tables.
    }
    if (momentum && n > this.momHeadSize) {
      this.momHeadSize = Math.ceil(n * 1.2)
      this.momHead = new Int32Array(this.momHeadSize)
    }
    this.epoch++
    if (this.epoch === 0x7fffffff) {
      this.stamp.fill(0)
      this.epoch = 1
    }
  }

  /** Mid-solve growth of the slot arrays, contents preserved (stamps included). */
  growSlots (need: number): void {
    const cap = Math.ceil(need * 1.5)
    const g = new Float64Array(cap); g.set(this.g); this.g = g
    const parent = new Int32Array(cap); parent.set(this.parent); this.parent = parent
    const meta = new Uint8Array(cap); meta.set(this.meta); this.meta = meta
    const stamp = new Int32Array(cap); stamp.set(this.stamp); this.stamp = stamp
    const closed = new Uint8Array(cap); closed.set(this.closed); this.closed = closed
    this.size = cap
  }

  growSec (need: number): void {
    const cap = Math.ceil(need * 1.5)
    const cell = new Int32Array(cap); cell.set(this.secCell); this.secCell = cell
    const dir = new Int32Array(cap); dir.set(this.secDir); this.secDir = dir
    const next = new Int32Array(cap); next.set(this.secNext); this.secNext = next
    this.secCap = cap
  }
}

const arenaPool: Arena[] = []
const MAX_POOLED_ARENAS = 4

function acquireArena (n: number, momentum: boolean): Arena {
  const need = momentum ? n + momentumReserve(n) : n
  let arena = arenaPool.find(a => !a.inUse && a.size >= need) ?? arenaPool.find(a => !a.inUse)
  if (!arena) {
    arena = new Arena()
    if (arenaPool.length < MAX_POOLED_ARENAS) arenaPool.push(arena)
  }
  arena.inUse = true
  arena.ensure(n, momentum)
  return arena
}

// Abandoned (never-finished) solvers release their arena on GC.
const arenaFinalizer = new FinalizationRegistry<Arena>((arena) => {
  arena.inUse = false
})

export class Solver {
  private readonly snap: SnapshotView
  private readonly moveGen: MoveGen
  private readonly goal: GoalEvaluator
  private readonly heap = new MinHeap(4096)
  private readonly startTime: number
  private readonly timeout: number
  private readonly maxCost: number
  private readonly cancelFlag: Int32Array | null
  private readonly myEpoch: number

  private readonly w: number
  private readonly l: number
  private readonly x0: number
  private readonly y0: number
  private readonly z0: number
  /** Cell count: slots below it are cells at momentum NONE. */
  private readonly n: number
  private readonly momentum: boolean
  /** Momentum slots created so far this solve (secondary region length). */
  private secCount = 0

  private readonly arena: Arena
  private bestIdx: number
  private bestH: number
  private readonly startIdx: number
  private visited = 0
  private openCount = 0
  private readonly chunkSet = new Set<number>()
  private readonly chunkList: Array<[number, number]> = []
  private done = false
  /** A move was pruned by the search radius (maxCost). */
  private radiusPruned = false
  /** Saved terminal result; compute() must not read an array pool released to another solve. */
  private finalResult: RawSolveResult | null = null
  /** computeReach's terminal result, kept like finalResult. */
  private finalReach: RawReachResult | null = null
  /** computeReach dropped a move by its maxCost. */
  private costPruned = false
  /** Per-node toBreak (cell indices) for canDig solves; lazily created. */
  private breaks: Map<number, number[]> | null = null
  /** Per-node slime stand cell for META_BOUNCE moves; lazily created. */
  private vias: Map<number, number> | null = null
  /** Per-node AIM byte for META_AIM moves; lazily created. */
  private aims: Map<number, number> | null = null

  constructor (
    snap: SnapshotView,
    cfg: MovementsConfig,
    goal: GoalEvaluator,
    start: { x: number, y: number, z: number },
    opts: SolveOptions,
    stepExclusion: StepExclusionFn = null,
    dig: DigContext | null = null
  ) {
    this.snap = snap
    this.goal = goal
    this.moveGen = new MoveGen(snap, cfg, stepExclusion, dig)
    this.startTime = performance.now()
    this.timeout = opts.timeout
    this.cancelFlag = opts.cancelFlag ?? null

    const m = snap.meta
    this.w = m.w
    this.l = m.l
    this.x0 = m.x0
    this.y0 = m.y0
    this.z0 = m.z0

    const n = m.w * m.h * m.l
    this.n = n
    this.momentum = this.moveGen.parkourMomentum
    const arena = acquireArena(n, this.momentum)
    this.arena = arena
    this.myEpoch = arena.epoch
    arenaFinalizer.register(this, arena, this)

    const sIdx = this.moveGen.cellIndex(start.x, start.y, start.z)
    const h0 = goal.heuristic(start.x, start.y, start.z)
    this.maxCost = opts.searchRadius < 0 ? -1 : h0 + opts.searchRadius
    this.bestH = h0
    this.startIdx = sIdx
    this.bestIdx = sIdx

    if (sIdx >= 0) {
      arena.stamp[sIdx] = this.myEpoch
      arena.closed[sIdx] = 0
      arena.g[sIdx] = 0
      arena.parent[sIdx] = -1
      arena.meta[sIdx] = 0
      this.heap.push(sIdx, h0)
      this.openCount = 1
    }
    // An out-of-box start cannot be searched; report a boundary-limited failure.
  }

  private finish (result: RawSolveResult): RawSolveResult {
    if (!this.done) {
      this.done = true
      this.finalResult = result
      this.arena.inUse = false
      arenaFinalizer.unregister(this)
    }
    return result
  }

  /** Number of momentum (cell, direction) states created this solve. */
  get momentumStates (): number {
    return this.secCount
  }

  /** Visited chunk keys for astarContext consumers. */
  get visitedChunks (): Set<string> {
    const out = new Set<string>()
    for (const [cx, cz] of this.chunkList) out.add(`${cx},${cz}`)
    return out
  }

  /** Whether this search opened the cell at any momentum, while it still owns the arrays.
   * Returns false after another solve reuses them; unreached cells guide physics-hop discovery. */
  reached (x: number, y: number, z: number): boolean {
    const lx = x - this.x0
    const ly = y - this.y0
    const lz = z - this.z0
    const m = this.snap.meta
    if (lx < 0 || lx >= m.w || ly < 0 || ly >= m.h || lz < 0 || lz >= m.l) return false
    const arena = this.arena
    if (arena.epoch !== this.myEpoch) return false
    const cell = (ly * this.l + lz) * this.w + lx
    if (arena.stamp[cell] === this.myEpoch) return true
    if (!this.momentum) return false
    let k = arena.momHead[cell]
    if (k < 0 || k >= this.secCount || arena.secCell[k] !== cell) return false
    for (;;) {
      if (arena.stamp[this.n + k] === this.myEpoch) return true
      const nx = arena.secNext[k]
      if (nx < 0) return false
      k = nx
    }
  }

  /** Cell index of a slot (momentum slots map back through the secondary). */
  private cellOf (slot: number): number {
    return slot < this.n ? slot : this.arena.secCell[slot - this.n]
  }

  /** Momentum of a slot (MOM_NONE for the cell region). */
  private momOf (slot: number): number {
    return slot < this.n ? MOM_NONE : this.arena.secDir[slot - this.n]
  }

  /** Find or create a slot for (cell, momentum); NONE uses the cell's own slot.
   * Per-cell lists are valid only when their first entry points back to the cell. */
  private slotFor (cell: number, mom: number): number {
    if (mom === MOM_NONE) return cell
    const arena = this.arena
    let k = arena.momHead[cell]
    let first = -1
    if (k >= 0 && k < this.secCount && arena.secCell[k] === cell) {
      first = k
      for (;;) {
        if (arena.secDir[k] === mom) return this.n + k
        const nx = arena.secNext[k]
        if (nx < 0) break
        k = nx
      }
    }
    const idx = this.secCount++
    if (this.n + idx >= arena.size) arena.growSlots(this.n + idx + 1)
    if (idx >= arena.secCap) arena.growSec(idx + 1)
    arena.secCell[idx] = cell
    arena.secDir[idx] = mom
    arena.secNext[idx] = first
    arena.momHead[cell] = idx
    return this.n + idx
  }

  private decodeX (idx: number): number {
    return (idx % this.w) + this.x0
  }

  private decodeZ (idx: number): number {
    return (Math.floor(idx / this.w) % this.l) + this.z0
  }

  private decodeY (idx: number): number {
    return Math.floor(idx / (this.w * this.l)) + this.y0
  }

  private makeResult (status: SolveStatus, node: number, cancelled = false): RawSolveResult {
    const arena = this.arena
    const path: RawPathNode[] = []
    const idxs: number[] = []
    let end = node
    if (node >= 0) {
      let cur = node
      while (cur >= 0 && arena.stamp[cur] === this.myEpoch && arena.parent[cur] >= 0) {
        idxs.push(cur)
        const parent = arena.parent[cur]
        const meta = arena.meta[cur]
        const cell = this.cellOf(cur)
        const x = this.decodeX(cell)
        const y = this.decodeY(cell)
        const z = this.decodeZ(cell)
        const node: RawPathNode = {
          x,
          y,
          z,
          cost: arena.g[cur] - arena.g[parent],
          parkour: (meta & META_PARKOUR) !== 0,
          useOne: (meta & META_USEONE) !== 0 ? { x, y, z } : null
        }
        if ((meta & META_RUN) !== 0) node.run = true
        if ((meta & META_CLUTCH) !== 0) node.clutch = true
        if ((meta & META_AIM) !== 0) {
          const aim = this.aims?.get(cur)
          if (aim !== undefined) node.aim = aim
        }
        const breakCells = this.breaks?.get(cur)
        if (breakCells !== undefined) {
          node.toBreak = breakCells.map(idx => ({
            x: this.decodeX(idx),
            y: this.decodeY(idx),
            z: this.decodeZ(idx)
          }))
        }
        if ((meta & (META_BOUNCE | META_CHAIN)) !== 0) {
          const via = this.vias?.get(cur)
          if (via !== undefined) node.via = { x: this.decodeX(via), y: this.decodeY(via), z: this.decodeZ(via) }
          if ((meta & META_CHAIN) !== 0) node.chain = true
        }
        path.push(node)
        cur = parent
      }
      path.reverse()
      idxs.reverse()
      // Only a whole path may spend a bucket on a one-way drop: a partial stops before it (lib.rs serialize_result).
      if (status !== 'success') {
        const cut = path.findIndex(n => n.clutch === true)
        if (cut >= 0) {
          path.length = cut
          end = cut > 0 ? idxs[cut - 1] : -1
        }
      }
    }
    return {
      status,
      cancelled,
      cost: end >= 0 && arena.stamp[end] === this.myEpoch ? arena.g[end] : 0,
      time: performance.now() - this.startTime,
      visitedNodes: this.visited,
      generatedNodes: this.visited + this.openCount,
      path,
      touchedChunks: this.chunkList.slice(),
      boundaryLimited: this.moveGen.boundaryTouched,
      radiusLimited: this.radiusPruned
    }
  }

  /** Resume for up to `sliceMs`; returns partial on slice expiry, timeout on total budget expiry,
   * or success/noPath when finished. Terminal results remain available after arrays are released. */
  compute (sliceMs: number): RawSolveResult {
    if (this.done) {
      // Released arrays may belong to another solve; return the saved result.
      return this.finalResult ?? this.makeEmptyResult('noPath')
    }
    if (this.startIdx < 0) {
      return this.finish(this.makeEmptyResult('noPath'))
    }
    const computeStart = performance.now()
    const heap = this.heap
    const goal = this.goal
    const moveGen = this.moveGen
    const arena = this.arena
    const myEpoch = this.myEpoch
    const maxCost = this.maxCost
    const momentum = this.momentum
    let sinceCheck = 0

    while (!heap.isEmpty()) {
      if (++sinceCheck >= 32) {
        sinceCheck = 0
        const now = performance.now()
        if (this.cancelFlag !== null && Atomics.load(this.cancelFlag, 0) !== 0) {
          return this.finish(this.makeResult('timeout', this.bestIdx, true))
        }
        if (now - computeStart > sliceMs) {
          return this.makeResult('partial', this.bestIdx)
        }
        if (now - this.startTime > this.timeout) {
          return this.finish(this.makeResult('timeout', this.bestIdx))
        }
      }

      const idx = heap.pop()
      if (arena.stamp[idx] !== myEpoch || arena.closed[idx] !== 0) continue // stale duplicate

      const cell = momentum ? this.cellOf(idx) : idx
      const x = this.decodeX(cell)
      const y = this.decodeY(cell)
      const z = this.decodeZ(cell)

      if (goal.isEnd(x, y, z)) {
        return this.finish(this.makeResult('success', idx))
      }

      arena.closed[idx] = 1
      this.visited++
      this.openCount--

      const chunkKey = (x >> 4) * 4194304 + (z >> 4)
      if (!this.chunkSet.has(chunkKey)) {
        this.chunkSet.add(chunkKey)
        this.chunkList.push([x >> 4, z >> 4])
      }

      moveGen.generate(x, y, z, momentum ? this.momOf(idx) : MOM_NONE)
      const count = moveGen.outCount
      // Grow before capturing array views; each neighbour may need a new momentum slot.
      if (momentum && this.n + this.secCount + count > arena.size) arena.growSlots(this.n + this.secCount + count)
      const gAll = arena.g
      const parentAll = arena.parent
      const metaAll = arena.meta
      const stampAll = arena.stamp
      const closedAll = arena.closed
      const outIdx = moveGen.outIdx
      const outX = moveGen.outX
      const outY = moveGen.outY
      const outZ = moveGen.outZ
      const outCost = moveGen.outCost
      const outMeta = moveGen.outMeta
      const outBreaks = moveGen.outBreaks
      const outVia = moveGen.outVia
      const outMom = moveGen.outMom
      const g = gAll[idx]

      for (let i = 0; i < count; i++) {
        const nIdx = momentum ? this.slotFor(outIdx[i], outMom[i]) : outIdx[i]
        const touched = stampAll[nIdx] === myEpoch

        const g2 = g + outCost[i]
        const h = goal.heuristic(outX[i], outY[i], outZ[i])
        if (maxCost > 0 && g2 + h > maxCost) {
          this.radiusPruned = true
          continue
        }

        if (touched) {
          if (closedAll[nIdx] !== 0) {
            // Parkour makes the octile heuristic inadmissible, so a closed node can get a cheaper route.
            if (gAll[nIdx] <= g2) continue
            closedAll[nIdx] = 0
            this.visited-- // Count unique closed nodes when reopening.
            this.openCount++
          } else {
            // Equal-cost routes replace the parent to preserve tie-breaking order.
            if (gAll[nIdx] < g2) continue
          }
        } else {
          stampAll[nIdx] = myEpoch
          closedAll[nIdx] = 0
        }

        gAll[nIdx] = g2
        parentAll[nIdx] = idx
        // A deep drop can make every remaining node unable to climb back.
        metaAll[nIdx] = outMeta[i] | (metaAll[idx] & META_DEEP)
        const br = outBreaks[i]
        if (br !== null) {
          (this.breaks ??= new Map()).set(nIdx, br)
        } else if (this.breaks !== null) {
          this.breaks.delete(nIdx)
        }
        const via = outVia[i]
        if (via >= 0) {
          (this.vias ??= new Map()).set(nIdx, via)
        } else if (this.vias !== null) {
          this.vias.delete(nIdx)
        }
        const aim = moveGen.outAim[i]
        if (aim !== 0) {
          (this.aims ??= new Map()).set(nIdx, aim)
        } else if (this.aims !== null) {
          this.aims.delete(nIdx)
        }
        if (h < this.bestH && (metaAll[nIdx] & META_DEEP) === 0) {
          this.bestH = h
          this.bestIdx = nIdx
        }
        if (!touched) this.openCount++
        heap.push(nIdx, g2 + h)
      }
    }

    return this.finish(this.makeResult('noPath', this.bestIdx))
  }

  /**
   * Many-target search (pf.reachable): the goal must be a ReachEvaluator. Targets resolve when a node meeting them
   * is popped and the search keeps expanding. No paths. Mirrors rust/src/reach.rs reach_run.
   */
  computeReach (sliceMs: number): RawReachResult {
    const reach = this.goal
    if (!(reach instanceof ReachEvaluator)) throw new Error('computeReach needs a ReachEvaluator goal')
    if (this.done) return this.finalReach ?? this.reachResult(reach, 'complete')
    const finish = (r: RawReachResult): RawReachResult => {
      this.finish(this.makeEmptyResult('noPath'))
      this.finalReach = r
      return r
    }
    // Checked on entry as wasm's batch loop does: a short search must not outrun a cancel or a spent budget.
    if (this.cancelFlag !== null && Atomics.load(this.cancelFlag, 0) !== 0) {
      const r = this.reachResult(reach, 'timeout')
      r.cancelled = true
      return finish(r)
    }
    if (performance.now() - this.startTime > this.timeout) return finish(this.reachResult(reach, 'timeout'))
    if (this.startIdx < 0) return finish(this.reachResult(reach, 'complete'))
    const computeStart = performance.now()
    const heap = this.heap
    const moveGen = this.moveGen
    const arena = this.arena
    const myEpoch = this.myEpoch
    const momentum = this.momentum
    const exact = reach.exact
    const maxCost = reach.maxCost
    let sinceCheck = 0

    while (!heap.isEmpty()) {
      if (++sinceCheck >= 32) {
        sinceCheck = 0
        const now = performance.now()
        if (this.cancelFlag !== null && Atomics.load(this.cancelFlag, 0) !== 0) {
          const r = this.reachResult(reach, 'timeout')
          r.cancelled = true
          return finish(r)
        }
        // The total budget first: slices shorter than one check interval must not hide it.
        if (now - this.startTime > this.timeout) return finish(this.reachResult(reach, 'timeout'))
        if (now - computeStart > sliceMs) return this.reachResult(reach, 'partial')
      }

      const idx = heap.pop()
      if (arena.stamp[idx] !== myEpoch || arena.closed[idx] !== 0) continue
      const cell = momentum ? this.cellOf(idx) : idx
      const x = this.decodeX(cell)
      const y = this.decodeY(cell)
      const z = this.decodeZ(cell)
      const g = arena.g[idx]
      // A resolved target can raise the heuristic: requeue an entry whose priority went stale.
      if (!exact && reach.version !== 0) {
        const f = g + reach.heuristic(x, y, z)
        if (f > heap.poppedF) {
          heap.push(idx, f)
          continue
        }
      }
      if (reach.resolve(x, y, z, g) && reach.remaining === 0) return finish(this.reachResult(reach, 'complete'))

      arena.closed[idx] = 1
      this.visited++
      this.openCount--
      const chunkKey = (x >> 4) * 4194304 + (z >> 4)
      if (!this.chunkSet.has(chunkKey)) {
        this.chunkSet.add(chunkKey)
        this.chunkList.push([x >> 4, z >> 4])
      }

      moveGen.generate(x, y, z, momentum ? this.momOf(idx) : MOM_NONE)
      const count = moveGen.outCount
      if (momentum && this.n + this.secCount + count > arena.size) arena.growSlots(this.n + this.secCount + count)
      const gAll = arena.g
      const stampAll = arena.stamp
      const closedAll = arena.closed
      const outIdx = moveGen.outIdx
      const outCost = moveGen.outCost
      const outMom = moveGen.outMom
      for (let i = 0; i < count; i++) {
        const nIdx = momentum ? this.slotFor(outIdx[i], outMom[i]) : outIdx[i]
        const touched = stampAll[nIdx] === myEpoch
        const g2 = g + outCost[i]
        if (maxCost >= 0 && g2 > maxCost) {
          this.costPruned = true
          continue
        }
        if (touched) {
          if (closedAll[nIdx] !== 0) {
            if (gAll[nIdx] <= g2) continue
            closedAll[nIdx] = 0
            this.visited--
            this.openCount++
          } else if (gAll[nIdx] < g2) {
            continue
          }
        } else {
          stampAll[nIdx] = myEpoch
          closedAll[nIdx] = 0
          this.openCount++
        }
        gAll[nIdx] = g2
        heap.push(nIdx, exact ? g2 : g2 + reach.heuristic(moveGen.outX[i], moveGen.outY[i], moveGen.outZ[i]))
      }
    }
    return finish(this.reachResult(reach, 'complete'))
  }

  private reachResult (reach: ReachEvaluator, status: RawReachResult['status']): RawReachResult {
    return {
      status,
      cancelled: false,
      time: performance.now() - this.startTime,
      visitedNodes: this.visited,
      generatedNodes: this.visited + this.openCount,
      touchedChunks: this.chunkList.slice(),
      boundaryLimited: this.moveGen.boundaryTouched,
      costLimited: this.costPruned,
      targets: reach.results()
    }
  }

  private makeEmptyResult (status: SolveStatus): RawSolveResult {
    return {
      status,
      cancelled: false,
      cost: 0,
      time: performance.now() - this.startTime,
      visitedNodes: this.visited,
      generatedNodes: this.visited + this.openCount,
      path: [],
      touchedChunks: this.chunkList.slice(),
      boundaryLimited: this.moveGen.boundaryTouched,
      radiusLimited: this.radiusPruned
    }
  }
}
