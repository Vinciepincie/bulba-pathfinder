// Accelerate supported goals with the Rust wasm core; load failures fall back to JavaScript.
// Snapshot and dig inputs stay resident by content key; epoch stamps avoid clearing search arrays.
import type { GoalDescriptor, MovementsConfig, RawPathNode, DigData, SnapshotMeta } from '../types.js'
import type { RawSolveResult } from '../solver.js'
import type { RawReachResult, RawReachTarget } from '../reachEval.js'
import { getParkourExtTable, serializeParkourTable } from '../parkourTable.js'
import { J_RUN, J_LOW_RUN, J_CHAIN, ENVELOPE_SAFETY_MARGIN } from '../parkourEnvelope.js'

interface WasmExports {
  memory: WebAssembly.Memory
  wasm_alloc (size: number): number
  wasm_free (ptr: number, size: number): void
  snap_begin (n: number, statesLen: number, specialLen: number): void
  snap_flags_ptr (): number
  snap_heights_ptr (): number
  snap_states_ptr (): number
  snap_special_ptr (): number
  snap_thin_begin (len: number): void
  snap_thin_ptr (): number
  ext_begin? (len: number): void
  ext_ptr? (): number
  ext_commit? (): number
  snap_set_meta (x0: number, y0: number, z0: number, w: number, h: number, l: number, worldMinY: number): void
  dig_begin (len: number): void
  dig_labor_ptr (): number
  dig_flags_ptr (): number
  solve_init (params: number): number
  solve_run (maxExpansions: number): number
  finalize (status: number): number
  result_ptr (): number
  arena_reserve (n: number, momentum: number): void
  node_reached? (x: number, y: number, z: number): number
  vol_begin? (n: number): void
  vol_ptr? (): number
  reach_init? (params: number): number
  reach_run? (maxExpansions: number): number
  reach_finalize? (status: number): number
}

const GOAL_KINDS: Record<string, number> = {
  block: 0,
  near: 1,
  follow: 1,
  xz: 2,
  nearxz: 3,
  y: 4,
  getToBlock: 5
}

interface GoalSpec {
  kind: number
  gx: number
  gy: number
  gz: number
  rangeSq: number
}

const MAX_GOAL_SPECS = 4096 // matches the solve_init cap in lib.rs

/** Extended-parkour table serialized on first use and shared across solves. */
let cachedExtBlob: ArrayBuffer | null = null

/** Flatten coordinate goals into wasm specs; compositeAny works because minimum is associative.
 * Return null if any leaf needs JavaScript goal evaluation. */
export function flattenGoalSpecs (d: GoalDescriptor): GoalSpec[] | null {
  const kind = GOAL_KINDS[d.type]
  if (kind !== undefined) {
    return [{
      kind,
      gx: (d.x as number) ?? 0,
      gy: (d.y as number) ?? 0,
      gz: (d.z as number) ?? 0,
      rangeSq: (d.rangeSq as number) ?? 0
    }]
  }
  if (d.type === 'compositeAny') {
    const children = d.goals as GoalDescriptor[]
    if (!Array.isArray(children) || children.length === 0) return null
    const specs: GoalSpec[] = []
    for (const child of children) {
      const s = flattenGoalSpecs(child)
      if (!s) return null
      specs.push(...s)
      if (specs.length > MAX_GOAL_SPECS) return null
    }
    return specs
  }
  return null
}

export function wasmSupportsGoal (d: GoalDescriptor): boolean {
  return flattenGoalSpecs(d) !== null
}

export interface WasmSnapshotInput {
  meta: SnapshotMeta
  flags: Uint8Array
  heights: Uint8Array
  states: Uint16Array | null
  special?: Uint8Array | null
  thin?: Uint8Array | null
  entityIdx: Int32Array
  entityWeight: Int32Array
  /** Banned (from cell, to cell) move pairs (SnapshotView.bannedEdges). */
  bannedEdges?: Int32Array | null
  /** Cost-volume grid (SnapshotView.volume), one u16 per cell; null or absent without volumes. */
  volume?: Uint16Array | null
  /** Content key of `volume` for residency; absent means upload every solve. */
  volumeKey?: string
}

export interface WasmSolveOptions {
  timeout: number
  searchRadius: number
  sliceMs: number
  cancelFlag: Int32Array | null
  onPartial: (result: RawSolveResult) => void
  /** Runs right after solve_init in place of the solve loop (solveReach); its return is the result. */
  afterInit?: (startTime: number) => RawSolveResult
}

export class WasmSolver {
  private readonly exports: WasmExports
  /** Content key of the snapshot currently resident in wasm memory. */
  private lastSnapKey: string | null = null
  /** Fingerprint of the dig tables currently resident in wasm memory. */
  private lastDigKey: string | null = null
  /** Whether the extended-parkour table is resident in the core (ext_begin / ext_commit). */
  private extResident = false
  /** Residency key of the volume grid in the core: '' none, null unknown (after a failure). */
  private lastVolKey: string | null = ''

  private constructor (exports: WasmExports) {
    this.exports = exports
  }

  /** Null when no wasm payload is embedded or instantiation fails. */
  static async create (): Promise<WasmSolver | null> {
    try {
      const { wasmBase64 } = await import('./solverWasmData.js')
      if (!wasmBase64) return null
      const bytes = Buffer.from(wasmBase64, 'base64')
      const { instance } = await WebAssembly.instantiate(bytes, {})
      return new WasmSolver(instance.exports as unknown as WasmExports)
    } catch (error) {
      console.warn('[bulba-pathfinder] wasm solver unavailable, using JS solver:', (error as Error).message)
      return null
    }
  }

  /** Grow the wasm search arrays to at least `cells`; no-op when the reserve export is absent. */
  reserve (cells: number): void {
    if (typeof this.exports.arena_reserve !== 'function') return
    this.exports.arena_reserve(Math.max(0, Math.floor(cells)), 1)
  }

  /** Whether the last solve reached a cell, for physics-hop discovery; false without the wasm export. */
  reached (x: number, y: number, z: number): boolean {
    return this.exports.node_reached !== undefined && this.exports.node_reached(x, y, z) === 1
  }

  /** Solve in batches, checking cancellation and budget and emitting interim partials between them. */
  solve (
    snap: WasmSnapshotInput,
    cfg: MovementsConfig,
    goal: GoalDescriptor,
    start: { x: number, y: number, z: number },
    dig: DigData | null,
    opts: WasmSolveOptions
  ): RawSolveResult {
    try {
      return this.solveInner(snap, cfg, goal, start, dig, opts)
    } catch (error) {
      // A partial upload or trap can invalidate residency; force a full upload next time.
      this.lastSnapKey = null
      this.lastDigKey = null
      this.extResident = false
      this.lastVolKey = null
      throw error
    }
  }

  /**
   * Many targets in one search (rust/src/reach.rs): one coordinate goal descriptor per target. The upload and
   * solve_init are the solve's own; reach_init and reach_run replace the solve loop.
   */
  solveReach (
    snap: WasmSnapshotInput,
    cfg: MovementsConfig,
    targets: ReadonlyArray<GoalDescriptor>,
    start: { x: number, y: number, z: number },
    dig: DigData | null,
    opts: { timeout: number, exact: boolean, maxCost: number, cancelFlag: Int32Array | null }
  ): RawReachResult {
    const ex = this.exports
    if (ex.reach_init === undefined || ex.reach_run === undefined || ex.reach_finalize === undefined) {
      throw new Error('wasm core has no reach support')
    }
    if (targets.length === 0) throw new RangeError('no reach targets')
    const specTarget: number[] = []
    targets.forEach((d, t) => {
      const s = flattenGoalSpecs(d)
      if (s === null) throw new Error(`wasm solver does not support goal type ${d.type}`)
      for (let k = 0; k < s.length; k++) specTarget.push(t)
    })
    if (specTarget.length > MAX_GOAL_SPECS) throw new RangeError(`${specTarget.length} goal specs, at most ${MAX_GOAL_SPECS}`)
    const out: { r: RawReachResult | null } = { r: null }
    this.solve(snap, cfg, { type: 'compositeAny', goals: targets.slice() }, start, dig, {
      timeout: opts.timeout,
      searchRadius: -1,
      sliceMs: 1e9,
      cancelFlag: opts.cancelFlag,
      onPartial: () => {},
      afterInit: (startTime) => {
        out.r = this.runReach(targets.length, specTarget, startTime, opts)
        return { status: 'noPath', cancelled: false, cost: 0, time: 0, visitedNodes: 0, generatedNodes: 0, path: [], touchedChunks: [], boundaryLimited: false }
      }
    })
    if (out.r === null) throw new Error('wasm reach did not run')
    return out.r
  }

  private runReach (
    count: number,
    specTarget: number[],
    startTime: number,
    opts: { timeout: number, exact: boolean, maxCost: number, cancelFlag: Int32Array | null }
  ): RawReachResult {
    const ex = this.exports
    const size = 4 + 8 + 4 + 4 + 4 * specTarget.length
    const ptr = ex.wasm_alloc(size)
    try {
      const view = new DataView(ex.memory.buffer)
      let off = ptr
      view.setInt32(off, opts.exact ? 1 : 0, true); off += 4
      view.setFloat64(off, opts.maxCost >= 0 ? opts.maxCost : -1, true); off += 8
      view.setInt32(off, count, true); off += 4
      view.setInt32(off, specTarget.length, true); off += 4
      for (const t of specTarget) { view.setInt32(off, t, true); off += 4 }
      const rc = (ex.reach_init as (p: number) => number)(ptr)
      if (rc !== 0) throw new Error(`wasm reach_init rejected the parameters (code ${rc})`)
    } finally {
      ex.wasm_free(ptr, size)
    }
    const run = ex.reach_run as (n: number) => number
    // Every expansion evaluates each open spec: keep a batch near 2048 single-spec expansions of work.
    const batch = Math.max(32, Math.min(2048, Math.floor(65536 / specTarget.length)))
    // Checks come first: a query cancelled during the upload does no search.
    for (;;) {
      if (opts.cancelFlag !== null && Atomics.load(opts.cancelFlag, 0) !== 0) {
        const r = this.readReach(2, startTime)
        r.cancelled = true
        return r
      }
      if (performance.now() - startTime > opts.timeout) return this.readReach(2, startTime)
      if (run(batch) === 1) return this.readReach(0, startTime)
    }
  }

  private readReach (status: number, startTime: number): RawReachResult {
    const ex = this.exports
    const len = (ex.reach_finalize as (s: number) => number)(status)
    const view = new DataView(ex.memory.buffer, ex.result_ptr(), len)
    let off = 0
    const statusByte = view.getUint8(off); off += 1
    const limits = view.getUint8(off); off += 1
    const visitedNodes = view.getUint32(off, true); off += 4
    const generatedNodes = view.getUint32(off, true); off += 4
    const chunkCount = view.getUint32(off, true); off += 4
    const touchedChunks: Array<[number, number]> = []
    for (let i = 0; i < chunkCount; i++) {
      touchedChunks.push([view.getInt32(off, true), view.getInt32(off + 4, true)])
      off += 8
    }
    const n = view.getUint32(off, true); off += 4
    const targets: RawReachTarget[] = []
    for (let t = 0; t < n; t++) {
      const reached = view.getUint8(off) !== 0
      const cost = view.getFloat64(off + 1, true)
      const x = view.getInt32(off + 9, true)
      const y = view.getInt32(off + 13, true)
      const z = view.getInt32(off + 17, true)
      off += 21
      targets.push({ reached, cost, x, y, z })
    }
    return {
      status: (['complete', 'partial', 'timeout'] as const)[statusByte] ?? 'timeout',
      cancelled: false,
      time: performance.now() - startTime,
      visitedNodes,
      generatedNodes,
      touchedChunks,
      boundaryLimited: (limits & 1) !== 0,
      costLimited: (limits & 2) !== 0,
      targets
    }
  }

  private solveInner (
    snap: WasmSnapshotInput,
    cfg: MovementsConfig,
    goal: GoalDescriptor,
    start: { x: number, y: number, z: number },
    dig: DigData | null,
    opts: WasmSolveOptions
  ): RawSolveResult {
    const ex = this.exports
    const startTime = performance.now()
    const m = snap.meta
    const n = m.w * m.h * m.l
    const timing = process.env.PF_SOLVE_TIMING === '1'
    let uploadMs = 0
    let initMs = 0

    const specs = flattenGoalSpecs(goal)
    if (!specs) throw new Error(`wasm solver does not support goal type ${goal.type}`)

    const statesLen = cfg.canDig && snap.states ? snap.states.length : 0
    const specialLen = snap.special ? snap.special.length : 0
    const thinLen = snap.thin ? snap.thin.length : 0
    const snapKey = `${m.generation}:${m.patchCount}:${m.x0},${m.y0},${m.z0}:${m.w}x${m.h}x${m.l}:${statesLen}:${specialLen}:${thinLen}`
    if (this.lastSnapKey !== snapKey) {
      this.lastSnapKey = null // a failure below must not leave a stale claim
      ex.snap_begin(n, statesLen, specialLen)
      ex.snap_thin_begin(thinLen)
      const flagsPtr = ex.snap_flags_ptr()
      const heightsPtr = ex.snap_heights_ptr()
      const statesPtr = statesLen > 0 ? ex.snap_states_ptr() : 0
      const specialPtr = specialLen > 0 ? ex.snap_special_ptr() : 0
      const thinPtr = thinLen > 0 ? ex.snap_thin_ptr() : 0
      // snap_begin can grow memory and detach existing views.
      const mem = new Uint8Array(ex.memory.buffer)
      mem.set(snap.flags, flagsPtr)
      mem.set(snap.heights, heightsPtr)
      if (statesLen > 0) {
        mem.set(new Uint8Array(snap.states!.buffer, snap.states!.byteOffset, statesLen * 2), statesPtr)
      }
      if (thinLen > 0) mem.set(snap.thin!, thinPtr)
      if (specialLen > 0) {
        mem.set(snap.special!, specialPtr)
      }
      ex.snap_set_meta(m.x0, m.y0, m.z0, m.w, m.h, m.l, m.worldMinY)
      this.lastSnapKey = snapKey
      if (timing) uploadMs = performance.now() - startTime
    }

    // Volume residency is independent of the snapshot: two goals share blocks, not volumes.
    const vol = snap.volume ?? null
    if (vol !== null) {
      if (vol.length !== n) throw new RangeError(`volume grid has ${vol.length} cells, the snapshot ${n}`)
      if (ex.vol_begin === undefined || ex.vol_ptr === undefined) throw new Error('wasm core has no cost-volume support')
      const volKey = snap.volumeKey !== undefined && snap.volumeKey !== '' ? `${n}:${snap.volumeKey}` : null
      if (volKey === null || this.lastVolKey !== volKey) {
        this.lastVolKey = null
        ex.vol_begin(n)
        const volPtr = ex.vol_ptr()
        // vol_begin can grow memory: take the view after it.
        new Uint8Array(ex.memory.buffer).set(new Uint8Array(vol.buffer, vol.byteOffset, n * 2), volPtr)
        this.lastVolKey = volKey
      }
    } else if (this.lastVolKey !== '') {
      if (ex.vol_begin !== undefined) ex.vol_begin(0)
      this.lastVolKey = ''
    }

    if (cfg.canDig && dig) {
      const digKey = dig.fingerprint ? `${dig.fingerprint}:${dig.labor.length}` : null
      if (digKey === null || this.lastDigKey !== digKey) {
        this.lastDigKey = null
        ex.dig_begin(dig.labor.length)
        const laborPtr = ex.dig_labor_ptr()
        const digFlagsPtr = ex.dig_flags_ptr()
        const mem = new Uint8Array(ex.memory.buffer)
        mem.set(new Uint8Array(dig.labor.buffer, dig.labor.byteOffset, dig.labor.length * 4), laborPtr)
        mem.set(dig.flags, digFlagsPtr)
        this.lastDigKey = digKey
      }
    }

    const entityCount = snap.entityIdx.length
    const entitySize = entityCount * 8
    const bannedPairs = snap.bannedEdges != null ? snap.bannedEdges.length >> 1 : 0
    const paramsSize = 4 * 4 + specs.length * 36 + 4 * 2 + 8 * 7 + 4 * 2 + 4 * 2 + 4 * 2 + 4 + 8
    // Upload the process-constant parkour table once when residency exports exist.
    const extWanted = cfg.allowParkourExtended && cfg.allowParkour && cfg.allowSprinting
    let extBlob: ArrayBuffer | null = null
    if (extWanted) {
      cachedExtBlob ??= serializeParkourTable(getParkourExtTable(), J_RUN, J_LOW_RUN, J_CHAIN)
      if (ex.ext_begin !== undefined && ex.ext_ptr !== undefined && ex.ext_commit !== undefined) {
        if (!this.extResident) {
          ex.ext_begin(cachedExtBlob.byteLength)
          new Uint8Array(ex.memory.buffer).set(new Uint8Array(cachedExtBlob), ex.ext_ptr())
          const rc = ex.ext_commit()
          if (rc !== 0) throw new Error(`wasm ext_commit rejected the parkour table (code ${rc})`)
          this.extResident = true
        }
      } else {
        extBlob = cachedExtBlob
      }
    }
    // Allocate before creating views: wasm memory growth detaches existing views.
    const entityPtr = entityCount > 0 ? ex.wasm_alloc(entitySize) : 0
    const extPtr = extBlob !== null ? ex.wasm_alloc(extBlob.byteLength) : 0
    const bannedPtr = bannedPairs > 0 ? ex.wasm_alloc(bannedPairs * 8) : 0
    const paramsPtr = ex.wasm_alloc(paramsSize)
    if (extBlob !== null) {
      new Uint8Array(ex.memory.buffer).set(new Uint8Array(extBlob), extPtr)
    }

    if (entityCount > 0) {
      const interleaved = new Int32Array(entityCount * 2)
      for (let i = 0; i < entityCount; i++) {
        interleaved[i * 2] = snap.entityIdx[i]
        interleaved[i * 2 + 1] = snap.entityWeight[i]
      }
      new Uint8Array(ex.memory.buffer).set(new Uint8Array(interleaved.buffer), entityPtr)
    }
    if (bannedPairs > 0) {
      const pairs = (snap.bannedEdges as Int32Array).slice(0, bannedPairs * 2)
      new Uint8Array(ex.memory.buffer).set(new Uint8Array(pairs.buffer), bannedPtr)
    }

    const view = new DataView(ex.memory.buffer)
    let off = paramsPtr
    const i32 = (v: number): void => { view.setInt32(off, v, true); off += 4 }
    const f64 = (v: number): void => { view.setFloat64(off, v, true); off += 8 }
    const u32 = (v: number): void => { view.setUint32(off, v, true); off += 4 }

    i32(start.x); i32(start.y); i32(start.z)
    i32(specs.length)
    for (const s of specs) {
      i32(s.kind); f64(s.gx); f64(s.gy); f64(s.gz); f64(s.rangeSq)
    }
    let cfgBits = 0
    if (cfg.allowSprinting) cfgBits |= 1
    if (cfg.allowParkour) cfgBits |= 2
    if (cfg.canOpenDoors) cfgBits |= 4
    if (cfg.canOpenDoors && cfg.canOpenRealDoors) cfgBits |= 8
    if (cfg.infiniteLiquidDropdownDistance) cfgBits |= 16
    if (cfg.canDig) cfgBits |= 32
    if (cfg.dontCreateFlow) cfgBits |= 64
    if (cfg.dontMineUnderFallingBlock) cfgBits |= 128
    if (cfg.useBubbleColumns) cfgBits |= 256
    if (cfg.allowParkourExtended) cfgBits |= 512
    if (cfg.allowParkourMomentum === true) cfgBits |= 1024
    i32(cfgBits)
    i32(cfg.maxDropDown)
    f64(cfg.liquidCost); f64(cfg.entityCost); f64(cfg.digCost)
    f64(cfg.bubbleCost)
    const marginCredit = ENVELOPE_SAFETY_MARGIN - (cfg.parkourSafetyMargin ?? ENVELOPE_SAFETY_MARGIN)
    f64(marginCredit)
    f64(cfg.allowParkourTight === false ? marginCredit : ENVELOPE_SAFETY_MARGIN) // tight-pass credit
    f64(opts.searchRadius)
    u32(entityPtr); u32(entityCount)
    u32(extPtr); u32(extBlob !== null ? extBlob.byteLength : 0)
    u32(bannedPtr); u32(bannedPairs)
    // Clutch drops, appended last (lib.rs solve_init).
    i32(cfg.clutchDropDown ?? 0)
    f64(cfg.clutchCost ?? 3)

    try {
      const initT0 = timing ? performance.now() : 0
      const rc = ex.solve_init(paramsPtr)
      if (rc !== 0) {
        throw new Error(`wasm solve_init rejected the parameters (code ${rc})`)
      }
      if (timing) initMs = performance.now() - initT0
      if (opts.afterInit !== undefined) return opts.afterInit(startTime)
      const done = (status: number): RawSolveResult => {
        const runT1 = timing ? performance.now() : 0
        const r = this.readResult(status, startTime)
        if (timing) {
          console.log(`[pf-timing] wasm n=${n} uploadMs=${uploadMs.toFixed(2)} initMs=${initMs.toFixed(2)} runMs=${(runT1 - startTime - uploadMs - initMs).toFixed(2)} readMs=${(performance.now() - runT1).toFixed(2)} visited=${r.visitedNodes} status=${r.status}`)
        }
        return r
      }

      // Small expansion batches bound cancellation delay and partial-path latency.
      const BATCH = 2048
      let lastPartial = performance.now()
      for (;;) {
        const runRc = ex.solve_run(BATCH)
        if (runRc === 1) return done(0)
        if (runRc === 2) return done(3)

        const now = performance.now()
        if (opts.cancelFlag !== null && Atomics.load(opts.cancelFlag, 0) !== 0) {
          const result = this.readResult(2, startTime)
          result.cancelled = true
          return result
        }
        if (now - startTime > opts.timeout) {
          return this.readResult(2, startTime)
        }
        if (now - lastPartial >= opts.sliceMs) {
          lastPartial = now
          opts.onPartial(this.readResult(1, startTime))
        }
      }
    } finally {
      ex.wasm_free(paramsPtr, paramsSize)
      if (entityPtr) ex.wasm_free(entityPtr, entitySize)
      if (extPtr) ex.wasm_free(extPtr, (extBlob as ArrayBuffer).byteLength)
      if (bannedPtr) ex.wasm_free(bannedPtr, bannedPairs * 8)
    }
  }

  private readResult (status: number, startTime: number): RawSolveResult {
    const ex = this.exports
    const len = ex.finalize(status)
    const ptr = ex.result_ptr()
    const view = new DataView(ex.memory.buffer, ptr, len)
    let off = 0
    const statusByte = view.getUint8(off); off += 1
    const limits = view.getUint8(off); off += 1
    const boundaryLimited = (limits & 1) !== 0
    const radiusLimited = (limits & 2) !== 0
    const cost = view.getFloat64(off, true); off += 8
    const visitedNodes = view.getUint32(off, true); off += 4
    const generatedNodes = view.getUint32(off, true); off += 4

    const chunkCount = view.getUint32(off, true); off += 4
    const touchedChunks: Array<[number, number]> = []
    for (let i = 0; i < chunkCount; i++) {
      const cx = view.getInt32(off, true); off += 4
      const cz = view.getInt32(off, true); off += 4
      touchedChunks.push([cx, cz])
    }

    const pathLen = view.getUint32(off, true); off += 4
    const path: RawPathNode[] = []
    for (let i = 0; i < pathLen; i++) {
      const x = view.getInt32(off, true); off += 4
      const y = view.getInt32(off, true); off += 4
      const z = view.getInt32(off, true); off += 4
      const edgeCost = view.getFloat64(off, true); off += 8
      const meta = view.getUint8(off); off += 1
      const node: RawPathNode = {
        x,
        y,
        z,
        cost: edgeCost,
        parkour: (meta & 1) !== 0,
        useOne: (meta & 2) !== 0 ? { x, y, z } : null
      }
      if ((meta & 16) !== 0) node.run = true // META_RUN
      if ((meta & 128) !== 0) node.clutch = true // META_CLUTCH
      if ((meta & 32) !== 0) {
        // META_AIM: the AIM byte follows the meta byte (lib.rs serialize_result)
        node.aim = view.getUint8(off); off += 1
      }
      if ((meta & (4 | 8)) !== 0) {
        // META_BOUNCE / META_CHAIN: the via cell follows the meta byte
        // (lib.rs serialize_result), before the toBreak list.
        const vx = view.getInt32(off, true); off += 4
        const vy = view.getInt32(off, true); off += 4
        const vz = view.getInt32(off, true); off += 4
        node.via = { x: vx, y: vy, z: vz }
        if ((meta & 8) !== 0) node.chain = true
      }
      const breakCount = view.getUint16(off, true); off += 2
      if (breakCount > 0) {
        node.toBreak = []
        for (let b = 0; b < breakCount; b++) {
          const bx = view.getInt32(off, true); off += 4
          const by = view.getInt32(off, true); off += 4
          const bz = view.getInt32(off, true); off += 4
          node.toBreak.push({ x: bx, y: by, z: bz })
        }
      }
      path.push(node)
    }

    const statusName = (['success', 'partial', 'timeout', 'noPath'] as const)[statusByte] ?? 'noPath'
    return {
      status: statusName,
      cancelled: false,
      cost,
      time: performance.now() - startTime,
      visitedNodes,
      generatedNodes,
      path,
      touchedChunks,
      boundaryLimited,
      radiusLimited
    }
  }
}
