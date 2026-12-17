// pf.reachable's search cores: Solver.computeReach (JS reference) and the wasm reach loop (rust/src/reach.rs) give
// identical results; each verdict agrees with a probe per target; no state leaks between reach and solve.
import { expect } from 'chai'
import { WasmSolver } from '../src/wasm/wasmSolver.js'
import { Solver } from '../src/solver.js'
import type { RawSolveResult } from '../src/solver.js'
import { ReachEvaluator, targetLeaves } from '../src/reachEval.js'
import type { RawReachResult } from '../src/reachEval.js'
import { fastEvaluator } from '../src/fastEvaluator.js'
import { GoalAdapter } from '../src/goalAdapter.js'
import { serializeGoal } from '../src/goalSerde.js'
import { GoalBlock, GoalNear, GoalXZ, GoalY, GoalGetToBlock, GoalCompositeAny } from '../src/goals.js'
import type { Goal } from '../src/goals.js'
import { rasterizeVolumes } from '../src/volumes.js'
import type { CostVolume } from '../src/volumes.js'
import type { Snapshot } from '../src/snapshot.js'
import type { Movements } from '../src/movements.js'
import {
  VoxelWorld, makeFakeBot, makeOurMovements, lutFor, snapshotFromWorld,
  AIR, STONE, DIRT, WATER, OAK_LEAVES, LADDER, OAK_FENCE_DRY, SLIME
} from './helpers/voxelWorld.js'

function mulberry32 (seed: number): () => number {
  let a = seed >>> 0
  return function () {
    a |= 0
    a = (a + 0x6D2B79F5) | 0
    let t = Math.imul(a ^ (a >>> 15), 1 | a)
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296
  }
}

/** Rough terrain with a sealed pen at (16..20, 16..20): its inside is walled off. */
function genWorld (seed: number): VoxelWorld {
  const rand = mulberry32(seed)
  const world = new VoxelWorld({ x0: 0, y0: 0, z0: 0, x1: 24, y1: 10, z1: 24 })
  world.fill(0, 0, 0, 24, 0, 24, STONE)
  for (let x = 0; x <= 24; x++) {
    for (let z = 0; z <= 24; z++) {
      const r = rand()
      if (r < 0.14) world.fill(x, 1, z, x, 1 + Math.floor(rand() * 3), z, rand() < 0.6 ? STONE : DIRT)
      else if (r < 0.18) world.set(x, 1, z, OAK_LEAVES)
      else if (r < 0.2) world.set(x, 1, z, WATER)
      else if (r < 0.21) world.set(x, 1, z, LADDER)
      else if (r < 0.225) world.fill(x, 1, z, x, 1 + Math.floor(rand() * 2), z, OAK_FENCE_DRY)
      else if (r < 0.235) world.fill(x, 0, z, x, Math.floor(rand() * 2), z, SLIME)
    }
  }
  world.fill(0, 1, 0, 2, 3, 2, AIR)
  // The pen: a ring of stone 6 high, open inside, with a roof.
  world.fill(15, 1, 15, 21, 7, 21, STONE)
  world.fill(16, 1, 16, 20, 6, 20, AIR)
  return world
}

interface Profile { parkourExtended?: boolean, momentum?: boolean }

interface Setup {
  movements: Movements
  snap: Snapshot
}

function setup (world: VoxelWorld, profile: Profile = {}, volumes?: CostVolume[], start = { x: 1, y: 1, z: 1 }): Setup {
  const bot = makeFakeBot(world)
  const overrides: Record<string, unknown> = {}
  if (profile.parkourExtended === true || profile.momentum === true) overrides.allowParkourExtended = true
  if (profile.momentum === true) overrides.allowParkourMomentum = true
  const movements = makeOurMovements(bot, overrides)
  const snap = snapshotFromWorld(world, lutFor(bot, movements))
  const grid = volumes !== undefined ? rasterizeVolumes(snap.meta, volumes, { start }) : null
  snap.volume = grid?.data ?? null
  snap.volumeKey = grid?.key ?? ''
  return { movements, snap }
}

function wasmInput (snap: Snapshot): Parameters<WasmSolver['solve']>[0] {
  return {
    meta: snap.meta,
    flags: snap.flags,
    heights: snap.heights,
    states: snap.states,
    special: snap.special,
    thin: snap.thin,
    entityIdx: snap.entityIdx,
    entityWeight: snap.entityWeight,
    volume: snap.volume,
    volumeKey: snap.volumeKey
  }
}

function reachJs (s: Setup, goals: Goal[], start: { x: number, y: number, z: number }, opts: { exact?: boolean, maxCost?: number } = {}): RawReachResult {
  const ev = new ReachEvaluator(goals.map(g => targetLeaves(g, serializeGoal(g), null)), opts)
  const solver = new Solver(s.snap, s.movements.toConfig(), ev, start, { timeout: 60000, searchRadius: -1 })
  let r = solver.computeReach(1e9)
  while (r.status === 'partial') r = solver.computeReach(1e9)
  return r
}

function reachWasm (wasm: WasmSolver, s: Setup, goals: Goal[], start: { x: number, y: number, z: number }, opts: { exact?: boolean, maxCost?: number } = {}): RawReachResult {
  return wasm.solveReach(wasmInput(s.snap), s.movements.toConfig(), goals.map(g => serializeGoal(g)!), start, null, {
    timeout: 60000, exact: opts.exact === true, maxCost: opts.maxCost ?? -1, cancelFlag: null
  })
}

function probeJs (s: Setup, goal: Goal, start: { x: number, y: number, z: number }): RawSolveResult {
  const solver = new Solver(s.snap, s.movements.toConfig(), fastEvaluator(serializeGoal(goal)!) ?? new GoalAdapter(goal), start, { timeout: 60000, searchRadius: -1 })
  let r = solver.compute(1e9)
  while (r.status === 'partial') r = solver.compute(1e9)
  return r
}

function assertSame (a: RawReachResult, b: RawReachResult, label: string): void {
  expect(b.status, `${label}: status`).to.equal(a.status)
  expect(b.visitedNodes, `${label}: visitedNodes`).to.equal(a.visitedNodes)
  expect(b.generatedNodes, `${label}: generatedNodes`).to.equal(a.generatedNodes)
  expect(b.boundaryLimited, `${label}: boundaryLimited`).to.equal(a.boundaryLimited)
  expect(b.costLimited, `${label}: costLimited`).to.equal(a.costLimited)
  const chunks = (r: RawReachResult): string => r.touchedChunks.map(c => c.join(',')).sort().join(';')
  expect(chunks(b), `${label}: touchedChunks`).to.equal(chunks(a))
  expect(b.targets.length, `${label}: target count`).to.equal(a.targets.length)
  for (let t = 0; t < a.targets.length; t++) {
    const x = a.targets[t]
    const y = b.targets[t]
    expect([y.reached, y.x, y.y, y.z], `${label}: target ${t}`).to.deep.equal([x.reached, x.x, x.y, x.z])
    expect(Object.is(y.cost, x.cost), `${label}: target ${t} cost bits js=${x.cost} wasm=${y.cost}`).to.equal(true)
  }
}

/** n targets: cells on the floor and on pillars, some in the pen, some out of the box, other goal kinds. */
function randomTargets (seed: number, n: number): Goal[] {
  const rand = mulberry32(seed)
  const out: Goal[] = []
  for (let i = 0; i < n; i++) {
    const r = rand()
    const x = Math.floor(rand() * 25)
    const z = Math.floor(rand() * 25)
    const y = 1 + Math.floor(rand() * 4)
    if (r < 0.45) out.push(new GoalBlock(x, y, z))
    else if (r < 0.55) out.push(new GoalBlock(17 + Math.floor(rand() * 3), 1, 17 + Math.floor(rand() * 3)))
    else if (r < 0.6) out.push(new GoalBlock(x + 40, 1, z))
    else if (r < 0.7) out.push(new GoalNear(x, y, z, 1 + Math.floor(rand() * 2)))
    else if (r < 0.75) out.push(new GoalXZ(x, z))
    else if (r < 0.8) out.push(new GoalY(y + 2))
    else if (r < 0.9) out.push(new GoalGetToBlock(x, y, z))
    else out.push(new GoalCompositeAny([new GoalBlock(x, 1, z), new GoalBlock(18, 1, 18)]))
  }
  return out
}

describe('reachable cores', function () {
  this.timeout(180000)
  let wasm: WasmSolver | null = null

  before(async function () {
    wasm = await WasmSolver.create()
    if (wasm === null) this.skip()
  })

  const CASES = Math.max(4, Math.floor(Number(process.env.PF_WASM_FUZZ_CASES ?? 40) / 4))
  for (const n of [1, 8, 64]) {
    for (const exact of [false, true]) {
      it(`JS and wasm are identical: ${n} targets, ${exact ? 'exact' : 'A*'}`, () => {
        for (let i = 0; i < CASES; i++) {
          const seed = 9100 + i * 13 + n
          const world = genWorld(seed)
          const s = setup(world)
          const goals = randomTargets(seed * 3 + 1, n)
          const start = { x: 1, y: 1, z: 1 }
          const a = reachJs(s, goals, start, { exact })
          const b = reachWasm(wasm!, s, goals, start, { exact })
          expect(a.engine).to.equal(undefined)
          assertSame(a, b, `seed ${seed}`)
          expect(a.status).to.equal('complete')
        }
      })
    }
  }

  for (const profile of [{ parkourExtended: true }, { momentum: true }] as Profile[]) {
    it(`JS and wasm are identical with ${profile.momentum === true ? 'momentum' : 'extended parkour'}, volumes and maxCost`, () => {
      for (let i = 0; i < CASES; i++) {
        const seed = 9300 + i
        const world = genWorld(seed)
        const rand = mulberry32(seed)
        const vx = 5 + rand() * 10
        const volumes: CostVolume[] = [
          { cost: 'forbidden', box: { min: { x: vx, y: 0, z: 3 }, max: { x: vx + 1 + rand() * 3, y: 5, z: 6 } } },
          { cost: 3.5, sphere: { center: { x: rand() * 25, y: 2, z: rand() * 25 }, radius: 3 } }
        ]
        const s = setup(world, profile, volumes)
        const goals = randomTargets(seed, 16)
        for (const opts of [{}, { exact: true }, { maxCost: 12 }, { exact: true, maxCost: 9.5 }]) {
          assertSame(reachJs(s, goals, { x: 1, y: 1, z: 1 }, opts), reachWasm(wasm!, s, goals, { x: 1, y: 1, z: 1 }, opts), `seed ${seed} ${JSON.stringify(opts)}`)
        }
      }
    })
  }

  it('agrees with one probe per target: reached iff the probe succeeds, exact cost at most the probe cost', () => {
    for (let i = 0; i < 6; i++) {
      const seed = 9500 + i
      const world = genWorld(seed)
      const s = setup(world)
      const goals = randomTargets(seed, 24)
      const start = { x: 1, y: 1, z: 1 }
      const astar = reachJs(s, goals, start)
      const exact = reachJs(s, goals, start, { exact: true })
      goals.forEach((g, t) => {
        const probe = probeJs(s, g, start)
        const ok = probe.status === 'success'
        expect(astar.targets[t].reached, `seed ${seed} target ${t} A*`).to.equal(ok)
        expect(exact.targets[t].reached, `seed ${seed} target ${t} exact`).to.equal(ok)
        if (ok) {
          expect(exact.targets[t].cost).to.be.at.most(probe.cost + 1e-9)
          expect(exact.targets[t].cost).to.be.at.most(astar.targets[t].cost + 1e-9)
          const end = exact.targets[t]
          expect(g.isEnd({ x: end.x, y: end.y, z: end.z } as never), `seed ${seed} target ${t} end`).to.equal(true)
        }
      })
    }
  })

  it('a walled target is unreached with no limit flag, as its probe is a noPath with no limit flag', () => {
    const world = genWorld(9600)
    const s = setup(world)
    const r = reachJs(s, [new GoalBlock(18, 1, 18)], { x: 1, y: 1, z: 1 })
    expect(r.targets[0].reached).to.equal(false)
    expect(r.status).to.equal('complete')
    const probe = probeJs(s, new GoalBlock(18, 1, 18), { x: 1, y: 1, z: 1 })
    expect(probe.status).to.equal('noPath')
    expect([r.boundaryLimited, r.costLimited]).to.deep.equal([probe.boundaryLimited, false])
  })

  it('maxCost: targets past it are unreached and the limit is reported', () => {
    const world = new VoxelWorld({ x0: -2, y0: -2, z0: -2, x1: 30, y1: 6, z1: 4 })
    world.fill(-2, -1, -2, 30, -1, 4, STONE)
    const s = setup(world)
    const goals = [new GoalBlock(3, 0, 0), new GoalBlock(10, 0, 0), new GoalBlock(25, 0, 0)]
    for (const exact of [false, true]) {
      const r = reachJs(s, goals, { x: 0, y: 0, z: 0 }, { exact, maxCost: 12 })
      expect(r.targets.map(t => t.reached)).to.deep.equal([true, true, false])
      expect(r.costLimited).to.equal(true)
      expect(r.targets[0].cost).to.equal(3)
      assertSame(r, reachWasm(wasm!, s, goals, { x: 0, y: 0, z: 0 }, { exact, maxCost: 12 }), `exact ${String(exact)}`)
      const all = reachJs(s, goals, { x: 0, y: 0, z: 0 }, { exact, maxCost: 100 })
      expect(all.costLimited).to.equal(false)
      expect(all.targets.every(t => t.reached)).to.equal(true)
    }
  })

  it('duplicates resolve alike, and a target met at the start costs 0', () => {
    const world = genWorld(9700)
    const s = setup(world)
    const goals = [new GoalBlock(1, 1, 1), new GoalBlock(6, 1, 1), new GoalBlock(6, 1, 1), new GoalNear(1, 1, 1, 2)]
    for (const exact of [false, true]) {
      const r = reachJs(s, goals, { x: 1, y: 1, z: 1 }, { exact })
      expect(r.targets[0]).to.deep.equal({ reached: true, cost: 0, x: 1, y: 1, z: 1 })
      expect(r.targets[3]).to.deep.equal({ reached: true, cost: 0, x: 1, y: 1, z: 1 })
      expect(r.targets[1]).to.deep.equal(r.targets[2])
      assertSame(r, reachWasm(wasm!, s, goals, { x: 1, y: 1, z: 1 }, { exact }), `exact ${String(exact)}`)
    }
  })

  it('reach and solve leak no state into each other on one wasm instance', () => {
    const world = genWorld(9800)
    const s = setup(world, { parkourExtended: true }, [{ cost: 'forbidden', box: { min: { x: 8, y: 0, z: 0 }, max: { x: 9, y: 4, z: 12 } } }])
    const plain = setup(world, { parkourExtended: true })
    const goals = randomTargets(9801, 12)
    const start = { x: 1, y: 1, z: 1 }
    const solveIt = (st: Setup): RawSolveResult => wasm!.solve(wasmInput(st.snap), st.movements.toConfig(), serializeGoal(new GoalBlock(20, 1, 3))!, start, null,
      { timeout: 60000, searchRadius: -1, sliceMs: 1e9, cancelFlag: null, onPartial: () => {} })
    const key = (r: RawSolveResult): string => JSON.stringify([r.status, r.cost, r.visitedNodes, r.path.map(n => [n.x, n.y, n.z, n.cost])])
    const fresh = key(solveIt(plain))
    const reach1 = reachWasm(wasm!, s, goals, start, { maxCost: 30 })
    expect(key(solveIt(plain)), 'solve after reach').to.equal(fresh)
    const reach2 = reachWasm(wasm!, s, goals, start, { maxCost: 30 })
    assertSame(reach1, reach2, 'reach after solve')
    assertSame(reachJs(s, goals, start, { maxCost: 30 }), reach2, 'JS')
    const jsSolve = probeJs(plain, new GoalBlock(20, 1, 3), start)
    expect(key(jsSolve)).to.equal(fresh)
  })

  it('a set cancel flag ends both cores with a cancelled timeout', () => {
    const world = genWorld(9900)
    const s = setup(world)
    const goals = [new GoalBlock(18, 1, 18), new GoalBlock(40, 1, 1)]
    const flag = new Int32Array(new SharedArrayBuffer(4))
    Atomics.store(flag, 0, 1)
    const ev = new ReachEvaluator(goals.map(g => targetLeaves(g, serializeGoal(g), null)))
    const js = new Solver(s.snap, s.movements.toConfig(), ev, { x: 1, y: 1, z: 1 }, { timeout: 60000, searchRadius: -1, cancelFlag: flag }).computeReach(1e9)
    expect([js.status, js.cancelled]).to.deep.equal(['timeout', true])
    const w = wasm!.solveReach(wasmInput(s.snap), s.movements.toConfig(), goals.map(g => serializeGoal(g)!), { x: 1, y: 1, z: 1 }, null,
      { timeout: 60000, exact: false, maxCost: -1, cancelFlag: flag })
    expect([w.status, w.cancelled]).to.deep.equal(['timeout', true])
    expect(w.targets.every(t => !t.reached)).to.equal(true)
  })

  it('a set cancel flag or a spent budget stops both cores before the first pop, a start target too', () => {
    const world = genWorld(9901)
    const s = setup(world)
    const goals = [new GoalBlock(1, 1, 1), new GoalBlock(2, 1, 1)]
    const start = { x: 1, y: 1, z: 1 }
    for (const mode of ['cancel', 'timeout'] as const) {
      const flag = new Int32Array(new SharedArrayBuffer(4))
      if (mode === 'cancel') Atomics.store(flag, 0, 1)
      const timeout = mode === 'cancel' ? 60000 : 0
      const ev = new ReachEvaluator(goals.map(g => targetLeaves(g, serializeGoal(g), null)))
      const js = new Solver(s.snap, s.movements.toConfig(), ev, start, { timeout, searchRadius: -1, cancelFlag: flag }).computeReach(1e9)
      const w = wasm!.solveReach(wasmInput(s.snap), s.movements.toConfig(), goals.map(g => serializeGoal(g)!), start, null,
        { timeout, exact: false, maxCost: -1, cancelFlag: flag })
      for (const [name, r] of [['js', js], ['wasm', w]] as const) {
        expect([r.status, r.cancelled, r.visitedNodes, r.targets.map(t => t.reached)], `${name} ${mode}`)
          .to.deep.equal(['timeout', mode === 'cancel', 0, [false, false]])
      }
    }
  })

  it('a target sealed inside a closed room is unreached with no limit flag on either core', () => {
    const world = new VoxelWorld({ x0: -4, y0: -2, z0: -4, x1: 22, y1: 10, z1: 14 })
    world.fill(-4, -1, -4, 22, -1, 14, STONE)
    // A room with walls and a roof well inside the box, and a sealed pen in it.
    world.fill(-1, 0, -1, 19, 6, 11, STONE)
    world.fill(0, 0, 0, 18, 5, 10, AIR)
    world.fill(13, 0, 3, 17, 3, 7, STONE)
    world.fill(14, 0, 4, 16, 2, 6, AIR)
    const s = setup(world)
    const goals = [new GoalBlock(15, 0, 5), new GoalBlock(8, 0, 8)]
    for (const exact of [false, true]) {
      const r = reachJs(s, goals, { x: 1, y: 0, z: 1 }, { exact })
      expect([r.status, r.boundaryLimited, r.costLimited, r.targets.map(t => t.reached)]).to.deep.equal(['complete', false, false, [false, true]])
      assertSame(r, reachWasm(wasm!, s, goals, { x: 1, y: 0, z: 1 }, { exact }), `exact ${String(exact)}`)
    }
    const probe = probeJs(s, goals[0], { x: 1, y: 0, z: 1 })
    expect([probe.status, probe.boundaryLimited]).to.deep.equal(['noPath', false])
  })
})
