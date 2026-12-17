// pf.reachable: verdicts per target, agreement with computePath probes, limits, errors, cancellation, and the worker
// (wasm and JS cores) against this thread.
import { existsSync } from 'node:fs'
import { dirname, join } from 'node:path'
import { fileURLToPath } from 'node:url'
import { expect } from 'chai'
import { Vec3 } from 'vec3'
import { createPathfinder } from '../src/plugin.js'
import { Movements } from '../src/movements.js'
import { GoalBlock, GoalNear, GoalY, GoalXZ, GoalCompositeAny, GoalCompositeAll, GoalInvert, GoalLookAtBlock } from '../src/goals.js'
import type { Goal } from '../src/goals.js'
import { Solver } from '../src/solver.js'
import { SolverWorkerHost } from '../src/worker/host.js'
import type { WorkerReachHandle } from '../src/worker/host.js'
import { nextSnapshotGeneration } from '../src/snapshot.js'
import { VoxelWorld, STONE, AIR, LADDER_DRY, applyProfile } from './helpers/voxelWorld.js'
import { makeDriveableBot, makeFakePhysics } from './helpers/fakeBot.js'
import type { DriveableBot } from './helpers/fakeBot.js'
import type { InvalidReachabilityError, Pathfinder } from '../src/api.js'
import type { PathfinderOptions, ReachableResult } from '../src/types.js'

const workerEntry = join(dirname(fileURLToPath(import.meta.url)), '..', 'dist', 'esm', 'worker', 'entry.js')

function floor (x0: number, z0: number, x1: number, z1: number): VoxelWorld {
  const world = new VoxelWorld({ x0, y0: -2, z0, x1, y1: 8, z1 })
  world.fill(x0, -1, z0, x1, -1, z1, STONE)
  return world
}

/** A two-high ring of stone at Chebyshev distance 2 around `c`: its inside is sealed. */
function pen (world: VoxelWorld, c: { x: number, z: number }): void {
  for (let dx = -2; dx <= 2; dx++) {
    for (let dz = -2; dz <= 2; dz++) {
      if (Math.max(Math.abs(dx), Math.abs(dz)) === 2) world.fill(c.x + dx, 0, c.z + dz, c.x + dx, 1, c.z + dz, STONE)
    }
  }
}

/** A yard with a sealed pen at (16, 16) and a wall with a gap: detours, walls and plain walks. */
function yard (): VoxelWorld {
  const world = floor(-8, -8, 24, 24)
  pen(world, { x: 16, z: 16 })
  world.fill(4, 0, -8, 4, 1, 6, STONE)
  return world
}

function setup (world: VoxelWorld, options: PathfinderOptions = {}, start = new Vec3(0.5, 0, 0.5)): { bot: DriveableBot, pf: Pathfinder } {
  const bot = makeDriveableBot(world, start)
  bot.loadPlugin(createPathfinder({ useWorkerThreads: false, physicsFactory: () => makeFakePhysics(world, bot), ...options }) as unknown as (b: unknown) => void)
  const pf = (bot as unknown as { pathfinder: Pathfinder }).pathfinder
  pf.setMovements(applyProfile(new Movements(bot as never) as never) as unknown as Movements)
  return { bot, pf }
}

const YARD_TARGETS = (): Array<Goal | { x: number, y: number, z: number }> => [
  new GoalBlock(2, 0, 0),
  new GoalBlock(16, 0, 16),
  new Vec3(10.7, 0.2, 3.4),
  new GoalNear(20, 0, 0, 2),
  new GoalY(5),
  new GoalXZ(-6, 20),
  new GoalCompositeAny([new GoalBlock(16, 0, 17), new GoalBlock(12, 0, 12)]),
  new GoalBlock(2, 0, 0)
]

function states (r: ReachableResult): string[] {
  return r.targets.map(t => t.state + (t.why !== undefined ? `:${t.why}` : ''))
}

async function rejection (p: Promise<unknown>): Promise<Error> {
  return await p.then(() => { throw new Error('resolved') }, (e: Error) => e)
}

describe('pathfinder.reachable', function () {
  this.timeout(60000)

  it('answers each target in input order: reached with cost and end, walled off as unreachable', async () => {
    const { pf } = setup(yard())
    const r = await pf.reachable(YARD_TARGETS())
    expect(states(r)).to.deep.equal(['reached', 'unreachable', 'reached', 'reached', 'unreachable', 'reached', 'reached', 'reached'])
    expect(r.status).to.equal('complete')
    expect([r.boundaryLimited, r.unloadedLimited]).to.deep.equal([false, false])
    expect(r.engine).to.equal('js')
    expect(r.targets[0]).to.deep.include({ cost: 2, end: { x: 2, y: 0, z: 0 } })
    expect(r.targets[2].end).to.deep.equal({ x: 10, y: 0, z: 3 })
    expect(r.targets[6].end).to.deep.equal({ x: 12, y: 0, z: 12 })
    expect(r.targets[7]).to.deep.equal(r.targets[0])
    expect(r.visitedNodes).to.be.greaterThan(0)
  })

  it('agrees with a computePath probe per target; exact costs are at most the probe costs', async () => {
    const { pf } = setup(yard())
    const targets = YARD_TARGETS()
    const astar = await pf.reachable(targets)
    const exact = await pf.reachable(targets, { exact: true })
    expect(states(exact)).to.deep.equal(states(astar))
    for (const [i, t] of targets.entries()) {
      const goal = 'isEnd' in t ? t as Goal : new GoalBlock(t.x, t.y, t.z)
      const probe = await pf.computePath(goal)
      expect(astar.targets[i].state === 'reached', `target ${i}`).to.equal(probe.status === 'success')
      if (astar.targets[i].state === 'unreachable') {
        expect(probe.status).to.equal('noPath')
        expect([probe.boundaryLimited, probe.unloadedLimited, probe.radiusLimited], `target ${i} probe flags`).to.deep.equal([false, false, false])
      }
      if (probe.status === 'success') expect(exact.targets[i].cost!, `target ${i}`).to.be.at.most(probe.cost + 1e-9)
    }
  })

  it('a start that meets a target costs 0; an empty list resolves at once without a snapshot', async () => {
    const { bot, pf } = setup(yard())
    const r = await pf.reachable([new GoalNear(0, 0, 0, 1)])
    expect(r.targets[0]).to.deep.equal({ state: 'reached', cost: 0, end: { x: 0, y: 0, z: 0 } })
    const columns = bot.world as unknown as { getColumn: (cx: number, cz: number) => unknown }
    const real = columns.getColumn.bind(columns)
    let reads = 0
    columns.getColumn = (cx, cz) => { reads++; return real(cx, cz) }
    const empty = await pf.reachable([])
    expect(empty.targets).to.deep.equal([])
    expect([empty.status, empty.visitedNodes, reads]).to.deep.equal(['complete', 0, 0])
  })

  it('uses one snapshot per call', async () => {
    const { pf } = setup(yard())
    const g0 = nextSnapshotGeneration()
    await pf.reachable(YARD_TARGETS())
    expect(nextSnapshotGeneration() - g0).to.equal(2)
  })

  it('maxCost: a target past it is unknown (cost), one within is reached', async () => {
    const { pf } = setup(floor(-8, -8, 30, 8))
    const r = await pf.reachable([new GoalBlock(5, 0, 0), new GoalBlock(25, 0, 0)], { maxCost: 10 })
    expect(states(r)).to.deep.equal(['reached', 'unknown:cost'])
    const all = await pf.reachable([new GoalBlock(5, 0, 0), new GoalBlock(25, 0, 0)], { maxCost: 40 })
    expect(states(all)).to.deep.equal(['reached', 'reached'])
  })

  it('a box too small for the floor: unknown (boundary); a target the box leaves out: unknown (outside)', async () => {
    const world = floor(-60, -8, 60, 8)
    world.fill(4, 0, -8, 4, 3, 8, STONE)
    const { bot, pf } = setup(world, { maxSnapshotCells: 20000 })
    // A hull too large even without margins: the box is a window around the start.
    const r = await pf.reachable([new GoalBlock(8, 0, 0), new GoalBlock(300, 0, 300), new GoalBlock(-2, 0, 0)])
    expect(r.boundaryLimited).to.equal(true)
    expect(states(r)).to.deep.equal(['unknown:boundary', 'unknown:outside', 'reached'])
    // A raycast goal sees only the box's blocks: one left out is never unreachable.
    const look = await pf.reachable([new GoalLookAtBlock(new Vec3(300, 0, 300), bot.world as never)])
    expect(states(look)).to.deep.equal(['unknown:outside'])
  })

  it('a target behind an unloaded column: unknown (unloaded)', async () => {
    const { bot, pf } = setup(floor(-8, -8, 40, 8))
    const columns = bot.world as unknown as { getColumn: (cx: number, cz: number) => unknown }
    const real = columns.getColumn.bind(columns)
    columns.getColumn = (cx, cz) => cx === 1 ? null : real(cx, cz)
    const r = await pf.reachable([new GoalBlock(20, 0, 0), new GoalBlock(6, 0, 0)])
    expect(r.unloadedLimited).to.equal(true)
    expect(states(r)).to.deep.equal(['unknown:unloaded', 'reached'])
  })

  it('a zero timeout: status timeout, the unresolved targets unknown (timeout)', async () => {
    const { pf } = setup(floor(-30, -30, 30, 30))
    pf.tickTimeout = 1
    const r = await pf.reachable([new GoalBlock(28, 0, 28), new GoalBlock(-200, 0, 0)], { timeout: 0 })
    expect(r.status).to.equal('timeout')
    expect(r.targets[1]).to.deep.equal({ state: 'unknown', why: 'timeout' })
    for (const t of r.targets) if (t.state !== 'reached') expect(t.why).to.equal('timeout')
    // Slices shorter than a check interval do not hide the total budget.
    pf.tickTimeout = 0
    const sliced = await pf.reachable([new GoalBlock(-200, 0, 0)], { timeout: 3 })
    expect(sliced.status).to.equal('timeout')
  })

  it('costVolumes: a forbidden target is unreachable, a priced one costs more', async () => {
    const { pf } = setup(floor(-8, -8, 16, 8))
    const r = await pf.reachable([new GoalBlock(6, 0, 0), new GoalBlock(8, 0, 4)], {
      exact: true,
      costVolumes: [{ cost: 'forbidden', box: { min: { x: 6, y: 0, z: 0 }, max: { x: 6, y: 1, z: 0 } } }, { cost: 5, box: { min: { x: 8, y: 0, z: 4 }, max: { x: 8, y: 1, z: 4 } } }]
    })
    const plain = await pf.reachable([new GoalBlock(8, 0, 4)], { exact: true })
    expect(states(r)).to.deep.equal(['unreachable', 'reached'])
    expect(r.targets[1].cost).to.equal(plain.targets[0].cost! + 5)
  })

  it('rejects bad input before any search', async () => {
    const { pf } = setup(yard())
    const bad = async (p: Promise<unknown>): Promise<InvalidReachabilityError> => await rejection(p) as InvalidReachabilityError
    const e1 = await bad(pf.reachable([new GoalBlock(1, 0, 0), {} as never]))
    expect([e1.name, e1.code, e1.index, e1 instanceof RangeError]).to.deep.equal(['InvalidReachability', 'invalid_target', 1, true])
    const e2 = await bad(pf.reachable(Array.from({ length: 4097 }, (_, i) => new GoalBlock(i % 10, 0, 0))))
    expect([e2.code, e2.index]).to.deep.equal(['invalid_target', 4096])
    const wide = new GoalCompositeAny(Array.from({ length: 4097 }, (_, i) => new GoalBlock(i % 10, 0, 0)))
    expect([(await bad(pf.reachable([wide]))).index]).to.deep.equal([0])
    class Custom extends GoalBlock {}
    const mixed = new GoalCompositeAny([...Array.from({ length: 4096 }, (_, i) => new GoalBlock(i % 10, 0, 0)), new Custom(1, 0, 0)])
    expect((await bad(pf.reachable([mixed]))).code).to.equal('invalid_target')
    const e3 = await bad(pf.reachable([new GoalBlock(1, 0, 0)], { maxCost: -1 }))
    expect(e3.code).to.equal('invalid_max_cost')
    expect((await bad(pf.reachable([new GoalBlock(1, 0, 0)], { maxCost: Number.NaN }))).code).to.equal('invalid_max_cost')
    expect((await bad(pf.reachable('x' as never))).code).to.equal('invalid_target')
    const e4 = await rejection(pf.reachable([new GoalBlock(1, 0, 0)], { costVolumes: [{ cost: -2, box: { min: { x: 0, y: 0, z: 0 }, max: { x: 1, y: 1, z: 1 } } }] }))
    expect(e4.name).to.equal('InvalidCostVolume')
  })

  it('an aborted signal rejects with its reason, before and during the search', async () => {
    const { pf } = setup(floor(-40, -40, 40, 40))
    const reason = new Error('called off')
    expect(await rejection(pf.reachable([new GoalBlock(3, 0, 0)], { signal: AbortSignal.abort(reason) }))).to.equal(reason)
    pf.tickTimeout = 1
    const controller = new AbortController()
    const sp = Solver.prototype as unknown as { computeReach: (ms: number) => unknown }
    const real = sp.computeReach
    let slices = 0
    sp.computeReach = function (this: Solver, ms: number) { slices++; return real.call(this, ms) }
    try {
      const going = pf.reachable([new GoalBlock(39, 0, 39), new GoalBlock(-300, 0, 0)], { signal: controller.signal })
      await new Promise(resolve => setImmediate(resolve))
      controller.abort(reason)
      expect(await rejection(going)).to.equal(reason)
      expect(slices).to.be.greaterThan(0)
    } finally {
      sp.computeReach = real
    }
    // A goal callback that aborts during the last slice still rejects.
    const late = new AbortController()
    class Aborting extends GoalBlock {
      isEnd (p: { x: number, y: number, z: number }): boolean { late.abort(reason); return super.isEnd(p as never) }
    }
    expect(await rejection(pf.reachable([new Aborting(1, 0, 0)], { signal: late.signal }))).to.equal(reason)
  })

  for (const core of ['wasm', 'js'] as const) {
    it(`the worker's ${core} core answers in one request, as this thread does`, async function () {
      if (!existsSync(workerEntry)) this.skip()
      const hp = SolverWorkerHost.prototype as unknown as {
        reach: (req: unknown) => Promise<WorkerReachHandle | null>
        solve: (req: unknown) => Promise<unknown>
      }
      const realReach = hp.reach
      const realSolve = hp.solve
      let reaches = 0
      let solves = 0
      hp.reach = async function (this: unknown, req: unknown) { reaches++; return await realReach.call(this, req) }
      hp.solve = async function (this: unknown, req: unknown) { solves++; return await realSolve.call(this, req) }
      try {
        const onWorker = (): Pathfinder => setup(yard(), { useWorkerThreads: true, workerEntryPath: workerEntry, core }).pf
        let r = await onWorker().reachable(YARD_TARGETS())
        // The worker answers with js while its wasm core loads.
        for (let i = 0; i < 100 && r.engine !== core; i++) {
          await new Promise(resolve => setTimeout(resolve, 50))
          r = await onWorker().reachable(YARD_TARGETS())
        }
        expect(r.engine).to.equal(core)
        reaches = 0
        for (const exact of [false, true]) {
          const local = await setup(yard()).pf.reachable(YARD_TARGETS(), { exact, maxCost: 30 })
          const remote = await onWorker().reachable(YARD_TARGETS(), { exact, maxCost: 30 })
          expect(remote.engine).to.equal(core)
          expect(remote.targets).to.deep.equal(local.targets)
          expect([remote.visitedNodes, remote.generatedNodes, remote.boundaryLimited]).to.deep.equal([local.visitedNodes, local.generatedNodes, local.boundaryLimited])
        }
        expect([reaches, solves]).to.deep.equal([2, 0])
        // A spent budget times out on the worker too (it gets an absolute deadline).
        const late = await onWorker().reachable(YARD_TARGETS(), { timeout: 0 })
        expect(late.status).to.equal('timeout')
        reaches--
        // Raycast-free custom goals stay on this thread.
        class Custom extends GoalBlock {}
        const custom = await onWorker().reachable([new Custom(2, 0, 0)])
        expect([custom.engine, custom.targets[0].state]).to.deep.equal(['js', 'reached'])
        expect(reaches).to.equal(2)

        // From here this thread must not search: a silent local fallback fails.
        const sp = Solver.prototype as unknown as { computeReach: (ms: number) => unknown }
        const realReachCore = sp.computeReach
        sp.computeReach = () => { throw new Error('searched on this thread') }
        try {
          // A spent budget expands nothing, a start target included.
          const spent = await onWorker().reachable([new GoalNear(0, 0, 0, 1), new GoalBlock(1, 0, 0)], { timeout: 0 })
          expect([spent.engine, spent.status, spent.visitedNodes, states(spent)]).to.deep.equal([core, 'timeout', 0, ['unknown:timeout', 'unknown:timeout']])
          // Time spent before the worker gets the request counts against the budget.
          const queued = onWorker().reachable(YARD_TARGETS(), { timeout: 100 })
          const until = performance.now() + 220
          while (performance.now() < until) { /* busy */ }
          expect((await queued).status).to.equal('timeout')
          // The default is A*, not Dijkstra.
          const near = [new GoalBlock(6, 0, 0), new GoalBlock(0, 0, 7)]
          const a = await onWorker().reachable(near)
          const e = await onWorker().reachable(near, { exact: true })
          expect(a.visitedNodes).to.be.lessThan(e.visitedNodes)
          // An inverted raycast goal: its block is in the box, so the worker's snapshot sees it.
          const world = floor(-60, -8, 60, 8)
          world.set(-2, 1, 0, STONE)
          const inv = new GoalInvert(new GoalLookAtBlock(new Vec3(-2, 1, 0), liveRays(world) as never))
          const remote = await setup(world, { maxSnapshotCells: 20000, useWorkerThreads: true, workerEntryPath: workerEntry, core }).pf
            .reachable([inv, new GoalBlock(300, 0, 300)], { exact: true })
          expect(remote.targets[0].state).to.equal('reached')
          expect(inv.isEnd(remote.targets[0].end as never), 'the end meets the goal').to.equal(true)
        } finally {
          sp.computeReach = realReachCore
        }

        // A query's volumes stay out of the profile's later solves and queries on the shared worker.
        const pf = onWorker()
        const before = await pf.computePath(new GoalBlock(10, 0, 3))
        const wall = [{ cost: 'forbidden' as const, box: { min: { x: 6, y: 0, z: -8 }, max: { x: 6, y: 2, z: 8 } } }]
        const walled = await pf.reachable([new GoalBlock(10, 0, 3)], { costVolumes: wall, exact: true })
        const after = await pf.computePath(new GoalBlock(10, 0, 3))
        expect([after.status, after.cost, after.path.length]).to.deep.equal([before.status, before.cost, before.path.length])
        const free = await pf.reachable([new GoalBlock(10, 0, 3)], { exact: true })
        expect(free.targets[0].cost!).to.be.lessThan(walled.targets[0].cost ?? Infinity)
        expect(free.targets[0].cost!).to.be.at.most(before.cost + 1e-9)
      } finally {
        hp.reach = realReach
        hp.solve = realSolve
      }
    })
  }

  it('a reach queued on the worker behind a long search counts the wait against its budget', async function () {
    if (!existsSync(workerEntry)) this.skip()
    const world = floor(-60, -60, 60, 60)
    pen(world, { x: 50, z: 50 })
    const { pf } = setup(world, { useWorkerThreads: true, workerEntryPath: workerEntry, core: 'js' })
    // Many walled targets: A* weighs each at every push, so the search, not the snapshot, takes the time.
    const walled = Array.from({ length: 400 }, (_, i) => new GoalBlock(49 + i % 3, 0, 49 + Math.floor(i / 3) % 3))
    const flood = async (): Promise<ReachableResult> => await pf.reachable(walled, { timeout: 20000 })
    await flood()
    const t0 = performance.now()
    expect((await flood()).status).to.equal('complete')
    const solo = performance.now() - t0
    expect(solo, 'the flood must be long enough to queue behind').to.be.greaterThan(40)
    const blocker = flood()
    await new Promise(resolve => setTimeout(resolve, 5))
    const queued = await pf.reachable([new GoalBlock(2, 0, 0)], { timeout: solo / 4 })
    expect(queued.status).to.equal('timeout')
    expect((await blocker).status).to.equal('complete')
  })
})

/** A live raycast over the voxel world: stone stops the ray. */
function liveRays (world: VoxelWorld): { raycast: (from: Vec3, dir: Vec3, range: number) => { position: Vec3, face: number } | null } {
  return {
    raycast: (from, dir, range) => {
      for (let t = 0.02; t <= range; t += 0.02) {
        const p = from.plus(dir.scaled(t)).floored()
        if (world.stateAt(p.x, p.y, p.z) === STONE) return { position: p, face: 1 }
      }
      return null
    }
  }
}

describe('pathfinder.reachable: review repairs', function () {
  this.timeout(60000)

  it('rejects a goal with a non-finite coordinate, nested ones too', async () => {
    const { pf } = setup(yard())
    const bad = async (t: Array<Goal | { x: number, y: number, z: number }>): Promise<InvalidReachabilityError> => await rejection(pf.reachable(t)) as InvalidReachabilityError
    const e1 = await bad([new GoalBlock(Number.NaN, 0, 0)])
    expect([e1.name, e1.code, e1.index]).to.deep.equal(['InvalidReachability', 'invalid_target', 0])
    const e2 = await bad([new GoalBlock(1, 0, 0), new GoalCompositeAny([new GoalBlock(2, 0, 0), new GoalXZ(Number.NaN, 0)])])
    expect([e2.code, e2.index]).to.deep.equal(['invalid_target', 1])
    // Infinity once hung computeBox's binary search.
    for (const g of [new GoalBlock(Infinity, 0, 0), new GoalInvert(new GoalNear(0, -Infinity, 0, 2)), new GoalY(Infinity)]) {
      const e = await bad([g])
      expect([e.code, e.index]).to.deep.equal(['invalid_target', 0])
    }
  })

  it('counts the leaves of GoalCompositeAll and GoalInvert toward the 4,096-goal cap', async () => {
    const { pf } = setup(yard())
    const many = (): Goal[] => Array.from({ length: 4097 }, (_, i) => new GoalBlock(i % 10, 0, 0))
    const wide = [new GoalCompositeAll(many()), new GoalInvert(new GoalCompositeAny(many())), new GoalCompositeAny([new GoalBlock(1, 0, 0), new GoalCompositeAll(many())])]
    for (const t of wide) {
      const e = await rejection(pf.reachable([new GoalBlock(1, 0, 0), t])) as InvalidReachabilityError
      expect([e.name, e.code, e.index]).to.deep.equal(['InvalidReachability', 'invalid_target', 1])
    }
  })

  it('a GoalY inside a composite widens the box as a standalone GoalY does', async () => {
    const world = new VoxelWorld({ x0: -8, y0: -2, z0: -8, x1: 8, y1: 40, z1: 8 })
    world.fill(-8, -1, -8, 8, -1, 8, STONE)
    world.fill(2, 0, 0, 2, 28, 0, LADDER_DRY)
    world.fill(2, 0, 1, 2, 30, 1, STONE)
    const { pf } = setup(world)
    const alone = await pf.reachable([new GoalY(24)])
    expect(alone.targets[0].state).to.equal('reached')
    const nested = await pf.reachable([new GoalCompositeAny([new GoalY(24)]), new GoalCompositeAll([new GoalY(24), new GoalXZ(2, 0)])])
    expect(nested.targets[0]).to.deep.equal(alone.targets[0])
    expect(nested.targets[1].state).to.equal('reached')
  })

  it('a raycast goal reads the snapshot on this thread too: a block removed between slices changes nothing', async () => {
    const world = floor(-4, -4, 20, 4)
    world.set(12, 1, 0, STONE)
    const { pf } = setup(world)
    pf.tickTimeout = 0
    const goal = new GoalLookAtBlock(new Vec3(12, 1, 0), liveRays(world) as never)
    const first = await pf.reachable([goal], { exact: true })
    expect(first.targets[0].state).to.equal('reached')
    const going = pf.reachable([goal], { exact: true })
    world.set(12, 1, 0, AIR)
    const r = await going
    expect(r.targets[0]).to.deep.equal(first.targets[0])
  })

  it('an inverted raycast goal: its block is in the box, and one the box leaves out is unknown (outside)', async () => {
    const world = floor(-60, -8, 60, 8)
    world.set(-2, 1, 0, STONE)
    const { pf } = setup(world, { maxSnapshotCells: 20000 })
    const near = new GoalInvert(new GoalLookAtBlock(new Vec3(-2, 1, 0), liveRays(world) as never))
    const r = await pf.reachable([near, new GoalBlock(300, 0, 300)], { exact: true })
    expect(r.targets[0].state).to.equal('reached')
    expect(near.isEnd(r.targets[0].end as never), 'the end meets the goal').to.equal(true)
    // Seen from the start with reach 30, but the windowed box leaves the block out.
    const open = floor(-60, -8, 60, 8)
    open.set(-26, 1, 4, STONE)
    const far = new GoalInvert(new GoalLookAtBlock(new Vec3(-26, 1, 4), liveRays(open) as never, { reach: 30 }))
    expect(far.isEnd({ x: 0, y: 0, z: 0 } as never)).to.equal(false)
    const blind = await setup(open, { maxSnapshotCells: 20000 }).pf.reachable([far, new GoalBlock(300, 0, 300)], { exact: true })
    expect(states(blind)[0]).to.equal('unknown:outside')
  })

  it('a spent budget stops the search before its first expansion', async () => {
    const { pf } = setup(yard())
    const r = await pf.reachable([new GoalNear(0, 0, 0, 1), new GoalBlock(1, 0, 0)], { timeout: 0 })
    expect([r.status, r.visitedNodes, states(r)]).to.deep.equal(['timeout', 0, ['unknown:timeout', 'unknown:timeout']])
  })

  it('the default search is A*: it expands fewer nodes than exact toward near targets', async () => {
    const { pf } = setup(floor(-30, -30, 30, 30))
    const targets = [new GoalBlock(6, 0, 0), new GoalBlock(0, 0, 7)]
    const astar = await pf.reachable(targets)
    const exact = await pf.reachable(targets, { exact: true })
    expect(astar.visitedNodes).to.be.lessThan(exact.visitedNodes)
  })

  it('an abort reason that is no Error rejects with an AbortError, as goto does', async () => {
    const { pf } = setup(yard())
    const e = await rejection(pf.reachable([new GoalBlock(3, 0, 0)], { signal: AbortSignal.abort('cancelled') }))
    expect([e instanceof Error, e.name]).to.deep.equal([true, 'AbortError'])
  })

  it('a profile callback run for the config is search work: a route asked for from it is refused pf_busy', async () => {
    const { pf } = setup(yard(), { routeHosting: true, hitboxPrecisionFix: false })
    const movements = pf.movements as unknown as { toConfig: () => unknown }
    const real = movements.toConfig.bind(movements)
    const codes: string[] = []
    let armed = false
    movements.toConfig = () => {
      if (armed) {
        armed = false
        const host = { run: async () => ({ ok: true }), step: () => null }
        pf.followRoute(host as never).catch((e: { code?: string }) => { codes.push(e.code ?? 'none') })
      }
      return real()
    }
    armed = true
    const r = await pf.reachable([new GoalBlock(2, 0, 0)])
    await new Promise(resolve => setImmediate(resolve))
    expect([r.targets[0].state, codes]).to.deep.equal(['reached', ['pf_busy']])
  })
})
