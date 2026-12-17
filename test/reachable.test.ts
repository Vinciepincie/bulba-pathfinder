// pf.reachable: verdicts per target, agreement with computePath probes, limits, errors, cancellation, and the worker
// (wasm and JS cores) against this thread.
import { existsSync } from 'node:fs'
import { dirname, join } from 'node:path'
import { fileURLToPath } from 'node:url'
import { expect } from 'chai'
import { Vec3 } from 'vec3'
import { createPathfinder } from '../src/plugin.js'
import { Movements } from '../src/movements.js'
import { GoalBlock, GoalNear, GoalY, GoalXZ, GoalCompositeAny, GoalLookAtBlock } from '../src/goals.js'
import type { Goal } from '../src/goals.js'
import { Solver } from '../src/solver.js'
import { SolverWorkerHost } from '../src/worker/host.js'
import type { WorkerReachHandle } from '../src/worker/host.js'
import { nextSnapshotGeneration } from '../src/snapshot.js'
import { VoxelWorld, STONE, applyProfile } from './helpers/voxelWorld.js'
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
      } finally {
        hp.reach = realReach
        hp.solve = realSolve
      }
    })
  }
})
