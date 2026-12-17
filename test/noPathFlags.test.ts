// Honest no-path results: boundaryLimited, unloadedLimited and radiusLimited on computePath results, path_update and
// the NoPath error. All three false means the search covered everything reachable: the goal is unreachable now.
import { existsSync } from 'node:fs'
import { dirname, join } from 'node:path'
import { fileURLToPath } from 'node:url'
import { expect } from 'chai'
import { Vec3 } from 'vec3'
import { createPathfinder } from '../src/plugin.js'
import type { ComputedPathResult } from '../src/plugin.js'
import { Movements } from '../src/movements.js'
import { GoalBlock, GoalNear } from '../src/goals.js'
import { Solver } from '../src/solver.js'
import type { RawSolveResult } from '../src/solver.js'
import { SolverWorkerHost } from '../src/worker/host.js'
import type { WorkerSolveHandle } from '../src/worker/host.js'
import { VoxelWorld, STONE, AIR, applyProfile, mcData, Block } from './helpers/voxelWorld.js'
import { makeDriveableBot, makeFakePhysics } from './helpers/fakeBot.js'
import type { DriveableBot } from './helpers/fakeBot.js'
import type { NoPathError, Pathfinder } from '../src/api.js'
import type { PathfinderOptions } from '../src/types.js'

const workerEntry = join(dirname(fileURLToPath(import.meta.url)), '..', 'dist', 'esm', 'worker', 'entry.js')

function floor (x0: number, z0: number, x1: number, z1: number): VoxelWorld {
  const world = new VoxelWorld({ x0, y0: -2, z0, x1, y1: 8, z1 })
  world.fill(x0, -1, z0, x1, -1, z1, STONE)
  return world
}

function setup (world: VoxelWorld, start = new Vec3(0.5, 0, 0.5), options: PathfinderOptions = {}): { bot: DriveableBot, pf: Pathfinder } {
  const bot = makeDriveableBot(world, start)
  bot.loadPlugin(createPathfinder({ useWorkerThreads: false, physicsFactory: () => makeFakePhysics(world, bot), ...options }) as unknown as (b: unknown) => void)
  const pf = (bot as unknown as { pathfinder: Pathfinder }).pathfinder
  pf.setMovements(applyProfile(new Movements(bot as never) as never) as unknown as Movements)
  return { bot, pf }
}

/** A two-high ring of stone at Chebyshev distance 2 around `c` (the mind's walker pen). */
function pen (world: VoxelWorld, c: { x: number, z: number }, gate: number | null = null): void {
  for (let dx = -2; dx <= 2; dx++) {
    for (let dz = -2; dz <= 2; dz++) {
      if (Math.max(Math.abs(dx), Math.abs(dz)) !== 2) continue
      if (gate !== null && dx === 0 && dz === 2) {
        // A lintel over the gate: the way out is through it, never over it.
        world.set(c.x, 0, c.z + dz, gate)
        world.set(c.x, 2, c.z + dz, STONE)
        continue
      }
      world.fill(c.x + dx, 0, c.z + dz, c.x + dx, 1, c.z + dz, STONE)
    }
  }
}

/** A cherry fence gate (a wood the static list lacks: only the registry knows it), facing north. */
function cherryGate (open: boolean): number {
  const b = mcData.blocksByName.cherry_fence_gate
  for (let s = b.minStateId; s <= b.maxStateId; s++) {
    const p = (Block.fromStateId(s, 0) as unknown as { getProperties: () => Record<string, unknown> }).getProperties()
    if (p.open === open && p.facing === 'north' && p.in_wall === false && p.powered === false) return s
  }
  throw new Error('no cherry gate state')
}

/** A wall at x = 5 with one two-high gap at z = 8: a detour far past a searchRadius of 2. */
function radiusWorld (): VoxelWorld {
  const world = floor(-8, -8, 24, 24)
  world.fill(5, 0, -8, 5, 8, 24, STONE)
  world.set(5, 0, 8, AIR)
  world.set(5, 1, 8, AIR)
  return world
}

const flags = (r: { boundaryLimited: boolean, unloadedLimited: boolean, radiusLimited: boolean }): boolean[] =>
  [r.boundaryLimited, r.unloadedLimited, r.radiusLimited]

/** Every final solver result while `fn` runs, in order. */
async function finals<T> (fn: () => Promise<T>): Promise<{ value: T, raws: RawSolveResult[] }> {
  const sp = Solver.prototype as unknown as { compute: (ms: number) => RawSolveResult }
  const compute = sp.compute
  const raws: RawSolveResult[] = []
  sp.compute = function (this: Solver, ms: number) {
    const r = compute.call(this, ms)
    if (r.status !== 'partial') raws.push(r)
    return r
  }
  try {
    return { value: await fn(), raws }
  } finally {
    sp.compute = compute
  }
}

async function settle<T> (bot: DriveableBot, promise: Promise<T>, maxTicks = 1500): Promise<{ resolved: boolean, error?: Error }> {
  let out: { resolved: boolean, error?: Error } | null = null
  promise.then(() => { out = { resolved: true } }, (error: Error) => { out = { resolved: false, error } })
  for (let i = 0; i < maxTicks && out === null; i++) {
    bot.tick()
    await new Promise(resolve => setTimeout(resolve, 1))
  }
  if (out === null) throw new Error('did not settle')
  return out
}

describe('no-path flags', function () {
  this.timeout(60000)

  it('a sealed pen in a box that fits: noPath with all three flags false', async () => {
    const world = floor(-24, -24, 40, 24)
    pen(world, { x: 0, z: 0 })
    const { pf } = setup(world)
    const r = await pf.computePath(new GoalNear(12, 0, 0, 1))
    expect(r.status).to.equal('noPath')
    expect(r.visitedNodes).to.be.greaterThan(0)
    expect(flags(r)).to.deep.equal([false, false, false])
  })

  it('a floor that runs past the largest box: noPath with boundaryLimited', async () => {
    const world = floor(-8, -8, 24, 24)
    world.fill(5, 0, -8, 5, 8, 24, STONE)
    // Small enough that growth stops at once.
    const { pf } = setup(world, new Vec3(0.5, 0, 0.5), { maxSnapshotCells: 20000 })
    const r = await pf.computePath(new GoalBlock(9, 0, 0))
    expect(r.status).to.equal('noPath')
    expect(r.boundaryLimited).to.equal(true)
    expect(r.unloadedLimited).to.equal(false)
  })

  it('reports the final attempt: a boundary hit, then an exhausted larger box, is false', async () => {
    // A walled yard wider than the first box: the first search reaches its edge, the grown one sees the walls.
    const world = floor(-45, -45, 50, 45)
    for (const x of [-30, 34]) world.fill(x, 0, -30, x, 1, 30, STONE)
    for (const z of [-30, 30]) world.fill(-30, 0, z, 34, 1, z, STONE)
    world.fill(3, 0, -1, 5, 2, 1, STONE)
    world.set(4, 0, 0, AIR)
    world.set(4, 1, 0, AIR)
    const { pf } = setup(world)
    const { value: r, raws } = await finals(() => pf.computePath(new GoalBlock(4, 0, 0)))
    expect(raws.length).to.be.greaterThan(1)
    expect(raws[0].boundaryLimited).to.equal(true)
    expect(raws[raws.length - 1].boundaryLimited).to.equal(false)
    expect(r.status).to.equal('noPath')
    expect(flags(r)).to.deep.equal([false, false, false])
  })

  it('a goal behind an unloaded column: unloadedLimited', async () => {
    const world = floor(-8, -8, 40, 24)
    const { bot, pf } = setup(world)
    const columns = bot.world as unknown as { getColumn: (cx: number, cz: number) => unknown }
    const real = columns.getColumn.bind(columns)
    columns.getColumn = (cx, cz) => cx === 1 ? null : real(cx, cz)
    const r = await pf.computePath(new GoalBlock(20, 0, 0))
    expect(r.status).to.equal('noPath')
    expect(r.unloadedLimited).to.equal(true)
    // A walk that stays in loaded chunks is not affected.
    const near = await pf.computePath(new GoalBlock(6, 0, 0))
    expect(near.status).to.equal('success')
  })

  it('a searchRadius too tight for the detour: noPath with radiusLimited, from the core', async () => {
    const { pf } = setup(radiusWorld())
    const open = await pf.computePath(new GoalBlock(9, 0, 0))
    expect(open.status).to.equal('success')
    expect(open.radiusLimited).to.equal(false)
    const { value: tight, raws } = await finals(() => pf.computePath(new GoalBlock(9, 0, 0), { searchRadius: 2 }))
    expect(raws.length).to.be.greaterThan(0)
    expect(raws.at(-1)?.radiusLimited, 'the final search was pruned by the radius').to.equal(true)
    expect(tight.status).to.equal('noPath')
    expect(tight.radiusLimited).to.equal(true)
  })

  it('goto under a tight searchRadius rejects NoPath with radiusLimited', async () => {
    const { bot, pf } = setup(radiusWorld())
    pf.searchRadius = 2
    const err = (await settle(bot, pf.goto(new GoalBlock(9, 0, 0)))).error as NoPathError
    expect(err.name).to.equal('NoPath')
    expect(err.radiusLimited).to.equal(true)
    expect(flags(err)).to.deep.equal(flags(err.result))
  })

  it('path_update carries the flags', async () => {
    const world = floor(-8, -8, 24, 24)
    const { bot, pf } = setup(world)
    const seen: ComputedPathResult[] = []
    bot.on('path_update', (r: ComputedPathResult) => seen.push(r))
    await settle(bot, pf.goto(new GoalBlock(4, 0, 0)))
    expect(seen.length).to.be.greaterThan(0)
    for (const r of seen) expect(flags(r).every(f => typeof f === 'boolean')).to.equal(true)
  })

  it('goto rejects NoPath with the flags and the final result, partial path included', async () => {
    const world = floor(-8, -8, 24, 24)
    world.fill(5, 0, -8, 5, 8, 24, STONE)
    const { bot, pf } = setup(world)
    const outcome = await settle(bot, pf.goto(new GoalBlock(9, 0, 0)))
    const err = outcome.error as NoPathError
    expect(err.name).to.equal('NoPath')
    expect(err.message).to.equal('No path to the goal!')
    expect(err.result.status).to.equal('noPath')
    expect(err.result.path.length).to.be.greaterThan(0)
    expect(flags(err)).to.deep.equal(flags(err.result))
    // The wall spans the world, and the growth retries reached its edges: a proof.
    expect(flags(err)).to.deep.equal([false, false, false])
  })

  it('goto in a sealed pen rejects NoPath with every flag false', async () => {
    const world = floor(-24, -24, 40, 24)
    pen(world, { x: 0, z: 0 })
    const { bot, pf } = setup(world)
    const err = (await settle(bot, pf.goto(new GoalBlock(12, 0, 0)))).error as NoPathError
    expect(err.name).to.equal('NoPath')
    expect(flags(err)).to.deep.equal([false, false, false])
  })

  it('a NoPath for a hand-made result without flags reads false', async () => {
    const { bot, pf } = setup(floor(-8, -8, 24, 24))
    const going = pf.goto(new GoalBlock(9, 0, 0))
    bot.emit('path_update', { status: 'noPath', path: [] })
    const err = (await settle(bot, going)).error as NoPathError
    expect(flags(err)).to.deep.equal([false, false, false])
  })

  for (const core of ['wasm', 'js'] as const) {
    it(`the worker's ${core} core serves the query and gives the same flags as this thread`, async function () {
      if (!existsSync(workerEntry)) this.skip()
      const hp = SolverWorkerHost.prototype as unknown as { solve: (req: unknown) => Promise<WorkerSolveHandle | null> }
      const sp = Solver.prototype as unknown as { compute: (ms: number) => RawSolveResult }
      const realSolve = hp.solve
      const realCompute = sp.compute
      const engines: string[] = []
      let mainComputes = 0
      hp.solve = async function (this: unknown, req: unknown) {
        const handle = await realSolve.call(this, req)
        if (handle !== null) handle.promise = handle.promise.then(r => { engines.push(r.engine ?? 'js'); return r })
        return handle
      }
      sp.compute = function (this: Solver, ms: number) {
        mainComputes++
        return realCompute.call(this, ms)
      }
      try {
        const onWorker = (world: VoxelWorld, options: PathfinderOptions = {}): { bot: DriveableBot, pf: Pathfinder } =>
          setup(world, new Vec3(0.5, 0, 0.5), { ...options, useWorkerThreads: true, workerEntryPath: workerEntry, core })
        // The worker answers with js while its wasm core loads: wait for wasm first.
        if (core === 'wasm') {
          for (let i = 0; i < 100 && engines.at(-1) !== 'wasm'; i++) {
            await onWorker(floor(-8, -8, 8, 8)).pf.computePath(new GoalBlock(3, 0, 0))
            if (engines.at(-1) !== 'wasm') await new Promise(resolve => setTimeout(resolve, 50))
          }
          expect(engines.at(-1), 'the wasm core loaded').to.equal('wasm')
        }
        const cases: Array<{ world: () => VoxelWorld, goal: GoalBlock, want: boolean[], options?: PathfinderOptions, unload?: boolean, searchRadius?: number }> = [
          { world: () => { const w = floor(-24, -24, 40, 24); pen(w, { x: 0, z: 0 }); return w }, goal: new GoalBlock(12, 0, 0), want: [false, false, false] },
          { world: () => { const w = floor(-8, -8, 24, 24); w.fill(5, 0, -8, 5, 8, 24, STONE); return w }, goal: new GoalBlock(9, 0, 0), options: { maxSnapshotCells: 20000 }, want: [true, false, false] },
          { world: () => floor(-8, -8, 40, 24), goal: new GoalBlock(20, 0, 0), unload: true, want: [false, true, false] },
          { world: radiusWorld, goal: new GoalBlock(9, 0, 0), searchRadius: 2, want: [false, false, true] }
        ]
        for (const [i, c] of cases.entries()) {
          const got: boolean[][] = []
          for (const worker of [false, true]) {
            const { bot, pf } = worker ? onWorker(c.world(), c.options) : setup(c.world(), new Vec3(0.5, 0, 0.5), c.options)
            if (c.unload === true) {
              const columns = bot.world as unknown as { getColumn: (cx: number, cz: number) => unknown }
              const real = columns.getColumn.bind(columns)
              columns.getColumn = (cx, cz) => cx === 1 ? null : real(cx, cz)
            }
            const served = engines.length
            mainComputes = 0
            const r = await pf.computePath(c.goal, c.searchRadius === undefined ? {} : { searchRadius: c.searchRadius })
            expect(r.status, `case ${i}`).to.equal('noPath')
            if (worker) {
              // Growth retries are more searches, all on the worker.
              const used = engines.slice(served)
              expect(used.length, `case ${i}: served by the worker`).to.be.greaterThan(0)
              expect(new Set(used), `case ${i}: by its ${core} core`).to.deep.equal(new Set([core]))
              expect(mainComputes, `case ${i}: no search on this thread`).to.equal(0)
            } else {
              expect(mainComputes, `case ${i}: searched on this thread`).to.be.greaterThan(0)
            }
            got.push(flags(r))
          }
          expect(got[0], `case ${i}`).to.deep.equal(c.want)
          expect(got[1], `case ${i}`).to.deep.equal(got[0])
        }
      } finally {
        hp.solve = realSolve
        sp.compute = realCompute
      }
    })
  }

  // The mind's walker-search verdicts (walker-search.test.mjs), from computePath alone: a walker in a loaded pen is
  // separated (noPath, no flag); an open gate, a step over the wall or an unloaded chunk next to it is not.
  describe('walker verdicts', () => {
    const mob = new Vec3(8.5, 0, 0.5)
    const player = new GoalNear(0, 0, 0, 1)
    const verdict = (r: ComputedPathResult): string =>
      // Missing flags prove nothing: each must be false.
      r.status === 'noPath' && r.boundaryLimited === false && r.unloadedLimited === false && r.radiusLimited === false &&
        r.visitedNodes > 0 ? 'separated' : 'danger'

    it('a loaded two-high pen: separated', async () => {
      const world = floor(-24, -24, 40, 24)
      pen(world, { x: 8, z: 0 })
      const { pf } = setup(world)
      expect(verdict(await pf.computePath(player, { from: mob }))).to.equal('separated')
    })

    it('an open gate in the pen (a walker that uses gates): danger; a closed one it cannot open: separated', async () => {
      const open = floor(-24, -24, 40, 24)
      pen(open, { x: 8, z: 0 }, cherryGate(true))
      const gates = setup(open).pf
      const walker = gates.movements
      walker.canOpenDoors = true
      gates.setMovements(walker)
      const r = await gates.computePath(player, { from: mob })
      expect(r.status).to.equal('success')
      expect(verdict(r)).to.equal('danger')
      const closed = floor(-24, -24, 40, 24)
      pen(closed, { x: 8, z: 0 }, cherryGate(false))
      expect(verdict(await setup(closed).pf.computePath(player, { from: mob }))).to.equal('separated')
    })

    it('a step inside the wall: danger', async () => {
      const world = floor(-24, -24, 40, 24)
      pen(world, { x: 8, z: 0 })
      world.set(9, 0, 0, STONE)
      const { pf } = setup(world)
      const r = await pf.computePath(player, { from: mob })
      // The step is a way out: a path, not only some result that is not a proof.
      expect(r.status).to.equal('success')
      expect(verdict(r)).to.equal('danger')
    })

    it('an unloaded chunk next to the pen: danger', async () => {
      // The pen at the chunk edge x = 15|16: the loaded side holds it, the unloaded side touches it.
      const world = floor(-24, -24, 40, 24)
      pen(world, { x: 12, z: 0 })
      const { bot, pf } = setup(world)
      const columns = bot.world as unknown as { getColumn: (cx: number, cz: number) => unknown }
      const real = columns.getColumn.bind(columns)
      columns.getColumn = (cx, cz) => cx === 1 ? null : real(cx, cz)
      const r = await pf.computePath(player, { from: new Vec3(12.5, 0, 0.5) })
      expect(r.status).to.equal('noPath')
      expect(r.unloadedLimited).to.equal(true)
      expect(verdict(r)).to.equal('danger')
    })
  })
})
