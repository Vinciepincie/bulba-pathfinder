// Cost volumes through the plugin: goto, computePath and getPathFromTo plan with them, the executor's shortcuts,
// corner cuts and free motion respect them, and a later goal without them never inherits their grid.
import { existsSync } from 'node:fs'
import { dirname, join } from 'node:path'
import { fileURLToPath } from 'node:url'
import { expect } from 'chai'
import { Vec3 } from 'vec3'
import { createPathfinder } from '../src/plugin.js'
import type { ComputedPathResult } from '../src/plugin.js'
import { Movements } from '../src/movements.js'
import { GoalBlock, GoalCompositeAny, GoalFollow, GoalNear } from '../src/goals.js'
import { Solver } from '../src/solver.js'
import { fastEvaluator } from '../src/fastEvaluator.js'
import { GoalAdapter } from '../src/goalAdapter.js'
import { instantiateGoal } from '../src/goalSerde.js'
import type { RawSolveResult } from '../src/solver.js'
import { SolverWorkerHost } from '../src/worker/host.js'
import type { WorkerSolveHandle } from '../src/worker/host.js'
import { VoxelWorld, STONE, AIR, applyProfile } from './helpers/voxelWorld.js'
import { makeDriveableBot, makeFakePhysics } from './helpers/fakeBot.js'
import type { DriveableBot } from './helpers/fakeBot.js'
import { rasterizeVolumes, skipTouches, hopTouches } from '../src/volumes.js'
import type { CostVolume } from '../src/volumes.js'
import type { InvalidCostVolumeError, Pathfinder, PathStoppedError } from '../src/api.js'
import type { NoPathDump, PathfinderOptions, PhysicsLike } from '../src/types.js'

const workerEntry = join(dirname(fileURLToPath(import.meta.url)), '..', 'dist', 'esm', 'worker', 'entry.js')

interface Cells { x0: number, x1: number, y0: number, y1: number, z0: number, z1: number }

/** The box between the start (0.5, 0, 0.5) and the goal (9, 0, 0): x 3..5, feet and head, z -3..3. */
const WALL: Cells = { x0: 3, x1: 5, y0: 0, y1: 1, z0: -3, z1: 3 }
/** A narrower priced block on the straight line: the cheap detour is one or two cells aside. */
const BLOCK: Cells = { x0: 3, x1: 5, y0: 0, y1: 1, z0: -1, z1: 1 }

const boxOf = (c: Cells): { min: { x: number, y: number, z: number }, max: { x: number, y: number, z: number } } =>
  ({ min: { x: c.x0, y: c.y0, z: c.z0 }, max: { x: c.x1, y: c.y1, z: c.z1 } })
const forbidden = (c: Cells): CostVolume => ({ cost: 'forbidden', box: boxOf(c) })
const priced = (c: Cells, cost = 50): CostVolume => ({ cost, box: boxOf(c) })

// Tall enough that a drive snapshot is reused across goals (the start needs 4 cells of margin below).
function floor (): VoxelWorld {
  const world = new VoxelWorld({ x0: -8, y0: -12, z0: -8, x1: 24, y1: 12, z1: 24 })
  world.fill(-8, -1, -8, 24, -1, 24, STONE)
  return world
}

function setup (world: VoxelWorld, options: PathfinderOptions = {}, physics: Partial<PhysicsLike> = {},
  start = new Vec3(0.5, 0, 0.5)): { bot: DriveableBot, pf: Pathfinder } {
  const bot = makeDriveableBot(world, start)
  bot.loadPlugin(createPathfinder({
    useWorkerThreads: false,
    physicsFactory: () => ({ ...makeFakePhysics(world, bot), ...physics }),
    ...options
  }) as unknown as (b: unknown) => void)
  const pf = (bot as unknown as { pathfinder: Pathfinder }).pathfinder
  pf.setMovements(applyProfile(new Movements(bot as never) as never) as unknown as Movements)
  return { bot, pf }
}

/** Whether the body's centre (feet) is in a cell of `c`, at least `depth` inside it horizontally. A planned diagonal
 * passes a corner cell's corner exactly (the documented brush), so walks are judged with some depth. */
function centreIn (c: Cells, p: { x: number, y: number, z: number }, depth = 0): boolean {
  const y = Math.floor(p.y + 1e-6)
  return p.x >= c.x0 + depth && p.x <= c.x1 + 1 - depth && y >= c.y0 && y <= c.y1 &&
    p.z >= c.z0 + depth && p.z <= c.z1 + 1 - depth
}
const DEPTH = 0.2

/** Whether the centre line through `points` passes over a cell of `c`. */
function lineCrosses (c: Cells, points: Array<{ x: number, y: number, z: number }>): boolean {
  for (let i = 1; i < points.length; i++) {
    const a = points[i - 1]
    const b = points[i]
    for (let t = 0; t <= 1; t += 0.02) {
      if (centreIn(c, { x: a.x + (b.x - a.x) * t, y: Math.min(a.y, b.y), z: a.z + (b.z - a.z) * t }, DEPTH)) return true
    }
  }
  return false
}

/** Ticks until `promise` settles, calling `onTick` before each tick. */
async function drive (bot: DriveableBot, promise: Promise<unknown>, onTick: () => void = () => {}, maxTicks = 1500): Promise<{ resolved: boolean, error?: Error }> {
  let out: { resolved: boolean, error?: Error } | null = null
  promise.then(() => { out = { resolved: true } }, (error: Error) => { out = { resolved: false, error } })
  for (let i = 0; i < maxTicks && out === null; i++) {
    onTick()
    bot.tick()
    await new Promise(resolve => setTimeout(resolve, 1))
  }
  if (out === null) throw new Error(`did not settle (bot at ${bot.entity.position.toString()})`)
  return out
}

/** Drives a goto and records whether the body's centre ever stood in `c`. */
async function walk (bot: DriveableBot, promise: Promise<unknown>, c: Cells): Promise<{ resolved: boolean, error?: Error, entered: boolean }> {
  let entered = false
  const out = await drive(bot, promise, () => { if (centreIn(c, bot.entity.position, DEPTH)) entered = true })
  if (centreIn(c, bot.entity.position, DEPTH)) entered = true
  return { ...out, entered }
}

/** Every Solver this thread constructs while `fn` runs (first compute), with its snapshot generation. */
async function solvers<T> (fn: () => Promise<T>): Promise<{ value: T, gens: number[], finals: RawSolveResult[] }> {
  const sp = Solver.prototype as unknown as { compute: (ms: number) => RawSolveResult }
  const compute = sp.compute
  const seen = new WeakSet<object>()
  const gens: number[] = []
  const finals: RawSolveResult[] = []
  sp.compute = function (this: Solver, ms: number) {
    if (!seen.has(this)) {
      seen.add(this)
      gens.push((this as unknown as { snap: { meta: { generation: number } } }).snap.meta.generation)
    }
    const r = compute.call(this, ms)
    if (r.status !== 'partial') finals.push(r)
    return r
  }
  try {
    return { value: await fn(), gens, finals }
  } finally {
    sp.compute = compute
  }
}

const shortcuts: Partial<PhysicsLike> = { canStraightLineBetween: () => true }

/** A worker stand-in on this thread: each solve's result arrives `delay` ticks (tick()) after dispatch. */
function fakeWorker (delay: number): { tick: () => void, requests: Array<{ volume: Uint16Array | null }>, restore: () => void } {
  const hp = SolverWorkerHost.prototype as unknown as Record<string, unknown>
  const real = { solve: hp.solve, prewarm: hp.prewarm }
  const queue: Array<{ left: number, run: () => void }> = []
  const requests: Array<{ volume: Uint16Array | null }> = []
  hp.prewarm = () => {}
  hp.solve = async (req: Record<string, any>) => {
    const volume = req.snapshot.volume as Uint16Array | null
    const volumeKey = req.snapshot.volumeKey as string
    requests.push({ volume })
    let cancelled = false
    const promise = new Promise<RawSolveResult>(resolve => {
      queue.push({
        left: delay,
        run: () => {
          if (cancelled) return
          req.snapshot.volume = volume
          req.snapshot.volumeKey = volumeKey
          const evaluator = fastEvaluator(req.goal) ?? new GoalAdapter(instantiateGoal(req.goal, null as never))
          const solver = new Solver(req.snapshot, req.cfg, evaluator as never, req.start,
            { timeout: req.timeout, searchRadius: req.searchRadius }, null, null)
          resolve(solver.compute(1e9))
        }
      })
    })
    return { promise, cancel: () => { cancelled = true } }
  }
  return {
    tick: () => {
      for (const q of queue.slice()) {
        if (--q.left <= 0) {
          queue.splice(queue.indexOf(q), 1)
          q.run()
        }
      }
    },
    requests,
    restore: () => { Object.assign(hp, real) }
  }
}

/** Ticks `n` times, calling `onTick` before each. */
async function ticks (bot: DriveableBot, n: number, onTick: (i: number) => void = () => {}): Promise<void> {
  for (let i = 0; i < n; i++) {
    onTick(i)
    bot.tick()
    await new Promise(resolve => setTimeout(resolve, 1))
  }
}

describe('cost volumes in the plugin', function () {
  this.timeout(60000)

  it('control: without volumes the bot walks straight through the box', async () => {
    const { bot, pf } = setup(floor())
    const r = await walk(bot, pf.goto(new GoalBlock(9, 0, 0)), WALL)
    expect(r.resolved).to.equal(true)
    expect(r.entered).to.equal(true)
  })

  it('goto keeps out of a forbidden box on this thread', async () => {
    const { bot, pf } = setup(floor())
    const r = await walk(bot, pf.goto(new GoalBlock(9, 0, 0), { costVolumes: [forbidden(WALL)] }), WALL)
    expect(r.resolved, String(r.error)).to.equal(true)
    expect(r.entered).to.equal(false)
    expect(bot.entity.position.floored().toString()).to.equal(new Vec3(9, 0, 0).toString())
  })

  it('the profile\'s volumes apply to setGoal and goto alike', async () => {
    const { bot, pf } = setup(floor())
    pf.movements.costVolumes = [forbidden(WALL)]
    const r = await walk(bot, pf.goto(new GoalBlock(9, 0, 0)), WALL)
    expect(r.resolved, String(r.error)).to.equal(true)
    expect(r.entered).to.equal(false)
  })

  it('a volume function is called once per search of the goal, each on this thread', async () => {
    const { bot, pf } = setup(floor())
    let calls = 0
    let replanned = false
    const { value: r, gens } = await solvers(async () => {
      const going = pf.goto(new GoalBlock(9, 0, 0), {
        costVolumes: () => {
          calls++
          return [forbidden(WALL)]
        }
      })
      let entered = false
      const out = await drive(bot, going, () => {
        if (centreIn(WALL, bot.entity.position, DEPTH)) entered = true
        // One replan mid-walk: the function is asked again.
        if (!replanned && bot.entity.position.x > 1.5) {
          replanned = true
          pf.setMovements(pf.movements)
        }
      })
      return { ...out, entered }
    })
    expect(r.resolved, String(r.error)).to.equal(true)
    expect(r.entered).to.equal(false)
    expect(replanned).to.equal(true)
    expect(calls).to.be.greaterThan(1)
    expect(calls).to.equal(gens.length)
  })

  it('a volume function that throws stops the goal with volumes_failed and the thrown cause', async () => {
    const warnings: string[] = []
    const { bot, pf } = setup(floor(), { logger: { warn: (m) => { warnings.push(m) } } })
    const boom = new Error('region data missing')
    const r = await drive(bot, pf.goto(new GoalBlock(9, 0, 0), { costVolumes: () => { throw boom } }))
    const err = r.error as PathStoppedError
    expect(err.name).to.equal('PathStopped')
    expect(err.reason).to.equal('volumes_failed')
    expect(err.cause).to.equal(boom)
    expect(pf.goal).to.equal(null)
    expect(warnings.some(w => w.includes('region data missing'))).to.equal(true)
  })

  it('a function returning an invalid list stops the goal with the InvalidCostVolume as cause', async () => {
    const { bot, pf } = setup(floor(), { logger: { warn: () => {} } })
    const r = await drive(bot, pf.goto(new GoalBlock(9, 0, 0), { costVolumes: () => [{ cost: -1, box: boxOf(WALL) }] }))
    const err = r.error as PathStoppedError
    expect(err.reason).to.equal('volumes_failed')
    expect((err.cause as InvalidCostVolumeError).code).to.equal('invalid_cost_volume')
  })

  it('an async volume function stops the goal with volumes_failed, and its rejection is not left unhandled', async () => {
    const unhandled: unknown[] = []
    const onUnhandled = (reason: unknown): void => { unhandled.push(reason) }
    const mochaHandlers = process.listeners('unhandledRejection')
    process.removeAllListeners('unhandledRejection')
    process.on('unhandledRejection', onUnhandled)
    try {
      const { bot, pf } = setup(floor(), { logger: { warn: () => {} } })
      const fn = async (): Promise<CostVolume[]> => { throw new Error('offline') }
      const r = await drive(bot, pf.goto(new GoalBlock(9, 0, 0), { costVolumes: fn as never }))
      const err = r.error as PathStoppedError
      expect(err.reason).to.equal('volumes_failed')
      expect((err.cause as InvalidCostVolumeError).code).to.equal('invalid_cost_volume')
      await new Promise(resolve => setTimeout(resolve, 20))
      expect(unhandled).to.deep.equal([])
    } finally {
      process.removeListener('unhandledRejection', onUnhandled)
      for (const h of mochaHandlers) process.on('unhandledRejection', h as never)
    }
  })

  it('an invalid list rejects with InvalidCostVolume before the running goal changes', async () => {
    const { bot, pf } = setup(floor())
    const first = new GoalBlock(9, 0, 0)
    const running = pf.goto(first)
    running.catch(() => {})
    bot.tick()
    const bad = [forbidden(WALL), { cost: 1, sphere: { center: { x: 0, y: 0, z: 0 }, radius: 0 }, id: 'mob' }] as CostVolume[]
    const err = await pf.goto(new GoalBlock(2, 0, 2), { costVolumes: bad }).then(() => null, (e: InvalidCostVolumeError) => e)
    expect(err?.name).to.equal('InvalidCostVolume')
    expect(err?.code).to.equal('invalid_cost_volume')
    expect(err?.index).to.equal(1)
    expect(err?.id).to.equal('mob')
    expect(err instanceof RangeError).to.equal(true)
    expect(pf.goal).to.equal(first)
    const notList = await pf.goto(new GoalBlock(2, 0, 2), { costVolumes: { cost: 1 } as never }).then(() => null, (e: Error) => e)
    expect(notList?.name).to.equal('InvalidCostVolume')
    expect(pf.goal).to.equal(first)
    const query = await pf.computePath(first, { costVolumes: [{ cost: Infinity, box: boxOf(WALL) }] }).then(() => null, (e: Error) => e)
    expect(query?.name).to.equal('InvalidCostVolume')
    expect((await drive(bot, running)).resolved).to.equal(true)
  })

  it('a goto that holds a list copies it: later edits by the caller change nothing', async () => {
    const { bot, pf } = setup(floor())
    const list: CostVolume[] = [forbidden(WALL)]
    const going = pf.goto(new GoalBlock(9, 0, 0), { costVolumes: list })
    list.length = 0
    const r = await walk(bot, going, WALL)
    expect(r.resolved).to.equal(true)
    expect(r.entered).to.equal(false)
  })

  it('the shortcut never crosses a priced cell the planned nodes go around', async () => {
    const plain = setup(floor(), {}, shortcuts)
    plain.pf.enablePathShortcut = true
    const control = await walk(plain.bot, plain.pf.goto(new GoalBlock(9, 0, 0)), BLOCK)
    expect(control.entered, 'control: straight through').to.equal(true)

    const { bot, pf } = setup(floor(), {}, shortcuts)
    pf.enablePathShortcut = true
    const paths: Array<Array<{ x: number, y: number, z: number }>> = []
    bot.on('path_update', ((r: ComputedPathResult) => { if (r.path.length > 0) paths.push(r.path.map(n => ({ x: n.x, y: n.y, z: n.z }))) }) as never)
    const r = await walk(bot, pf.goto(new GoalBlock(9, 0, 0), { costVolumes: [priced(BLOCK)] }), BLOCK)
    expect(r.resolved, String(r.error)).to.equal(true)
    expect(r.entered).to.equal(false)
    expect(paths.length).to.be.greaterThan(0)
    expect(lineCrosses(BLOCK, [{ x: 0.5, y: 0, z: 0.5 }, ...paths[0]])).to.equal(false)
  })

  it('the corner cut never crosses a priced cell', async () => {
    const { bot, pf } = setup(floor())
    expect(pf.movements.allowCornerCut).to.equal(true)
    const r = await walk(bot, pf.goto(new GoalBlock(9, 0, 0), { costVolumes: [priced(BLOCK)] }), BLOCK)
    expect(r.resolved, String(r.error)).to.equal(true)
    expect(r.entered).to.equal(false)
  })

  it('a bot standing in a forbidden sphere walks out and on to its goal', async () => {
    const { bot, pf } = setup(floor())
    const sphere: CostVolume = { cost: 'forbidden', sphere: { center: { x: 0.5, y: 0.5, z: 0.5 }, radius: 3 } }
    // The search pays the softened cost (whenInside) of the cells it leaves the sphere through.
    const plain = await pf.computePath(new GoalBlock(9, 0, 0))
    const out = await pf.computePath(new GoalBlock(9, 0, 0), { costVolumes: [sphere] })
    expect(out.status).to.equal('success')
    expect(out.cost).to.be.greaterThan(plain.cost)
    const r = await drive(bot, pf.goto(new GoalBlock(9, 0, 0), { costVolumes: [sphere] }))
    expect(r.resolved, String(r.error)).to.equal(true)
    expect(bot.entity.position.floored().toString()).to.equal(new Vec3(9, 0, 0).toString())
  })

  it('a goal inside a forbidden volume has no path', async () => {
    const { bot, pf } = setup(floor())
    const r = await drive(bot, pf.goto(new GoalBlock(4, 0, 0), { costVolumes: [forbidden(WALL)] }))
    expect(r.error?.name).to.equal('NoPath')
  })

  it('the onNoPath dump carries the search\'s volume grid, and none without volumes', async () => {
    const dumps: NoPathDump[] = []
    const { bot, pf } = setup(floor(), { onNoPath: d => { dumps.push(d) } })
    expect((await drive(bot, pf.goto(new GoalBlock(4, 0, 0), { costVolumes: [forbidden(WALL)] }))).error?.name).to.equal('NoPath')
    expect(dumps.length).to.equal(1)
    expect(dumps[0].volume).to.be.instanceOf(Uint16Array)
    expect(dumps[0].volume?.length).to.equal(dumps[0].flags.length)
    expect(dumps[0].volumeKey).to.be.a('string').that.is.not.equal('')
    // A goal up in the air: no path, and no volumes.
    expect((await drive(bot, pf.goto(new GoalBlock(4, 4, 0)))).error?.name).to.equal('NoPath')
    expect(dumps.length).to.equal(2)
    expect('volume' in dumps[1]).to.equal(false)
  })

  it('free motion to an entity is off while the goal has volumes', async () => {
    const target = { position: new Vec3(9.5, 0, 0.5) }
    /** Follows the target for a while (free motion never ends a goal) and tells whether the body crossed the box. */
    const follow = async (profileVolumes: CostVolume[]): Promise<boolean> => {
      const { bot, pf } = setup(floor())
      pf.movements.allowFreeMotion = true
      pf.movements.costVolumes = profileVolumes
      pf.setGoal(new GoalFollow(target as never, 1), true)
      let entered = false
      for (let i = 0; i < 300; i++) {
        bot.tick()
        if (centreIn(WALL, bot.entity.position, DEPTH)) entered = true
        await new Promise(resolve => setTimeout(resolve, 1))
      }
      expect(bot.entity.position.distanceTo(target.position), 'it got there').to.be.lessThan(2)
      pf.setGoal(null)
      return entered
    }
    expect(await follow([]), 'control: free motion walks straight').to.equal(true)
    expect(await follow([forbidden(WALL)])).to.equal(false)

    // A goal's own volumes do the same.
    const { bot, pf } = setup(floor())
    pf.movements.allowFreeMotion = true
    const r = await walk(bot, pf.goto(new GoalFollow(target as never, 1), { costVolumes: [forbidden(WALL)] }), WALL)
    expect(r.resolved, String(r.error)).to.equal(true)
    expect(r.entered).to.equal(false)
  })

  it('a goal with volumes, then a plain goal on the same snapshot: the plain one gets the plain path', async () => {
    const { bot, pf } = setup(floor())
    const firsts: Array<Array<{ x: number, y: number, z: number }>> = []
    const { gens } = await solvers(async () => {
      let seen = 0
      const onUpdate = (r: ComputedPathResult): void => {
        if (r.status === 'success' && seen++ === 0) firsts.push(r.path.map(n => ({ x: n.x, y: n.y, z: n.z })))
      }
      bot.on('path_update', onUpdate as never)
      const a = pf.goto(new GoalBlock(9, 0, 0), { costVolumes: [forbidden(WALL)] })
      a.catch(() => {})
      expect(seen).to.equal(1)
      seen = 0
      const b = pf.goto(new GoalBlock(9, 0, 0))
      expect(seen).to.equal(1)
      expect((await drive(bot, b)).resolved).to.equal(true)
      bot.removeListener('path_update', onUpdate as never)
    })
    expect(firsts.length).to.equal(2)
    expect(gens.length).to.be.greaterThan(1)
    expect(gens[1], 'the second goal searched the same snapshot').to.equal(gens[0])
    expect(firsts[0].some(n => centreIn(WALL, n))).to.equal(false)
    expect(firsts[1].some(n => centreIn(WALL, n)), 'plain path goes through').to.equal(true)
  })

  it('computePath plans around a forbidden box, and its shortcut around a priced one', async () => {
    const { pf } = setup(floor(), {}, shortcuts)
    pf.enablePathShortcut = true
    const plain = await pf.computePath(new GoalBlock(9, 0, 0))
    expect(lineCrosses(BLOCK, [{ x: 0.5, y: 0, z: 0.5 }, ...plain.path])).to.equal(true)
    const walled = await pf.computePath(new GoalBlock(9, 0, 0), { costVolumes: [forbidden(WALL)] })
    expect(walled.status).to.equal('success')
    expect(walled.path.some(n => centreIn(WALL, n))).to.equal(false)
    const cheap = await pf.computePath(new GoalBlock(9, 0, 0), { costVolumes: [priced(BLOCK)] })
    expect(cheap.status).to.equal('success')
    expect(lineCrosses(BLOCK, [{ x: 0.5, y: 0, z: 0.5 }, ...cheap.path])).to.equal(false)
    // The default profile's volumes count for queries too.
    pf.movements.costVolumes = [forbidden(WALL)]
    const profiled = await pf.computePath(new GoalBlock(9, 0, 0))
    expect(profiled.path.some(n => centreIn(WALL, n))).to.equal(false)
  })

  it('getPathFromTo takes costVolumes', () => {
    const { bot, pf } = setup(floor())
    const gen = pf.getPathFromTo(pf.movements, bot.entity.position, new GoalBlock(9, 0, 0), { costVolumes: [forbidden(WALL)] })
    let last: ComputedPathResult | null = null
    for (const step of gen) last = step.result
    expect(last?.status).to.equal('success')
    expect(last?.path.some(n => centreIn(WALL, n))).to.equal(false)
  })

  it('the trim to the nearest node never cuts across a forbidden cell after a shortcut', async () => {
    // The goal is just behind a thin wall: the shortcut thins the detour, and the goal is the node nearest the body.
    const thin: Cells = { x0: 1, x1: 1, y0: 0, y1: 1, z0: -4, z1: 4 }
    const { bot, pf } = setup(floor(), {}, shortcuts)
    pf.enablePathShortcut = true
    const r = await walk(bot, pf.goto(new GoalBlock(2, 0, 0), { costVolumes: [forbidden(thin)] }), thin)
    expect(r.resolved, String(r.error)).to.equal(true)
    expect(r.entered).to.equal(false)
  })

  it('a volume function that installs another goal and then throws leaves the new goal running', async () => {
    const { bot, pf } = setup(floor(), { logger: { warn: () => {} } })
    let b: Promise<void> | null = null
    const a = pf.goto(new GoalBlock(9, 0, 0), {
      costVolumes: () => {
        b = pf.goto(new GoalBlock(0, 0, 6))
        throw new Error('late')
      }
    })
    const ra = await drive(bot, a)
    expect(ra.error?.name).to.equal('GoalChanged')
    expect(b).to.not.equal(null)
    expect((await drive(bot, b as unknown as Promise<void>)).resolved).to.equal(true)
  })

  it('a volume function that sets a profile on every call: each search uses it, and searches still run', async () => {
    const { bot, pf } = setup(floor())
    const walled = applyProfile(new Movements(bot as never) as never) as unknown as Movements
    walled.costVolumes = [forbidden(WALL)]
    const r = await walk(bot, pf.goto(new GoalBlock(9, 0, 0), {
      costVolumes: () => {
        pf.setMovements(walled)
        return []
      }
    }), WALL)
    expect(r.resolved, String(r.error)).to.equal(true)
    expect(r.entered).to.equal(false)
  })

  it('a profile whose costVolumes is null plans as with none', async () => {
    const { bot, pf } = setup(floor())
    ;(pf.movements as unknown as { costVolumes: null }).costVolumes = null
    expect((await drive(bot, pf.goto(new GoalBlock(9, 0, 0)))).resolved).to.equal(true)
    expect((await pf.computePath(new GoalBlock(0, 0, 6))).status).to.equal('success')
  })

  it('a bot starting inside a priced box walks on through it to its goal', async () => {
    const { bot, pf } = setup(floor(), {}, shortcuts)
    pf.enablePathShortcut = true
    const around: Cells = { x0: -3, x1: 3, y0: 0, y1: 1, z0: -3, z1: 3 }
    const plain = await pf.computePath(new GoalBlock(9, 0, 0))
    const out = await pf.computePath(new GoalBlock(9, 0, 0), { costVolumes: [priced(around, 3)] })
    expect(out.cost, 'the box is paid for').to.be.greaterThan(plain.cost)
    const r = await drive(bot, pf.goto(new GoalBlock(9, 0, 0), { costVolumes: [priced(around, 3)] }))
    expect(r.resolved, String(r.error)).to.equal(true)
    expect(bot.entity.position.floored().toString()).to.equal(new Vec3(9, 0, 0).toString())
  })

  it('a volume function that swaps the profile: the search runs again with the new profile\'s volumes', async () => {
    const { bot, pf } = setup(floor())
    const walled = applyProfile(new Movements(bot as never) as never) as unknown as Movements
    walled.costVolumes = [forbidden(WALL)]
    let swapped = false
    const r = await walk(bot, pf.goto(new GoalBlock(9, 0, 0), {
      costVolumes: () => {
        if (!swapped) {
          swapped = true
          pf.setMovements(walled)
        }
        return []
      }
    }), WALL)
    expect(swapped).to.equal(true)
    expect(r.resolved, String(r.error)).to.equal(true)
    expect(r.entered).to.equal(false)
  })

  it('a volume function that returns no array stops the goal; null as the option is refused', async () => {
    const { bot, pf } = setup(floor(), { logger: { warn: () => {} } })
    const r = await drive(bot, pf.goto(new GoalBlock(9, 0, 0), { costVolumes: (() => undefined) as never }))
    expect((r.error as PathStoppedError).reason).to.equal('volumes_failed')
    expect(((r.error as PathStoppedError).cause as Error).name).to.equal('InvalidCostVolume')
    const err = await pf.goto(new GoalBlock(9, 0, 0), { costVolumes: null as never }).then(() => null, (e: Error) => e)
    expect(err?.name).to.equal('InvalidCostVolume')
    const q = await pf.computePath(new GoalBlock(9, 0, 0), { costVolumes: null as never }).then(() => null, (e: Error) => e)
    expect(q?.name).to.equal('InvalidCostVolume')
  })

  it('stop() from the volume function ends the goal as a stop, before any search', async () => {
    // A sealed yard: the search would end in a noPath at once, which must not win over the stop.
    const world = floor()
    for (let i = -6; i <= 6; i++) {
      for (const [x, z] of [[i, -6], [i, 6], [-6, i], [6, i]]) world.fill(x, 0, z, x, 1, z, STONE)
    }
    const { bot, pf } = setup(world)
    let stopped = false
    const r = await drive(bot, pf.goto(new GoalBlock(4, 0, 0), {
      costVolumes: () => {
        if (!stopped) {
          stopped = true
          pf.stop()
        }
        return [forbidden(WALL)]
      }
    }))
    expect(r.error?.name).to.equal('PathStopped')
    expect((r.error as PathStoppedError).reason).to.equal('stop')
  })

  it('two gotos of one goal object with volumes do not share it: aborting the first leaves the second', async () => {
    const { bot, pf } = setup(floor())
    const g = new GoalBlock(9, 0, 0)
    const ac = new AbortController()
    const first = pf.goto(g, { costVolumes: [forbidden(WALL)], signal: ac.signal })
    first.catch(() => {})
    const second = pf.goto(g)
    ac.abort()
    const r1 = await drive(bot, first)
    expect(r1.error?.name).to.equal('GoalChanged')
    expect((await drive(bot, second)).resolved).to.equal(true)
  })

  it('setMovements and setGoal refuse a profile with a bad volume before anything changes', async () => {
    const { bot, pf } = setup(floor())
    const running = pf.goto(new GoalBlock(9, 0, 0))
    running.catch(() => {})
    const resets: string[] = []
    bot.on('path_reset', ((reason: string) => { resets.push(reason) }) as never)
    const bad = applyProfile(new Movements(bot as never) as never) as unknown as Movements
    bad.costVolumes = [{ cost: -2, box: boxOf(WALL) }]
    expect(() => { pf.setMovements(bad) }).to.throw(RangeError).with.property('code', 'invalid_cost_volume')
    expect(pf.movements).to.not.equal(bad)
    expect(resets).to.deep.equal([])
    const g = pf.goal
    pf.movements.costVolumes = [{ cost: 1, sphere: { center: { x: 0, y: 0, z: 0 }, radius: -1 } }]
    expect(() => { pf.setGoal(new GoalBlock(2, 0, 2)) }).to.throw(RangeError)
    expect(pf.goal).to.equal(g)
    pf.movements.costVolumes = []
    expect((await drive(bot, running)).resolved).to.equal(true)
  })

  it('skipTouches: a skip is refused when a non-zero cell is in its nodes\' box, feet to head, grown by 1', () => {
    const meta = { x0: -8, y0: -4, z0: -8, w: 24, h: 12, l: 24 }
    const nodes = [0, 1, 2, 3, 4].map(x => ({ cell: [x, 0, 0] }))
    const body = { x: 0.5, y: 0, z: 0.5 }
    const at = (x: number, y: number, z: number): Uint16Array =>
      (rasterizeVolumes(meta, [{ cost: 1, cells: [{ x, y, z }] }]) as { data: Uint16Array }).data
    expect(skipTouches(null, meta, body, nodes, 4)).to.equal(false)
    expect(skipTouches(at(5, 0, 0), meta, body, nodes, 4), 'one past the last node').to.equal(true)
    expect(skipTouches(at(5, 0, 0), meta, body, nodes, 3), 'two past').to.equal(false)
    expect(skipTouches(at(-1, 0, 0), meta, body, nodes, 1), 'one behind the body').to.equal(true)
    expect(skipTouches(at(2, 0, 1), meta, body, nodes, 4), 'one aside').to.equal(true)
    expect(skipTouches(at(2, 0, 2), meta, body, nodes, 4), 'two aside').to.equal(false)
    expect(skipTouches(at(2, 2, 0), meta, body, nodes, 4), 'one over the head').to.equal(true)
    expect(skipTouches(at(2, 3, 0), meta, body, nodes, 4), 'two over the head').to.equal(false)
    expect(skipTouches(at(2, -1, 0), meta, body, nodes, 4), 'the floor').to.equal(true)
  })

  it('the trim keeps the planned prefix when no node is clear of the volumes from the body', async () => {
    // Off centre, every chord from the body clips a forbidden cell, the one to the goal behind the wall too.
    const wall: Cells = { x0: 1, x1: 1, y0: 0, y1: 1, z0: -3, z1: 5 }
    const { bot, pf } = setup(floor(), {}, shortcuts, new Vec3(0.69, 0, 0.98))
    pf.enablePathShortcut = true
    const vols: CostVolume[] = [forbidden(wall), { cost: 'forbidden', cells: [{ x: 0, y: 0, z: -1 }] }]
    const r = await walk(bot, pf.goto(new GoalBlock(2, 0, 0), { costVolumes: vols }), wall)
    expect(r.resolved, String(r.error)).to.equal(true)
    expect(r.entered).to.equal(false)
  })

  it('volumes never force the main thread: the worker gets each solve\'s grid', async () => {
    const worker = fakeWorker(2)
    try {
      const { bot, pf } = setup(floor(), { useWorkerThreads: true })
      const r = await drive(bot, pf.goto(new GoalBlock(9, 0, 0), { costVolumes: [forbidden(WALL)] }), worker.tick)
      expect(r.resolved, String(r.error)).to.equal(true)
      expect(worker.requests.length).to.be.greaterThan(0)
      expect(worker.requests.every(q => q.volume !== null)).to.equal(true)
    } finally {
      worker.restore()
    }
  })

  it('a soft replan whose function forbids cells ahead: the kept path stops short of them', async () => {
    const worker = fakeWorker(14)
    try {
      const { bot, pf } = setup(floor(), { useWorkerThreads: true })
      const target = { position: new Vec3(9.5, 0, 0.5) }
      let walled = false
      const run = pf.goto(new GoalFollow(target as never, 1), { costVolumes: () => walled ? [forbidden(WALL)] : [] })
      run.catch(() => {})
      let entered = false
      // The first path (no volumes) is walked when the target moves and the function starts forbidding the box.
      await ticks(bot, 300, i => {
        if (i === 18) {
          walled = true
          target.position = new Vec3(13.5, 0, 0.5)
        }
        worker.tick()
        if (walled && centreIn(WALL, bot.entity.position, DEPTH)) entered = true
      })
      expect(worker.requests.length).to.be.greaterThan(1)
      expect(worker.requests.at(-1)?.volume).to.not.equal(null)
      expect(bot.entity.position.distanceTo(target.position), 'it got there').to.be.lessThan(2)
      expect(entered).to.equal(false)
      pf.stop()
    } finally {
      worker.restore()
    }
  })

  it('a soft replan that cuts the walked path short of an unchecked goal: no arrival one block below it', async () => {
    // GoalNear(9,1,0,1) holds at (9,0,0) and one up from (8,0,0); the cut ends the walked path at (8,0,0).
    const worker = fakeWorker(40)
    try {
      const { bot, pf } = setup(floor(), { useWorkerThreads: true })
      const goal = new GoalCompositeAny([new GoalNear(9, 1, 0, 1), new GoalBlock(9, 0, 3)])
      let walled = false
      const arrivals: Vec3[] = []
      bot.on('goal_reached', (() => { arrivals.push(bot.entity.position.clone()) }) as never)
      const run = pf.goto(goal, { costVolumes: () => walled ? [{ cost: 'forbidden', cells: [{ x: 9, y: 0, z: 0 }] }] : [] })
      const out = await drive(bot, run, () => {
        if (!walled && pf.isMoving() && bot.entity.position.x > 6.2) {
          walled = true
          pf.replan()
        }
        worker.tick()
      })
      expect(walled).to.equal(true)
      expect(arrivals.length).to.equal(1)
      expect(goal.isEnd(arrivals[0].floored()), `arrived at ${arrivals[0].toString()}`).to.equal(true)
      expect(out.resolved, String(out.error)).to.equal(true)
    } finally {
      worker.restore()
    }
  })

  it('a volume function that fails in the air: goto rejects at once, the goal ends once the bot lands', async () => {
    const world = new VoxelWorld({ x0: -8, y0: -12, z0: -8, x1: 24, y1: 12, z1: 24 })
    world.fill(-8, -1, -8, 2, -1, 24, STONE)
    world.fill(3, -4, -8, 24, -4, 24, STONE)
    const { bot, pf } = setup(world, { logger: { warn: () => {} } })
    const target = { position: new Vec3(9.5, -3, 0.5) }
    const boom = new Error('tracker down')
    let failing = false
    let failedCalls = 0
    let err: PathStoppedError | null = null
    pf.goto(new GoalFollow(target as never, 1), {
      costVolumes: () => {
        if (failing) {
          failedCalls++
          throw boom
        }
        return []
      }
    }).catch((e: PathStoppedError) => { err = e })
    const stops: Array<{ reason: string, onGround: boolean }> = []
    bot.on('path_stop', ((reason: string) => { stops.push({ reason, onGround: bot.entity.onGround }) }) as never)
    let rejectedInAir = false
    let goalInAir = false
    await ticks(bot, 200, () => {
      if (!failing && !bot.entity.onGround && bot.entity.position.x > 2.6) {
        failing = true
        target.position = new Vec3(12.5, -3, 0.5)
      } else if (failing && !bot.entity.onGround) {
        if (err !== null) rejectedInAir = true
        if (pf.goal !== null) goalInAir = true
      }
    })
    expect(failing, 'it fell').to.equal(true)
    expect((err as PathStoppedError | null)?.reason).to.equal('volumes_failed')
    expect((err as PathStoppedError | null)?.cause).to.equal(boom)
    expect(rejectedInAir, 'rejected before landing').to.equal(true)
    expect(goalInAir, 'the goal ran on in the air').to.equal(true)
    expect(failedCalls, 'no search after the failure').to.equal(1)
    expect(stops).to.deep.equal([{ reason: 'volumes_failed', onGround: true }])
    expect(pf.goal).to.equal(null)
  })

  it('a goal whose volumes failed in the air is not reached on the way down: it stops on landing', async () => {
    const { bot, pf } = setup(floor(), { logger: { warn: () => {} } }, {}, new Vec3(0.5, 5, 0.5))
    bot.entity.onGround = false
    const events: string[] = []
    bot.on('goal_reached', (() => { events.push('goal_reached') }) as never)
    bot.on('path_stop', ((reason: string) => { events.push(`path_stop:${reason}:${String(bot.entity.onGround)}`) }) as never)
    const r = await drive(bot, pf.goto(new GoalBlock(0, 2, 0), { costVolumes: () => { throw new Error('boom') } }))
    expect((r.error as PathStoppedError).reason).to.equal('volumes_failed')
    await ticks(bot, 40)
    expect(bot.entity.position.y).to.equal(0)
    expect(events).to.deep.equal(['path_stop:volumes_failed:true'])
  })

  it('a path_stop listener that installs a recovery goal leaves goto its volumes_failed', async () => {
    const { bot, pf } = setup(floor(), { logger: { warn: () => {} } })
    const boom = new Error('boom')
    const recovery = new GoalBlock(0, 0, 4)
    bot.on('path_stop', ((reason: string) => { if (reason === 'volumes_failed') pf.setGoal(recovery) }) as never)
    const r = await drive(bot, pf.goto(new GoalBlock(9, 0, 0), { costVolumes: () => { throw boom } }))
    expect((r.error as PathStoppedError).reason).to.equal('volumes_failed')
    expect((r.error as PathStoppedError).cause).to.equal(boom)
    expect(pf.goal).to.equal(recovery)
  })

  it('a late path is trimmed to the nearest node the body reaches clear of the volumes, not rewound', async () => {
    // The body moved off the line while the search ran; walking back to the first node would cross the cell.
    const cell: Cells = { x0: 3, x1: 3, y0: 0, y1: 1, z0: 1, z1: 1 }
    const worker = fakeWorker(6)
    try {
      const { bot, pf } = setup(floor(), { useWorkerThreads: true })
      const run = pf.goto(new GoalBlock(9, 0, 0), { costVolumes: [forbidden(cell)] })
      let entered = false
      let moved = false
      const out = await drive(bot, run, () => {
        if (!moved) {
          moved = true
          bot.entity.position = new Vec3(4.5, 0, 1.6)
        }
        worker.tick()
        if (centreIn(cell, bot.entity.position, DEPTH)) entered = true
      })
      expect(out.resolved, String(out.error)).to.equal(true)
      expect(entered).to.equal(false)
    } finally {
      worker.restore()
    }
  })

  it('a correction across a forbidden wall while the search runs: the late path is searched again from the body', async () => {
    const wall: Cells = { x0: -4, x1: 12, y0: 0, y1: 1, z0: 1, z1: 1 }
    const worker = fakeWorker(6)
    try {
      const { bot, pf } = setup(floor(), { useWorkerThreads: true })
      const run = pf.goto(new GoalBlock(0, 0, 5), { costVolumes: [forbidden(wall)] })
      let entered = false
      let moved = false
      const out = await drive(bot, run, () => {
        if (!moved) {
          moved = true
          bot.entity.position = new Vec3(0.5, 0, 2.4)
          bot.emit('forcedMove' as never)
        }
        worker.tick()
        if (centreIn(wall, bot.entity.position, DEPTH)) entered = true
      })
      expect(out.resolved, String(out.error)).to.equal(true)
      expect(entered).to.equal(false)
    } finally {
      worker.restore()
    }
  })

  it('a forced move that leaves the next node behind a forbidden cell replans from the body', async () => {
    const { bot, pf } = setup(floor(), {}, shortcuts)
    pf.enablePathShortcut = true
    const resets: string[] = []
    bot.on('path_reset', ((reason: string) => { resets.push(reason) }) as never)
    const run = pf.goto(new GoalBlock(9, 0, 0), { costVolumes: [{ cost: 'forbidden', cells: [{ x: 9, y: 0, z: -1 }] }] })
    let forced = false
    const out = await drive(bot, run, () => {
      if (!forced && bot.entity.position.x > 6) {
        forced = true
        bot.entity.position = new Vec3(8.6, 0, -0.9)
        bot.emit('forcedMove' as never)
      }
    })
    expect(out.resolved, String(out.error)).to.equal(true)
    expect(forced).to.equal(true)
    expect(resets).to.include('forced_move')
  })

  it('hopTouches: a long first leg counts up to the reach, not just the body\'s cell', () => {
    const meta = { x0: -8, y0: -4, z0: -8, w: 24, h: 12, l: 24 }
    const grid = (rasterizeVolumes(meta, [{ cost: 1, cells: [{ x: 2, y: 2, z: 0 }] }]) as { data: Uint16Array }).data
    const body = { x: 0.5, y: 0, z: 0.5 }
    expect(hopTouches(grid, meta, body, [{ x: 9.5, y: 0, z: 0.5 }])).to.equal(true)
    expect(hopTouches(grid, meta, body, [{ x: 0.5, y: 0, z: 9.5 }]), 'another way').to.equal(false)
    expect(hopTouches(grid, meta, { x: 8.5, y: 0, z: 0.5 }, [{ x: 9.5, y: 0, z: 0.5 }]), 'past it').to.equal(false)
  })

  it('a soft replan in the air: a hop toward a far shortcut node does not carry the walk into new forbidden cells', async () => {
    const worker = fakeWorker(14)
    try {
      const { bot, pf } = setup(floor(), { useWorkerThreads: true }, { ...shortcuts, sprintHopBetter: () => true })
      pf.enablePathShortcut = true
      pf.movements.allowSprintHop = true
      const target = { position: new Vec3(9.5, 0, 0.5) }
      let walled = false
      const run = pf.goto(new GoalFollow(target as never, 1), { costVolumes: () => walled ? [forbidden(WALL)] : [] })
      run.catch(() => {})
      let entered = false
      let airborneReplan = false
      await ticks(bot, 300, () => {
        if (!walled && !bot.entity.onGround && bot.entity.position.x > 1) {
          walled = true
          airborneReplan = true
          target.position = new Vec3(13.5, 0, 0.5)
        }
        worker.tick()
        if (walled && centreIn(WALL, bot.entity.position, DEPTH)) entered = true
      })
      expect(airborneReplan, 'the replan came in the air').to.equal(true)
      expect(entered).to.equal(false)
      pf.stop()
    } finally {
      worker.restore()
    }
  })

  it('a soft replan that forbids the headroom over the kept path (y + 2) stops the walk short of it', async () => {
    const roof: Cells = { x0: 3, x1: 5, y0: 2, y1: 2, z0: -3, z1: 3 }
    const worker = fakeWorker(14)
    try {
      const { bot, pf } = setup(floor(), { useWorkerThreads: true })
      const target = { position: new Vec3(9.5, 0, 0.5) }
      let walled = false
      let walledAt = -1
      let answeredAt = -1
      const run = pf.goto(new GoalFollow(target as never, 1), { costVolumes: () => walled ? [forbidden(roof)] : [] })
      run.catch(() => {})
      const under: number[] = []
      bot.on('path_update', ((r: ComputedPathResult) => { if (walled && answeredAt < 0 && r.status === 'success') answeredAt = tick }) as never)
      let tick = 0
      await ticks(bot, 60, i => {
        tick = i
        if (i === 18) {
          walled = true
          walledAt = i
          target.position = new Vec3(13.5, 0, 0.5)
        }
        worker.tick()
        const p = bot.entity.position
        if (walled && answeredAt < 0 && p.x > roof.x0 - 0.3 + 1e-9) under.push(i)
      })
      expect(walledAt).to.equal(18)
      expect(under, 'under the new roof before the new path').to.deep.equal([])
      pf.stop()
    } finally {
      worker.restore()
    }
  })

  describe('kernel gait gates beside a priced cell over the walk', () => {
    /** Priced cells two above the walk's feet: the planner walks under them, a hop or a skip would pass them. */
    const over: Cells = { x0: 1, x1: 11, y0: 2, y1: 2, z0: -1, z1: 1 }
    interface Seen { ahead: number, walk: number, neo: number, jumps: number }
    async function gait (kind: 'run' | 'hop', volumes: CostVolume[], kernel = true): Promise<Seen> {
      const seen: Seen = { ahead: 0, walk: 0, neo: 0, jumps: 0 }
      const holder: { bot?: DriveableBot } = {}
      const stub: Partial<PhysicsLike> = kernel
        ? {
            hopFrom: () => null,
            gaitDrive: gp => {
              const p = (holder.bot as DriveableBot).entity.position
              const n = gp[0]
              return { kind, flight: null, strafe: false, ease: 0, yaw: Math.atan2(-(n.x - p.x), -(n.z - p.z)), sprint: false, cut: Math.min(2, gp.length - 1) }
            },
            skipAhead: () => { seen.ahead++; return null },
            skipWalk: (path, allowed) => {
              if (path.length > 1 && allowed(path[1])) seen.walk++
              return null
            }
          }
        : { sprintHopBetter: () => true }
      const { bot, pf } = setup(floor(), {}, stub)
      holder.bot = bot
      pf.movements.allowSprintHop = true
      pf.movements.allowHopIntoJump = kernel
      // The skips ask only along the planned nodes, not along a corner cut's synthetic line.
      pf.movements.allowCornerCut = false
      const run = pf.goto(new GoalBlock(9, 0, 0), { costVolumes: volumes })
      const out = await drive(bot, run, () => { if (bot.controlState.jump) seen.jumps++ })
      expect(out.resolved, String(out.error)).to.equal(true)
      return seen
    }

    it('no skip search starts next to a priced cell', async () => {
      const control = await gait('run', [])
      expect(control.ahead + control.walk, 'control: the skips are asked').to.be.greaterThan(0)
      const near = await gait('run', [priced(over)])
      expect(near.ahead).to.equal(0)
      expect(near.walk).to.equal(0)
    })

    it('no hop under a priced cell, kernel gait or plain sprint hop', async () => {
      expect((await gait('hop', [])).jumps, 'control: the kernel hops').to.be.greaterThan(0)
      expect((await gait('hop', [priced(over)])).jumps).to.equal(0)
      expect((await gait('hop', [], false)).jumps, 'control: the sprint hop').to.be.greaterThan(0)
      expect((await gait('hop', [priced(over)], false)).jumps).to.equal(0)
    })
  })

  it('a step-up back-off never backs into a volume cell off the path', async () => {
    // A corridor along -z turns up a one-block riser along +x; backing off the riser goes -x, off the path.
    const back: Cells = { x0: -1, x1: -1, y0: 0, y1: 1, z0: 0, z1: 0 }
    const backs = async (volumes: CostVolume[]): Promise<boolean> => {
      const world = floor()
      world.fill(-3, 0, -3, 6, 1, 6, STONE)
      world.fill(0, 0, 0, 0, 1, 4, AIR)
      world.fill(-1, 0, 0, -1, 1, 0, AIR)
      world.fill(1, 1, 0, 4, 1, 0, AIR)
      // A low roof over the corridor: the only jump up is from its end, straight along +x.
      world.fill(0, 2, 1, 0, 2, 4, STONE)
      const { bot, pf } = setup(world, {}, { canSprintJump: () => false, canWalkJump: () => false, canNudge: () => true },
        new Vec3(0.5, 0, 4.5))
      const run = pf.goto(new GoalBlock(4, 1, 0), { costVolumes: volumes })
      run.catch(() => {})
      let entered = false
      // Short of the wedge recovery's own nudges back (an escape, not gated).
      await ticks(bot, 45, () => {
        // The fake physics ignores the back key: step the body back along its facing.
        const e = bot.entity
        if (bot.controlState.back && e.onGround) {
          const nx = e.position.x + Math.sin(e.yaw) * 0.15
          const nz = e.position.z + Math.cos(e.yaw) * 0.15
          if (world.stateAt(Math.floor(nx), Math.floor(e.position.y), Math.floor(nz)) === AIR) {
            e.position.x = nx
            e.position.z = nz
          }
        }
        if (centreIn(back, e.position, DEPTH)) entered = true
      })
      pf.stop()
      return entered
    }
    expect(await backs([]), 'control: it backs off the riser').to.equal(true)
    expect(await backs([priced(back)])).to.equal(false)
  })

  for (const core of ['wasm', 'js'] as const) {
    it(`goto and computePath with volumes stay on the worker's ${core} core`, async function () {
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
        const onWorker = (): { bot: DriveableBot, pf: Pathfinder } =>
          setup(floor(), { useWorkerThreads: true, workerEntryPath: workerEntry, core })
        if (core === 'wasm') {
          for (let i = 0; i < 100 && engines.at(-1) !== 'wasm'; i++) {
            await onWorker().pf.computePath(new GoalBlock(3, 0, 0))
            if (engines.at(-1) !== 'wasm') await new Promise(resolve => setTimeout(resolve, 50))
          }
          expect(engines.at(-1), 'the wasm core loaded').to.equal('wasm')
        }
        const { bot, pf } = onWorker()
        engines.length = 0
        mainComputes = 0
        const r = await walk(bot, pf.goto(new GoalBlock(9, 0, 0), { costVolumes: [forbidden(WALL)] }), WALL)
        expect(r.resolved, String(r.error)).to.equal(true)
        expect(r.entered).to.equal(false)
        expect(engines.length, 'served by the worker').to.be.greaterThan(0)
        expect(new Set(engines)).to.deep.equal(new Set([core]))
        expect(mainComputes, 'no search on this thread').to.equal(0)

        const q = onWorker()
        engines.length = 0
        const res = await q.pf.computePath(new GoalBlock(9, 0, 0), { costVolumes: [forbidden(WALL)] })
        expect(res.status).to.equal('success')
        expect(res.path.some(n => centreIn(WALL, n))).to.equal(false)
        expect(new Set(engines)).to.deep.equal(new Set([core]))
        expect(mainComputes).to.equal(0)
      } finally {
        hp.solve = realSolve
        sp.compute = realCompute
      }
    })
  }
})
