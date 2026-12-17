// goto's checkPath: every path is checked before the bot walks it; a verdict accepts, rejects (keeping the first nodes
// or none) or replans with volumes to avoid. Never for computePath.
import { existsSync } from 'node:fs'
import { dirname, join } from 'node:path'
import { fileURLToPath } from 'node:url'
import { expect } from 'chai'
import { Vec3 } from 'vec3'
import { createPathfinder } from '../src/plugin.js'
import { Movements } from '../src/movements.js'
import { GoalBlock } from '../src/goals.js'
import { Move } from '../src/move.js'
import { Solver } from '../src/solver.js'
import type { RawSolveResult } from '../src/solver.js'
import { fastEvaluator } from '../src/fastEvaluator.js'
import { SolverWorkerHost } from '../src/worker/host.js'
import type { WorkerSolveHandle } from '../src/worker/host.js'
import { pathRejectedError, runPathCheck } from '../src/pathCheck.js'
import type { PathCheck, PathCheckInfo, PathRejectedError, PathVerdict } from '../src/pathCheck.js'
import { VoxelWorld, STONE, AIR, applyProfile } from './helpers/voxelWorld.js'
import { makeDriveableBot, makeFakePhysics } from './helpers/fakeBot.js'
import type { DriveableBot } from './helpers/fakeBot.js'
import type { Pathfinder, PathStoppedError } from '../src/api.js'
import type { PathfinderOptions } from '../src/types.js'

const workerEntry = join(dirname(fileURLToPath(import.meta.url)), '..', 'dist', 'esm', 'worker', 'entry.js')

function floor (): VoxelWorld {
  const world = new VoxelWorld({ x0: -8, y0: -12, z0: -8, x1: 24, y1: 12, z1: 24 })
  world.fill(-8, -1, -8, 24, -1, 24, STONE)
  return world
}

function setup (world: VoxelWorld, options: PathfinderOptions = {}): { bot: DriveableBot, pf: Pathfinder } {
  const bot = makeDriveableBot(world, new Vec3(0.5, 0, 0.5))
  bot.loadPlugin(createPathfinder({
    useWorkerThreads: false,
    physicsFactory: () => makeFakePhysics(world, bot),
    ...options
  }) as unknown as (b: unknown) => void)
  const pf = (bot as unknown as { pathfinder: Pathfinder }).pathfinder
  pf.setMovements(applyProfile(new Movements(bot as never) as never) as unknown as Movements)
  return { bot, pf }
}

const GOAL = (): GoalBlock => new GoalBlock(9, 0, 0)

/** The floor with the goal (9, 0, 0) sealed in a stone pocket: every search is a noPath. */
function sealed (): VoxelWorld {
  const world = floor()
  world.fill(7, 0, -2, 11, 1, -2, STONE)
  world.fill(7, 0, 2, 11, 1, 2, STONE)
  world.fill(7, 0, -2, 7, 1, 2, STONE)
  world.fill(11, 0, -2, 11, 1, 2, STONE)
  world.fill(7, 2, -2, 11, 2, 2, STONE)
  return world
}
const key = (n: Readonly<Move>): string => n.cell.join(',')
const cellBox = (c: readonly number[]): { min: { x: number, y: number, z: number }, max: { x: number, y: number, z: number } } =>
  ({ min: { x: c[0], y: c[1], z: c[2] }, max: { x: c[0], y: c[1] + 1, z: c[2] } })

interface Outcome { resolved: boolean, error?: Error }

/** Ticks until `promise` settles, calling `onTick` before each tick. */
async function drive (bot: DriveableBot, promise: Promise<unknown>, onTick: () => void = () => {}, maxTicks = 1500): Promise<Outcome> {
  let out: Outcome | null = null
  promise.then(() => { out = { resolved: true } }, (error: Error) => { out = { resolved: false, error } })
  for (let i = 0; i < maxTicks && out === null; i++) {
    onTick()
    bot.tick()
    await new Promise(resolve => setTimeout(resolve, 1))
  }
  if (out === null) throw new Error(`did not settle (bot at ${bot.entity.position.toString()})`)
  return out
}

async function ticks (bot: DriveableBot, n: number, onTick: () => void = () => {}): Promise<void> {
  for (let i = 0; i < n; i++) {
    onTick()
    bot.tick()
    await new Promise(resolve => setTimeout(resolve, 1))
  }
}

/** Records every call of a check that answers with `decide`. */
function recorder (decide: (path: ReadonlyArray<Readonly<Move>>, info: PathCheckInfo, call: number) => PathVerdict):
{ check: PathCheck, calls: Array<{ path: string[], info: PathCheckInfo }> } {
  const calls: Array<{ path: string[], info: PathCheckInfo }> = []
  return {
    calls,
    check: (path, info) => {
      calls.push({ path: path.map(key), info })
      return decide(path, info, calls.length - 1)
    }
  }
}

function stops (bot: DriveableBot): Array<{ reason: string, onGround: boolean, y: number }> {
  const out: Array<{ reason: string, onGround: boolean, y: number }> = []
  bot.on('path_stop' as never, ((reason: string) => { out.push({ reason, onGround: bot.entity.onGround, y: bot.entity.position.y }) }) as never)
  return out
}

/** A worker stand-in on this thread: a partial of the first `partialNodes` nodes (if any) after 1 tick, the final after
 * `delay` ticks (a function: per search, from 0). `shape` may rewrite a search's partial and final. */
function streamingWorker (delay: number | ((search: number) => number), partialNodes: number,
  shape?: (search: number, partial: RawSolveResult, final: RawSolveResult) => void): { tick: () => void, restore: () => void } {
  const hp = SolverWorkerHost.prototype as unknown as Record<string, unknown>
  const real = { solve: hp.solve, prewarm: hp.prewarm }
  const queue: Array<{ at: number, run: () => void }> = []
  let now = 0
  let searches = 0
  hp.prewarm = () => {}
  hp.solve = async (req: Record<string, any>) => {
    const solver = new Solver(req.snapshot, req.cfg, fastEvaluator(req.goal) as never, req.start,
      { timeout: req.timeout, searchRadius: req.searchRadius }, null, null)
    const final = solver.compute(1e9)
    const partial: RawSolveResult = { ...final, status: 'partial', path: final.path.slice(0, partialNodes) }
    const search = searches++
    shape?.(search, partial, final)
    const wait = typeof delay === 'function' ? delay(search) : delay
    let cancelled = false
    const promise = new Promise<RawSolveResult>(resolve => {
      if (partialNodes > 0) queue.push({ at: now + 1, run: () => { if (!cancelled) req.onPartial(partial) } })
      queue.push({ at: now + wait, run: () => { if (!cancelled) resolve(final) } })
    })
    return { promise, cancel: () => { cancelled = true } }
  }
  return {
    tick: () => {
      now++
      for (const q of queue.slice()) {
        if (q.at <= now) {
          queue.splice(queue.indexOf(q), 1)
          q.run()
        }
      }
    },
    restore: () => { Object.assign(hp, real) }
  }
}

describe('runPathCheck', () => {
  const info = {} as PathCheckInfo
  it('passes well-formed verdicts and fails closed on anything else', () => {
    expect(runPathCheck(() => ({ action: 'accept' }), [], info)).to.deep.equal({ action: 'accept' })
    expect(runPathCheck(() => ({ action: 'reject', reason: 'no' }), [], info))
      .to.deep.equal({ action: 'reject', reason: 'no', detail: undefined, keep: 0 })
    const replan = runPathCheck(() => ({ action: 'replan', reason: 'r', avoid: [{ cost: 5, box: cellBox([1, 0, 0]) }] }), [], info)
    expect(replan.action).to.equal('replan')
    const bad: unknown[] = [undefined, null, 3, {}, { action: 'maybe' }, { action: 'reject' }, { action: 'reject', reason: 'x', keep: -1 },
      { action: 'reject', reason: 'x', keep: 1.5 }, { action: 'replan', reason: 'x' }, { action: 'replan', reason: 'x', avoid: [] },
      { action: 'replan', reason: 'x', avoid: [{ cost: -1, box: cellBox([0, 0, 0]) }] }, { action: 'reject', reason: 'x', keep: null },
      { get action () { throw new Error('getter') } }]
    for (const v of bad) {
      const r = runPathCheck(() => v as PathVerdict, [], info)
      expect(r, String(bad.indexOf(v))).to.include({ action: 'fail', code: 'invalid_path_check_result' })
    }
    const thrown = new Error('boom')
    expect(runPathCheck(() => { throw thrown }, [], info)).to.deep.include({ action: 'fail', code: 'path_check_failed', cause: thrown })
  })

  it('a promise is refused and its rejection swallowed', async () => {
    let unhandled = 0
    const onUnhandled = (): void => { unhandled++ }
    process.on('unhandledRejection', onUnhandled)
    try {
      const r = runPathCheck(() => Promise.reject(new Error('late')) as never, [], info)
      expect(r).to.include({ action: 'fail', code: 'invalid_path_check_result' })
      // A callable thenable too.
      const p = Promise.reject(new Error('callable'))
      const fn = Object.assign(() => {}, { then: p.then.bind(p) })
      expect(runPathCheck(() => fn as never, [], info)).to.include({ action: 'fail', code: 'invalid_path_check_result' })
      await new Promise(resolve => setTimeout(resolve, 20))
      expect(unhandled).to.equal(0)
    } finally {
      process.off('unhandledRejection', onUnhandled)
    }
  })

  it('a thenable that settles later is handed callable handlers', async () => {
    const handlers: string[] = []
    let threw: unknown = null
    const thenable = {
      then (resolve: unknown, reject: unknown) {
        handlers.push(typeof resolve, typeof reject)
        queueMicrotask(() => {
          try { (resolve as (v: unknown) => void)({ action: 'accept' }) } catch (error) { threw = error }
        })
      }
    }
    expect(runPathCheck(() => thenable as never, [], info)).to.include({ action: 'fail', code: 'invalid_path_check_result' })
    await new Promise(resolve => setTimeout(resolve, 5))
    expect(handlers).to.deep.equal(['function', 'function'])
    expect(threw).to.equal(null)
  })

  it('PathRejectedError.path keeps the moves as the check saw them', () => {
    const m = new Move(1, 0, 0, 0, 1, [new Vec3(1, 1, 0)], [{ x: 1, y: -1, z: 0, dx: 0, dy: 1, dz: 0 }])
    const err = pathRejectedError('path_rejected', 'r', [m], 0)
    // The executor consumes a walked node's actions.
    m.toBreak.shift()
    m.toPlace.shift()
    expect(err.path[0]).to.be.instanceOf(Move)
    expect(err.path[0]).to.not.equal(m)
    expect(err.path[0].toBreak.length).to.equal(1)
    expect(err.path[0].toPlace.length).to.equal(1)
    expect(err.path[0].cell).to.deep.equal([1, 0, 0])
  })
})

describe('goto checkPath', function () {
  this.timeout(60000)

  it('a rejected first path: the bot never moves, goto rejects path_rejected, path_stop says so', async () => {
    const { bot, pf } = setup(floor())
    const seen = stops(bot)
    const updates: number[] = []
    bot.on('path_update' as never, ((r: { path: unknown[] }) => { updates.push(r.path.length) }) as never)
    const { check, calls } = recorder(() => ({ action: 'reject', reason: 'lava ahead', detail: { at: 4 } }))
    const start = bot.entity.position.clone()
    const out = await drive(bot, pf.goto(GOAL(), { checkPath: check }))
    await ticks(bot, 5)
    const err = out.error as PathRejectedError
    expect(out.resolved).to.equal(false)
    expect(err.name).to.equal('PathRejected')
    expect(err.code).to.equal('path_rejected')
    expect(err.reason).to.equal('lava ahead')
    expect(err.detail).to.deep.equal({ at: 4 })
    expect(err.rounds).to.equal(0)
    expect(err.path.map(key)).to.deep.equal(calls[0].path)
    expect(calls.length).to.equal(1)
    expect(calls[0].info).to.include({ final: true, status: 'success', round: 0, boundaryLimited: false })
    expect(calls[0].info.goal).to.be.instanceOf(GoalBlock)
    expect(calls[0].info.movements).to.equal(pf.movements)
    expect(calls[0].info.from).to.deep.equal({ x: 0, y: 0, z: 0 })
    expect(updates, 'no path_update for a rejected path').to.deep.equal([])
    expect(seen.map(s => s.reason)).to.deep.equal(['path_rejected'])
    expect(bot.entity.position.distanceTo(start)).to.be.lessThan(0.01)
    expect(pf.goal).to.equal(null)
  })

  it('an accepted path walks as without the check', async () => {
    const plain = setup(floor())
    const a = await drive(plain.bot, plain.pf.goto(GOAL()))
    const checked = setup(floor())
    const { check, calls } = recorder(() => ({ action: 'accept' }))
    const b = await drive(checked.bot, checked.pf.goto(GOAL(), { checkPath: check }))
    expect(a.resolved && b.resolved).to.equal(true)
    expect(calls.length).to.be.greaterThan(0)
    expect(checked.bot.entity.position.floored().toString()).to.equal(plain.bot.entity.position.floored().toString())
  })

  it('a replan with an avoid volume: the second path keeps out of it, round 1', async () => {
    const { bot, pf } = setup(floor())
    let avoided: readonly number[] | null = null
    const { check, calls } = recorder((path, info) => {
      if (info.round > 0) return { action: 'accept' }
      avoided = path[Math.floor(path.length / 2)].cell
      return { action: 'replan', reason: 'mob', avoid: [{ cost: 'forbidden', box: cellBox(avoided) }] }
    })
    const resets: string[] = []
    bot.on('path_reset' as never, ((r: string) => { resets.push(r) }) as never)
    const visited = new Set<string>()
    const out = await drive(bot, pf.goto(GOAL(), { checkPath: check }), () => { visited.add(bot.entity.position.floored().toString()) })
    expect(out.resolved, String(out.error)).to.equal(true)
    expect(calls.length).to.equal(2)
    expect(calls[1].info.round).to.equal(1)
    const cell = (avoided as unknown as number[]).join(',')
    expect(calls[0].path).to.include(cell)
    expect(calls[1].path).to.not.include(cell)
    expect(visited.has(new Vec3(...(avoided as unknown as [number, number, number])).toString())).to.equal(false)
    // Nothing was walked yet, so there was no path to reset.
    expect(resets).to.deep.equal([])
  })

  it('replans past maxPathReplans fail with path_replan_limit', async () => {
    const far = { cost: 'forbidden' as const, box: cellBox([20, 0, 20]) }
    for (const [max, rounds] of [[undefined, 3], [0, 0], [1, 1]] as const) {
      const { bot, pf } = setup(floor())
      const { check, calls } = recorder(() => ({ action: 'replan', reason: 'again', avoid: [far] }))
      const out = await drive(bot, pf.goto(GOAL(), { checkPath: check, ...(max !== undefined ? { maxPathReplans: max } : {}) }))
      const err = out.error as PathRejectedError
      expect(err.code, String(err)).to.equal('path_replan_limit')
      expect(err.rounds).to.equal(rounds)
      expect(calls.length).to.equal(rounds + 1)
      expect(calls.map(c => c.info.round)).to.deep.equal([...Array(rounds + 1).keys()])
    }
  })

  it('throw, undefined and a promise end the goal: path_check_failed, invalid_path_check_result', async () => {
    const thrown = new Error('scorer broke')
    let unhandled = 0
    const onUnhandled = (): void => { unhandled++ }
    process.on('unhandledRejection', onUnhandled)
    try {
      const cases: Array<[PathCheck, string]> = [
        [() => { throw thrown }, 'path_check_failed'],
        [() => undefined as never, 'invalid_path_check_result'],
        [() => Promise.reject(new Error('async scorer')) as never, 'invalid_path_check_result'],
        [() => Promise.resolve({ action: 'accept' }) as never, 'invalid_path_check_result'],
        [() => ({ action: 'replan', reason: 'x', avoid: [{ cost: 'forbidden' } as never] }), 'invalid_path_check_result']
      ]
      for (const [check, code] of cases) {
        const { bot, pf } = setup(floor())
        const start = bot.entity.position.clone()
        const out = await drive(bot, pf.goto(GOAL(), { checkPath: check }))
        const err = out.error as PathRejectedError
        expect(err.name).to.equal('PathRejected')
        expect(err.code).to.equal(code)
        if (code === 'path_check_failed') expect(err.cause).to.equal(thrown)
        expect(bot.entity.position.distanceTo(start)).to.be.lessThan(0.01)
      }
      await new Promise(resolve => setTimeout(resolve, 20))
      expect(unhandled).to.equal(0)
    } finally {
      process.off('unhandledRejection', onUnhandled)
    }
  })

  it('bad options reject before the goal changes', async () => {
    const { bot, pf } = setup(floor())
    const updated: unknown[] = []
    bot.on('goal_updated' as never, ((g: unknown) => { updated.push(g) }) as never)
    const bad: Array<[object, string]> = [[{ checkPath: 3 }, 'TypeError'], [{ maxPathReplans: -1 }, 'RangeError'], [{ maxPathReplans: 1.5 }, 'RangeError']]
    for (const [options, name] of bad) {
      let error: Error | null = null
      await pf.goto(GOAL(), options as never).catch((e: Error) => { error = e })
      expect((error as Error | null)?.name).to.equal(name)
      expect(pf.goal).to.equal(null)
    }
    expect(updated).to.deep.equal([])
  })

  it('keep: 3 walks the first three nodes, then the goal ends (rejects, or resolves with bestEffort)', async () => {
    for (const bestEffort of [false, true]) {
      const { bot, pf } = setup(floor())
      const seen = stops(bot)
      const { check, calls } = recorder(() => ({ action: 'reject', reason: 'too long', keep: 3 }))
      const out = await drive(bot, pf.goto(GOAL(), { checkPath: check, bestEffort }))
      await ticks(bot, 20)
      expect(calls.length).to.equal(1)
      const third = calls[0].path[2]
      if (bestEffort) expect(out.resolved, String(out.error)).to.equal(true)
      else {
        expect((out.error as PathRejectedError).code).to.equal('path_rejected')
        expect((out.error as PathRejectedError).path.map(key)).to.deep.equal(calls[0].path)
      }
      expect(bot.entity.position.floored().toArray().join(',')).to.equal(third)
      expect(seen.map(s => s.reason)).to.deep.equal(['path_rejected'])
      expect(pf.goal).to.equal(null)
    }
  })

  it('keep past the goal is a plain arrival', async () => {
    const { bot, pf } = setup(floor())
    const { check, calls } = recorder(() => ({ action: 'reject', reason: 'whatever', keep: 99 }))
    const out = await drive(bot, pf.goto(GOAL(), { checkPath: check }))
    expect(out.resolved, String(out.error)).to.equal(true)
    expect(calls.length).to.equal(1)
    expect(bot.entity.position.floored().toString()).to.equal(new Vec3(9, 0, 0).toString())
  })

  it('a rejected streamed part is not walked; the final path is checked and walked', async () => {
    for (const acceptParts of [false, true]) {
      const worker = streamingWorker(12, 4)
      try {
        const { bot, pf } = setup(floor(), { useWorkerThreads: true })
        const { check, calls } = recorder((_p, info) => info.final || acceptParts ? { action: 'accept' } : { action: 'reject', reason: 'part' })
        const start = bot.entity.position.clone()
        let movedBeforeFinal = false
        const out = await drive(bot, pf.goto(GOAL(), { checkPath: check }), () => {
          worker.tick()
          if (!calls.some(c => c.info.final) && bot.entity.position.distanceTo(start) > 0.05) movedBeforeFinal = true
        })
        expect(out.resolved, String(out.error)).to.equal(true)
        expect(calls[0].info).to.include({ final: false, status: 'partial' })
        expect(calls[0].path.length).to.equal(4)
        expect(calls.some(c => c.info.final && c.info.status === 'success')).to.equal(true)
        expect(movedBeforeFinal).to.equal(acceptParts)
      } finally {
        worker.restore()
      }
    }
  })

  it('a replacement rejected in mid-air: the fall lands, then the goal stops', async () => {
    // Two blocks down past x = 3: the body is in the air for a few ticks.
    const world = floor()
    world.fill(4, -2, -8, 24, -1, 24, AIR)
    world.fill(4, -3, -8, 24, -3, 24, STONE)
    const { bot, pf } = setup(world)
    const seen = stops(bot)
    let airborneCall = false
    const { check, calls } = recorder((_p, info) => {
      if (calls.length === 1) return { action: 'accept' }
      airborneCall = !bot.entity.onGround
      return { action: 'reject', reason: 'no replacement', detail: info.round }
    })
    let replanned = false
    const out = await drive(bot, pf.goto(new GoalBlock(9, -2, 0), { checkPath: check }), () => {
      if (!replanned && !bot.entity.onGround && bot.entity.position.y < -0.2) {
        replanned = true
        pf.replan()
      }
    })
    await ticks(bot, 30)
    expect(replanned).to.equal(true)
    expect(airborneCall).to.equal(true)
    expect((out.error as PathRejectedError).code).to.equal('path_rejected')
    expect(seen.length).to.equal(1)
    expect(seen[0]).to.include({ reason: 'path_rejected', onGround: true })
    expect(seen[0].y).to.be.closeTo(-2, 1e-6)
  })

  it('replan() keeps walking the old path meanwhile; replan({ hold: true }) drops it and stands still', async () => {
    for (const hold of [false, true]) {
      const worker = streamingWorker(8, 0)
      try {
        const { bot, pf } = setup(floor(), { useWorkerThreads: true })
        const { check, calls } = recorder(() => ({ action: 'accept' }))
        let at: Vec3 | null = null
        let movedWhileSearching = 0
        const out = await drive(bot, pf.goto(GOAL(), { checkPath: check }), () => {
          worker.tick()
          if (at === null && bot.entity.position.x > 3) {
            at = bot.entity.position.clone()
            pf.replan({ hold })
          }
          if (at !== null && calls.length === 1) movedWhileSearching = bot.entity.position.distanceTo(at)
        })
        expect(out.resolved, String(out.error)).to.equal(true)
        expect(calls.length).to.equal(2)
        if (hold) expect(movedWhileSearching).to.be.lessThan(0.05)
        else expect(movedWhileSearching).to.be.greaterThan(0.5)
      } finally {
        worker.restore()
      }
    }
    for (const hold of [false, true]) {
      const { bot, pf } = setup(floor())
      const { check, calls } = recorder(() => ({ action: 'accept' }))
      const resets: string[] = []
      bot.on('path_reset' as never, ((r: string) => { resets.push(r) }) as never)
      let done = false
      let movingAfter: boolean | null = null
      const out = await drive(bot, pf.goto(GOAL(), { checkPath: check }), () => {
        if (!done && bot.entity.position.x > 3) {
          done = true
          pf.replan({ hold })
          movingAfter = pf.isMoving()
        }
      })
      expect(out.resolved, String(out.error)).to.equal(true)
      expect(resets).to.deep.equal(['replan'])
      expect(movingAfter).to.equal(!hold)
      expect(calls.length).to.be.greaterThan(1)
    }
  })

  it('replan() without a goal does nothing', () => {
    const { pf } = setup(floor())
    pf.replan()
    pf.replan({ hold: true })
    expect(pf.goal).to.equal(null)
  })

  it('a hook that stops, replaces or clears the goal: its verdict is not acted on', async () => {
    // stop(): goto rejects PathStopped, nothing walked.
    {
      const { bot, pf } = setup(floor())
      const start = bot.entity.position.clone()
      const out = await drive(bot, pf.goto(GOAL(), { checkPath: () => { pf.stop(); return { action: 'accept' } } }))
      expect((out.error as PathStoppedError).name).to.equal('PathStopped')
      expect((out.error as PathStoppedError).reason).to.equal('stop')
      expect(bot.entity.position.distanceTo(start)).to.be.lessThan(0.01)
    }
    // goto(other): the first rejects GoalChanged, the second arrives, even though the first's verdict was a reject.
    {
      const { bot, pf } = setup(floor())
      let second: Promise<void> | null = null
      const first = pf.goto(GOAL(), {
        checkPath: () => {
          second ??= pf.goto(new GoalBlock(0, 0, 6))
          return { action: 'reject', reason: 'go elsewhere' }
        }
      })
      const a = await drive(bot, first)
      expect(a.error?.name).to.equal('GoalChanged')
      const b = await drive(bot, second as unknown as Promise<void>)
      expect(b.resolved, String(b.error)).to.equal(true)
      expect(bot.entity.position.floored().toString()).to.equal(new Vec3(0, 0, 6).toString())
    }
    // setGoal(null): GoalChanged, and the replan verdict adds no round to anything.
    {
      const { bot, pf } = setup(floor())
      const out = await drive(bot, pf.goto(GOAL(), {
        checkPath: () => {
          pf.setGoal(null)
          return { action: 'replan', reason: 'x', avoid: [{ cost: 'forbidden', box: cellBox([4, 0, 0]) }] }
        }
      }))
      expect(out.error?.name).to.equal('GoalChanged')
      await ticks(bot, 5)
      expect(pf.goal).to.equal(null)
      expect(pf.isMoving()).to.equal(false)
    }
  })

  it('bestEffort: noPath legs are checked, and only accepted legs count toward maxBestEffortLegs', async () => {
    const world = floor()
    // A sealed pocket around the goal: every leg is a noPath toward the closest cell.
    world.fill(7, 0, -2, 11, 1, -2, STONE)
    world.fill(7, 0, 2, 11, 1, 2, STONE)
    world.fill(7, 0, -2, 7, 1, 2, STONE)
    world.fill(11, 0, -2, 11, 1, 2, STONE)
    world.fill(7, 2, -2, 11, 2, 2, STONE)
    const { bot, pf } = setup(world)
    const legs: string[] = []
    bot.on('path_update' as never, ((r: { status: string }) => { legs.push(r.status) }) as never)
    const far = { cost: 'forbidden' as const, box: cellBox([20, 0, 20]) }
    const { check, calls } = recorder((_p, info) => info.round < 2 ? { action: 'replan', reason: 'not yet', avoid: [far] } : { action: 'accept' })
    const out = await drive(bot, pf.goto(GOAL(), { checkPath: check, bestEffort: true, maxBestEffortLegs: 1 }))
    expect(out.resolved, String(out.error)).to.equal(true)
    expect(calls.slice(0, 3).map(c => c.info.status)).to.deep.equal(['noPath', 'noPath', 'noPath'])
    // Two replanned legs were never emitted; the accepted one was walked.
    expect(legs[0]).to.equal('noPath')
    expect(bot.entity.position.x).to.be.greaterThan(4)
  })

  it('a noPath without bestEffort is not checked: goto rejects NoPath', async () => {
    const world = floor()
    world.fill(7, 0, -2, 11, 1, -2, STONE)
    world.fill(7, 0, 2, 11, 1, 2, STONE)
    world.fill(7, 0, -2, 7, 1, 2, STONE)
    world.fill(11, 0, -2, 11, 1, 2, STONE)
    world.fill(7, 2, -2, 11, 2, 2, STONE)
    const { bot, pf } = setup(world)
    const { check, calls } = recorder(() => ({ action: 'reject', reason: 'x' }))
    const out = await drive(bot, pf.goto(GOAL(), { checkPath: check }))
    expect(out.error?.name).to.equal('NoPath')
    expect(calls.length).to.equal(0)
  })

  it('computePath never runs a goal\'s check', async () => {
    const { bot, pf } = setup(floor())
    const { check, calls } = recorder(() => ({ action: 'accept' }))
    const going = pf.goto(GOAL(), { checkPath: check })
    const before = calls.length
    const r = await pf.computePath(new GoalBlock(0, 0, 5))
    expect(r.status).to.equal('success')
    expect(calls.length).to.equal(before)
    const out = await drive(bot, going)
    expect(out.resolved, String(out.error)).to.equal(true)
    expect(calls.length, 'the goal\'s own paths were checked').to.be.greaterThan(0)
  })

  it('a later goto of the same goal object without the check replaces it (GoalChanged)', async () => {
    const { bot, pf } = setup(floor())
    const goal = GOAL()
    const first = pf.goto(goal, { checkPath: () => ({ action: 'accept' }) })
    const second = pf.goto(goal)
    const a = await drive(bot, first)
    expect(a.error?.name).to.equal('GoalChanged')
    const b = await drive(bot, second)
    expect(b.resolved, String(b.error)).to.equal(true)
  })

  it('free motion to an entity waits for the check like any path', async () => {
    const worker = streamingWorker(6, 0)
    try {
      const { bot, pf } = setup(floor(), { useWorkerThreads: true })
      pf.movements.allowFreeMotion = true
      const target = { position: new Vec3(6.5, 0, 0.5) }
      const { GoalFollow } = await import('../src/goals.js')
      const start = bot.entity.position.clone()
      let movedBefore = 0
      const { check, calls } = recorder(() => ({ action: 'reject', reason: 'no' }))
      const out = await drive(bot, pf.goto(new GoalFollow(target as never, 1), { checkPath: check }), () => {
        worker.tick()
        if (calls.length === 0) movedBefore = bot.entity.position.distanceTo(start)
      })
      expect((out.error as PathRejectedError).code).to.equal('path_rejected')
      expect(movedBefore).to.be.lessThan(0.01)
    } finally {
      worker.restore()
    }
  })

  it('a stop asked for in a streamed part\'s check: the final path of the same tick is not checked', async () => {
    const worker = streamingWorker(1, 3)
    try {
      const { bot, pf } = setup(floor(), { useWorkerThreads: true })
      const seen = stops(bot)
      const { check, calls } = recorder((_p, info) => {
        if (!info.final) pf.stop()
        return info.final ? { action: 'reject', reason: 'final' } : { action: 'accept' }
      })
      const going = pf.goto(GOAL(), { checkPath: check })
      let out: Outcome | null = null
      going.then(() => { out = { resolved: true } }, (error: Error) => { out = { resolved: false, error } })
      // The final result lands (a microtask) before the next tick.
      for (let i = 0; i < 50 && out === null; i++) {
        worker.tick()
        for (let j = 0; j < 5; j++) await Promise.resolve()
        bot.tick()
        await new Promise(resolve => setTimeout(resolve, 1))
      }
      out = out as Outcome | null
      if (out === null) throw new Error('did not settle')
      expect((out.error as PathStoppedError).name).to.equal('PathStopped')
      expect((out.error as PathStoppedError).reason).to.equal('stop')
      expect(calls.length).to.equal(1)
      expect(seen.map(s => s.reason)).to.deep.equal(['stop'])
    } finally {
      worker.restore()
    }
  })

  it('a goto started while the rejected goto settles is not stopped by that rejection', async () => {
    const { bot, pf } = setup(floor())
    let next: Promise<void> | null = null
    const onRemove = (event: string): void => {
      if (event === 'path_update' && next === null) next = pf.goto(new GoalBlock(0, 0, 5))
    }
    bot.on('removeListener' as never, onRemove as never)
    // The first rejects in its eager solve, inside this call.
    const first = pf.goto(GOAL(), { checkPath: () => ({ action: 'reject', reason: 'no' }) })
    const a = await drive(bot, first)
    bot.off('removeListener' as never, onRemove as never)
    expect(a.error?.name).to.equal('PathRejected')
    expect(next).to.not.equal(null)
    const b = await drive(bot, next as unknown as Promise<void>)
    expect(b.resolved, String(b.error)).to.equal(true)
    expect(bot.entity.position.floored().toString()).to.equal(new Vec3(0, 0, 5).toString())
  })

  it('a reset during a kept path searches again and checks the new path', async () => {
    const { bot, pf } = setup(floor())
    const { check, calls } = recorder((_p, _i, call) => call === 0 ? { action: 'reject', reason: 'short', keep: 4 } : { action: 'accept' })
    let reset = false
    const out = await drive(bot, pf.goto(GOAL(), { checkPath: check }), () => {
      if (!reset && bot.entity.position.x > 1.2) {
        reset = true
        pf.replan({ hold: true })
      }
    })
    expect(out.resolved, String(out.error)).to.equal(true)
    expect(calls.length).to.equal(2)
    expect(bot.entity.position.floored().toString()).to.equal(new Vec3(9, 0, 0).toString())
  })

  it('a kept path ends its goal in the tick its last node is reached', async () => {
    const { bot, pf } = setup(floor())
    const { check, calls } = recorder(() => ({ action: 'reject', reason: 'short', keep: 3 }))
    let gap = 0
    let started = false
    await drive(bot, pf.goto(GOAL(), { checkPath: check, bestEffort: true }), () => {
      if (pf.isMoving()) started = true
      else if (started && pf.goal !== null) gap++
    })
    expect(started).to.equal(true)
    expect(gap).to.equal(0)
    // It ended on the third node, not at the goal.
    expect(calls.length).to.equal(1)
    expect(bot.entity.position.floored().toArray().join(',')).to.equal(calls[0].path[2])
  })

  it('a failed search\'s path is not walked, not even in the air', async () => {
    const world = sealed()
    const bot = makeDriveableBot(world, new Vec3(0.5, 3, 0.5))
    bot.entity.onGround = false
    bot.loadPlugin(createPathfinder({ useWorkerThreads: false, physicsFactory: () => makeFakePhysics(world, bot) }) as unknown as (b: unknown) => void)
    const pf = (bot as unknown as { pathfinder: Pathfinder }).pathfinder
    pf.setMovements(applyProfile(new Movements(bot as never) as never) as unknown as Movements)
    const seen = stops(bot)
    const { check, calls } = recorder(() => ({ action: 'reject', reason: 'x' }))
    const out = await drive(bot, pf.goto(GOAL(), { checkPath: check }))
    await ticks(bot, 20)
    expect(out.error?.name).to.equal('NoPath')
    expect(calls.length).to.equal(0)
    expect(seen.map(s => s.reason)).to.deep.equal(['no_path'])
    expect(Math.hypot(bot.entity.position.x - 0.5, bot.entity.position.z - 0.5)).to.be.lessThan(0.01)
  })

  it('a stop asked for in a streamed part\'s check also wins over a final noPath of the same tick', async () => {
    const worker = streamingWorker(1, 3)
    try {
      // The start walled in: the search ends noPath inside its box, with no growth retry.
      const world = floor()
      world.fill(-3, 0, -3, 4, 2, -3, STONE)
      world.fill(-3, 0, 3, 4, 2, 3, STONE)
      world.fill(-3, 0, -3, -3, 2, 3, STONE)
      world.fill(4, 0, -3, 4, 2, 3, STONE)
      const { bot, pf } = setup(world, { useWorkerThreads: true })
      const { check, calls } = recorder(() => {
        pf.stop()
        return { action: 'accept' }
      })
      const going = pf.goto(GOAL(), { checkPath: check })
      let out: Outcome | null = null
      going.then(() => { out = { resolved: true } }, (error: Error) => { out = { resolved: false, error } })
      for (let i = 0; i < 50 && out === null; i++) {
        worker.tick()
        for (let j = 0; j < 5; j++) await Promise.resolve()
        bot.tick()
        await new Promise(resolve => setTimeout(resolve, 1))
      }
      out = out as Outcome | null
      if (out === null) throw new Error('did not settle')
      expect(calls.length).to.equal(1)
      expect(out.error?.name).to.equal('PathStopped')
    } finally {
      worker.restore()
    }
  })

  it('a replan that forbids a cell just ahead stops the walk short of it at once', async () => {
    const worker = streamingWorker(8, 0)
    try {
      const { bot, pf } = setup(floor(), { useWorkerThreads: true })
      let ahead: [number, number, number] | null = null
      let replanned = false
      const { check } = recorder((_p, info) => {
        if (info.round > 0 || !replanned) return { action: 'accept' }
        ahead = [Math.floor(bot.entity.position.x) + 1, 0, 0]
        return { action: 'replan', reason: 'mob ahead', avoid: [{ cost: 'forbidden', box: cellBox(ahead) }] }
      })
      const resets: string[] = []
      bot.on('path_reset' as never, ((r: string) => { resets.push(r) }) as never)
      let entered = false
      const out = await drive(bot, pf.goto(GOAL(), { checkPath: check }), () => {
        worker.tick()
        if (!replanned && bot.entity.position.x > 1.2) {
          replanned = true
          pf.replan()
        }
        const a = ahead as [number, number, number] | null
        if (a !== null && bot.entity.position.floored().equals(new Vec3(...a))) entered = true
      })
      expect(out.resolved, String(out.error)).to.equal(true)
      expect(ahead).to.not.equal(null)
      expect(entered).to.equal(false)
      // The walked path was dropped for the replan, even when the cut left nothing of it.
      expect(resets).to.deep.equal(['replan', 'path_rejected'])
    } finally {
      worker.restore()
    }
  })

  it('a kept path that ends next to the goal is no arrival', async () => {
    const { bot, pf } = setup(floor())
    const { GoalNear } = await import('../src/goals.js')
    const goal = new GoalNear(9, 1, 0, 1)
    const { check, calls } = recorder(path => ({ action: 'reject', reason: 'short', keep: path.length - 1 }))
    const out = await drive(bot, pf.goto(goal, { checkPath: check }))
    expect(calls.length).to.equal(1)
    expect(goal.isEnd(bot.entity.position.floored())).to.equal(false)
    expect((out.error as PathRejectedError).code).to.equal('path_rejected')
  })

  it('a reset of a kept path does not walk on while the next search runs', async () => {
    const worker = streamingWorker(10, 0)
    try {
      const world = floor()
      const { bot, pf } = setup(world, { useWorkerThreads: true })
      const { check, calls } = recorder((_p, _i, call) => call === 0 ? { action: 'reject', reason: 'short', keep: 5 } : { action: 'accept' })
      let resetAt: Vec3 | null = null
      let drift = 0
      let held = 0
      let landedAt: Vec3 | null = null
      const out = await drive(bot, pf.goto(GOAL(), { checkPath: check }), () => {
        worker.tick()
        if (resetAt === null && bot.entity.position.x > 1.6) {
          resetAt = bot.entity.position.clone()
          const at = new Vec3(Math.floor(resetAt.x) + 1, 1, 1)
          const before = bot.blockAt(at)
          world.set(at.x, at.y, at.z, STONE)
          bot.emit('blockUpdate', before as never, bot.blockAt(at) as never)
          // Keys a step-back or a hop could have left down.
          bot.setControlState('back', true)
          bot.setControlState('jump', true)
        } else if (resetAt !== null && calls.length === 1 && bot.entity.onGround) {
          // The jump pressed above lands first; from then on nothing may drive.
          landedAt ??= bot.entity.position.clone()
          const cs = bot.controlState as unknown as Record<string, boolean>
          if (cs.back || cs.jump || cs.forward) held++
          drift = Math.max(drift, bot.entity.position.distanceTo(landedAt))
        }
      })
      expect(out.resolved, String(out.error)).to.equal(true)
      expect(calls.length).to.equal(2)
      expect(landedAt).to.not.equal(null)
      expect(drift).to.be.lessThan(0.3)
      expect(held, 'ticks with a key down while waiting').to.equal(0)
    } finally {
      worker.restore()
    }
  })

  it('a failed goto falling through its goal cell is not reached on the way down', async () => {
    const world = floor()
    const bot = makeDriveableBot(world, new Vec3(0.5, 5, 0.5))
    bot.entity.onGround = false
    bot.loadPlugin(createPathfinder({ useWorkerThreads: false, physicsFactory: () => makeFakePhysics(world, bot) }) as unknown as (b: unknown) => void)
    const pf = (bot as unknown as { pathfinder: Pathfinder }).pathfinder
    pf.setMovements(applyProfile(new Movements(bot as never) as never) as unknown as Movements)
    const seen = stops(bot)
    let reached = 0
    bot.on('goal_reached' as never, (() => { reached++ }) as never)
    const out = await drive(bot, pf.goto(new GoalBlock(0, 2, 0), { checkPath: () => ({ action: 'accept' }) }))
    await ticks(bot, 30)
    expect(out.error?.name).to.equal('NoPath')
    expect(reached).to.equal(0)
    expect(seen.map(s => s.reason)).to.deep.equal(['no_path'])
    expect(bot.entity.onGround).to.equal(true)
  })

  it('a replan that cuts the walked path short of the goal is no arrival', async () => {
    // The replan()'s search answers at once; the search with the avoid is slow, so the cut path's end is reached first.
    const worker = streamingWorker(search => search < 2 ? 1 : 60, 0)
    try {
      const { bot, pf } = setup(floor(), { useWorkerThreads: true })
      const { GoalNear } = await import('../src/goals.js')
      const goal = new GoalNear(9, 1, 0, 1)
      let replanned = false
      const { check } = recorder((_p, info, call) => call === 1 && info.round === 0
        ? { action: 'replan', reason: 'mob at the end', avoid: [{ cost: 'forbidden', box: cellBox([9, 0, 0]) }] }
        : { action: 'accept' })
      let reached = 0
      bot.on('goal_reached' as never, (() => { reached++ }) as never)
      const out = await drive(bot, pf.goto(goal, { checkPath: check }), () => {
        worker.tick()
        if (!replanned && bot.entity.position.x > 1.2) {
          replanned = true
          pf.replan()
        }
      })
      expect(replanned).to.equal(true)
      expect(reached, 'no arrival at (8, 0, 0)').to.equal(0)
      expect(out.error?.name).to.equal('NoPath')
      expect(goal.isEnd(bot.entity.position.floored())).to.equal(false)
    } finally {
      worker.restore()
    }
  })

  it('a checked path dropped on the ground lets go of the keys before the next physics step', async () => {
    const worker = streamingWorker(search => search === 0 ? 1 : 20, 0)
    try {
      const world = floor()
      const { bot, pf } = setup(world, { useWorkerThreads: true })
      const { check, calls } = recorder(() => ({ action: 'accept' }))
      let resetAt: Vec3 | null = null
      let drift = 0
      const out = await drive(bot, pf.goto(GOAL(), { checkPath: check }), () => {
        worker.tick()
        if (resetAt === null && bot.entity.onGround && bot.entity.position.x > 1.9) {
          resetAt = bot.entity.position.clone()
          const at = new Vec3(Math.floor(resetAt.x) + 1, 1, 1)
          const before = bot.blockAt(at)
          world.set(at.x, at.y, at.z, STONE)
          bot.emit('blockUpdate', before as never, bot.blockAt(at) as never)
        } else if (resetAt !== null && calls.length === 1) {
          drift = Math.max(drift, bot.entity.position.distanceTo(resetAt))
        }
      })
      expect(out.resolved, String(out.error)).to.equal(true)
      expect(resetAt).to.not.equal(null)
      expect(calls.length).to.equal(2)
      expect(drift).to.be.lessThan(0.01)
    } finally {
      worker.restore()
    }
  })

  it('replan({ hold: true }) holds a free-motion goal until the new path', async () => {
    const worker = streamingWorker(search => search === 0 ? 1 : 15, 0)
    try {
      const { bot, pf } = setup(floor(), { useWorkerThreads: true })
      pf.movements.allowFreeMotion = true
      const { GoalFollow } = await import('../src/goals.js')
      const target = { position: new Vec3(12.5, 0, 0.5) }
      let updates = 0
      bot.on('path_update' as never, (() => { updates++ }) as never)
      let heldAt: Vec3 | null = null
      let heldUpdates = 0
      let moved = 0
      pf.setGoal(new GoalFollow(target as never, 1), true)
      await ticks(bot, 80, () => {
        worker.tick()
        if (heldAt === null && bot.entity.position.x > 2) {
          heldAt = bot.entity.position.clone()
          heldUpdates = updates
          pf.replan({ hold: true })
        } else if (heldAt !== null && updates === heldUpdates) {
          moved = Math.max(moved, bot.entity.position.distanceTo(heldAt))
        }
      })
      pf.setGoal(null)
      expect(heldAt).to.not.equal(null)
      expect(updates).to.be.greaterThan(heldUpdates)
      expect(moved).to.be.lessThan(0.01)
    } finally {
      worker.restore()
    }
  })

  it('keep on a final path that leaves out a streamed landing: the goal searches again', async () => {
    // The streamed part's first node carries a program (a streamed leg); the final path goes round it.
    const prog = { sx: 0.5, sy: 0, sz: 0.5, tx: 1, ty: 0, tz: 0, run: {}, air1: {}, air2: {}, jumpAt: 0, turnAir: Infinity, sprint: false, ticks: 4, family: 'straight' }
    const worker = streamingWorker(search => search === 0 ? 12 : 1, 4, (search, partial, final) => {
      if (search !== 0) return
      partial.path = partial.path.map((n, i) => i === 0 ? { ...n, program: prog as never } : n)
      final.path = [
        ...[2, 3, 4, 5, 6, 7, 8].map(x => ({ ...final.path[0], x, y: 0, z: 1, program: undefined })),
        { ...final.path[0], x: 9, y: 0, z: 0, program: undefined }
      ]
    })
    try {
      const { bot, pf } = setup(floor(), { useWorkerThreads: true })
      // The program is only there to mark the leg; the fake physics walks it.
      bot.on('path_update' as never, ((r: { path: Move[] }) => { for (const n of r.path) n.program = null }) as never)
      let finals = 0
      const { check, calls } = recorder((_p, info) => {
        if (!info.final) return { action: 'accept' }
        return finals++ === 0 ? { action: 'reject', reason: 'short', keep: 2 } : { action: 'accept' }
      })
      const out = await drive(bot, pf.goto(GOAL(), { checkPath: check, bestEffort: true }), () => { worker.tick() })
      expect(out.resolved, String(out.error)).to.equal(true)
      expect(calls.filter(c => c.info.final).length, 'the next final path is checked').to.equal(2)
      expect(bot.entity.position.floored().toString()).to.equal(new Vec3(9, 0, 0).toString())
    } finally {
      worker.restore()
    }
  })

  it('both worker cores hand the check the same candidate', async function () {
    if (!existsSync(workerEntry)) this.skip()
    const hp = SolverWorkerHost.prototype as unknown as { solve: (req: unknown) => Promise<WorkerSolveHandle | null> }
    const realSolve = hp.solve
    const engines: string[] = []
    hp.solve = async function (this: unknown, req: unknown) {
      const handle = await realSolve.call(this, req)
      if (handle !== null) handle.promise = handle.promise.then(r => { engines.push(r.engine ?? 'js'); return r })
      return handle
    }
    try {
      const seen: Record<string, string[][]> = {}
      for (const core of ['wasm', 'js'] as const) {
        const onWorker = (): { bot: DriveableBot, pf: Pathfinder } => setup(floor(), { useWorkerThreads: true, workerEntryPath: workerEntry, core })
        if (core === 'wasm') {
          for (let i = 0; i < 100 && engines.at(-1) !== 'wasm'; i++) {
            await onWorker().pf.computePath(new GoalBlock(3, 0, 0))
            if (engines.at(-1) !== 'wasm') await new Promise(resolve => setTimeout(resolve, 50))
          }
          expect(engines.at(-1), 'the wasm core loaded').to.equal('wasm')
        }
        const { bot, pf } = onWorker()
        engines.length = 0
        const { check, calls } = recorder(() => ({ action: 'accept' }))
        const out = await drive(bot, pf.goto(GOAL(), { checkPath: check }))
        expect(out.resolved, String(out.error)).to.equal(true)
        expect(new Set(engines)).to.deep.equal(new Set([core]))
        seen[core] = calls.filter(c => c.info.final).map(c => c.path)
      }
      expect(seen.wasm.length).to.be.greaterThan(0)
      expect(seen.wasm[0]).to.deep.equal(seen.js[0])
    } finally {
      hp.solve = realSolve
    }
  })
})
