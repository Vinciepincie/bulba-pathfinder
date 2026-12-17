// Route hosting (createPathfinder({ routeHosting: true }) and followRoute): the opt-in, the inject check, admission,
// and the route's ticks. A route's program runs in the caller's own physics wrapper; pf only holds the session.
import type { EventEmitter } from 'node:events'
import { expect } from 'chai'
import { Vec3 } from 'vec3'
import prismarineItem from 'prismarine-item'
import { createPathfinder } from '../src/plugin.js'
import { Movements } from '../src/movements.js'
import { GoalBlock } from '../src/goals.js'
import { getSharedWorkerHost } from '../src/worker/host.js'
import { FallGuard } from '../src/fall/guard.js'
import type { FallInfo, GuardHost } from '../src/fall/guard.js'
import { VoxelWorld, STONE, WATER, SLIME, LADDER_DRY, applyProfile, mcData } from './helpers/voxelWorld.js'
import { makeDriveableBot, makeFakePhysics } from './helpers/fakeBot.js'
import type { DriveableBot } from './helpers/fakeBot.js'
import { drive, fakeTime, flush, keepSharedWarn, makeRouteBot, routeStats, scriptHost, spyWork, times, ROUTE_OPTIONS } from './helpers/routeBot.js'
import type { RouteBot, ScriptHost, ScriptTick } from './helpers/routeBot.js'
import type { Pathfinder, RouteAbortedError, RouteHost, RouteRefusedError, RouteStepInfo } from '../src/api.js'
import type { InterruptHandle } from '../src/interrupt.js'
import type { PathfinderOptions } from '../src/types.js'

function flat (): VoxelWorld {
  const world = new VoxelWorld({ x0: -8, y0: -12, z0: -8, x1: 24, y1: 24, z1: 24 })
  world.fill(-8, -1, -8, 24, -1, 24, STONE)
  return world
}

function makeBot (world: VoxelWorld, start = new Vec3(0.5, 0, 0.5)): DriveableBot {
  const bot = makeDriveableBot(world, start)
  Object.assign(bot.physics, { playerHalfWidth: 0.3, playerHeight: 1.8 })
  return bot
}

function setup (world: VoxelWorld, options: PathfinderOptions = ROUTE_OPTIONS, start?: Vec3): { bot: DriveableBot, pf: Pathfinder } {
  const bot = makeBot(world, start)
  bot.loadPlugin(createPathfinder({ physicsFactory: () => makeFakePhysics(world, bot), ...options }) as unknown as (b: unknown) => void)
  const pf = (bot as unknown as { pathfinder: Pathfinder }).pathfinder
  pf.setMovements(applyProfile(new Movements(bot as never) as never) as unknown as Movements)
  return { bot, pf }
}

interface End { ok: boolean, reason?: string, thrown?: unknown }

/** A host whose run waits for finish(); it counts its runs and keeps the signal and route number it was given. */
function host (): RouteHost<End> & { runs: number, signal: AbortSignal | null, route: unknown, finish: (end: End) => void, fail: (e: unknown) => void } {
  let resolve: (end: End) => void = () => {}
  let reject: (e: unknown) => void = () => {}
  const h = {
    runs: 0,
    signal: null as AbortSignal | null,
    route: null as unknown,
    run: async (signal: AbortSignal, route?: number): Promise<End> => {
      h.runs++
      h.signal = signal
      h.route = route
      return await new Promise<End>((res, rej) => { resolve = res; reject = rej })
    },
    step: (): RouteStepInfo | null => null,
    finish: (end: End) => { resolve(end) },
    fail: (e: unknown) => { reject(e) }
  }
  return h
}

/** Every write pf could make to the body, counted. */
function spyWrites (bot: DriveableBot): { count: () => number, restore: () => void } {
  let n = 0
  const set = bot.setControlState
  const clear = bot.clearControlStates
  const look = bot.look
  const lookAt = bot.lookAt
  const pos = bot.entity.position.clone()
  const vel = bot.entity.velocity.clone()
  bot.setControlState = (k, v) => { n++; set(k, v) }
  bot.clearControlStates = () => { n++; clear() }
  bot.look = async (y, p, f) => { n++; await look(y, p, f) }
  bot.lookAt = async (p, f) => { n++; await lookAt(p, f) }
  return {
    count: () => n + (bot.entity.position.equals(pos) ? 0 : 1) + (bot.entity.velocity.equals(vel) ? 0 : 1),
    restore: () => {
      bot.setControlState = set
      bot.clearControlStates = clear
      bot.look = look
      bot.lookAt = lookAt
    }
  }
}

/** followRoute must refuse: no run, no write, and a RouteRefused with a code. */
async function refusal (bot: DriveableBot, pf: Pathfinder, options?: { signal?: AbortSignal }): Promise<string> {
  const h = host()
  const spy = spyWrites(bot)
  let error: RouteRefusedError | null = null
  try {
    const going = pf.followRoute(h, options)
    h.finish({ ok: true }) // an admitted route ends, and fails below
    await going
  } catch (e) {
    error = e as RouteRefusedError
  } finally {
    spy.restore()
  }
  expect(error, 'followRoute should reject').to.not.equal(null)
  expect(error!.name).to.equal('RouteRefused')
  expect(h.runs).to.equal(0)
  expect(spy.count()).to.equal(0)
  return error!.code
}

function walkTicks (bot: DriveableBot, n: number): void {
  for (let i = 0; i < n; i++) bot.tick()
}

/** Walking towards +x. */
const EAST = -Math.PI / 2
const WALK: ScriptTick = { keys: { forward: true }, yaw: EAST, step: { i: 1, kind: 'level', phase: 'walk' } }
const CREEP: ScriptTick = { keys: { forward: true, sneak: true }, yaw: EAST, step: { i: 2, kind: 'down', phase: 'lean' } }
/** Ten ticks that end on the move, sneaking and off the cell's centre: all that a stop of pf's would undo. */
const TRAVEL = [...times(7, WALK), ...times(3, CREEP)]
const START = new Vec3(0.4, 0, 0.5)

/** TRAVEL in one route and one catch-up, with nothing else going on. */
async function travelled (rb: RouteBot): Promise<void> {
  const going = rb.pf.followRoute(scriptHost(rb.port, TRAVEL))
  rb.tick(TRAVEL.length)
  expect(await going).to.deep.equal({ ok: true })
}

/** pf's own walk along z 0 to `x`, until it is there and still. */
async function walkTo (rb: RouteBot, x: number): Promise<void> {
  rb.pf.setGoal(new GoalBlock(x, 0, 0))
  for (let i = 0; i < 80 && rb.pf.goal !== null; i++) {
    rb.tick()
    await flush()
  }
  expect(rb.pf.goal, `the walk to ${x}`).to.equal(null)
  rb.tick(10)
}

/** The events the bot emits from here on, physicsTick and the route's own events aside. */
function events (bot: DriveableBot): string[] {
  const seen: string[] = []
  const emit = bot.emit.bind(bot)
  bot.emit = (name: string | symbol, ...args: unknown[]): boolean => {
    if (name !== 'physicsTick' && !String(name).startsWith('pathfinder:route_')) seen.push(String(name))
    return emit(name, ...args)
  }
  return seen
}

describe('route hosting', function () {
  this.timeout(30000)

  describe('the opt-in and the inject check', () => {
    it('is off by default: routeHosting reads false and followRoute refuses with route_hosting_off', async () => {
      const { bot, pf } = setup(flat(), { useWorkerThreads: false })
      expect(pf.routeHosting).to.equal(false)
      expect(await refusal(bot, pf)).to.equal('route_hosting_off')
    })

    it('takes only true as on: a truthy non-boolean is off everywhere, as routeHosting reads', async () => {
      for (const value of [1, 'yes', {}]) {
        const { bot, pf } = setup(flat(), { routeHosting: value as unknown as boolean, hitboxPrecisionFix: false, useWorkerThreads: false })
        expect(pf.routeHosting).to.equal(false)
        expect(await refusal(bot, pf)).to.equal('route_hosting_off')
        // Off, so the inject check does not apply either.
        const other = makeBot(flat())
        other.loadPlugin(createPathfinder({ physicsFactory: () => makeFakePhysics(flat(), other), routeHosting: value as unknown as boolean, useWorkerThreads: false }) as never)
        expect((other as unknown as { pathfinder: Pathfinder }).pathfinder.routeHosting).to.equal(false)
      }
    })

    it('reads true on a route-hosting instance, and cannot be set', () => {
      const { pf } = setup(flat())
      expect(pf.routeHosting).to.equal(true)
      expect(() => { (pf as unknown as { routeHosting: boolean }).routeHosting = false }).to.throw(TypeError)
      expect(pf.routeHosting).to.equal(true)
    })

    it('refuses to inject with the hitbox nudge on, before it nudges or prewarms', () => {
      const world = flat()
      const bot = makeBot(world)
      const shared = getSharedWorkerHost()
      const prewarm = shared.prewarm
      let prewarms = 0
      shared.prewarm = () => { prewarms++ }
      const errors: unknown[] = []
      try {
        for (const options of [{ routeHosting: true, useWorkerThreads: false }, { routeHosting: true, useWorkerThreads: false, hitboxPrecisionFix: true }]) {
          try { bot.loadPlugin(createPathfinder(options) as never) } catch (e) { errors.push(e) }
        }
      } finally {
        shared.prewarm = prewarm
      }
      // Judged first: the side effects a late check would already have made.
      const ph = bot.physics as unknown as { playerHalfWidth: number, playerHeight: number }
      expect(ph.playerHalfWidth).to.equal(0.3)
      expect(ph.playerHeight).to.equal(1.8)
      expect(prewarms).to.equal(0)
      expect(errors).to.have.length(2)
      for (const e of errors) expect(String(e)).to.match(/hitboxPrecisionFix/)
      expect(bot.pathfinder).to.equal(undefined)
    })

    it('refuses to inject with worker threads on, before it nudges or prewarms', () => {
      const bot = makeBot(flat())
      const shared = getSharedWorkerHost()
      const prewarm = shared.prewarm
      let prewarms = 0
      shared.prewarm = () => { prewarms++ }
      const errors: unknown[] = []
      try {
        for (const options of [{ routeHosting: true, hitboxPrecisionFix: false }, { routeHosting: true, hitboxPrecisionFix: false, useWorkerThreads: true }]) {
          try { bot.loadPlugin(createPathfinder(options) as never) } catch (e) { errors.push(e) }
        }
      } finally {
        shared.prewarm = prewarm
      }
      expect(prewarms).to.equal(0)
      const ph = bot.physics as unknown as { playerHalfWidth: number, playerHeight: number }
      expect(ph.playerHalfWidth).to.equal(0.3)
      expect(ph.playerHeight).to.equal(1.8)
      expect(errors).to.have.length(2)
      for (const e of errors) expect(String(e)).to.match(/useWorkerThreads/)
      expect(bot.pathfinder).to.equal(undefined)
    })

    it('injects with both options off, and leaves the hitbox alone', () => {
      const { bot, pf } = setup(flat())
      const ph = bot.physics as unknown as { playerHalfWidth: number, playerHeight: number }
      expect(ph.playerHalfWidth).to.equal(0.3)
      expect(ph.playerHeight).to.equal(1.8)
      expect(pf.routeHosting).to.equal(true)
    })
  })

  describe('a route session', () => {
    it('runs the host once and resolves with exactly what run resolved', async () => {
      const { pf } = setup(flat())
      const h = host()
      const going = pf.followRoute(h)
      // Reserved and started in the call itself, before any await.
      expect(h.runs).to.equal(1)
      expect(h.signal).to.be.instanceOf(AbortSignal)
      expect(h.signal!.aborted).to.equal(false)
      const end = { ok: false, reason: 'blocked', thrown: new Error('inner') }
      h.finish(end)
      expect(await going).to.equal(end)
    })

    it('rejects with run\'s own error, and is free again after', async () => {
      const { bot, pf } = setup(flat())
      const h = host()
      const going = pf.followRoute(h)
      const boom = new Error('boom')
      h.fail(boom)
      let caught: unknown = null
      try { await going } catch (e) { caught = e }
      expect(caught).to.equal(boom)
      const again = host()
      const next = pf.followRoute(again)
      expect(again.runs).to.equal(1)
      again.finish({ ok: true })
      expect(await next).to.deep.equal({ ok: true })
      expect(bot.pathfinder).to.equal(pf)
    })

    it('reserves the session synchronously: a second route in the same turn is refused route_active', async () => {
      const { bot, pf } = setup(flat())
      const first = host()
      const going = pf.followRoute(first)
      expect(await refusal(bot, pf)).to.equal('route_active')
      first.finish({ ok: true })
      await going
      // Free once the first has ended.
      const second = host()
      const next = pf.followRoute(second)
      expect(second.runs).to.equal(1)
      second.finish({ ok: true })
      await next
    })

    it('refuses an already aborted signal with aborted', async () => {
      const { bot, pf } = setup(flat())
      const c = new AbortController()
      c.abort()
      expect(await refusal(bot, pf, { signal: c.signal })).to.equal('aborted')
    })

    it('aborts the host\'s signal when the caller\'s signal aborts', async () => {
      const { pf } = setup(flat())
      const h = host()
      const c = new AbortController()
      const going = pf.followRoute(h, { signal: c.signal })
      expect(h.signal!.aborted).to.equal(false)
      const why = new Error('enough')
      c.abort(why)
      expect(h.signal!.aborted).to.equal(true)
      expect(h.signal!.reason).to.equal(why)
      h.finish({ ok: false, reason: 'aborted' })
      expect(await going).to.deep.equal({ ok: false, reason: 'aborted' })
    })

    it('leaves no session behind when the caller\'s signal cannot be wired, and reads it once', async () => {
      const { bot, pf } = setup(flat())
      const told: string[] = []
      for (const e of ['pathfinder:route_start', 'pathfinder:route_end']) bot.on(e, () => { told.push(e.slice(17)) })
      const outcome = async (options: unknown): Promise<string> => {
        const h = host()
        try {
          const going = pf.followRoute(h, options as { signal?: AbortSignal })
          h.finish({ ok: true })
          await going
          return `ran ${h.runs}`
        } catch (e) {
          return `${(e as Error).name} ran ${h.runs}`
        }
      }
      // A real AbortSignal (anything else is a TypeError before the session) whose listener cannot be added.
      const throwing = new AbortController().signal
      throwing.addEventListener = () => { throw new Error('no listeners here') }
      let reads = 0
      const real = new AbortController().signal
      const twice = { get signal () { if (++reads > 1) throw new Error('read twice'); return real } }
      const got = []
      for (const options of [{ signal: { aborted: false } }, { signal: {} }, { signal: throwing }, twice]) {
        got.push(await outcome(options))
        // Free again: the next route runs.
        got.push(await outcome({}))
      }
      await flush()
      expect(got).to.deep.equal(['TypeError ran 0', 'ran 1', 'TypeError ran 0', 'ran 1', 'Error ran 0', 'ran 1', 'ran 1', 'ran 1'])
      // One route_end for every route_start, and none for a signal refused before the session.
      expect(told).to.deep.equal(['start', 'end', 'start', 'end', 'start', 'end', 'start', 'end', 'start', 'end', 'start', 'end'])
    })
  })

  describe('admission refusals', () => {
    it('refuses with ended after dispose', async () => {
      const { bot, pf } = setup(flat())
      pf.dispose()
      expect(await refusal(bot, pf)).to.equal('ended')
    })

    it('refuses with ended after the connection ended', async () => {
      const { bot, pf } = setup(flat())
      bot.emit('end', 'socketClosed')
      expect(await refusal(bot, pf)).to.equal('ended')
    })

    it('refuses with pf_busy while pf has a goal, and leaves the goal alone', async () => {
      const { bot, pf } = setup(flat())
      const goal = new GoalBlock(10, 0, 0)
      pf.setGoal(goal)
      expect(await refusal(bot, pf)).to.equal('pf_busy')
      expect(pf.goal).to.equal(goal)
      walkTicks(bot, 5)
      expect(pf.isMoving()).to.equal(true)
      expect(await refusal(bot, pf)).to.equal('pf_busy')
      pf.setGoal(null)
    })

    it('refuses with pf_leftover while pf brakes its own stop, and is free once the body is still', async () => {
      const { bot, pf } = setup(flat())
      pf.setGoal(new GoalBlock(12, 0, 0))
      walkTicks(bot, 12)
      expect(pf.isMoving()).to.equal(true)
      pf.stop()
      bot.tick() // the stop: settling from here
      expect(pf.goal).to.equal(null)
      expect(await refusal(bot, pf)).to.equal('pf_leftover')
      bot.tick() // still on the ground: settling ends
      const h = host()
      const going = pf.followRoute(h)
      expect(h.runs).to.equal(1)
      h.finish({ ok: true })
      await going
    })

    it('refuses with pf_leftover while pf coasts its own stop in flight', async () => {
      const { bot, pf } = setup(flat())
      ;(bot as unknown as { getControlState: (k: string) => boolean }).getControlState = (k) => bot.controlState[k]
      pf.setGoal(new GoalBlock(12, 0, 0))
      walkTicks(bot, 12)
      expect(bot.controlState.forward).to.equal(true)
      // Hold the body in the air: the stop coasts instead of releasing forward.
      bot.frozen = true
      bot.entity.onGround = false
      bot.entity.position.y = 0.6
      pf.stop()
      bot.tick() // the stop: a coast, and settling
      bot.tick() // the coast holds forward, which ends settling
      expect(pf.goal).to.equal(null)
      expect(bot.controlState.forward).to.equal(true)
      expect(await refusal(bot, pf)).to.equal('pf_leftover')
    })

    it('refuses with pf_leftover while pf holds sneak on a climbable after its own stop', async () => {
      const world = flat()
      world.fill(13, 0, -1, 13, 8, -1, STONE)
      world.fill(13, 0, 0, 13, 8, 0, LADDER_DRY)
      const { bot, pf } = setup(world)
      pf.setGoal(new GoalBlock(12, 0, 0))
      walkTicks(bot, 8)
      expect(pf.isMoving()).to.equal(true)
      // Put the body on the ladder, off the ground: the stop latches sneak to hold it there.
      bot.frozen = true
      bot.entity.position.set(13.5, 2, 0.5)
      bot.entity.onGround = false
      bot.entity.velocity.set(0, 0, 0)
      pf.stop()
      bot.tick() // the stop: sneak held, and settling
      expect(bot.controlState.sneak).to.equal(true)
      bot.entity.onGround = true
      bot.tick() // still: settling ends, the hold stays
      expect(bot.controlState.sneak).to.equal(true)
      expect(await refusal(bot, pf)).to.equal('pf_leftover')
    })

    it('admits a route once that climb hold\'s sneak is up: a hold that holds nothing is no leftover', async () => {
      const world = flat()
      world.fill(13, 0, -1, 13, 8, -1, STONE)
      world.fill(13, 0, 0, 13, 8, 0, LADDER_DRY)
      const { bot, pf } = setup(world)
      pf.setGoal(new GoalBlock(12, 0, 0))
      walkTicks(bot, 8)
      bot.frozen = true
      bot.entity.position.set(13.5, 2, 0.5)
      bot.entity.onGround = false
      bot.entity.velocity.set(0, 0, 0)
      pf.stop()
      bot.tick()
      expect(bot.controlState.sneak).to.equal(true)
      // Someone else takes the body off the ladder, onto the ground, and lets go of sneak.
      bot.entity.position.set(5.5, 0, 0.5)
      bot.entity.onGround = true
      bot.setControlState('sneak', false)
      walkTicks(bot, 3)
      const h = host()
      const spy = spyWrites(bot)
      const going = pf.followRoute(h)
      expect(h.runs).to.equal(1)
      h.finish({ ok: true })
      await going
      spy.restore()
      expect(spy.count()).to.equal(0)
    })

    it('refuses with interrupt_wanted while an interrupt waits, and interrupt_held while one is held', async () => {
      const { bot, pf } = setup(flat())
      const asked = pf.interrupt('test')
      expect(await refusal(bot, pf)).to.equal('interrupt_wanted')
      bot.tick()
      const handle = await asked
      expect(handle.active).to.equal(true)
      expect(await refusal(bot, pf)).to.equal('interrupt_held')
      handle.release()
    })

    it('refuses with fall_active while a fall episode is open', async () => {
      const world = flat()
      const { bot, pf } = setup(world, ROUTE_OPTIONS, new Vec3(0.5, 20, 0.5))
      let started = false
      bot.on('pathfinder:fall_start', () => { started = true })
      for (let i = 0; i < 10 && !started; i++) bot.tick()
      expect(started).to.equal(true)
      expect(await refusal(bot, pf)).to.equal('fall_active')
    })

    it('refuses with pf_busy from a listener of the fall guard\'s own events, whose tick goes on after them', async () => {
      const world = flat()
      const { bot, pf } = setup(world, ROUTE_OPTIONS, new Vec3(0.5, 20, 0.5))
      const h = host()
      let code = ''
      bot.once('pathfinder:fall_finish', () => {
        pf.followRoute(h).then(() => { code = 'admitted' }, (e: RouteRefusedError) => { code = e.code })
        h.finish({ ok: true })
      })
      let finished = false
      bot.on('pathfinder:fall_finish', () => { finished = true })
      for (let i = 0; i < 200 && !finished; i++) bot.tick()
      await flush()
      expect({ finished, runs: h.runs, code }).to.deep.equal({ finished: true, runs: 0, code: 'pf_busy' })
    })

    it('opens no fall episode in a route asked for from fall_finish on a fall that starts again in its cleanup', async () => {
      const world = flat()
      const { bot, pf } = setup(world, ROUTE_OPTIONS, new Vec3(0.5, 20, 0.5))
      const proto = FallGuard.prototype as unknown as Record<string, (...a: unknown[]) => unknown>
      const begin = proto.begin
      let inRoute = 0
      const h = host()
      proto.begin = function (this: unknown, ...a: unknown[]) {
        if (h.runs > 0) inRoute++
        return begin.apply(this, a)
      }
      try {
        let code = ''
        let started = false
        bot.once('pathfinder:fall_start', () => { started = true })
        bot.tick()
        for (let i = 0; i < 100 && !bot.entity.onGround; i++) bot.tick()
        expect({ started, mode: pf.fallRecovery.mode }).to.deep.equal({ started: true, mode: 'observe' })
        bot.tick()
        bot.tick()
        // Knocked off again while the guard still cleans up after the landing.
        bot.once('pathfinder:fall_finish', () => {
          pf.followRoute(h).then(() => { code = 'admitted' }, (e: RouteRefusedError) => { code = e.code })
        })
        bot.entity.position.y = 12
        bot.entity.onGround = false
        for (let i = 0; i < 4 && code === '' && h.runs === 0; i++) bot.tick()
        h.finish({ ok: true })
        await flush()
        expect({ inRoute, code }).to.deep.equal({ inRoute: 0, code: 'pf_busy' })
      } finally {
        proto.begin = begin
      }
    })

    it('refuses with fall_staged while a bucket is staged for a planned clutch drop', async () => {
      // A ledge 12 up (stand y 14) over a stone floor (stand y 2), the goal down on the floor.
      const world = new VoxelWorld({ x0: -4, y0: 0, z0: -4, x1: 8, y1: 20, z1: 4 })
      world.fill(1, 1, -4, 8, 1, 4, STONE)
      world.fill(-4, 13, -4, 0, 13, 4, STONE)
      const { bot, pf } = setup(world, ROUTE_OPTIONS, new Vec3(0.5, 14, 0.5))
      const Item = (prismarineItem as unknown as (v: string) => new (type: number, count: number) => { slot: number })(mcData.version.minecraftVersion as string)
      const slots: unknown[] = new Array(46).fill(null)
      const bucket = new Item((mcData.itemsByName as Record<string, { id: number }>).water_bucket.id, 1)
      bucket.slot = 38
      slots[38] = bucket
      let staged = false
      Object.assign(bot, {
        inventory: { slots, items: () => slots.filter(s => s !== null) },
        quickBarSlot: 0,
        currentWindow: null,
        setQuickBarSlot: (i: number) => { (bot as unknown as { quickBarSlot: number }).quickBarSlot = i; staged = true }
      })
      pf.fallRecovery.mode = 'recover'
      pf.movements.maxClutchDropDown = 30
      pf.setGoal(new GoalBlock(4, 2, 0))
      for (let i = 0; i < 200 && !staged; i++) {
        bot.tick()
        await new Promise(resolve => setTimeout(resolve, 1))
      }
      expect(staged).to.equal(true)
      expect(bot.entity.onGround).to.equal(true)
      pf.stop()
      bot.tick()
      expect(pf.goal).to.equal(null)
      expect(await refusal(bot, pf)).to.equal('fall_staged')
    })

    it('admits a route once fall recovery is off and the staged bucket was put back', async () => {
      const world = new VoxelWorld({ x0: -4, y0: 0, z0: -4, x1: 8, y1: 20, z1: 4 })
      world.fill(1, 1, -4, 8, 1, 4, STONE)
      world.fill(-4, 13, -4, 0, 13, 4, STONE)
      const { bot, pf } = setup(world, ROUTE_OPTIONS, new Vec3(0.5, 14, 0.5))
      const Item = (prismarineItem as unknown as (v: string) => new (type: number, count: number) => { slot: number })(mcData.version.minecraftVersion as string)
      const slots: unknown[] = new Array(46).fill(null)
      const bucket = new Item((mcData.itemsByName as Record<string, { id: number }>).water_bucket.id, 1)
      bucket.slot = 38
      slots[38] = bucket
      const held: number[] = []
      Object.assign(bot, {
        inventory: { slots, items: () => slots.filter(s => s !== null) },
        quickBarSlot: 0,
        currentWindow: null,
        setQuickBarSlot: (i: number) => { (bot as unknown as { quickBarSlot: number }).quickBarSlot = i; held.push(i) }
      })
      pf.fallRecovery.mode = 'recover'
      pf.movements.maxClutchDropDown = 30
      pf.setGoal(new GoalBlock(4, 2, 0))
      for (let i = 0; i < 200 && held.length === 0; i++) {
        bot.tick()
        await new Promise(resolve => setTimeout(resolve, 1))
      }
      expect(held).to.deep.equal([2])
      pf.stop()
      bot.tick()
      expect(await refusal(bot, pf)).to.equal('fall_staged')
      pf.fallRecovery.mode = 'off'
      bot.tick()
      expect({ held, slot: (bot as unknown as { quickBarSlot: number }).quickBarSlot }).to.deep.equal({ held: [2, 0], slot: 0 })
      const h = host()
      const going = pf.followRoute(h)
      expect(h.runs).to.equal(1)
      h.finish({ ok: true })
      expect(await going).to.deep.equal({ ok: true })
    })

    it('refuses with pf_busy a route asked for from inside the put-back\'s own writes', async () => {
      const world = new VoxelWorld({ x0: -4, y0: 0, z0: -4, x1: 8, y1: 20, z1: 4 })
      world.fill(1, 1, -4, 8, 1, 4, STONE)
      world.fill(-4, 13, -4, 0, 13, 4, STONE)
      const { bot, pf } = setup(world, ROUTE_OPTIONS, new Vec3(0.5, 14, 0.5))
      const Item = (prismarineItem as unknown as (v: string) => new (type: number, count: number) => { slot: number })(mcData.version.minecraftVersion as string)
      const slots: unknown[] = new Array(46).fill(null)
      const bucket = new Item((mcData.itemsByName as Record<string, { id: number }>).water_bucket.id, 1)
      bucket.slot = 38
      slots[38] = bucket
      const held: number[] = []
      const h = host()
      let code = ''
      Object.assign(bot, {
        inventory: { slots, items: () => slots.filter(s => s !== null) },
        quickBarSlot: 0,
        currentWindow: null,
        setQuickBarSlot: (i: number) => {
          (bot as unknown as { quickBarSlot: number }).quickBarSlot = i
          held.push(i)
          // A listener of the held-item change, as mineflayer emits it inside setQuickBarSlot.
          if (i === 0) pf.followRoute(h).then(() => { code = 'admitted' }, (e: RouteRefusedError) => { code = e.code })
        }
      })
      pf.fallRecovery.mode = 'recover'
      pf.movements.maxClutchDropDown = 30
      pf.setGoal(new GoalBlock(4, 2, 0))
      for (let i = 0; i < 200 && held.length === 0; i++) {
        bot.tick()
        await new Promise(resolve => setTimeout(resolve, 1))
      }
      expect(held).to.deep.equal([2])
      pf.stop()
      // Past the stop's own leftovers, which would refuse the route anyway.
      for (let i = 0; i < 3; i++) bot.tick()
      expect(await refusal(bot, pf)).to.equal('fall_staged')
      pf.fallRecovery.mode = 'off'
      bot.tick()
      if (h.runs > 0) h.finish({ ok: true })
      await flush()
      expect({ held, runs: h.runs, code }).to.deep.equal({ held: [2, 0], runs: 0, code: 'pf_busy' })
    })

    it('puts the staged bucket back only once auto-eat\'s exclusive hold is released', async () => {
      const world = new VoxelWorld({ x0: -4, y0: 0, z0: -4, x1: 8, y1: 20, z1: 4 })
      world.fill(1, 1, -4, 8, 1, 4, STONE)
      world.fill(-4, 13, -4, 0, 13, 4, STONE)
      const { bot, pf } = setup(world, ROUTE_OPTIONS, new Vec3(0.5, 14, 0.5))
      const Item = (prismarineItem as unknown as (v: string) => new (type: number, count: number) => { slot: number })(mcData.version.minecraftVersion as string)
      const slots: unknown[] = new Array(46).fill(null)
      const bucket = new Item((mcData.itemsByName as Record<string, { id: number }>).water_bucket.id, 1)
      bucket.slot = 38
      slots[38] = bucket
      const held: number[] = []
      Object.assign(bot, {
        inventory: { slots, items: () => slots.filter(s => s !== null) },
        quickBarSlot: 0,
        currentWindow: null,
        setQuickBarSlot: (i: number) => { (bot as unknown as { quickBarSlot: number }).quickBarSlot = i; held.push(i) }
      })
      pf.fallRecovery.mode = 'recover'
      pf.movements.maxClutchDropDown = 30
      pf.setGoal(new GoalBlock(4, 2, 0))
      for (let i = 0; i < 200 && held.length === 0; i++) {
        bot.tick()
        await new Promise(resolve => setTimeout(resolve, 1))
      }
      expect(held).to.deep.equal([2])
      pf.stop()
      bot.tick()
      // No adapter loaded: auto-eat's reason is 'autoeat'.
      const asked = pf.interrupt('autoeat', { exclusive: true })
      bot.tick()
      const handle = await asked
      pf.fallRecovery.mode = 'off'
      for (let i = 0; i < 5; i++) bot.tick()
      expect({ active: handle.active, held }).to.deep.equal({ active: true, held: [2] })
      handle.release()
      bot.tick()
      bot.tick()
      expect(held).to.deep.equal([2, 0])
    })
  })

  describe('a route tick', () => {
    /** The owner's own move after a travel: the shift key stays as the travel left it. */
    const ADJUST = times(4, { keys: { back: true } })

    /** The scripted travel in 4-tick catch-ups, up to followRoute's continuation. */
    async function travel (rb: RouteBot, during: (pump: number) => void = () => {}): Promise<ScriptHost> {
      const h = scriptHost(rb.port, TRAVEL)
      const going = rb.pf.followRoute(h)
      for (let pump = 0; pump < 3; pump++) {
        rb.tick(4)
        during(pump)
        await flush()
      }
      expect(await going).to.deep.equal({ ok: true })
      return h
    }

    it('takes every tick while the route is open, and counts only the ticks with a step', async () => {
      const rb = makeRouteBot(flat(), START)
      const work = spyWork(rb)
      const full = scriptHost(rb.port, times(12, WALK))
      let going = rb.pf.followRoute(full)
      try {
        for (let pump = 0; pump < 3; pump++) {
          rb.tick(4)
          await flush()
        }
      } finally {
        work.restore()
      }
      expect(await going).to.deep.equal({ ok: true })
      expect(full.reads()).to.equal(12)
      expect(work.count()['tick opened']).to.equal(0)
      expect(routeStats(rb.pf)).to.deep.equal({ entered: 12, ticks: 12 })
      // Idle ticks are no route ticks.
      rb.tick(4)
      expect(full.reads()).to.equal(12)
      expect(routeStats(rb.pf)).to.deep.equal({ entered: 12, ticks: 12 })

      // Five ticks of program in two catch-ups: the branch takes the three tail ticks too, and does not count them.
      const short = scriptHost(rb.port, times(5, WALK))
      going = rb.pf.followRoute(short)
      rb.tick(4)
      await flush()
      rb.tick(4)
      expect(await going).to.deep.equal({ ok: true })
      expect(short.reads()).to.equal(8)
      expect(routeStats(rb.pf)).to.deep.equal({ entered: 20, ticks: 5 })
      expect(rb.strays).to.deep.equal([])
    })

    it('grants no interrupt while the route is open: not the gate, not force, not the deadline timer', async () => {
      const rb = makeRouteBot(flat(), START)
      const clock = fakeTime()
      try {
        const h = scriptHost(rb.port, TRAVEL)
        const going = rb.pf.followRoute(h)
        rb.tick(4)
        const granted: string[] = []
        const asked = rb.pf.interrupt('asked mid-route')
        const forced = rb.pf.interrupt('forced mid-route', { force: true })
        void asked.then(() => { granted.push('asked') })
        void forced.then(() => { granted.push('forced') })
        await flush()
        rb.tick(4)
        await flush()
        expect(granted, 'by the gate').to.deep.equal([])
        clock.advance(6000)
        await flush()
        expect(granted, 'by the deadline timer').to.deep.equal([])
        rb.tick(4) // past its deadline now
        expect(rb.pf.motion.paused).to.equal(false)
        expect(await going).to.deep.equal({ ok: true })
        await flush()
        expect(granted, 'before a tick after the route').to.deep.equal([])
        rb.tick()
        expect(rb.pf.motion.paused).to.equal(true)
        await flush()
        expect(granted).to.deep.equal(['asked'])
        ;(await asked).release()
        ;(await forced).release()
        expect(rb.strays).to.deep.equal([])
      } finally {
        clock.restore()
      }
    })

    it('gives a deadline that passed in the route its timer again at the route\'s end: no tick needed after it', async () => {
      const rb = makeRouteBot(flat(), START)
      const clock = fakeTime()
      try {
        const going = rb.pf.followRoute(scriptHost(rb.port, times(8, WALK)))
        rb.tick(2)
        let granted = false
        void rb.pf.interrupt('other', { timeout: 5000 }).then((h) => { granted = true; h.release() })
        await flush()
        clock.advance(6000)
        await flush()
        expect(granted, 'in the route').to.equal(false)
        rb.tick(6)
        expect(await going).to.deep.equal({ ok: true })
        await flush()
        expect(granted, 'at the route\'s end').to.equal(false)
        // No tick comes (dead, or the connection stalls): the timer still grants it.
        clock.advance(1)
        await flush()
        expect({ granted, strays: rb.strays }).to.deep.equal({ granted: true, strays: [] })
      } finally {
        clock.restore()
      }
    })

    it('hands over after a route without a write: the owner\'s next move runs as with no waiter', async () => {
      const run = async (waiter: boolean): Promise<RouteBot> => {
        const rb = makeRouteBot(flat(), START)
        let asked: Promise<InterruptHandle> | null = null
        await travel(rb, (pump) => { if (waiter && pump === 0) asked = rb.pf.interrupt('another plugin') })
        // What a stop would undo: the shift key, the drift, and a body more than 0.2 off its cell's centre.
        if (!waiter) {
          const { position: p, velocity: v } = rb.bot.entity
          expect(rb.bot.controlState.sneak).to.equal(true)
          expect(Math.abs(v.x)).to.be.greaterThan(0.01)
          expect(Math.abs(p.x - Math.floor(p.x) - 0.5)).to.be.greaterThan(0.25)
        }

        rb.tick() // the first tick after the route
        expect(rb.pf.motion.paused).to.equal(waiter)
        const handle = asked === null ? null : await (asked as Promise<InterruptHandle>)
        const adjusted = drive(rb.port, ADJUST)
        rb.tick(4)
        expect(await adjusted).to.deep.equal({ ok: true })
        handle?.release()
        rb.tick(5)
        return rb
      }
      const alone = await run(false)
      const waited = await run(true)
      expect(waited.trace).to.have.length(22)
      expect({ strays: waited.strays, trace: waited.trace }).to.deep.equal({ strays: [], trace: alone.trace })
      expect(alone.strays).to.deep.equal([])
    })

    it('admits the next route as soon as such a waiter lets go: the hand-over left nothing to brake', async () => {
      const rb = makeRouteBot(flat(), START)
      const asked = rb.pf.interrupt('another plugin')
      rb.tick()
      ;(await asked).release()
      await travel(rb)
      expect(rb.strays).to.deep.equal([])
    })

    it('hands over to a shared holder in water without pressing jump, but still floats a body pf stopped itself', async () => {
      const pool = (): VoxelWorld => {
        const world = flat()
        world.fill(-8, 0, -8, 24, 2, 24, WATER)
        return world
      }
      const rb = makeRouteBot(pool(), START)
      await travel(rb, (pump) => { if (pump === 0) void rb.pf.interrupt('watcher', { exclusive: false }) })
      rb.tick(3)
      expect(rb.pf.motion.paused).to.equal(true)
      expect((rb.bot.entity as { isInWater?: boolean }).isInWater).to.equal(true)
      expect(rb.strays).to.deep.equal([])

      const own = makeRouteBot(pool(), START)
      own.pf.setGoal(new GoalBlock(12, 0, 0))
      own.tick(4)
      void own.pf.interrupt('watcher', { exclusive: false })
      own.tick()
      expect(own.pf.motion.paused).to.equal(true)
      own.tick()
      expect(own.bot.controlState.jump).to.equal(true)
    })

    it('writes nothing on a death mid-route, and the route goes on', async () => {
      const alone = makeRouteBot(flat(), START)
      await travel(alone)
      const rb = makeRouteBot(flat(), START)
      const h = await travel(rb, (pump) => { if (pump === 1) rb.bot.emit('death') })
      expect({ strays: rb.strays, trace: rb.trace }).to.deep.equal({ strays: [], trace: alone.trace })
      expect(h.signal()!.aborted).to.equal(false)
      expect(h.reads()).to.equal(12)
    })

    it('writes nothing on a death between routes either: the owner\'s own move keeps its keys', async () => {
      const rb = makeRouteBot(flat(), START)
      await travelled(rb)
      rb.tick(3)
      // The owner's own move after a travel (the builder's adjust at an edge): forward and sneak held.
      const adjusting = drive(rb.port, times(6, CREEP))
      rb.tick(2)
      rb.bot.emit('death')
      const keys = { ...rb.bot.controlState }
      rb.tick(4)
      await adjusting
      expect({ strays: rb.strays, forward: keys.forward, sneak: keys.sneak }).to.deep.equal({ strays: [], forward: true, sneak: true })
    })

    it('pin: a death still lets go of pf\'s own keys on a route-hosting instance: its walk, its coast', async () => {
      const walking = makeRouteBot(flat(), START)
      walking.pf.setGoal(new GoalBlock(12, 0, 0))
      walking.tick(8)
      expect(walking.bot.controlState.forward).to.equal(true)
      walking.bot.emit('death')
      expect(walking.bot.controlState.forward).to.equal(false)
      // A coast of pf's own stop in flight, with no goal left.
      const { bot, pf } = setup(flat())
      ;(bot as unknown as { getControlState: (k: string) => boolean }).getControlState = (k) => bot.controlState[k]
      pf.setGoal(new GoalBlock(12, 0, 0))
      walkTicks(bot, 12)
      bot.frozen = true
      bot.entity.onGround = false
      bot.entity.position.y = 0.6
      pf.stop()
      bot.tick()
      bot.tick()
      expect({ goal: pf.goal, forward: bot.controlState.forward }).to.deep.equal({ goal: null, forward: true })
      bot.emit('death')
      expect(bot.controlState.forward).to.equal(false)
    })

    it('refuses pf_leftover over a one-tick key of pf\'s own brake, which the next idle tick would release', async () => {
      // A goal with no path yet, on a body whose drift only a back key keeps on its support.
      const world = flat()
      const bot = makeBot(world)
      const physics = Object.assign(makeFakePhysics(world, bot), { holdsOn: (k: { back?: boolean } | null) => k?.back === true })
      bot.loadPlugin(createPathfinder({ ...ROUTE_OPTIONS, physicsFactory: () => physics }) as unknown as (b: unknown) => void)
      const pf = (bot as unknown as { pathfinder: Pathfinder }).pathfinder
      pf.setMovements(applyProfile(new Movements(bot as never) as never) as unknown as Movements)
      bot.frozen = true
      bot.entity.velocity.x = 0.1
      pf.setGoal(new GoalBlock(0, 12, 0)) // no way up
      for (let i = 0; i < 20 && !bot.controlState.back; i++) bot.tick()
      expect(bot.controlState.back).to.equal(true)
      pf.setGoal(null)
      expect(bot.controlState.back).to.equal(false)
      expect(await refusal(bot, pf)).to.equal('pf_leftover')
      bot.tick()
      const h = host()
      const going = pf.followRoute(h)
      h.finish({ ok: true })
      await going
      const spy = spyWrites(bot)
      bot.tick()
      expect(spy.count()).to.equal(0)
    })

    /** A stop without snap on a drifting body whose support only a sneaking back key holds; `between` runs after it. */
    function sneakBrake (options: PathfinderOptions, between: (bot: DriveableBot) => void = () => {}): { bot: DriveableBot, pf: Pathfinder, pressed: boolean } {
      const world = flat()
      const bot = makeBot(world)
      const physics = Object.assign(makeFakePhysics(world, bot), { holdsOn: (k: { back?: boolean, sneak?: boolean } | null) => k?.back === true && k?.sneak === true })
      bot.loadPlugin(createPathfinder({ ...options, physicsFactory: () => physics }) as unknown as (b: unknown) => void)
      const pf = (bot as unknown as { pathfinder: Pathfinder }).pathfinder
      pf.setMovements(applyProfile(new Movements(bot as never) as never) as unknown as Movements)
      pf.movements.allowStopSnap = false
      bot.frozen = true
      bot.entity.velocity.x = 0.1
      pf.setGoal(new GoalBlock(12, 0, 0))
      bot.tick()
      bot.tick()
      pf.stop()
      // The stop lands on the next tick; that tick clears every key and brakes nothing yet.
      bot.tick()
      if (bot.controlState.sneak) throw new Error('the brake pressed sneak on the stop tick')
      between(bot)
      for (let i = 0; i < 20 && !bot.controlState.sneak; i++) bot.tick()
      const pressed = bot.controlState.sneak
      bot.tick()
      bot.entity.velocity.x = 0
      bot.tick()
      return { bot, pf, pressed }
    }

    it('a brake lets go of the sneak it pressed once the body is still, so a route does not start crouching', async () => {
      const { bot, pf, pressed } = sneakBrake(ROUTE_OPTIONS)
      const after = bot.controlState.sneak
      let sneakAtRun: boolean | null = null
      const code = await pf.followRoute({ run: async () => { sneakAtRun = bot.controlState.sneak; return { ok: true } }, step: () => null })
        .then(() => 'admitted', (e: RouteRefusedError) => e.code)
      expect({ pressed, after, code, sneakAtRun }).to.deep.equal({ pressed: true, after: false, code: 'admitted', sneakAtRun: false })
    })

    it('a brake keeps a sneak the caller pressed, or pressed again after letting go of the brake\'s', async () => {
      const { bot } = sneakBrake(ROUTE_OPTIONS, (b) => { b.setControlState('sneak', true) })
      expect(bot.controlState.sneak).to.equal(true)
      // The brake's own sneak, let go of by the caller as the body comes to rest, then pressed again: the caller's.
      const again = sneakBrake(ROUTE_OPTIONS)
      again.bot.entity.velocity.x = 0.1
      again.pf.setGoal(new GoalBlock(12, 0, 0))
      again.bot.tick()
      again.pf.stop()
      for (let i = 0; i < 20 && !again.bot.controlState.sneak; i++) again.bot.tick()
      again.bot.setControlState('sneak', false)
      again.bot.entity.velocity.x = 0
      again.bot.tick()
      again.bot.setControlState('sneak', true)
      again.bot.tick()
      const how = await again.pf.followRoute({ run: async () => ({ ok: true }), step: () => null }).then(() => 'admitted', (e: RouteRefusedError) => e.code)
      expect({ sneak: again.bot.controlState.sneak, how }).to.deep.equal({ sneak: true, how: 'admitted' })
    })

    it('a release and re-press of the brake\'s sneak between two ticks makes it the caller\'s: it stays down', () => {
      const r = sneakBrake(ROUTE_OPTIONS)
      r.bot.entity.velocity.x = 0.1
      r.pf.setGoal(new GoalBlock(12, 0, 0))
      r.bot.tick()
      r.pf.stop()
      for (let i = 0; i < 20 && !r.bot.controlState.sneak; i++) r.bot.tick()
      r.bot.setControlState('sneak', false)
      r.bot.setControlState('sneak', true)
      r.bot.entity.velocity.x = 0
      r.bot.tick()
      expect(r.bot.controlState.sneak).to.equal(true)
    })

    /** A brake holding sneak; `press` runs while it is down, then the brake ends by rest or a movement key. */
    function pressDuringBrake (options: PathfinderOptions, press: (bot: DriveableBot) => void, byKey: boolean): { held: boolean, after: boolean } {
      const r = sneakBrake(options)
      r.bot.entity.velocity.x = 0.1
      r.pf.setGoal(new GoalBlock(12, 0, 0))
      r.bot.tick()
      r.pf.stop()
      for (let i = 0; i < 20 && !r.bot.controlState.sneak; i++) r.bot.tick()
      const held = r.bot.controlState.sneak
      press(r.bot)
      if (byKey) r.bot.setControlState('back', true)
      else r.bot.entity.velocity.x = 0
      r.bot.tick()
      r.bot.tick()
      return { held, after: r.bot.controlState.sneak }
    }

    it('a sneak the caller presses while the brake already holds it down stays down when the brake ends', () => {
      const press = (b: DriveableBot): void => { b.setControlState('sneak', true) }
      const own = (): void => {}
      const D = { useWorkerThreads: false }
      expect({
        restDefault: pressDuringBrake(D, press, false),
        keyDefault: pressDuringBrake(D, press, true),
        restHosting: pressDuringBrake(ROUTE_OPTIONS, press, false),
        ownDefault: pressDuringBrake(D, own, false)
      }).to.deep.equal({
        restDefault: { held: true, after: true },
        keyDefault: { held: true, after: true },
        restHosting: { held: true, after: true },
        ownDefault: { held: true, after: false }
      })
    })

    it('dispose() puts back the setControlState it wrapped', () => {
      const world = flat()
      const bot = makeBot(world)
      const set = bot.setControlState
      bot.loadPlugin(createPathfinder({ useWorkerThreads: false }) as unknown as (b: unknown) => void)
      const pf = (bot as unknown as { pathfinder: Pathfinder }).pathfinder
      const wrapped = bot.setControlState !== set
      pf.dispose()
      expect({ wrapped, restored: bot.setControlState === set }).to.deep.equal({ wrapped: true, restored: true })
    })

    it('dispose() during a brake lets go of its back key and keeps its sneak down while the body still drifts', () => {
      const keys = (b: DriveableBot): { back: boolean, sneak: boolean } => ({ back: b.controlState.back, sneak: b.controlState.sneak })
      const r = sneakBrake({ useWorkerThreads: false })
      r.bot.entity.velocity.x = 0.1
      r.pf.setGoal(new GoalBlock(12, 0, 0))
      r.bot.tick()
      r.pf.stop()
      for (let i = 0; i < 20 && !r.bot.controlState.sneak; i++) r.bot.tick()
      const braking = keys(r.bot)
      r.pf.dispose()
      expect({ braking, after: keys(r.bot) }).to.deep.equal({ braking: { back: true, sneak: true }, after: { back: false, sneak: true } })
    })

    it('dispose() from an earlier listener of the same tick: the brake presses nothing after it', () => {
      const r = sneakBrake({ useWorkerThreads: false })
      r.bot.entity.velocity.x = 0.1
      r.pf.setGoal(new GoalBlock(12, 0, 0))
      r.bot.tick()
      r.pf.stop()
      for (let i = 0; i < 20 && !r.bot.controlState.sneak; i++) r.bot.tick()
      const braking = { back: r.bot.controlState.back, sneak: r.bot.controlState.sneak }
      ;(r.bot as unknown as { prependListener: (e: string, f: () => void) => void }).prependListener('physicsTick', () => { r.pf.dispose() })
      r.bot.tick()
      expect({ braking, after: { back: r.bot.controlState.back, sneak: r.bot.controlState.sneak } })
        .to.deep.equal({ braking: { back: true, sneak: true }, after: { back: false, sneak: true } })
    })

    it('a wrapper put back over a disposed instance\'s is taken off by the next instance, so dispose() restores the original', () => {
      const world = flat()
      const bot = makeBot(world)
      const set = bot.setControlState
      bot.loadPlugin(createPathfinder({ useWorkerThreads: false }) as unknown as (b: unknown) => void)
      const first = (bot as unknown as { pathfinder: Pathfinder }).pathfinder
      // A screen's wrapper over it, as bulba-base's: on close it puts back what it found if still on top.
      const found = bot.setControlState
      const screen = function (this: unknown, c: string, s: boolean): void { found.call(this, c as never, s) }
      bot.setControlState = screen as typeof found
      first.dispose()
      if (bot.setControlState === screen) bot.setControlState = found
      bot.loadPlugin(createPathfinder({ useWorkerThreads: false }) as unknown as (b: unknown) => void)
      ;(bot as unknown as { pathfinder: Pathfinder }).pathfinder.dispose()
      expect(bot.setControlState === set).to.equal(true)
    })

    it('a default instance\'s brake lets go of the sneak it pressed once the body is still (0.2.0 kept it down)', () => {
      const { bot, pressed } = sneakBrake({ useWorkerThreads: false })
      expect({ pressed, after: bot.controlState.sneak }).to.deep.equal({ pressed: true, after: false })
    })

    it('a default instance\'s brake keeps a sneak the caller pressed, and lets go of its own', () => {
      const caller = sneakBrake({ useWorkerThreads: false }, (b) => { b.setControlState('sneak', true) })
      const own = sneakBrake({ useWorkerThreads: false })
      expect({ caller: caller.bot.controlState.sneak, own: own.pressed && !own.bot.controlState.sneak }).to.deep.equal({ caller: true, own: true })
    })

    // Pins: green before the branch too.

    it('pin: pf writes nothing and does no work on a route\'s ticks or the 5 idle ticks after it', async () => {
      const rb = makeRouteBot(flat(), START)
      const work = spyWork(rb)
      try {
        await travel(rb)
        rb.tick(5)
      } finally {
        work.restore()
      }
      expect(rb.strays).to.deep.equal([])
      expect(rb.calls).to.deep.equal({ real: 17, copies: 0 })
      for (const [name, n] of Object.entries(work.count())) if (name !== 'tick opened') expect(n, name).to.equal(0)
    })

    it('pin: the harness sees pf\'s own writes and work', () => {
      const rb = makeRouteBot(flat(), START)
      const work = spyWork(rb)
      try {
        rb.pf.setGoal(new GoalBlock(8, 0, 0))
        rb.tick(8)
      } finally {
        work.restore()
      }
      expect(rb.strays.some(s => s.includes('setControlState(forward, true)'))).to.equal(true)
      expect(rb.trace[7].pos[0]).to.be.greaterThan(START.x)
      const n = work.count()
      expect(n['solver slice']).to.be.greaterThan(0)
      expect(n['snapshot column']).to.be.greaterThan(0)
      expect(n['reset or replan']).to.be.greaterThan(0)
    })

    it('pin: a grant still stops pf\'s own walk, and its brake, on a route-hosting instance', async () => {
      const rb = makeRouteBot(flat(), START)
      rb.pf.setGoal(new GoalBlock(12, 0, 0))
      rb.tick(8)
      expect(rb.bot.controlState.forward).to.equal(true)
      let asked = rb.pf.interrupt('mid-walk')
      rb.tick()
      expect(rb.bot.controlState.forward).to.equal(false)
      expect(rb.strays.filter(s => s.includes('clearControlStates()'))).to.have.length(2) // setGoal's, and the hand-over's
      ;(await asked).release()
      rb.tick(8)
      rb.pf.stop()
      asked = rb.pf.interrupt('right after the stop')
      rb.tick() // the stop; the grant waits a tick, over a body still settling
      const before = rb.strays.length
      rb.tick()
      expect((await asked).active).to.equal(true)
      expect(rb.strays.slice(before).some(s => s.includes('clearControlStates()'))).to.equal(true)
      ;(await asked).release()
    })

    it('pin: without routeHosting an idle grant still stops the body', async () => {
      const rb = makeRouteBot(flat(), START, { useWorkerThreads: false })
      const moving = drive(rb.port, TRAVEL)
      rb.tick(12)
      await moving
      const asked = rb.pf.interrupt('another plugin')
      rb.tick()
      expect((await asked).active).to.equal(true)
      expect(rb.strays.some(s => s.includes('clearControlStates() with sneak held'))).to.equal(true)
      expect(rb.bot.entity.velocity.x).to.equal(0)
      expect(rb.bot.controlState.sneak).to.equal(false)
      ;(await asked).release()
      expect(routeStats(rb.pf)?.entered ?? 0).to.equal(0)
    })
  })

  describe('the end of a route', () => {
    // Its warning tests give pf a logger, which replaces the shared worker host's warn.
    keepSharedWarn()
    const ABORTED = { ok: false, reason: 'aborted' }
    /** A travel that does not end by itself within a test. */
    const LONG = times(60, WALK)

    function expectAborted (h: ScriptHost, reason: string): void {
      expect(h.signal()!.aborted, 'the host\'s signal').to.equal(true)
      const why = h.signal()!.reason as RouteAbortedError
      expect({ name: why.name, reason: why.reason }).to.deep.equal({ name: 'RouteAborted', reason })
    }

    it('stop() inside a catch-up ends the route at the next tick, keys up, and writes nothing', async () => {
      const rb = makeRouteBot(flat(), START)
      const h = scriptHost(rb.port, LONG)
      const going = rb.pf.followRoute(h)
      rb.tick(4)
      rb.bot.on('physicsTick', () => {
        if (rb.trace.length !== 5) return // only in tick 6; twice, as a second stop changes nothing
        rb.pf.stop()
        rb.pf.stop()
      })
      rb.tick(4)
      expectAborted(h, 'aborted')
      expect(rb.trace.map(t => t.ran)).to.deep.equal([...new Array(6).fill('forward'), '', ''])
      expect(await going).to.deep.equal(ABORTED)
      expect(routeStats(rb.pf)).to.deep.equal({ entered: 8, ticks: 6 })
      expect(rb.strays).to.deep.equal([])
    })

    it('stop() between ticks ends the route too, and leaves no stop behind for the next goal', async () => {
      const rb = makeRouteBot(flat(), START)
      const h = scriptHost(rb.port, LONG)
      const going = rb.pf.followRoute(h)
      rb.tick(4)
      rb.pf.stop()
      expectAborted(h, 'aborted')
      rb.tick()
      expect(rb.trace[4].ran).to.equal('')
      expect(await going).to.deep.equal(ABORTED)
      rb.tick(4)
      expect(rb.strays).to.deep.equal([])
      const goal = new GoalBlock(8, 0, 0)
      rb.pf.setGoal(goal)
      rb.tick(4)
      expect(rb.pf.goal).to.equal(goal)
      rb.pf.setGoal(null)
    })

    it('dispose() ends the route, with no route tick after it, and writes nothing', async () => {
      const rb = makeRouteBot(flat(), START)
      const h = scriptHost(rb.port, LONG)
      const going = rb.pf.followRoute(h)
      rb.tick(4)
      // Ahead of pf's own listeners, which this emit still calls after the dispose.
      rb.bot.prependListener('physicsTick', () => { if (rb.trace.length === 5) rb.pf.dispose() })
      rb.tick(4)
      expectAborted(h, 'disposed')
      expect(rb.trace.slice(4).map(t => t.ran)).to.deep.equal(['forward', 'forward', '', ''])
      expect(h.reads(), 'step() reads').to.equal(5)
      expect(routeStats(rb.pf)).to.deep.equal({ entered: 5, ticks: 5 })
      expect(await going).to.deep.equal(ABORTED)
      rb.tick(4)
      expect(h.reads()).to.equal(5)
      expect(rb.strays).to.deep.equal([])
    })

    it('a helper of the disposed pf still writes nothing while the route\'s program ends', async () => {
      const rb = makeRouteBot(flat(), START)
      const going = rb.pf.followRoute(scriptHost(rb.port, LONG))
      rb.tick(4)
      rb.pf.dispose()
      const codes: string[] = []
      for (const call of [() => rb.pf.settle(), () => rb.pf.jumpOnce()]) {
        void call().then(() => { codes.push('ran') }, (e: RouteRefusedError) => { codes.push(e.code) })
      }
      rb.tick()
      await flush()
      expect({ strays: rb.strays, codes }).to.deep.equal({ strays: [], codes: ['route_active', 'route_active'] })
      expect(await going).to.deep.equal(ABORTED)
    })

    it('a disconnect ends the route without waiting for a tick, and writes nothing', async () => {
      const rb = makeRouteBot(flat(), START)
      const h = scriptHost(rb.port, LONG)
      let end: unknown = null
      void rb.pf.followRoute(h).then(r => { end = r })
      rb.tick(4)
      rb.bot.emit('end', 'socketClosed')
      expectAborted(h, 'disconnected')
      await flush()
      expect(end).to.deep.equal(ABORTED)
      expect(rb.trace).to.have.length(4)
      expect(rb.strays).to.deep.equal([])
    })

    it('a disconnect inside a catch-up: the rest of it runs keys up and is not the route\'s', async () => {
      const rb = makeRouteBot(flat(), START)
      const h = scriptHost(rb.port, LONG)
      const going = rb.pf.followRoute(h)
      rb.bot.prependListener('physicsTick', () => { if (rb.trace.length === 1) rb.bot.emit('end', 'socketClosed') })
      rb.tick(4)
      expectAborted(h, 'disconnected')
      expect(rb.trace.map(t => t.ran)).to.deep.equal(['forward', 'forward', '', ''])
      expect(h.reads()).to.equal(1)
      expect(await going).to.deep.equal(ABORTED)
      expect(rb.strays).to.deep.equal([])
    })

    it('a step() that throws aborts the route with its error, and does not break the tick', async () => {
      const warnings: string[] = []
      const rb = makeRouteBot(flat(), START, { ...ROUTE_OPTIONS, logger: { warn: m => { warnings.push(m) } } })
      const boom = new Error('boom')
      const h = scriptHost(rb.port, LONG)
      const step = h.step
      h.step = () => {
        if (rb.trace.length > 0) throw boom
        return step()
      }
      const going = rb.pf.followRoute(h)
      rb.tick(4)
      expect(h.signal()!.reason).to.equal(boom)
      expect(warnings).to.have.length(1)
      expect(rb.trace.map(t => t.ran)).to.deep.equal(['forward', 'forward', '', ''])
      expect(await going).to.deep.equal(ABORTED)
      expect(routeStats(rb.pf)).to.deep.equal({ entered: 4, ticks: 1 })
      expect(rb.strays).to.deep.equal([])
    })

    it('still aborts the route when the warning about a step() throw fails too', async () => {
      // A logger that throws, and a thrown value that String() cannot print.
      const odd = Object.create(null) as object
      for (const [logger, thrown] of [[{ warn: () => { throw new Error('logger down') } }, new Error('boom')], [{ warn: () => {} }, odd]] as const) {
        const rb = makeRouteBot(flat(), START, { ...ROUTE_OPTIONS, logger })
        const h = scriptHost(rb.port, LONG)
        const step = h.step
        h.step = () => {
          if (rb.trace.length > 0) throw thrown
          return step()
        }
        const going = rb.pf.followRoute(h)
        let escaped: unknown = null
        try { rb.tick(4) } catch (e) { escaped = e }
        expect({ escaped, aborted: h.signal()!.aborted, reason: h.signal()!.reason === thrown }).to.deep.equal({ escaped: null, aborted: true, reason: true })
        expect(await going).to.deep.equal(ABORTED)
        expect(rb.strays).to.deep.equal([])
      }
    })

    it('makes the first goal after a route read the world again, and only that one', async () => {
      const rb = makeRouteBot(flat(), new Vec3(0.5, 0, 0.5))
      const work = spyWork(rb)
      /** World columns read by a walk to x. */
      const walk = async (x: number): Promise<number> => {
        const before = work.count()['snapshot column']
        await walkTo(rb, x)
        return work.count()['snapshot column'] - before
      }
      try {
        expect(await walk(4)).to.be.greaterThan(0)
        expect(await walk(0)).to.equal(0)
        const going = rb.pf.followRoute(scriptHost(rb.port, times(4, WALK)))
        rb.tick(4)
        await going
        rb.tick(10)
        expect(await walk(4), 'after the route').to.be.greaterThan(0)
        expect(await walk(0)).to.equal(0)
      } finally {
        work.restore()
      }
    })

    it('pin: a death and a respawn do not end the route', async () => {
      const alone = makeRouteBot(flat(), START)
      await travelled(alone)
      const rb = makeRouteBot(flat(), START)
      const h = scriptHost(rb.port, TRAVEL)
      const going = rb.pf.followRoute(h)
      rb.tick(4)
      rb.bot.emit('death')
      await flush()
      rb.tick()
      for (const event of ['respawn', 'spawn', 'forcedMove']) rb.bot.emit(event)
      await flush()
      expect(h.signal()!.aborted).to.equal(false)
      expect(await refusal(rb.bot, rb.pf)).to.equal('route_active')
      rb.tick(5)
      expect(await going).to.deep.equal({ ok: true })
      expect({ strays: rb.strays, trace: rb.trace }).to.deep.equal({ strays: [], trace: alone.trace })
    })
  })

  describe('pf\'s own users and an open route', () => {
    const FAR = new GoalBlock(8, 0, 0)
    const CALLS: Record<string, (pf: Pathfinder, bot: DriveableBot) => unknown> = {
      'setGoal(goal)': pf => { pf.setGoal(FAR) },
      'setGoal(null)': pf => { pf.setGoal(null) },
      'replan()': pf => { pf.replan() },
      'replan({ hold: true })': pf => { pf.replan({ hold: true }) },
      setMovements: (pf, bot) => { pf.setMovements(applyProfile(new Movements(bot as never) as never) as unknown as Movements) },
      getPathTo: pf => { pf.getPathTo(pf.movements, FAR) },
      getPathFromTo: (pf, bot) => { pf.getPathFromTo(pf.movements, bot.entity.position, FAR).next() },
      goto: pf => pf.goto(FAR),
      computePath: pf => pf.computePath(FAR),
      reachable: pf => pf.reachable([FAR]),
      settle: pf => pf.settle(),
      unstick: pf => pf.unstick(),
      centreInCell: pf => pf.centreInCell(new Vec3(3, 0, 0)),
      jumpOnce: pf => pf.jumpOnce()
    }
    const PROMISED = ['goto', 'computePath', 'reachable', 'settle', 'unstick', 'centreInCell', 'jumpOnce']
    const GOTO_EVENTS = ['path_stop', 'goal_reached', 'goal_updated', 'path_update']

    for (const [name, call] of Object.entries(CALLS)) {
      it(`${name} is refused with route_active, and writes, plans and emits nothing`, async () => {
        const alone = makeRouteBot(flat(), START)
        await travelled(alone)

        const rb = makeRouteBot(flat(), START)
        const movements = rb.pf.movements
        const going = rb.pf.followRoute(scriptHost(rb.port, TRAVEL))
        rb.tick(4)
        const seen = events(rb.bot)
        const listeners = (): number[] => GOTO_EVENTS.map(e => rb.bot.listenerCount(e))
        const before = listeners()
        const work = spyWork(rb)
        let error = null as RouteRefusedError | null
        let promised = false
        try {
          try {
            const out = call(rb.pf, rb.bot)
            promised = out instanceof Promise
            if (out instanceof Promise) out.catch((e: unknown) => { error = e as RouteRefusedError })
          } catch (e) {
            error = e as RouteRefusedError
          }
          await flush()
          rb.tick(6)
          await flush()
        } finally {
          work.restore()
        }
        // Judged first: what an accepted call would have done in the route.
        const did = Object.entries(work.count()).filter(([what, n]) => what !== 'tick opened' && n > 0).map(([what]) => what)
        expect({ strays: rb.strays, seen, did, refused: error !== null }).to.deep.equal({ strays: [], seen: [], did: [], refused: true })
        expect({ name: error!.name, code: error!.code }).to.deep.equal({ name: 'RouteRefused', code: 'route_active' })
        expect(promised, 'as a rejected promise').to.equal(PROMISED.includes(name))
        expect(await going).to.deep.equal({ ok: true })
        expect(rb.trace).to.deep.equal(alone.trace)
        expect(rb.pf.goal).to.equal(null)
        expect(rb.pf.movements).to.equal(movements)
        expect(listeners()).to.deep.equal(before)
      })
    }

    it('ends a search already under way with route_active: no slice of it runs in the route', async () => {
      const rb = makeRouteBot(flat(), START)
      const away = new GoalBlock(20, 12, 20) // no way up: the search has to see the whole floor
      rb.pf.tickTimeout = -1 // every slice ends at its first clock check
      let error = null as RouteRefusedError | null
      const over = new AbortController()
      const query = rb.pf.computePath(away, { signal: over.signal }).catch((e: unknown) => { error = e as RouteRefusedError })
      const search = rb.pf.getPathFromTo(rb.pf.movements, rb.bot.entity.position, away)
      const first = search.next().value as { result: { status: string }, astarContext: { compute: () => unknown } }
      expect(first.result.status).to.equal('partial')

      const going = rb.pf.followRoute(scriptHost(rb.port, TRAVEL))
      const work = spyWork(rb)
      const codes: string[] = []
      try {
        rb.tick(4)
        for (const more of [() => first.astarContext.compute(), () => search.next()]) {
          try { more() } catch (e) { codes.push((e as RouteRefusedError).code) }
        }
        for (let i = 0; i < 10; i++) await flush()
      } finally {
        work.restore()
        over.abort()
      }
      expect(work.count()['solver slice']).to.equal(0)
      expect(codes).to.deep.equal(['route_active', 'route_active'])
      await query
      expect(error?.code).to.equal('route_active')
      rb.tick(6)
      expect(await going).to.deep.equal({ ok: true })
      expect((await rb.pf.computePath(away)).status).to.equal('noPath')
      expect(rb.strays).to.deep.equal([])
    })

    it('ends a search under way when a whole route came and went between two of its slices', async () => {
      const rb = makeRouteBot(flat(), START)
      const away = new GoalBlock(20, 12, 20)
      rb.pf.tickTimeout = -1
      let error = null as RouteRefusedError | null
      const query = rb.pf.computePath(away).catch((e: unknown) => { error = e as RouteRefusedError })
      const search = rb.pf.getPathFromTo(rb.pf.movements, rb.bot.entity.position, away)
      const first = search.next().value as { result: { status: string }, astarContext: { compute: () => unknown } }
      expect(first.result.status).to.equal('partial')
      // A route that opens and ends before computePath's next slice (it waits for setImmediate).
      expect(await rb.pf.followRoute({ run: async () => ({ ok: true }), step: () => null })).to.deep.equal({ ok: true })
      const work = spyWork(rb)
      const codes: string[] = []
      try {
        for (const more of [() => first.astarContext.compute(), () => search.next()]) {
          try { more() } catch (e) { codes.push((e as RouteRefusedError).code) }
        }
        await query
      } finally {
        work.restore()
      }
      expect({ codes, error: error?.code, slices: work.count()['solver slice'] }).to.deep.equal({ codes: ['route_active', 'route_active'], error: 'route_active', slices: 0 })
      // A search begun after the route goes on as usual.
      expect(rb.pf.getPathFromTo(rb.pf.movements, rb.bot.entity.position, away).next().value?.result.status).to.equal('partial')
    })

    it('ends a search that would go on in a larger snapshot: none is built in the route', async () => {
      // A floor wider than the first snapshot, and no way up to the goal.
      const world = new VoxelWorld({ x0: -90, y0: -2, z0: -90, x1: 90, y1: 24, z1: 90 })
      world.fill(-90, -1, -90, 90, -1, 90, STONE)
      const rb = makeRouteBot(world, START)
      rb.pf.tickTimeout = 10000 // the whole search in one slice, inside the call
      const work = spyWork(rb)
      try {
        const codes: string[] = []
        const query = rb.pf.computePath(new GoalBlock(4, 12, 0)).then(r => { codes.push(r.status) }, (e: RouteRefusedError) => { codes.push(e.code) })
        const read = work.count()['snapshot column']
        expect(read).to.be.greaterThan(0)
        const going = rb.pf.followRoute(scriptHost(rb.port, TRAVEL))
        await query
        expect({ codes, more: work.count()['snapshot column'] - read }).to.deep.equal({ codes: ['route_active'], more: 0 })
        rb.tick(10)
        expect(await going).to.deep.equal({ ok: true })
      } finally {
        work.restore()
      }
    })

    it('refuses a route with pf_busy while one of pf\'s helpers still runs, and is free right after it', async () => {
      const helpers: Array<(pf: Pathfinder) => Promise<unknown>> =
        [pf => pf.jumpOnce(), pf => pf.settle(), pf => pf.centreInCell(new Vec3(1, 0, 0))]
      for (const start of helpers) {
        const rb = makeRouteBot(flat(), START)
        const h = host()
        let going: Promise<unknown> | null = null
        const helping = start(rb.pf)
        void helping.then(() => { going = rb.pf.followRoute(h) })
        await flush() // past its first writes, to its first wait for a tick
        expect(await refusal(rb.bot, rb.pf)).to.equal('pf_busy')
        for (let i = 0; i < 60 && going === null; i++) {
          rb.tick()
          await flush()
        }
        expect(h.runs).to.equal(1)
        h.finish({ ok: true })
        expect(await going).to.deep.equal({ ok: true })
      }
    })

    it('is free right after a helper that failed, and leaves that failure to its caller', async () => {
      const rb = makeRouteBot(flat(), START)
      ;(rb.bot as unknown as { waitForTicks: () => Promise<void> }).waitForTicks = async () => { throw new Error('the bot went away') }
      let failed = ''
      await rb.pf.jumpOnce().catch((e: Error) => { failed = e.message })
      expect(failed).to.equal('the bot went away')
      const h = host()
      const going = rb.pf.followRoute(h)
      expect(h.runs).to.equal(1)
      h.finish({ ok: true })
      await going
    })

    it('refuses a route with pf_busy from a listener inside pf\'s own stop, and the stop lets go of its keys', async () => {
      const ways: Array<[event: string, stop: (pf: Pathfinder) => void]> = [
        ['path_stop', pf => { pf.stop() }],
        ['goal_updated', pf => { pf.setGoal(null) }],
        // A stop still pending when the next goal comes is told before that goal is set.
        ['path_stop', pf => { pf.stop(); pf.setGoal(FAR) }],
        ['path_stop', pf => { pf.stop(); pf.goto(FAR).catch(() => {}) }]
      ]
      for (const [event, stop] of ways) {
        const rb = makeRouteBot(flat(), START)
        rb.pf.setGoal(new GoalBlock(12, 0, 0))
        rb.tick(8)
        expect(rb.bot.controlState.forward).to.equal(true)
        const h = host()
        let code = ''
        let inside: Record<string, boolean> = {}
        rb.bot.once(event, () => {
          inside = { ...rb.bot.controlState }
          rb.pf.followRoute(h).catch((e: unknown) => { code = (e as RouteRefusedError).code })
          h.finish({ ok: true })
        })
        const from = rb.strays.length
        stop(rb.pf)
        if (code === '' && h.runs === 0) rb.tick()
        await flush()
        expect(inside.forward, 'keys still down in the listener').to.equal(true)
        const released = rb.strays.slice(from).some(s => s.includes('clearControlStates() with forward'))
        expect({ runs: h.runs, code, released }, event).to.deep.equal({ runs: 0, code: 'pf_busy', released: true })
        rb.pf.setGoal(null)
      }
    })

    it('refuses a route with pf_busy while a pf.dig is between its approach walk and its turn, and is free after it', async () => {
      const world = flat()
      world.set(9, 0, 0, STONE)
      const rb = makeRouteBot(world, new Vec3(0.5, 0, 0.5))
      const target = new Vec3(9, 0, 0)
      ;(rb.bot.world as unknown as { raycast: unknown }).raycast = (from: Vec3, _dir: Vec3, reach: number) =>
        from.distanceTo(target.offset(0.5, 0.5, 0.5)) <= reach ? { position: target.clone() } : null
      let goals = 0
      rb.bot.on('goal_updated', (g: unknown) => { if (g !== null) goals++ })
      const cancel = new AbortController()
      const dug = rb.pf.dig(target, { signal: cancel.signal }).then(() => 'dug', (e: Error) => e.name)
      // Only microtasks between ticks: the walk's own settle, on a timer, has not run when its goal clears.
      const micro = async (): Promise<void> => { for (let i = 0; i < 50; i++) await Promise.resolve() }
      for (let i = 0; i < 200 && !(goals > 0 && rb.pf.goal === null); i++) {
        rb.tick()
        await micro()
      }
      expect({ walked: goals > 0, goal: rb.pf.goal }).to.deep.equal({ walked: true, goal: null })
      rb.tick(2)
      await micro()
      expect(await refusal(rb.bot, rb.pf)).to.equal('pf_busy')
      cancel.abort()
      await dug
      const h = host()
      const going = rb.pf.followRoute(h)
      expect(h.runs).to.equal(1)
      h.finish({ ok: true })
      await going
    })

    it('refuses a route with pf_busy while a dig of pf\'s own walk still aims after its stop: no look in the route', async () => {
      const world = flat()
      world.fill(2, 0, -8, 2, 8, 24, STONE)
      const { bot, pf } = setup(world)
      pf.movements.canDig = true
      pf.setMovements(pf.movements)
      pf.setGoal(new GoalBlock(4, 0, 0))
      for (let i = 0; i < 400 && !pf.isMining(); i++) {
        bot.tick()
        await new Promise(resolve => setTimeout(resolve, 1))
      }
      expect(pf.isMining()).to.equal(true)
      pf.stop()
      const h = host()
      let going: Promise<End> | null = null
      const codes = new Set<string>()
      for (let i = 0; i < 100 && going === null; i++) {
        bot.tick()
        await new Promise(resolve => setTimeout(resolve, 5))
        const asked = pf.followRoute(h)
        if (h.runs > 0) going = asked
        else codes.add(await asked.then(() => 'resolved', (e: RouteRefusedError) => e.code))
      }
      expect(going, 'a route opens once the dig has let go').to.not.equal(null)
      const spy = spyWrites(bot)
      try {
        for (let i = 0; i < 20; i++) {
          bot.tick()
          await new Promise(resolve => setTimeout(resolve, 20))
        }
      } finally {
        spy.restore()
      }
      h.finish({ ok: true })
      await going
      expect({ writes: spy.count(), busy: codes.has('pf_busy') }).to.deep.equal({ writes: 0, busy: true })
    })

    it('queues a pf action from a context that once held an interrupt: it waits for the route, as any other', async () => {
      const rb = makeRouteBot(flat(), START)
      let go: () => void = () => {}
      const gate = new Promise<void>(resolve => { go = resolve })
      let late: Promise<unknown> = Promise.resolve()
      // Work started inside a hold and still pending after it: AsyncLocalStorage keeps the hold's mark on it.
      const held = rb.pf.withInterrupt('setup', async () => {
        late = (async () => {
          await gate
          await rb.pf.activate(new Vec3(1, -1, 0), { approach: false, settle: false, sneak: true })
        })()
      })
      rb.tick()
      await held
      rb.tick(3)
      const activations = (rb.bot as unknown as { activations: unknown[] }).activations
      // The owner holds the body still, so the block stays in reach after the route.
      const going = rb.pf.followRoute(scriptHost(rb.port, times(40, { keys: {}, step: { i: 0, kind: 'level', phase: 'wait' } })))
      rb.tick(2)
      go()
      await flush()
      await new Promise(resolve => setTimeout(resolve, 100))
      await flush()
      const inRoute = { strays: [...rb.strays], activations: activations.length }
      rb.tick(38)
      await going
      for (let i = 0; i < 10 && activations.length === 0; i++) {
        rb.tick()
        await flush()
      }
      await late
      expect(inRoute).to.deep.equal({ strays: [], activations: 0 })
      expect(activations.length, 'after the route').to.equal(1)
    })

    it('refuses a route with pf_busy from a listener inside pf\'s tick', async () => {
      const rb = makeRouteBot(flat(), START)
      const h = host()
      let code = ''
      rb.bot.once('goal_reached', () => {
        rb.pf.followRoute(h).catch((e: unknown) => { code = (e as RouteRefusedError).code })
        h.finish({ ok: true })
      })
      await walkTo(rb, 4)
      expect({ runs: h.runs, code }).to.deep.equal({ runs: 0, code: 'pf_busy' })
      expect(rb.bot.controlState.forward).to.equal(false)
    })
  })

  describe('pf\'s listeners and an open route', () => {
    /** A bot whose pf has walked before: its listeners have a snapshot and touched chunks to act on. */
    async function walked (world: VoxelWorld): Promise<RouteBot> {
      const rb = makeRouteBot(world, new Vec3(0.5, 0, 0.5))
      await walkTo(rb, 2)
      rb.strays.length = 0
      rb.trace.length = 0
      return rb
    }

    /** A block beside the row the body walks turns to stone, told as mineflayer tells it: the body never touches it. */
    function build (world: VoxelWorld, rb: RouteBot): void {
      const at = new Vec3(Math.floor(rb.bot.entity.position.x) + 1, 0, 1)
      const before = rb.bot.blockAt(at)
      world.set(at.x, at.y, at.z, STONE)
      rb.bot.emit('blockUpdate', before, rb.bot.blockAt(at))
    }

    it('pin: a block update, a forced move and a chunk load in a route cause no write, event or work', async () => {
      const alone = await walked(flat())
      await travelled(alone)

      const world = flat()
      const rb = await walked(world)
      const going = rb.pf.followRoute(scriptHost(rb.port, TRAVEL))
      const provoke = (): void => {
        build(world, rb)
        rb.bot.emit('forcedMove')
        for (const [x, z] of [[0, 0], [16, 0], [0, 16], [-16, 0]]) rb.bot.emit('chunkColumnLoad', new Vec3(x, 0, z))
      }
      rb.bot.on('physicsTick', () => { if (rb.trace.length === 5) provoke() }) // between two ticks of a catch-up
      const seen = events(rb.bot)
      const work = spyWork(rb)
      try {
        rb.tick(4)
        await flush()
        provoke()
        rb.tick(6)
        expect(await going).to.deep.equal({ ok: true })
      } finally {
        work.restore()
      }
      expect({ strays: rb.strays, trace: rb.trace }).to.deep.equal({ strays: [], trace: alone.trace })
      const provoked = ['blockUpdate', 'forcedMove', 'chunkColumnLoad', 'chunkColumnLoad', 'chunkColumnLoad', 'chunkColumnLoad']
      expect(seen).to.deep.equal([...provoked, ...provoked])
      for (const [what, n] of Object.entries(work.count())) if (what !== 'tick opened') expect(n, what).to.equal(0)
    })

    it('pin: the same block update, forced move and chunk load do act on pf\'s own walk', async () => {
      const acts: Array<(world: VoxelWorld, rb: RouteBot) => void> = [
        build,
        (_world, rb) => { rb.bot.entity.position.z += 4; rb.bot.emit('forcedMove') },
        (_world, rb) => { rb.bot.emit('chunkColumnLoad', new Vec3(16, 0, 0)) }
      ]
      for (const [i, act] of acts.entries()) {
        const world = flat()
        const rb = await walked(world)
        rb.pf.setGoal(new GoalBlock(12, 0, 0))
        rb.tick(4)
        expect(rb.pf.isMoving()).to.equal(true)
        const seen = events(rb.bot)
        act(world, rb)
        expect(seen, `act ${i}`).to.include('path_reset')
        rb.pf.setGoal(null)
      }
    })

    it('pin: a hop on slime in a route lands and rebounds with no sneak of pf\'s', async () => {
      const world = flat()
      world.fill(1, -1, -1, 8, -1, 2, SLIME)
      const rb = makeRouteBot(world, new Vec3(2.5, 0, 0.5))
      const going = rb.pf.followRoute(scriptHost(rb.port, [{ keys: { jump: true } }, ...times(29, { keys: {} })]))
      rb.tick(30)
      expect(await going).to.deep.equal({ ok: true })
      const down = rb.trace.findIndex((t, i) => i > 5 && t.onGround)
      expect(down, 'a landing').to.be.greaterThan(5)
      expect(rb.trace.slice(down).some(t => t.vel[1] > 0.1), 'a rebound').to.equal(true)
      expect(rb.trace.every(t => !t.ran.includes('sneak') && !t.after.includes('sneak'))).to.equal(true)
      expect(rb.strays).to.deep.equal([])
    })
  })

  describe('route events', () => {
    const ROUTE_EVENTS = ['route_start', 'route_step', 'route_end']
    /** A route event as heard: its name, its payload, the ticks pumped by then, and whether a pump was running. */
    type Heard = Record<string, unknown> & { event: string, at: number, pumping: boolean }

    function hear (rb: RouteBot): { heard: Heard[], pump: (n?: number) => void, ends: () => Heard[] } {
      const heard: Heard[] = []
      let pumping = false
      for (const name of ROUTE_EVENTS) {
        rb.bot.on(`pathfinder:${name}`, (payload?: Record<string, unknown>) => {
          heard.push({ event: name, ...payload, at: rb.trace.length, pumping })
        })
      }
      const pump = (n = 1): void => {
        pumping = true
        try { rb.tick(n) } finally { pumping = false }
      }
      return { heard, pump, ends: () => heard.filter(h => h.event === 'route_end') }
    }

    const step = (i: number, kind: string, phase: string): ScriptTick => ({ keys: { forward: true }, yaw: EAST, step: { i, kind, phase } })
    const LONG = times(60, WALK)

    it('gives the steps that change inside one catch-up in order, after it, and the last one\'s end on the tail', async () => {
      const rb = makeRouteBot(flat(), START)
      const { heard, pump } = hear(rb)
      const script = [step(1, 'level', 'walk'), step(1, 'level', 'walk'), step(2, 'diagonal', 'walk'),
        step(3, 'down', 'lean'), step(3, 'down', 'lean'), step(3, 'down', 'drop')]
      const going = rb.pf.followRoute(scriptHost(rb.port, script))
      pump(4)
      expect(heard, 'nothing inside the pump').to.deep.equal([])
      await flush()
      pump(4)
      expect(await going).to.deep.equal({ ok: true })
      const at = (n: number): { at: number, pumping: boolean } => ({ at: n, pumping: false })
      expect(heard).to.deep.equal([
        { event: 'route_start', route: 1, ...at(4) },
        { event: 'route_step', route: 1, i: 1, kind: 'level', phase: 'walk', edge: 'start', ticks: 0, ...at(4) },
        { event: 'route_step', route: 1, i: 1, kind: 'level', phase: 'walk', edge: 'end', ticks: 2, ...at(4) },
        { event: 'route_step', route: 1, i: 2, kind: 'diagonal', phase: 'walk', edge: 'start', ticks: 0, ...at(4) },
        { event: 'route_step', route: 1, i: 2, kind: 'diagonal', phase: 'walk', edge: 'end', ticks: 1, ...at(4) },
        { event: 'route_step', route: 1, i: 3, kind: 'down', phase: 'lean', edge: 'start', ticks: 0, ...at(4) },
        // A phase change is no new step; its end names the phase it ended in.
        { event: 'route_step', route: 1, i: 3, kind: 'down', phase: 'drop', edge: 'end', ticks: 3, ...at(8) },
        { event: 'route_end', route: 1, ok: true, ticks: 6, ...at(8) }
      ])
      expect(rb.strays).to.deep.equal([])
    })

    it('lets a listener stop the route: nothing inside the catch-up, the program ends after it', async () => {
      const rb = makeRouteBot(flat(), START)
      const { heard, pump } = hear(rb)
      let stoppedAt: number | null = null
      rb.bot.on('pathfinder:route_step', (e: { i: number, edge: string }) => {
        if (e.i !== 2 || e.edge !== 'start') return
        stoppedAt = rb.trace.length
        rb.pf.stop()
      })
      const going = rb.pf.followRoute(scriptHost(rb.port, [step(1, 'level', 'walk'), ...times(30, step(2, 'level', 'walk'))]))
      pump(4)
      await flush()
      pump(4)
      expect(stoppedAt).to.equal(4)
      expect(rb.trace.map(t => t.ran)).to.deep.equal([...new Array(4).fill('forward'), '', '', '', ''])
      expect(await going).to.deep.equal({ ok: false, reason: 'aborted' })
      expect(heard.slice(-2)).to.deep.equal([
        { event: 'route_step', route: 1, i: 2, kind: 'level', phase: 'walk', edge: 'end', ticks: 3, at: 4, pumping: false },
        { event: 'route_end', route: 1, ok: false, reason: 'aborted', ticks: 4, at: 4, pumping: false }
      ])
      expect(rb.strays).to.deep.equal([])
    })

    it('gives exactly one route_end per admitted route: an end, a failure, a throw, an abort, a dispose; none for a refusal', async () => {
      const off = makeRouteBot(flat(), START, { useWorkerThreads: false })
      const offHeard = hear(off).heard
      await off.pf.followRoute(scriptHost(off.port, TRAVEL)).catch(() => {})
      off.tick(4)
      await flush()
      expect(offHeard, 'route hosting off').to.deep.equal([])

      const rb = makeRouteBot(flat(), START)
      const { heard, pump, ends } = hear(rb)
      const thrown: string[] = []
      const route = async <T extends { ok: boolean }>(h: RouteHost<T>, during: () => void): Promise<void> => {
        const going = rb.pf.followRoute(h).catch((e: Error) => { thrown.push(e.message) })
        during()
        await going
        await flush()
      }
      await route(scriptHost(rb.port, TRAVEL), () => { pump(10) })
      await route(scriptHost(rb.port, times(3, WALK), { ok: false, reason: 'stuck', detail: 'the step program threw: x', thrown: true }),
        () => { pump(4) })
      const two = scriptHost(rb.port, times(2, WALK))
      await route({ step: two.step, run: async (signal, route) => { await two.run(signal, route); throw new Error('boom') } }, () => { pump(4) })
      await route({ step: () => null, run: () => { throw new Error('at once') } }, () => {})
      await route(scriptHost(rb.port, LONG), () => {
        pump(4)
        rb.pf.followRoute(host()).catch(() => {}) // refused: a route is open
        rb.pf.stop()
      })
      await route(scriptHost(rb.port, LONG), () => {
        pump(4)
        rb.pf.dispose()
      })
      await rb.pf.followRoute(host()).catch(() => {}) // refused: ended
      await flush()

      expect(thrown).to.deep.equal(['boom', 'at once'])
      const ended = ends().map(({ at: _at, pumping, event: _e, ...end }) => ({ ...end, pumping }))
      expect(ended).to.deep.equal([
        { route: 1, ok: true, ticks: 10, pumping: false },
        { route: 2, ok: false, reason: 'stuck', detail: 'the step program threw: x', ticks: 3, pumping: false },
        { route: 3, ok: false, reason: 'thrown', detail: 'boom', ticks: 2, pumping: false },
        { route: 4, ok: false, reason: 'thrown', detail: 'at once', ticks: 0, pumping: false },
        { route: 5, ok: false, reason: 'aborted', ticks: 4, pumping: false },
        { route: 6, ok: false, reason: 'aborted', ticks: 4, pumping: false }
      ])
      // Each route's start, then its end, before the next route's start.
      const bounds = heard.filter(h => h.event !== 'route_step').map(h => h.event)
      expect(bounds).to.deep.equal(new Array(6).fill(['route_start', 'route_end']).flat())
      expect(heard.every(h => !h.pumping)).to.equal(true)
      expect(rb.strays).to.deep.equal([])
    })

    it('counts only the route\'s own ticks: a program that ends on the first tick of a catch-up ran 1', async () => {
      const rb = makeRouteBot(flat(), START)
      const { heard, pump, ends } = hear(rb)
      let going = rb.pf.followRoute(scriptHost(rb.port, times(1, WALK)))
      pump(4)
      await going
      await flush()
      going = rb.pf.followRoute(scriptHost(rb.port, times(5, WALK)))
      pump(4)
      await flush()
      pump(4)
      await going
      await flush()
      expect(ends().map(e => e.ticks)).to.deep.equal([1, 5])
      expect(heard.filter(h => h.edge === 'end').map(h => h.ticks)).to.deep.equal([1, 5])
    })

    it('tells a step\'s end at the first tick without a step, while run has yet to settle', async () => {
      const rb = makeRouteBot(flat(), START)
      const { heard, pump } = hear(rb)
      const h = host()
      const steps = [{ i: 0, kind: 'level', phase: 'walk' }, { i: 0, kind: 'level', phase: 'walk' }]
      h.step = () => steps[rb.trace.length] ?? null
      const going = rb.pf.followRoute(h)
      pump(4)
      await flush()
      expect(heard.map(e => [e.event, e.edge, e.ticks])).to.deep.equal(
        [['route_start', undefined, undefined], ['route_step', 'start', 0], ['route_step', 'end', 2]])
      h.finish({ ok: true })
      await going
      await flush()
      expect(heard.slice(3).map(e => [e.event, e.ticks])).to.deep.equal([['route_end', 2]])
    })

    it('has the caller go on before the next pumped tick, with route_end already told', async () => {
      const rb = makeRouteBot(flat(), START)
      const { ends } = hear(rb)
      let resumed: { at: number, ends: number } | null = null
      void rb.pf.followRoute(scriptHost(rb.port, times(2, WALK))).then(() => { resumed = { at: rb.trace.length, ends: ends().length } })
      rb.tick(4)
      // Only promise continuations: no timer, no setImmediate.
      for (let i = 0; i < 50 && resumed === null; i++) await Promise.resolve()
      expect(resumed).to.deep.equal({ at: 4, ends: 1 })
    })

    describe('route numbers', () => {
      it('numbers the admitted routes 1, 2, 3, tells one number on a route\'s start, steps and end, and hands it to run', async () => {
        const rb = makeRouteBot(flat(), START)
        const { heard, pump } = hear(rb)
        const given: unknown[] = []
        for (let n = 0; n < 3; n++) {
          const sh = scriptHost(rb.port, [step(1, 'level', 'walk'), step(2, 'down', 'lean')])
          const going = rb.pf.followRoute({ step: sh.step, run: async (signal, route) => { given.push(route); return await sh.run(signal, route) } })
          pump(4)
          expect(await going).to.deep.equal({ ok: true })
          await flush()
        }
        expect(given).to.deep.equal([1, 2, 3])
        expect(heard.map(h => [h.event, h.edge, h.route])).to.deep.equal([1, 2, 3].flatMap(r => [
          ['route_start', undefined, r],
          ['route_step', 'start', r], ['route_step', 'end', r], ['route_step', 'start', r], ['route_step', 'end', r],
          ['route_end', undefined, r]
        ]))
      })

      it('takes no number for a refused followRoute, nor for a call with no host or no signal', async () => {
        const off = makeRouteBot(flat(), START, { useWorkerThreads: false })
        expect(await refusal(off.bot, off.pf)).to.equal('route_hosting_off')
        expect(off.pf.openRoute).to.equal(null)

        const rb = makeRouteBot(flat(), START)
        const { heard } = hear(rb)
        const aborted = new AbortController()
        aborted.abort()
        expect(await refusal(rb.bot, rb.pf, { signal: aborted.signal })).to.equal('aborted')
        const first = host()
        const going = rb.pf.followRoute(first)
        expect(await refusal(rb.bot, rb.pf)).to.equal('route_active')
        const typeErrors: string[] = []
        for (const call of [() => rb.pf.followRoute({} as never), () => rb.pf.followRoute(host(), { signal: {} as never })]) {
          await call().catch((e: Error) => { typeErrors.push(e.name) })
        }
        expect(typeErrors).to.deep.equal(['TypeError', 'TypeError'])
        expect(rb.pf.openRoute).to.equal(1)
        first.finish({ ok: true })
        await going
        const second = host()
        const next = rb.pf.followRoute(second)
        second.finish({ ok: true })
        await next
        rb.pf.dispose()
        expect(await refusal(rb.bot, rb.pf)).to.equal('ended')
        await flush()
        expect([first.route, second.route]).to.deep.equal([1, 2])
        expect(heard.map(h => [h.event, h.route])).to.deep.equal([['route_start', 1], ['route_end', 1], ['route_start', 2], ['route_end', 2]])
      })

      it('reads the open route\'s number as openRoute: null before, the number until the route closes, null from its end', async () => {
        const rb = makeRouteBot(flat(), START)
        const pf = rb.pf
        expect(pf.openRoute).to.equal(null)
        const seen: unknown[] = []
        rb.bot.on('pathfinder:route_start', (e?: { route?: number }) => { seen.push(['start', e?.route, pf.openRoute]) })
        rb.bot.on('pathfinder:route_end', (e?: { route?: number }) => { seen.push(['end', e?.route, pf.openRoute]) })
        const h = host()
        const going = pf.followRoute(h)
        expect(pf.openRoute).to.equal(1)
        pf.stop()
        expect(h.signal!.aborted).to.equal(true)
        await flush()
        expect(pf.openRoute, 'aborted, its run not yet settled').to.equal(1)
        h.finish({ ok: false, reason: 'aborted' })
        await going
        expect(pf.openRoute).to.equal(null)
        await flush()
        expect(seen).to.deep.equal([['start', 1, 1], ['end', 1, null]])
        expect(() => { (pf as unknown as { openRoute: number }).openRoute = 5 }).to.throw(TypeError)
        expect(pf.openRoute).to.equal(null)
      })

      it('lets a late route_start listener tell its route from the next: run throws at once, the next route stays open', async () => {
        // astra's P8: A ends inside its own call, B is admitted in the same turn, A's start is told after that.
        const rb = makeRouteBot(flat(), START)
        const { heard, pump } = hear(rb)
        rb.bot.once('pathfinder:route_start', (e?: { route?: number }) => {
          if (e?.route === rb.pf.openRoute) rb.pf.stop()
        })
        let aRoute: unknown = null
        const a = rb.pf.followRoute({ step: () => null, run: (_signal: AbortSignal, route: number) => { aRoute = route; throw new Error('at once') } })
          .catch((e: Error) => e.message)
        const b = scriptHost(rb.port, times(5, WALK))
        const going = rb.pf.followRoute(b)
        expect(await a).to.equal('at once')
        await flush()
        expect(b.signal()!.aborted, 'the second route was stopped by the first one\'s listener').to.equal(false)
        expect(aRoute).to.equal(1)
        expect(rb.pf.openRoute).to.equal(2)
        pump(5)
        expect(await going).to.deep.equal({ ok: true })
        await flush()
        expect(heard.filter(h => h.event !== 'route_step').map(h => [h.event, h.route])).to.deep.equal(
          [['route_start', 1], ['route_end', 1], ['route_start', 2], ['route_end', 2]])
        expect(rb.strays).to.deep.equal([])
      })
    })
  })

  describe('the fall guard and an open route', () => {
    /** Counts the guard's table builds (its host's tables()) and the episodes it opens, from here on. */
    function spyGuard (): { tables: () => number, episodes: () => number, restore: () => void } {
      type Method = (this: { host: GuardHost }, ...args: unknown[]) => unknown
      const proto = FallGuard.prototype as unknown as Record<'tick' | 'begin', Method>
      const tick = proto.tick
      const begin = proto.begin
      const wrapped = new WeakSet<GuardHost>()
      const unwrap: Array<() => void> = []
      let tables = 0
      let episodes = 0
      proto.tick = function (...args) {
        const h = this.host
        if (!wrapped.has(h)) {
          wrapped.add(h)
          const real = h.tables
          h.tables = () => { tables++; return real() }
          unwrap.push(() => { h.tables = real })
        }
        return tick.apply(this, args)
      }
      proto.begin = function (...args) {
        episodes++
        return begin.apply(this, args)
      }
      return {
        tables: () => tables,
        episodes: () => episodes,
        restore: () => {
          proto.tick = tick
          proto.begin = begin
          for (const u of unwrap) u()
        }
      }
    }

    /** pathfinder:fall_start as heard, with the ticks pumped by then. */
    function falls (rb: RouteBot): Array<{ cause: string, executed: boolean, at: number }> {
      const heard: Array<{ cause: string, executed: boolean, at: number }> = []
      rb.bot.on('pathfinder:fall_start', (info: FallInfo) => { heard.push({ cause: info.cause, executed: info.executed, at: rb.trace.length }) })
      return heard
    }

    /** The floor ends at x 3; the ground is 10 below. */
    function ledge (): VoxelWorld {
      const world = new VoxelWorld({ x0: -8, y0: -12, z0: -8, x1: 24, y1: 24, z1: 24 })
      world.fill(-8, -1, -8, 3, -1, 24, STONE)
      world.fill(-8, -11, -8, 24, -11, 24, STONE)
      return world
    }

    const east = (step: RouteStepInfo, extra: ScriptTick['keys'] = {}): ScriptTick => ({ keys: { forward: true, ...extra }, yaw: EAST, step })
    const last = (rb: RouteBot): { y: number, onGround: boolean } => {
      const t = rb.trace[rb.trace.length - 1]
      return { y: t.pos[1], onGround: t.onGround }
    }

    it('in observe mode an up step builds no fall table and opens no episode', async () => {
      const world = flat()
      world.fill(3, 0, -8, 24, 0, 24, STONE)
      const rb = makeRouteBot(world, new Vec3(2.2, 0, 0.5))
      const spy = spyGuard()
      const heard = falls(rb)
      const UP = { i: 1, kind: 'up', phase: 'jump' }
      const script = [...times(2, east(UP)), east(UP, { jump: true }), ...times(15, east(UP))]
      try {
        expect(rb.pf.fallRecovery.mode).to.equal('observe')
        const going = rb.pf.followRoute(scriptHost(rb.port, script))
        for (let pump = 0; pump < 5; pump++) {
          rb.tick(4)
          await flush()
        }
        expect(await going).to.deep.equal({ ok: true })
      } finally {
        spy.restore()
      }
      expect(rb.trace.some(t => !t.onGround && t.vel[1] < 0), 'a falling tick').to.equal(true)
      expect(last(rb)).to.deep.equal({ y: 1, onGround: true })
      expect(spy.tables()).to.equal(0)
      expect(spy.episodes()).to.equal(0)
      expect(heard).to.deep.equal([])
      expect(rb.strays).to.deep.equal([])
    })

    it('writes nothing when recover mode is set mid-route, over an unplanned drop', async () => {
      const rb = makeRouteBot(ledge(), new Vec3(2.5, 0, 0.5))
      const spy = spyGuard()
      const heard = falls(rb)
      const going = rb.pf.followRoute(scriptHost(rb.port, times(40, WALK)))
      try {
        rb.tick(4)
        await flush()
        expect(last(rb).onGround, 'still on the ledge').to.equal(true)
        rb.pf.fallRecovery.mode = 'recover'
        for (let pump = 1; pump < 10; pump++) {
          rb.tick(4)
          await flush()
        }
        expect(await going).to.deep.equal({ ok: true })
      } finally {
        spy.restore()
      }
      expect(rb.strays).to.deep.equal([])
      expect(last(rb)).to.deep.equal({ y: -10, onGround: true })
      expect(spy.tables()).to.equal(0)
      expect(spy.episodes()).to.equal(0)
      expect(heard).to.deep.equal([])
    })

    it('pin: after the route, an unplanned fall in observe mode opens an episode as before', async () => {
      const rb = makeRouteBot(ledge(), new Vec3(2.5, 0, 0.5))
      const spy = spyGuard()
      const heard = falls(rb)
      try {
        const going = rb.pf.followRoute(scriptHost(rb.port, times(3, WALK)))
        rb.tick(4)
        expect(await going).to.deep.equal({ ok: true })
        await flush()
        rb.tick(5)
        expect(last(rb).onGround, 'on the ledge after the route').to.equal(true)
        const off = drive(rb.port, times(40, { keys: { forward: true }, yaw: EAST }))
        rb.tick(40)
        expect(await off).to.deep.equal({ ok: true })
      } finally {
        spy.restore()
      }
      expect(heard.map(h => [h.cause, h.executed])).to.deep.equal([['airborne', false]])
      expect(spy.episodes()).to.equal(1)
      expect(spy.tables()).to.be.greaterThan(0)
      expect(last(rb)).to.deep.equal({ y: -10, onGround: true })
      expect(rb.strays).to.deep.equal([])
    })

    it('takes a fall that goes on after the route has ended as its own again', async () => {
      const rb = makeRouteBot(ledge(), new Vec3(2.5, 0, 0.5))
      const heard = falls(rb)
      const going = rb.pf.followRoute(scriptHost(rb.port, times(12, WALK)))
      rb.tick(14)
      expect(await going).to.deep.equal({ ok: true })
      expect(last(rb).onGround, 'in the air at the route\'s end').to.equal(false)
      await flush()
      rb.tick(30)
      expect(heard.map(h => [h.cause, h.executed])).to.deep.equal([['airborne', false]])
      expect(heard[0].at, 'heard after the route').to.be.at.least(12)
      expect(last(rb)).to.deep.equal({ y: -10, onGround: true })
      expect(rb.strays).to.deep.equal([])
    })

    it('after a route that jumped off a ledge, with a knock at its take-off: the whole fall, as airborne', async () => {
      const rb = makeRouteBot(ledge(), new Vec3(3.5, 0, 0.5), ROUTE_OPTIONS, { client: true })
      Object.assign(rb.bot.entity, { id: 7 })
      const heard: Array<{ cause: string, fallDistance: number, y: number }> = []
      rb.bot.on('pathfinder:fall_start', (info: FallInfo) => { heard.push({ cause: info.cause, fallDistance: info.fallDistance, y: info.position.y }) })
      const JUMP = { i: 1, kind: 'up', phase: 'jump' }
      const going = rb.pf.followRoute(scriptHost(rb.port, [east(JUMP, { jump: true }), ...times(13, east(JUMP))]))
      // A knock told right at the take-off, more than KNOCK_TICKS before the route ends in mid-air.
      // mineflayer sets the velocity before pf hears the packet; put back at once, so the flight is the same.
      const v = rb.bot.entity.velocity.clone()
      rb.bot.entity.velocity.set(0.3, 0.3, 0)
      ;(rb.bot as unknown as { _client: EventEmitter })._client.emit('entity_velocity', { entityId: 7, velocity: { x: 0.3, y: 0.3, z: 0 } })
      rb.bot.entity.velocity.set(v.x, v.y, v.z)
      rb.tick(14)
      expect(await going).to.deep.equal({ ok: true })
      expect(last(rb).onGround, 'in the air at the route\'s end').to.equal(false)
      await flush()
      rb.tick(30)
      const apex = Math.max(...rb.trace.map(t => t.pos[1]))
      expect(apex, 'the jump rose').to.be.greaterThan(1)
      expect(heard.map(h => h.cause)).to.deep.equal(['airborne'])
      // Counted from the jump's top, through the route: the guard tracked the body all along.
      expect(heard[0].fallDistance).to.be.closeTo(apex - heard[0].y, 1e-6)
      expect(last(rb)).to.deep.equal({ y: -10, onGround: true })
    })

    it('counts pf\'s own falls afresh after a route: a descent in a route is no landing to wait out', async () => {
      // Stand y 5 up to x 3, then four steps down to stand y 0 from x 8.
      const world = new VoxelWorld({ x0: -8, y0: -12, z0: -8, x1: 24, y1: 24, z1: 24 })
      world.fill(-8, -1, -8, 24, -1, 24, STONE)
      world.fill(-8, 0, -8, 3, 4, 24, STONE)
      for (let s = 1; s <= 4; s++) world.fill(3 + s, 0, -8, 3 + s, 4 - s, 24, STONE)
      // Whole-fall damage (1.21.5 on), so a 5 block landing would hurt.
      const reg = mcData as unknown as { isNewerOrEqualTo?: (v: string) => boolean }
      const had = Object.prototype.hasOwnProperty.call(reg, 'isNewerOrEqualTo')
      const real = reg.isNewerOrEqualTo
      reg.isNewerOrEqualTo = () => true
      const rb = ((): RouteBot => {
        try {
          return makeRouteBot(world, new Vec3(1.5, 5, 0.5))
        } finally {
          if (had) reg.isNewerOrEqualTo = real
          else delete reg.isNewerOrEqualTo
        }
      })()
      // pf's own walk up top: its fall count starts there.
      rb.pf.setGoal(new GoalBlock(2, 5, 0))
      for (let i = 0; i < 80 && rb.pf.goal !== null; i++) {
        rb.tick()
        await flush()
      }
      expect(rb.pf.goal, 'the walk up top').to.equal(null)
      rb.tick(10)
      const going = rb.pf.followRoute(scriptHost(rb.port, times(40, WALK)))
      rb.tick(40)
      expect(await going).to.deep.equal({ ok: true })
      await flush()
      rb.tick(3)
      expect(last(rb)).to.deep.equal({ y: 0, onGround: true })
      const from = rb.trace.length
      rb.pf.setGoal(new GoalBlock(14, 0, 0))
      for (let i = 0; i < 80 && rb.pf.goal !== null; i++) {
        rb.tick()
        await flush()
      }
      expect(rb.pf.goal, 'the walk down below').to.equal(null)
      const sneaked = rb.trace.slice(from).filter(t => t.after.includes('sneak')).length
      expect(sneaked, 'ticks of a landing wait').to.equal(0)
    })
  })
})
