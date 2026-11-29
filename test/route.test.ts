// Route hosting (createPathfinder({ routeHosting: true }) and followRoute): the opt-in, the inject check, and
// admission. A route's program runs in the caller's own physics wrapper; pf only holds the session.
import { expect } from 'chai'
import { Vec3 } from 'vec3'
import prismarineItem from 'prismarine-item'
import { createPathfinder } from '../src/plugin.js'
import { Movements } from '../src/movements.js'
import { GoalBlock } from '../src/goals.js'
import { getSharedWorkerHost } from '../src/worker/host.js'
import { VoxelWorld, STONE, LADDER_DRY, applyProfile, mcData } from './helpers/voxelWorld.js'
import { makeDriveableBot, makeFakePhysics } from './helpers/fakeBot.js'
import type { DriveableBot } from './helpers/fakeBot.js'
import type { Pathfinder, RouteHost, RouteRefusedError, RouteStepInfo } from '../src/api.js'

const ROUTE_OPTIONS = { routeHosting: true, hitboxPrecisionFix: false, useWorkerThreads: false }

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

function setup (world: VoxelWorld, options: Record<string, unknown> = ROUTE_OPTIONS, start?: Vec3): { bot: DriveableBot, pf: Pathfinder } {
  const bot = makeBot(world, start)
  bot.loadPlugin(createPathfinder({ physicsFactory: () => makeFakePhysics(world, bot), ...options }) as unknown as (b: unknown) => void)
  const pf = (bot as unknown as { pathfinder: Pathfinder }).pathfinder
  pf.setMovements(applyProfile(new Movements(bot as never) as never) as unknown as Movements)
  return { bot, pf }
}

interface End { ok: boolean, reason?: string, thrown?: unknown }

/** A host whose run waits for finish(); it counts its runs and keeps the signal it was given. */
function host (): RouteHost<End> & { runs: number, signal: AbortSignal | null, finish: (end: End) => void, fail: (e: unknown) => void } {
  let resolve: (end: End) => void = () => {}
  let reject: (e: unknown) => void = () => {}
  const h = {
    runs: 0,
    signal: null as AbortSignal | null,
    run: async (signal: AbortSignal): Promise<End> => {
      h.runs++
      h.signal = signal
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
    await pf.followRoute(h, options)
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

describe('route hosting', function () {
  this.timeout(30000)

  describe('the opt-in and the inject check', () => {
    it('is off by default: routeHosting reads false and followRoute refuses with route_hosting_off', async () => {
      const { bot, pf } = setup(flat(), { useWorkerThreads: false })
      expect(pf.routeHosting).to.equal(false)
      expect(await refusal(bot, pf)).to.equal('route_hosting_off')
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
  })
})
