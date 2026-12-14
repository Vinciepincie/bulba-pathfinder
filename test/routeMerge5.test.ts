// Merge review round 3, final check: each `it` names its item (A1-A5 in astra's final list) and what the route
// contract promises, or what the docs now say.
import { expect } from 'chai'
import { Vec3 } from 'vec3'
import prismarineItem from 'prismarine-item'
import { createPathfinder } from '../src/plugin.js'
import { Movements } from '../src/movements.js'
import { autoEatIntegration } from '../src/integrations/autoEat.js'
import { VoxelWorld, STONE, WATER, applyProfile, mcData } from './helpers/voxelWorld.js'
import { makeDriveableBot, makeFakePhysics } from './helpers/fakeBot.js'
import type { DriveableBot } from './helpers/fakeBot.js'
import { flush, keepSharedWarn, makeRouteBot, ROUTE_OPTIONS } from './helpers/routeBot.js'
import type { RouteBot } from './helpers/routeBot.js'
import type { Pathfinder, RouteRefusedError } from '../src/api.js'
import type { PathfinderOptions } from '../src/types.js'

function flat (): VoxelWorld {
  const world = new VoxelWorld({ x0: -8, y0: -12, z0: -8, x1: 24, y1: 30, z1: 24 })
  world.fill(-8, -1, -8, 24, -1, 24, STONE)
  return world
}

function setup (world: VoxelWorld, options: PathfinderOptions = ROUTE_OPTIONS, start = new Vec3(0.5, 0, 0.5)): { bot: DriveableBot, pf: Pathfinder } {
  const bot = makeDriveableBot(world, start)
  Object.assign(bot.physics, { playerHalfWidth: 0.3, playerHeight: 1.8 })
  bot.loadPlugin(createPathfinder({ physicsFactory: () => makeFakePhysics(world, bot), ...options }) as unknown as (b: unknown) => void)
  const pf = (bot as unknown as { pathfinder: Pathfinder }).pathfinder
  pf.setMovements(applyProfile(new Movements(bot as never) as never) as unknown as Movements)
  return { bot, pf }
}

type Slot = { slot: number, name: string, count: number } | null
const Item = (prismarineItem as unknown as (v: string) => new (type: number, count: number) => NonNullable<Slot>)(mcData.version.minecraftVersion as string)
const item = (name: string, slot: number, count = 1): NonNullable<Slot> => {
  const b = new Item((mcData.itemsByName as Record<string, { id: number }>)[name].id, count)
  b.slot = slot
  return b
}

const queued = (rb: RouteBot): boolean => (rb.bot as unknown as { jumpQueued?: boolean }).jumpQueued === true

/** A route asked for now: its refusal code, or 'admitted' with the keys run saw and the first route tick's vy. */
async function routeNow (rb: RouteBot): Promise<{ code: string, atRun?: { jump: boolean, queued: boolean }, vy?: number }> {
  let atRun: { jump: boolean, queued: boolean } | undefined
  let finish = (): void => {}
  const going = rb.pf.followRoute({
    run: async () => {
      atRun = { jump: rb.bot.controlState.jump, queued: queued(rb) }
      await new Promise<void>(resolve => { finish = resolve })
      return { ok: true }
    },
    step: () => null
  }).then(() => 'admitted', (err: { code?: string }) => err.code ?? String(err))
  await flush()
  if (atRun === undefined) return { code: await going }
  rb.tick()
  const vy = rb.bot.entity.velocity.y
  finish()
  return { code: await going, atRun, vy }
}

/** The refusal code of a route asked for now, or 'admitted' (that route is then ended at once). */
async function ask (pf: Pathfinder): Promise<string> {
  let finish = (): void => {}
  const going = pf.followRoute({ run: async () => await new Promise<{ ok: boolean }>(resolve => { finish = () => resolve({ ok: true }) }), step: () => null })
    .then(() => 'admitted', (e: RouteRefusedError) => e.code)
  await flush()
  finish()
  return await going
}

describe('route hosting: merge review round 3, final check', function () {
  this.timeout(60000)
  keepSharedWarn()

  describe('A1: an unstick whose tick waits time out (physics stalled)', () => {
    it('keeps the jump it queued pf\'s: a route waits for the next simulation', async () => {
      const world = flat()
      world.set(0, 0, 0, STONE)
      const rb = makeRouteBot(world, new Vec3(0.5, 0, 0.5))
      // mineflayer's waitForTicks gives up after 5 s with no physics tick: here at once.
      Object.assign(rb.bot, { waitForTicks: async () => { throw new Error('Timeout waiting for 1 ticks after 5050ms') } })
      expect(rb.pf.isStuck(), 'inside a block').to.equal(true)
      expect(await rb.pf.unstick()).to.equal(false)
      expect({ jump: rb.bot.controlState.jump, queued: queued(rb) }, 'let go, still queued').to.deep.equal({ jump: false, queued: true })
      const stalled = await routeNow(rb)
      // Physics resumes: the jump is taken outside any route.
      rb.tick()
      await flush()
      const next = await routeNow(rb)
      expect({ stalled, next: { code: next.code, atRun: next.atRun } }).to.deep.equal({
        stalled: { code: 'pf_leftover' },
        next: { code: 'admitted', atRun: { jump: false, queued: false } }
      })
    })
  })

  describe('A2: the auto-eat adapter\'s swimming jump, eatNow() failing at once', () => {
    /** A bot afloat, the adapter loaded, an eatNow() whose eat() rejects at once, settled. */
    async function failedEat (options: PathfinderOptions): Promise<RouteBot> {
      const world = flat()
      world.fill(-8, 0, -8, 24, 8, 24, WATER)
      const rb = makeRouteBot(world, new Vec3(0.5, 2, 0.5), options)
      Object.assign(rb.bot, { autoEat: { eat: async () => { throw new Error('no food') } } })
      rb.bot.loadPlugin(autoEatIntegration({ checkEveryTicks: 1000 }) as unknown as (b: unknown) => void)
      rb.tick(40)
      await flush()
      expect(rb.bot.controlState.jump, 'idle, nothing pressed').to.equal(false)
      let failed = false
      rb.bot.on('pathfinder:autoeat_failed', () => { failed = true })
      const eating = (rb.bot as unknown as { pathfinderAutoEat: { eatNow: () => Promise<boolean> } }).pathfinderAutoEat.eatNow()
      for (let i = 0; i < 20 && !failed; i++) {
        rb.tick()
        await flush()
      }
      expect(await eating).to.equal(false)
      return rb
    }

    it('leaves no queued jump for a route asked for right after', async () => {
      const rb = await failedEat(ROUTE_OPTIONS)
      const now = await routeNow(rb)
      expect({ code: now.code, atRun: now.atRun }).to.deep.equal({ code: 'admitted', atRun: { jump: false, queued: false } })
    })

    it('pin: on a default instance the press stays queued for the next tick, as on main', async () => {
      const rb = await failedEat({ hitboxPrecisionFix: false, useWorkerThreads: false })
      expect({ jump: rb.bot.controlState.jump, queued: queued(rb) }).to.deep.equal({ jump: false, queued: true })
    })
  })

  describe('A3: an openBlock wrapped by a plugin that awaits before it hands off to mineflayer', () => {
    it('a route waits until its late click settles, so the click never lands inside one', async () => {
      const rb = makeRouteBot(flat(), new Vec3(0.4, 0, 0.5))
      const bot = rb.bot as unknown as { activateBlock: (...a: unknown[]) => Promise<void>, openBlock: (...a: unknown[]) => Promise<unknown>, once: (e: string, l: (...a: unknown[]) => void) => void }
      let limit: () => void = () => {}
      let entered = false
      const clicks: Array<number | null> = []
      let go: () => void = () => {}
      bot.activateBlock = async () => {
        clicks.push(rb.pf.openRoute)
        await new Promise<void>(resolve => { go = resolve })
      }
      // mineflayer's openBlock: the click started, not awaited, then the window waited for.
      const mineflayerOpen = async (...a: unknown[]): Promise<unknown> => {
        void bot.activateBlock(...a)
        return await new Promise(resolve => { bot.once('windowOpen', resolve) })
      }
      // A plugin's rate limiter in front of it.
      bot.openBlock = async (...a: unknown[]) => {
        entered = true
        await new Promise<void>(resolve => { limit = resolve })
        return await mineflayerOpen(...a)
      }
      const cancel = new AbortController()
      const opening = rb.pf.open(new Vec3(1, -1, 0), { approach: false, signal: cancel.signal }).then(() => 'done', (e: Error) => e.name)
      for (let i = 0; i < 200 && !entered; i++) {
        rb.tick()
        await new Promise(resolve => setTimeout(resolve, 5))
      }
      expect(entered, 'openBlock entered').to.equal(true)
      cancel.abort()
      expect(await opening).to.equal('ActionAborted')
      // A route asked for now: one admitted stays open while the limiter lets the click through.
      let finish = (): void => {}
      const during = rb.pf.followRoute({ run: async () => await new Promise<{ ok: boolean }>(resolve => { finish = () => resolve({ ok: true }) }), step: () => null })
        .then(() => 'admitted', (err: { code?: string }) => err.code ?? String(err))
      await flush()
      limit()
      await flush()
      finish()
      const code = await during
      const clicking = await ask(rb.pf)
      go()
      await flush()
      expect({ code, clicking, after: await ask(rb.pf), clicks: clicks.map(c => c === null ? null : 'in a route') })
        .to.deep.equal({ code: 'pf_busy', clicking: 'pf_busy', after: 'admitted', clicks: [null] })
    })

    it('an openBlock that settles without a click lets routes go', async () => {
      const rb = makeRouteBot(flat(), new Vec3(0.4, 0, 0.5))
      const bot = rb.bot as unknown as { activateBlock: (...a: unknown[]) => Promise<void>, openBlock: (...a: unknown[]) => Promise<unknown> }
      let limit: (ok: boolean) => void = () => {}
      let entered = false
      bot.activateBlock = async () => {}
      bot.openBlock = async () => {
        entered = true
        const ok = await new Promise<boolean>(resolve => { limit = resolve })
        if (!ok) throw new Error('rate limited')
      }
      const cancel = new AbortController()
      const opening = rb.pf.open(new Vec3(1, -1, 0), { approach: false, signal: cancel.signal }).then(() => 'done', (e: Error) => e.name)
      for (let i = 0; i < 200 && !entered; i++) {
        rb.tick()
        await new Promise(resolve => setTimeout(resolve, 5))
      }
      cancel.abort()
      expect(await opening).to.equal('ActionAborted')
      const pending = await ask(rb.pf)
      limit(false)
      await flush()
      expect({ pending, after: await ask(rb.pf) }).to.deep.equal({ pending: 'pf_busy', after: 'admitted' })
    })

    it('another caller\'s activateBlock while the wrapped openBlock waits is not taken for its click', async () => {
      const rb = makeRouteBot(flat(), new Vec3(0.4, 0, 0.5))
      const bot = rb.bot as unknown as { activateBlock: (...a: unknown[]) => Promise<void>, openBlock: (...a: unknown[]) => Promise<unknown> }
      let limit: () => void = () => {}
      let entered = false
      const own = bot.activateBlock = async () => {}
      bot.openBlock = async (...a: unknown[]) => {
        entered = true
        await new Promise<void>(resolve => { limit = resolve })
        void bot.activateBlock(...a)
        return await new Promise(() => {})
      }
      const cancel = new AbortController()
      const opening = rb.pf.open(new Vec3(1, -1, 0), { approach: false, signal: cancel.signal }).then(() => 'done', (e: Error) => e.name)
      for (let i = 0; i < 200 && !entered; i++) {
        rb.tick()
        await new Promise(resolve => setTimeout(resolve, 5))
      }
      cancel.abort()
      expect(await opening).to.equal('ActionAborted')
      // Someone else clicks a block while the open's openBlock still waits.
      await bot.activateBlock({ position: new Vec3(5, 0, 5) })
      await flush()
      const before = await ask(rb.pf)
      limit()
      await flush()
      await flush()
      expect({ before, after: await ask(rb.pf), restored: bot.activateBlock === own }).to.deep.equal({ before: 'pf_busy', after: 'admitted', restored: true })
    })
  })

  describe('A4 (docs): listeners of the interrupt events are not refused pf_busy', () => {
    it('an idle instance admits a route from pathfinder:interrupt_requested; the request then waits for it', async () => {
      const rb = makeRouteBot(flat(), new Vec3(0.5, 0, 0.5))
      rb.tick(5)
      await flush()
      let finish = (): void => {}
      let code: Promise<string> | null = null
      rb.bot.once('pathfinder:interrupt_requested', () => {
        code = rb.pf.followRoute({ run: async () => await new Promise<{ ok: boolean }>(resolve => { finish = () => resolve({ ok: true }) }), step: () => null })
          .then(() => 'admitted', (err: { code?: string }) => err.code ?? String(err))
      })
      let granted = false
      const asked = rb.pf.interrupt('watcher').then((h) => { granted = true; return h })
      await flush()
      rb.tick(3)
      await flush()
      const during = { route: rb.pf.openRoute !== null, granted }
      finish()
      expect(await (code as unknown as Promise<string>)).to.equal('admitted')
      rb.tick(2)
      const handle = await asked
      handle.release()
      expect(during).to.deep.equal({ route: true, granted: false })
    })

    it('a pathfinder:resumed listener can start a route once the last holder lets go', async () => {
      const rb = makeRouteBot(flat(), new Vec3(0.5, 0, 0.5))
      rb.tick(5)
      await flush()
      const asked = rb.pf.interrupt('watcher')
      rb.tick(2)
      const handle = await asked
      let code: Promise<string> | null = null
      rb.bot.once('pathfinder:resumed', () => { code = ask(rb.pf) })
      handle.release()
      expect(await (code as unknown as Promise<string>)).to.equal('admitted')
    })
  })

  describe('A5 (docs): a rejected put-back is reconciled on a later tick with no window open', () => {
    it('the slot changed by hand: a route asked for at once is still refused, one after the next tick is not', async () => {
      const warnings: string[] = []
      const { bot, pf } = setup(flat(), { ...ROUTE_OPTIONS, logger: { warn: (s: string) => { warnings.push(s) } } }, new Vec3(0.5, 20, 0.5))
      const slots: Slot[] = new Array(46).fill(null)
      slots[14] = item('water_bucket', 14)
      slots[36] = item('bucket', 36, 16)
      const clicks: Array<{ slot: number, settle: (ok: boolean) => void }> = []
      Object.assign(bot, {
        quickBarSlot: 0,
        currentWindow: null,
        inventory: { slots, items: () => slots.filter(Boolean) },
        clickWindow: async (slot: number, hb: number) => {
          await new Promise<void>((resolve, reject) => {
            clicks.push({
              slot,
              settle: (ok) => {
                if (!ok) { reject(new Error('server refused')); return }
                const a = slots[slot]; const b = slots[36 + hb]
                slots[slot] = b; slots[36 + hb] = a
                if (a !== null) a.slot = 36 + hb
                if (b !== null) b.slot = slot
                resolve()
              }
            })
          })
        },
        activateItem: () => {},
        setQuickBarSlot: () => {}
      })
      pf.fallRecovery.mode = 'recover'
      bot.entity.onGround = false
      for (let i = 0; i < 200 && clicks.length < 1; i++) bot.tick()
      clicks[0].settle(true)
      await flush()
      slots[36] = item('bucket', 36)
      pf.fallRecovery.mode = 'off'
      bot.tick()
      expect(clicks.length, 'put-back sent').to.equal(2)
      clicks[1].settle(false)
      await flush()
      bot.entity.onGround = true
      bot.tick()
      expect(await ask(pf)).to.equal('fall_staged')
      // Moved by hand: no tick yet.
      slots[36] = item('bucket', 36, 17)
      const atOnce = await ask(pf)
      // A window open on the next tick: still not reconciled.
      Object.assign(bot, { currentWindow: { id: 1 } })
      bot.tick()
      const windowOpen = await ask(pf)
      Object.assign(bot, { currentWindow: null })
      bot.tick()
      expect({ atOnce, windowOpen, next: await ask(pf) }).to.deep.equal({ atOnce: 'fall_staged', windowOpen: 'fall_staged', next: 'admitted' })
    })
  })
})
