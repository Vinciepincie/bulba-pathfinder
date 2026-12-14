// Merge review round 3, F items: each `it` names its item (F1-F3 in the round-3 merge3 reviews) and what the route
// contract, or the default path, promises.
import { expect } from 'chai'
import { Vec3 } from 'vec3'
import prismarineItem from 'prismarine-item'
import { createPathfinder } from '../src/plugin.js'
import { Movements } from '../src/movements.js'
import { GoalBlock } from '../src/goals.js'
import { VoxelWorld, STONE, LAVA, applyProfile, mcData } from './helpers/voxelWorld.js'
import { makeDriveableBot, makeFakePhysics } from './helpers/fakeBot.js'
import type { DriveableBot } from './helpers/fakeBot.js'
import { flush, keepSharedWarn, makeRouteBot, ROUTE_OPTIONS } from './helpers/routeBot.js'
import type { RouteBot } from './helpers/routeBot.js'
import type { Pathfinder } from '../src/api.js'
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

describe('route hosting: merge review round 3, F items', function () {
  this.timeout(60000)
  keepSharedWarn()

  describe('F1: a jump pf queued and let go of keeps a route waiting until the next tick', () => {
    it('a walk climbing a step, its goal cleared on the tick pf pressed jump', async () => {
      const world = flat()
      world.fill(3, 0, -8, 24, 0, 24, STONE)
      const rb = makeRouteBot(world, new Vec3(0.5, 0, 0.5))
      rb.tick(5)
      await flush()
      rb.pf.setGoal(new GoalBlock(6, 1, 0))
      let found = -1
      for (let i = 0; i < 200; i++) {
        rb.tick()
        await flush()
        if (queued(rb) && rb.bot.controlState.jump && rb.bot.entity.onGround) { found = i; break }
      }
      expect(found, 'pf pressed jump on the ground').to.be.greaterThan(-1)
      rb.pf.setGoal(null)
      const sameTick = await routeNow(rb)
      // The next tick takes pf's queued jump, outside any route.
      rb.tick()
      await flush()
      const next = await routeNow(rb)
      expect({ sameTick, next: { code: next.code, atRun: next.atRun } }).to.deep.equal({
        sameTick: { code: 'pf_leftover' },
        next: { code: 'admitted', atRun: { jump: false, queued: false } }
      })
    })

    it('a hazard escape in lava, recovery off, its goal cleared before the next tick', async () => {
      const world = flat()
      world.fill(-8, 0, -8, 24, 1, 24, LAVA)
      const rb = makeRouteBot(world, new Vec3(0.5, 0, 0.5))
      rb.pf.fallRecovery.mode = 'off'
      rb.tick(5)
      await flush()
      rb.pf.setGoal(new GoalBlock(0, 0, 0))
      let found = -1
      for (let i = 0; i < 20; i++) {
        rb.tick()
        await flush()
        if (queued(rb) && rb.bot.controlState.jump) { found = i; break }
      }
      expect(found, 'pf pressed jump in lava').to.be.greaterThan(-1)
      rb.pf.setGoal(null)
      expect(rb.bot.controlState.jump, 'resetPath let go of jump').to.equal(false)
      const sameTick = await routeNow(rb)
      rb.tick()
      await flush()
      const next = await routeNow(rb)
      expect({ sameTick, next: { code: next.code, atRun: next.atRun } }).to.deep.equal({
        sameTick: { code: 'pf_leftover' },
        next: { code: 'admitted', atRun: { jump: false, queued: false } }
      })
    })
  })
  describe('F1: a jump pf queued in a physicsTick listener that runs before its own', () => {
    it('a goal set and cleared there: its eager first drive\'s jump keeps a route waiting until the next tick', async () => {
      const world = flat()
      world.fill(3, 0, -8, 24, 0, 24, STONE)
      let armed = false
      let seen: { jump: boolean, queued: boolean } | null = null
      // A plugin loaded before pf: its listener runs ahead of pf's.
      const rb: RouteBot = makeRouteBot(world, new Vec3(2.5, 0, 0.5), ROUTE_OPTIONS, {
        before: (bot) => {
          bot.on('physicsTick', () => {
            if (!armed || seen !== null) return
            rb.pf.setGoal(new GoalBlock(6, 1, 0))
            seen = { jump: rb.bot.controlState.jump, queued: queued(rb) }
            rb.pf.setGoal(null)
          })
        }
      })
      rb.tick(5)
      await flush()
      armed = true
      rb.tick()
      expect(seen, 'the eager drive pressed jump').to.deep.equal({ jump: true, queued: true })
      const sameTick = await routeNow(rb)
      rb.tick()
      await flush()
      const next = await routeNow(rb)
      expect({ sameTick, next: { code: next.code, atRun: next.atRun } }).to.deep.equal({
        sameTick: { code: 'pf_leftover' },
        next: { code: 'admitted', atRun: { jump: false, queued: false } }
      })
    })
  })

  describe('F3: work a disposed instance left running holds a replacement instance\'s routes', () => {
    /** A route asked for on `pf` whose run presses `key` (jump by default) and records it; settled at once. */
    async function askHolding (bot: DriveableBot, pf: Pathfinder, key: 'jump' | 'sneak' = 'jump'): Promise<{ code: string, jumpAfter?: boolean }> {
      let finish = (): void => {}
      let ran = false
      const going = pf.followRoute({
        run: async () => {
          ran = true
          bot.setControlState(key, true)
          await new Promise<void>(resolve => { finish = resolve })
          return { ok: true }
        },
        step: () => null
      }).then(() => 'admitted', (err: { code?: string }) => err.code ?? String(err))
      if (!ran) return { code: await going }
      // The old instance's late work, if any, runs now: inside the route.
      for (let i = 0; i < 5; i++) await flush()
      const jumpAfter = (bot.controlState as unknown as Record<string, boolean>)[key]
      finish()
      bot.setControlState(key, false)
      return { code: await going, jumpAfter }
    }

    function reinstall (bot: DriveableBot, old: Pathfinder): Pathfinder {
      old.dispose()
      bot.loadPlugin(createPathfinder({ physicsFactory: () => makeFakePhysics(flat(), bot), ...ROUTE_OPTIONS }) as unknown as (b: unknown) => void)
      return (bot as unknown as { pathfinder: Pathfinder }).pathfinder
    }

    it('an open whose resync jump waits for a tick: its cleanup comes before the new instance\'s route', async () => {
      const { bot, pf } = setup(flat())
      let pressed = false
      const set = bot.setControlState.bind(bot)
      bot.setControlState = (k: never, v: boolean) => {
        if (k === 'jump' && v) pressed = true
        set(k, v)
      }
      Object.assign(bot, {
        // The resync's one-tick wait never gets its tick: only the dispose ends it.
        waitForTicks: async (n: number) => { if (n === 1 && pressed) await new Promise(() => {}) },
        activateBlock: async () => {},
        // As mineflayer's: the click before the first await, then a window that never comes.
        openBlock: async (...a: unknown[]) => { void (bot as unknown as { activateBlock: (...x: unknown[]) => Promise<void> }).activateBlock(...a); return await new Promise(() => {}) }
      })
      const opening = pf.open(new Vec3(1, -1, 0), { approach: false, windowTimeout: 5 }).then(() => null, (e: Error) => e.name)
      for (let i = 0; i < 400 && !pressed; i++) { bot.tick(); await new Promise(resolve => setTimeout(resolve, 1)) }
      expect(pressed, 'the resync pressed jump').to.equal(true)
      const pf2 = reinstall(bot, pf)
      const sameTurn = await askHolding(bot, pf2)
      await opening
      await flush()
      const later = await askHolding(bot, pf2)
      expect({ sameTurn, later }).to.deep.equal({ sameTurn: { code: 'pf_busy' }, later: { code: 'admitted', jumpAfter: true } })
    })

    it('an open run inline in a withInterrupt: its resync cleanup comes before the new instance\'s route', async () => {
      const { bot, pf } = setup(flat())
      let pressed = false
      const set = bot.setControlState.bind(bot)
      bot.setControlState = (k: never, v: boolean) => {
        if (k === 'jump' && v) pressed = true
        set(k, v)
      }
      Object.assign(bot, {
        waitForTicks: async (n: number) => { if (n === 1 && pressed) await new Promise(() => {}) },
        activateBlock: async () => {},
        openBlock: async (...a: unknown[]) => { void (bot as unknown as { activateBlock: (...x: unknown[]) => Promise<void> }).activateBlock(...a); return await new Promise(() => {}) }
      })
      let opening: Promise<string | null> = Promise.resolve(null)
      const held = pf.withInterrupt('caller', async () => {
        opening = pf.open(new Vec3(1, -1, 0), { approach: false, windowTimeout: 5 }).then(() => null, (e: Error) => e.name)
        await opening
      }).catch(() => {})
      for (let i = 0; i < 400 && !pressed; i++) { bot.tick(); await new Promise(resolve => setTimeout(resolve, 1)) }
      expect(pressed, 'the resync pressed jump').to.equal(true)
      const pf2 = reinstall(bot, pf)
      const sameTurn = await askHolding(bot, pf2)
      await opening
      await held
      await flush()
      const later = await askHolding(bot, pf2)
      expect({ sameTurn, later }).to.deep.equal({ sameTurn: { code: 'pf_busy' }, later: { code: 'admitted', jumpAfter: true } })
    })

    it('an open run inline in a withInterrupt is counted before its synchronous start (closeWindow reinstalls)', async () => {
      const { bot, pf } = setup(flat())
      let pf2: Pathfinder | null = null
      let sameTurn: Promise<{ code: string, jumpAfter?: boolean }> | null = null
      Object.assign(bot, {
        currentWindow: { id: 1 },
        // mineflayer's closeWindow emits windowClose synchronously; a listener there disposes and reinstalls.
        closeWindow: () => {
          Object.assign(bot, { currentWindow: null })
          pf2 = reinstall(bot, pf)
          sameTurn = askHolding(bot, pf2, 'sneak')
        },
        waitForTicks: async () => {},
        activateBlock: async () => {},
        openBlock: async () => await new Promise(() => {})
      })
      const held = pf.withInterrupt('caller', async () => {
        await pf.open(new Vec3(1, -1, 0), { approach: false, windowTimeout: 5, retries: 1 }).catch(() => {})
      }).catch(() => {})
      for (let i = 0; i < 400 && sameTurn === null; i++) { bot.tick(); await new Promise(resolve => setTimeout(resolve, 1)) }
      expect(sameTurn, 'closeWindow ran').to.not.equal(null)
      const first = await (sameTurn as unknown as Promise<{ code: string, jumpAfter?: boolean }>)
      await held
      await flush()
      const later = await askHolding(bot, pf2 as unknown as Pathfinder, 'sneak')
      expect({ first, later }).to.deep.equal({ first: { code: 'pf_busy' }, later: { code: 'admitted', jumpAfter: true } })
    })

    it('a jumpOnce whose tick wait a dispose ends: its cleanup comes before the new instance\'s route', async () => {
      const { bot, pf } = setup(flat())
      Object.assign(bot, { waitForTicks: async () => await new Promise(() => {}) })
      const jumping = pf.jumpOnce().then(() => null, (e: Error) => e.name)
      await flush()
      expect(bot.controlState.jump, 'jumpOnce pressed jump').to.equal(true)
      const pf2 = reinstall(bot, pf)
      const sameTurn = await askHolding(bot, pf2)
      expect(await jumping, 'the dispose ended the wait').to.not.equal(null)
      await flush()
      const later = await askHolding(bot, pf2)
      expect({ sameTurn, later }).to.deep.equal({ sameTurn: { code: 'pf_busy' }, later: { code: 'admitted', jumpAfter: true } })
    })

    it('a swap click of fall recovery\'s not yet answered (1.16.5 and older): routes wait for it', async () => {
      const { bot, pf } = setup(flat(), ROUTE_OPTIONS, new Vec3(0.5, 20, 0.5))
      const slots: Slot[] = new Array(46).fill(null)
      slots[14] = item('water_bucket', 14)
      const clicks: Array<() => void> = []
      Object.assign(bot, {
        quickBarSlot: 0,
        currentWindow: null,
        inventory: { slots, items: () => slots.filter(Boolean) },
        clickWindow: async () => { await new Promise<void>(resolve => { clicks.push(resolve) }) },
        activateItem: () => {},
        setQuickBarSlot: () => {}
      })
      pf.fallRecovery.mode = 'recover'
      bot.entity.onGround = false
      for (let i = 0; i < 200 && clicks.length < 1; i++) bot.tick()
      expect(clicks.length, 'staged').to.equal(1)
      const pf2 = reinstall(bot, pf)
      // The replacement finds the body standing on the floor.
      bot.entity.position.set(0.5, 0, 0.5)
      bot.entity.velocity.set(0, 0, 0)
      bot.entity.onGround = true
      for (let i = 0; i < 3; i++) bot.tick()
      const pending = await askHolding(bot, pf2)
      clicks[0]()
      await flush()
      const answered = await askHolding(bot, pf2)
      expect({ pending, answered }).to.deep.equal({ pending: { code: 'pf_busy' }, answered: { code: 'admitted', jumpAfter: true } })
    })
  })
})
