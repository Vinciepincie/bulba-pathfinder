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
  try {
    const going = pf.followRoute({ run: async () => await new Promise<{ ok: boolean }>(resolve => { finish = () => resolve({ ok: true }) }), step: () => null })
    await flush()
    finish()
    await going
    return 'admitted'
  } catch (e) { return (e as RouteRefusedError).code }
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
})
