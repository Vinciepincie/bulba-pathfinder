// Merge review round 2: each `it` names its item (R1 to R14) and asserts what the route contract, or the default
// path's clutch put-back, promises.
import { expect } from 'chai'
import { Vec3 } from 'vec3'
import prismarineItem from 'prismarine-item'
import { createPathfinder } from '../src/plugin.js'
import { Movements } from '../src/movements.js'
import { GoalBlock } from '../src/goals.js'
import { VoxelWorld, STONE, applyProfile, mcData } from './helpers/voxelWorld.js'
import { makeDriveableBot, makeFakePhysics } from './helpers/fakeBot.js'
import type { DriveableBot } from './helpers/fakeBot.js'
import { flush, keepSharedWarn, ROUTE_OPTIONS } from './helpers/routeBot.js'
import type { Pathfinder, RouteHost, RouteRefusedError, RouteStepInfo } from '../src/api.js'
import type { PathfinderOptions } from '../src/types.js'
import * as reach from '../src/actions/reach.js'

const DEFAULT: PathfinderOptions = { hitboxPrecisionFix: false, useWorkerThreads: false }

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

interface End { ok: boolean }
/** A host whose run waits for finish(); `during` runs inside run, before the wait. */
function host (during: () => void = () => {}): RouteHost<End> & { runs: number, finish: () => void } {
  let resolve: (e: End) => void = () => {}
  const h = {
    runs: 0,
    run: async (): Promise<End> => {
      h.runs++
      during()
      return await new Promise<End>((res) => { resolve = res })
    },
    step: (): RouteStepInfo | null => null,
    finish: () => { resolve({ ok: true }) }
  }
  return h
}

/** The refusal code of a route asked for now, or 'admitted' (that route is then ended at once). */
async function ask (pf: Pathfinder): Promise<string> {
  const h = host()
  try {
    const going = pf.followRoute(h)
    h.finish()
    await going
    return 'admitted'
  } catch (e) { return (e as RouteRefusedError).code }
}

const Item = (prismarineItem as unknown as (v: string) => new (type: number, count: number) => { slot: number, name: string })(mcData.version.minecraftVersion as string)
const bucketAt = (slot: number): { slot: number, name: string } => {
  const b = new Item((mcData.itemsByName as Record<string, { id: number }>).water_bucket.id, 1)
  b.slot = slot
  return b
}

/** A clutch-drop world: a ledge at y 13, the floor at y 1. The bot starts on the ledge. */
function ledge (): VoxelWorld {
  const world = new VoxelWorld({ x0: -4, y0: 0, z0: -4, x1: 8, y1: 20, z1: 4 })
  world.fill(1, 1, -4, 8, 1, 4, STONE)
  world.fill(-4, 13, -4, 0, 13, 4, STONE)
  return world
}

/** Stages a hotbar bucket (slot 38) for a planned clutch drop, then stops: held is [2]. */
async function stagedOnLedge (options: PathfinderOptions, extra: Record<string, unknown> = {}): Promise<{ bot: DriveableBot, pf: Pathfinder, held: number[], slots: Array<{ slot: number } | null> }> {
  const { bot, pf } = setup(ledge(), options, new Vec3(0.5, 14, 0.5))
  const slots: Array<{ slot: number } | null> = new Array(46).fill(null)
  slots[38] = bucketAt(38)
  const held: number[] = []
  Object.assign(bot, {
    inventory: { slots, items: () => slots.filter(s => s !== null) },
    quickBarSlot: 0,
    currentWindow: null,
    setQuickBarSlot: (i: number) => { (bot as unknown as { quickBarSlot: number }).quickBarSlot = i; held.push(i) },
    ...extra
  })
  pf.fallRecovery.mode = 'recover'
  pf.movements.maxClutchDropDown = 30
  pf.setGoal(new GoalBlock(4, 2, 0))
  for (let i = 0; i < 300 && held.length === 0; i++) {
    bot.tick()
    await new Promise(resolve => setTimeout(resolve, 1))
  }
  expect(held).to.deep.equal([2])
  pf.stop()
  return { bot, pf, held, slots }
}

describe('route hosting: merge review round 2', function () {
  this.timeout(60000)
  keepSharedWarn()

  describe('R1: an unused staging and multi-tick pf actions back to back, on a default instance', () => {
    it('is put back within PREP_TICKS + ACTION_WAIT_TICKS (and one action) of the staging, not after 100 actions', async () => {
      let ticks = 0
      const { bot, pf, held } = await stagedOnLedge(DEFAULT, {
        // Each activation takes 10 ticks, as a slow server's would.
        activateBlock: async () => {
          const until = ticks + 10
          await new Promise<void>((resolve) => {
            const on = (): void => { if (ticks >= until) { bot.removeListener('physicsTick', on); resolve() } }
            bot.on('physicsTick', on)
          })
        }
      })
      bot.on('physicsTick', () => { ticks++ })
      const stoppedAt = ticks
      let looping = true
      let actions = 0
      const loop = (async () => {
        while (looping) {
          await pf.activate(new Vec3(0, 13, 0), { approach: false, settle: false }).catch(() => { looping = false })
          actions++
        }
      })()
      let putBackAt = -1
      for (let i = 0; i < 400 && putBackAt < 0; i++) {
        bot.tick()
        await new Promise(resolve => setTimeout(resolve, 1))
        if (held.length > 1) putBackAt = ticks
      }
      looping = false
      for (let i = 0; i < 15; i++) {
        bot.tick()
        await new Promise(resolve => setTimeout(resolve, 1))
      }
      await loop
      // PREP_TICKS (100) to the put-back, ACTION_WAIT_TICKS (100) more, then the gap after the action in flight.
      expect({ held, inTime: putBackAt >= 0 && putBackAt - stoppedAt <= 100 + 100 + 15, busy: actions > 10 })
        .to.deep.equal({ held: [2, 0], inTime: true, busy: true })
    })
  })

  describe('R4: getPathFromTo\'s arity', () => {
    it('pin: is 3, as before route hosting (movements, startPos, goal; options optional)', () => {
      const { pf } = setup(flat(), DEFAULT)
      expect(pf.getPathFromTo.length).to.equal(3)
    })
  })

  describe('R2: an unused staging and an aborted action still clicking, on a default instance', () => {
    it('is not put back while that mineflayer call runs, as on a hosting instance', async () => {
      let go: () => void = () => {}
      let entered = false
      const heldAtClick: number[] = []
      let quick = (): number => -1
      const rig = await stagedOnLedge(DEFAULT, {
        activateBlock: async () => {
          entered = true
          await new Promise<void>(resolve => { go = resolve })
          heldAtClick.push(quick())
        }
      })
      const { bot, pf, held } = rig
      quick = () => (bot as unknown as { quickBarSlot: number }).quickBarSlot
      for (let i = 0; i < 3; i++) bot.tick()
      const cancel = new AbortController()
      const acting = pf.activate(new Vec3(0, 13, 0), { approach: false, settle: false, signal: cancel.signal }).then(() => 'done', (e: Error) => e.name)
      for (let i = 0; i < 40 && !entered; i++) {
        bot.tick()
        await new Promise(resolve => setTimeout(resolve, 1))
      }
      expect(entered, 'activateBlock started').to.equal(true)
      cancel.abort()
      expect(await acting).to.equal('ActionAborted')
      pf.fallRecovery.mode = 'off'
      bot.tick()
      const whileClicking = [...held]
      go()
      await flush()
      bot.tick()
      expect({ whileClicking, heldAtClick, after: held }).to.deep.equal({ whileClicking: [2], heldAtClick: [2], after: [2, 0] })
    })
  })

  describe('R3: a default instance loaded after a disposed hosting one on the same bot', () => {
    /** An aborted activation still running on this instance: is its mineflayer call counted? */
    async function countedAfterAbort (bot: DriveableBot, pf: Pathfinder): Promise<boolean> {
      let go: () => void = () => {}
      let entered = false
      Object.assign(bot, { activateBlock: async () => { entered = true; await new Promise<void>(resolve => { go = resolve }) } })
      const cancel = new AbortController()
      const acting = pf.activate(new Vec3(1, -1, 0), { approach: false, settle: false, signal: cancel.signal }).catch(() => null)
      for (let i = 0; i < 40 && !entered; i++) {
        bot.tick()
        await flush()
      }
      expect(entered, 'activateBlock started').to.equal(true)
      cancel.abort()
      await acting
      const counted = reach.opsRunning(bot)
      go()
      await flush()
      return counted
    }

    it('counts mineflayer calls exactly as a default instance on a fresh bot does', async () => {
      const fresh = setup(flat(), DEFAULT)
      const freshCounts = await countedAfterAbort(fresh.bot, fresh.pf)
      const world = flat()
      const { bot, pf } = setup(world, ROUTE_OPTIONS)
      ;(pf as unknown as { dispose: () => void }).dispose()
      bot.loadPlugin(createPathfinder({ physicsFactory: () => makeFakePhysics(world, bot), ...DEFAULT }) as unknown as (b: unknown) => void)
      const next = (bot as unknown as { pathfinder: Pathfinder }).pathfinder
      next.setMovements(applyProfile(new Movements(bot as never) as never) as unknown as Movements)
      expect({ routeHosting: next.routeHosting, counted: await countedAfterAbort(bot, next) }).to.deep.equal({ routeHosting: false, counted: freshCounts })
    })
  })
})
