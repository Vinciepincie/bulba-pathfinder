// Merge review round 2: each `it` names its item (R1 to R14) and asserts what the route contract, or the default
// path's clutch put-back, promises.
import { expect } from 'chai'
import { createRequire } from 'node:module'
import { EventEmitter } from 'node:events'
import { performance } from 'node:perf_hooks'
import { Vec3 } from 'vec3'
import prismarineItem from 'prismarine-item'
import { createPathfinder } from '../src/plugin.js'
import { Movements } from '../src/movements.js'
import { GoalBlock } from '../src/goals.js'
import { VoxelWorld, STONE, WATER, LADDER_DRY, applyProfile, mcData } from './helpers/voxelWorld.js'
import { makeDriveableBot, makeFakePhysics } from './helpers/fakeBot.js'
import type { DriveableBot } from './helpers/fakeBot.js'
import { autoEatIntegration } from '../src/integrations/autoEat.js'
import { flush, keepSharedWarn, makeRouteBot, scriptHost, times, ROUTE_OPTIONS } from './helpers/routeBot.js'
import type { RouteBot } from './helpers/routeBot.js'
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

  describe('R5: a helper that never takes jump, called while pf\'s water brake holds it', () => {
    /** pf's own stop in deep water, a shared pause taken and let go of: the brake holds jump. */
    async function brakingInWater (): Promise<RouteBot> {
      const world = flat()
      world.fill(-8, 0, -8, 24, 8, 24, WATER)
      const rb = makeRouteBot(world, new Vec3(0.4, 0, 0.5))
      rb.pf.setGoal(new GoalBlock(12, 0, 0))
      rb.tick(10)
      rb.pf.stop()
      const asked = rb.pf.interrupt('watcher', { exclusive: false })
      rb.tick(2)
      const handle = await asked
      rb.tick(3)
      handle.release()
      expect(rb.bot.controlState.jump, 'the brake holds jump').to.equal(true)
      return rb
    }

    /** Lets the brake end, then asks for a route: its code and the jump key `run` finds. */
    async function routeAfterBrake (rb: RouteBot): Promise<{ code: string, jumpAtRun: boolean | null }> {
      for (let i = 0; i < 300; i++) {
        rb.tick()
        if (i % 50 === 0) await flush()
      }
      let jumpAtRun: boolean | null = null
      const code = await rb.pf.followRoute({ run: async () => { jumpAtRun = rb.bot.controlState.jump; return { ok: true } }, step: () => null })
        .then(() => 'admitted', (err: { code?: string }) => err.code ?? String(err))
      return { code, jumpAtRun }
    }

    it('an already centred centreInCell leaves the brake its jump, which goes up when the brake ends', async () => {
      const rb = await brakingInWater()
      const p = rb.bot.entity.position
      expect(await rb.pf.centreInCell(p.floored(), 10)).to.equal(true)
      expect(await routeAfterBrake(rb)).to.deep.equal({ code: 'admitted', jumpAtRun: false })
    })

    it('an unstick with nothing to do leaves it too', async () => {
      const rb = await brakingInWater()
      expect(await rb.pf.unstick()).to.equal(true)
      expect(await routeAfterBrake(rb)).to.deep.equal({ code: 'admitted', jumpAtRun: false })
    })

    it('a jumpOnce that failed leaves it too', async () => {
      const rb = await brakingInWater()
      const bot = rb.bot as unknown as { waitForTicks?: (n: number) => Promise<void> }
      const real = bot.waitForTicks
      bot.waitForTicks = async () => { throw new Error('the bot went away') }
      await rb.pf.jumpOnce().catch(() => {})
      bot.waitForTicks = real
      expect(await routeAfterBrake(rb)).to.deep.equal({ code: 'admitted', jumpAtRun: false })
    })

    it('pin: a jump pressed by jumpOnce itself is the helper\'s: the brake does not let go of it under the helper', async () => {
      const rb = await brakingInWater()
      const writes: string[] = []
      const set = rb.bot.setControlState
      rb.bot.setControlState = (k, v) => { if (k === 'jump') writes.push(String(v)); set(k, v) }
      const bot = rb.bot as unknown as { waitForTicks?: (n: number) => Promise<void> }
      // The helper's tick: the body comes to rest in it, so the brake would end there.
      bot.waitForTicks = async () => {
        rb.bot.entity.velocity.set(0, rb.bot.entity.velocity.y, 0)
        rb.tick()
        writes.push('tick')
      }
      await rb.pf.jumpOnce()
      rb.bot.setControlState = set
      // jumpOnce's own press, the tick, then its own release: nothing of the brake's in between.
      expect(writes).to.deep.equal(['true', 'tick', 'false'])
    })

    it('a claim the owner let go of before admission is not pf\'s after the route: the owner\'s jump stays', async () => {
      const rb = await brakingInWater()
      const bot = rb.bot as unknown as { waitForTicks?: (n: number) => Promise<void> }
      const real = bot.waitForTicks
      // The brake ends in the helper's tick; the helper then fails with jump still down (it was down before it).
      bot.waitForTicks = async () => {
        rb.bot.entity.velocity.set(0, rb.bot.entity.velocity.y, 0)
        rb.tick()
        throw new Error('the bot went away')
      }
      await rb.pf.jumpOnce().catch(() => {})
      bot.waitForTicks = real
      expect(rb.bot.controlState.jump, 'jump still down after the helper').to.equal(true)
      // The owner lets go of jump and opens a route in the same tick; it presses jump in the route.
      rb.bot.setControlState('jump', false)
      await rb.pf.followRoute({ run: async () => { rb.bot.setControlState('jump', true); return { ok: true } }, step: () => null })
      const writes: string[] = []
      const set = rb.bot.setControlState
      rb.bot.setControlState = (k, v) => { if (k === 'jump') writes.push(String(v)); set(k, v) }
      rb.tick(3)
      rb.bot.setControlState = set
      expect({ writes, jump: rb.bot.controlState.jump }).to.deep.equal({ writes: [], jump: true })
    })
  })

  describe('R6: a route asked for while fall recovery starts an episode', () => {
    /** A hosting bot falling from y 20 in 'recover' mode with a bucket in slot 14; `asking` gets the bot's reads. */
    function falling (): { bot: DriveableBot, pf: Pathfinder, inRoute: string[] } {
      const world = flat()
      const bot = makeDriveableBot(world, new Vec3(0.5, 20, 0.5))
      Object.assign(bot.physics, { playerHalfWidth: 0.3, playerHeight: 1.8 })
      bot.entity.onGround = false
      bot.loadPlugin(createPathfinder({ physicsFactory: () => makeFakePhysics(world, bot), ...ROUTE_OPTIONS }) as unknown as (b: unknown) => void)
      const pf = (bot as unknown as { pathfinder: Pathfinder }).pathfinder
      pf.setMovements(applyProfile(new Movements(bot as never) as never) as unknown as Movements)
      const slots: Array<{ slot: number, name: string } | null> = new Array(46).fill(null)
      slots[14] = bucketAt(14)
      const inRoute: string[] = []
      const note = (what: string): void => { if (pf.openRoute !== null) inRoute.push(what) }
      const set = bot.setControlState
      bot.setControlState = (k, v) => { note(`key ${k} ${String(v)}`); set(k, v) }
      const look = bot.look
      bot.look = async (yaw, pitch, force) => { note('look'); await look(yaw, pitch, force) }
      Object.assign(bot, {
        inventory: { slots, items: () => slots.filter(s => s !== null) },
        currentWindow: null,
        clickWindow: async (slot: number, button: number) => {
          note(`click ${slot} ${button}`)
          const a = slots[slot]; const b = slots[36 + button]
          slots[slot] = b; slots[36 + button] = a
        },
        setQuickBarSlot: (i: number) => { note(`held ${i}`) },
        activateItem: () => { note('use_item') }
      })
      pf.fallRecovery.mode = 'recover'
      return { bot, pf, inRoute }
    }

    /** Asks for a route from `hook` while the fall goes on, until one opens or 200 ticks pass; then ends it. */
    async function askDuring (bot: DriveableBot, pf: Pathfinder, arm: (ask: () => void) => void): Promise<string[]> {
      const h = host()
      const codes: string[] = []
      let admitted = false
      arm(() => {
        if (admitted || codes.length > 50) return
        pf.followRoute(h).then(() => {}, (e: RouteRefusedError) => { codes.push(e.code) })
        if (pf.openRoute !== null) admitted = true
      })
      for (let i = 0; i < 200 && !admitted; i++) bot.tick()
      for (let i = 0; i < 5; i++) bot.tick()
      h.finish()
      await flush()
      return [...new Set(codes)].concat(admitted ? ['admitted'] : [])
    }

    it('from a blockAt the guard\'s fall detection reads: no recovery write lands in a route', async () => {
      const { bot, pf, inRoute } = falling()
      const codes = await askDuring(bot, pf, (ask) => {
        const real = bot.blockAt
        // Only the read of the detection itself, after the guard's check for an open route.
        bot.blockAt = (pos: Vec3, extra?: boolean) => { if (new Error().stack?.includes('maybeStart') === true) ask(); return real(pos, extra) }
      })
      expect({ inRoute, asked: codes.length > 0 }).to.deep.equal({ inRoute: [], asked: true })
    })

    it('from the held-slot read as the episode begins: no recovery write lands in a route', async () => {
      const { bot, pf, inRoute } = falling()
      let slot = 0
      const codes = await askDuring(bot, pf, (ask) => {
        Object.defineProperty(bot, 'quickBarSlot', { get () { ask(); return slot }, set (v: number) { slot = v }, configurable: true })
      })
      expect({ inRoute, asked: codes.length > 0 }).to.deep.equal({ inRoute: [], asked: true })
    })
  })

  describe('R7: a route asked for from a callback of the eager first solve or of setMovements', () => {
    it('an exclusion callback of the first slice that clears the goal opens no route: the slice never runs in one', async () => {
      const rb = makeRouteBot(flat(), new Vec3(0.4, 0, 0.5))
      const h = host()
      let going: Promise<unknown> | null = null
      let inRoute = 0
      const movements = rb.pf.movements as unknown as { exclusionAreasStep: Array<(b: unknown) => number> }
      movements.exclusionAreasStep.push(() => {
        if (rb.pf.openRoute !== null) inRoute++
        if (going === null) {
          rb.pf.setGoal(null)
          going = rb.pf.followRoute(h).then(() => 'admitted', (e: { code?: string }) => e.code)
        }
        return 0
      })
      rb.pf.setMovements(rb.pf.movements)
      rb.pf.setGoal(new GoalBlock(8, 0, 0))
      const open = rb.pf.openRoute
      h.finish()
      expect({ asked: going !== null, how: await going, runs: h.runs, open, inRoute }).to.deep.equal({ asked: true, how: 'pf_busy', runs: 0, open: null, inRoute: 0 })
    })

    it('a logger callback of setMovements opens no route: its snapshot warming never runs in one', async () => {
      const h = host()
      let going: Promise<unknown> | null = null
      let rb: RouteBot | null = null
      const options = { ...ROUTE_OPTIONS, logger: { warn: () => { if (going === null && rb !== null) going = rb.pf.followRoute(h).then(() => 'admitted', (e: { code?: string }) => e.code) } } }
      rb = makeRouteBot(flat(), new Vec3(0.4, 0, 0.5), options)
      const bot = rb.bot
      // A profile that warns about an option it ignores, every time.
      class Warning extends Movements {
        assertSupported (warn: (m: string) => void = console.warn): void { warn('an option this planner ignores') }
      }
      const world = bot.world as { getColumn: (...a: unknown[]) => unknown }
      const getColumn = world.getColumn
      let readsInRoute = 0
      world.getColumn = function (this: unknown, ...a: unknown[]) {
        if (rb?.pf.openRoute !== null) readsInRoute++
        return getColumn.apply(this, a)
      }
      rb.pf.setMovements(applyProfile(new Warning(bot as never) as never) as unknown as Movements)
      world.getColumn = getColumn
      h.finish()
      expect({ asked: going !== null, how: await going, runs: h.runs, readsInRoute }).to.deep.equal({ asked: true, how: 'pf_busy', runs: 0, readsInRoute: 0 })
    })
  })

  describe('R8: a dig given up on whose mineflayer dig still runs', () => {
    it('refuses a route pf_busy until that dig settles, so its write never lands in a route', async () => {
      const world = flat()
      world.fill(1, 0, 0, 1, 0, 0, STONE)
      const bot = makeDriveableBot(world, new Vec3(0.5, 0, 0.5))
      Object.assign(bot.physics, { playerHalfWidth: 0.3, playerHeight: 1.8 })
      let go: () => void = () => {}
      let entered = false
      const writes: Array<number | null> = []
      let pf: Pathfinder | null = null
      // A mineflayer dig that neither stopDigging nor its own timer settles: it finishes later, and writes then.
      Object.assign(bot, {
        dig: async () => {
          entered = true
          await new Promise<void>(resolve => { go = resolve })
          writes.push(pf?.openRoute ?? null)
        },
        digTime: () => 10
      })
      bot.loadPlugin(createPathfinder({ physicsFactory: () => makeFakePhysics(world, bot), ...ROUTE_OPTIONS }) as unknown as (b: unknown) => void)
      pf = (bot as unknown as { pathfinder: Pathfinder }).pathfinder
      pf.setMovements(applyProfile(new Movements(bot as never) as never) as unknown as Movements)
      const pump = setInterval(() => { bot.tick() }, 5)
      try {
        const cancel = new AbortController()
        const digging = pf.dig(new Vec3(1, 0, 0), { approach: false, signal: cancel.signal, pacing: 'none' } as never).then(() => 'done', (e: Error) => e.name)
        for (let i = 0; i < 400 && !entered; i++) await new Promise(resolve => setTimeout(resolve, 5))
        expect(entered, 'bot.dig started').to.equal(true)
        cancel.abort()
        await digging
        // The swing's own timeout (10 ms + its 2 s slack) runs out too.
        await new Promise(resolve => setTimeout(resolve, 2300))
      } finally {
        clearInterval(pump)
      }
      const h = host()
      const going = pf.followRoute(h).then(() => 'admitted', (e: { code?: string }) => e.code)
      go()
      await flush()
      h.finish()
      expect({ how: await going, writes }).to.deep.equal({ how: 'pf_busy', writes: [null] })
    })
  })

  describe('R8b: a timed-out dig whose chunk unloaded under mineflayer\'s finish', () => {
    /** Digs stone at (1,0,0) with pf.dig on a route bot whose bot.dig `install` sets up; returns the dig's outcome. */
    async function digThenAsk (install: (bot: DriveableBot) => void, options: PathfinderOptions = ROUTE_OPTIONS): Promise<{ bot: DriveableBot, pf: Pathfinder, dig: string }> {
      const world = flat()
      world.fill(1, 0, 0, 1, 0, 0, STONE)
      const bot = makeDriveableBot(world, new Vec3(0.5, 0, 0.5))
      Object.assign(bot.physics, { playerHalfWidth: 0.3, playerHeight: 1.8 })
      install(bot)
      bot.loadPlugin(createPathfinder({ physicsFactory: () => makeFakePhysics(world, bot), ...options }) as unknown as (b: unknown) => void)
      const pf = (bot as unknown as { pathfinder: Pathfinder }).pathfinder
      pf.setMovements(applyProfile(new Movements(bot as never) as never) as unknown as Movements)
      const pump = setInterval(() => { bot.tick() }, 5)
      let dig = ''
      try {
        dig = await pf.dig(new Vec3(1, 0, 0), { approach: false, pacing: 'none', retries: 1 } as never)
          .then(() => 'done', (e: Error & { code?: string }) => `${e.code ?? e.name}: ${/dig timed out/.test(e.message) ? 'timed out' : e.message}`)
      } finally {
        clearInterval(pump)
      }
      return { bot, pf, dig }
    }

    /** Mineflayer's dig on a column that is gone: FINISH sent and target cleared in 10 ms, its block update listener
     * left waiting, the promise never settling. */
    function lostDig (bot: DriveableBot): (block: { position: Vec3 }) => Promise<void> {
      const b = bot as unknown as { targetDigBlock: unknown, lastDigTime: unknown }
      b.targetDigBlock = null
      b.lastDigTime = null
      return (block) => {
        // Named as mineflayer's own.
        bot.on(`blockUpdate:${block.position.toString()}` as never, function onBlockUpdate () {} as never)
        b.targetDigBlock = block
        setTimeout(() => { b.targetDigBlock = null; b.lastDigTime = performance.now() }, 10)
        return new Promise(() => {})
      }
    }

    it('lets the count go once mineflayer has finished the dig and holds no target, so routes are admitted', async () => {
      const { bot, pf, dig } = await digThenAsk((bot) => {
        Object.assign(bot, {
          dig: lostDig(bot),
          stopDigging: () => {},
          digTime: () => 10
        })
      })
      expect({ dig, running: reach.opsRunning(bot), how: await ask(pf) })
        .to.deep.equal({ dig: 'DigFailed: timed out', running: false, how: 'admitted' })
    })

    it('a foreign dig its start cancelled settles nothing, of another block or of the same: the count still goes', async () => {
      const out: unknown[] = []
      for (const at of [new Vec3(5, 0, 5), new Vec3(1, 0, 0)]) {
        const { bot, pf, dig } = await digThenAsk((bot) => {
          const raw = lostDig(bot)
          Object.assign(bot, {
            dig: (block: { position: Vec3 }) => {
              // Another consumer's dig, cancelled by this start.
              bot.emit('diggingAborted', { position: at })
              return raw(block)
            },
            stopDigging: () => {},
            digTime: () => 10
          })
        })
        out.push({ dig, running: reach.opsRunning(bot), how: await ask(pf) })
      }
      expect(out).to.deep.equal([
        { dig: 'DigFailed: timed out', running: false, how: 'admitted' },
        { dig: 'DigFailed: timed out', running: false, how: 'admitted' }
      ])
    })

    it('keeps counting a bot.dig wrapper that has not started this dig yet while a foreign dig ends', async () => {
      let go: () => void = () => {}
      const { bot, pf, dig } = await digThenAsk((bot) => {
        const raw = lostDig(bot)
        const b = bot as unknown as { targetDigBlock: unknown, lastDigTime: unknown }
        Object.assign(bot, {
          // Queued behind another plugin's dig, which ends elsewhere meanwhile.
          dig: async (block: { position: Vec3 }) => {
            b.targetDigBlock = { position: new Vec3(5, 0, 5) }
            setTimeout(() => {
              b.targetDigBlock = null
              b.lastDigTime = performance.now()
              bot.emit('diggingCompleted', { position: new Vec3(5, 0, 5) })
            }, 10)
            await new Promise<void>(resolve => { go = resolve })
            return await raw(block)
          },
          stopDigging: () => {},
          digTime: () => 10
        })
      })
      expect({ dig, running: reach.opsRunning(bot), how: await ask(pf) })
        .to.deep.equal({ dig: 'DigFailed: timed out', running: true, how: 'pf_busy' })
      go()
    })

    it('keeps counting a bot.dig wrapper whose mineflayer dig is of another block', async () => {
      const { bot, pf, dig } = await digThenAsk((bot) => {
        const raw = lostDig(bot)
        Object.assign(bot, {
          // Re-aimed: digs the block under its cursor instead.
          dig: async () => await raw({ position: new Vec3(2, 0, 0) }),
          stopDigging: () => {},
          digTime: () => 10
        })
      })
      expect({ dig, running: reach.opsRunning(bot), how: await ask(pf) })
        .to.deep.equal({ dig: 'DigFailed: timed out', running: true, how: 'pf_busy' })
    })

    it('with mineflayer\'s own digging plugin: no packet after the release, and routes are admitted', async () => {
      const packets: number[] = []
      const { bot, pf, dig } = await digThenAsk((bot) => {
        const require = createRequire(import.meta.url)
        const inject = require('mineflayer/lib/plugins/digging.js') as (b: unknown) => void
        Object.assign(bot, {
          _client: Object.assign(new EventEmitter(), { write: (name: string, data: { status: number }) => { if (name === 'block_dig') packets.push(data.status) } }),
          swingArm: () => {},
          // The column is gone: the world write emits no blockUpdate.
          _updateBlockState: () => {}
        })
        inject(bot)
        Object.assign(bot, { digTime: () => 10 })
      })
      const sent = packets.length
      await new Promise(resolve => setTimeout(resolve, 50))
      expect({ dig, running: reach.opsRunning(bot), how: await ask(pf), packets, late: packets.length - sent })
        .to.deep.equal({ dig: 'DigFailed: timed out', running: false, how: 'admitted', packets: [0, 2], late: 0 })
    })

    it('with mineflayer\'s own digging plugin: a world switch after the finish drops its wait, and routes are still admitted', async () => {
      const packets: number[] = []
      const { bot, pf, dig } = await digThenAsk((bot) => {
        const require = createRequire(import.meta.url)
        const inject = require('mineflayer/lib/plugins/digging.js') as (b: unknown) => void
        // Mineflayer's switchWorld: every sole blockUpdate listener gets (null, null) and is removed.
        const switchWorld = (): void => {
          for (const name of bot.eventNames()) {
            const ls = bot.listeners(name)
            if (typeof name === 'string' && name.startsWith('blockUpdate:') && ls.length === 1) {
              bot.emit(name as never, null as never, null as never)
              bot.off(name as never, ls[0] as never)
            }
          }
        }
        Object.assign(bot, {
          _client: Object.assign(new EventEmitter(), {
            write: (name: string, data: { status: number }) => {
              if (name !== 'block_dig') return
              packets.push(data.status)
              if (data.status === 2) setTimeout(switchWorld, 200)
            }
          }),
          swingArm: () => {},
          _updateBlockState: () => {}
        })
        inject(bot)
        Object.assign(bot, { digTime: () => 10 })
      })
      expect({ dig, running: reach.opsRunning(bot), how: await ask(pf), packets })
        .to.deep.equal({ dig: 'DigFailed: timed out', running: false, how: 'admitted', packets: [0, 2] })
    })

    it('keeps counting a wrapper whose own block-update listener outlasts mineflayer\'s settled dig', async () => {
      const out: unknown[] = []
      // A rollback watcher of the wrapper's, named or not: neither is mineflayer's wait.
      for (const watcher of [function onRollback () {}, () => {}]) {
        let wrapped: Promise<void> | null = null
        const { bot, pf, dig } = await digThenAsk((bot) => {
          const b = bot as unknown as { targetDigBlock: unknown, lastDigTime: unknown }
          b.targetDigBlock = null
          b.lastDigTime = null
          const raw = (block: unknown): Promise<void> => {
            b.targetDigBlock = block
            return new Promise(resolve => setTimeout(() => { b.targetDigBlock = null; b.lastDigTime = performance.now(); resolve() }, 10))
          }
          Object.assign(bot, {
            dig: (block: { position: Vec3 }) => {
              wrapped = raw(block).then(async () => {
                bot.on(`blockUpdate:${block.position.toString()}` as never, watcher as never)
                await new Promise(resolve => setTimeout(resolve, 2500))
              })
              return wrapped
            },
            stopDigging: () => {},
            digTime: () => 10
          })
        })
        out.push({ dig, running: reach.opsRunning(bot), how: await ask(pf) })
        await wrapped
      }
      expect(out).to.deep.equal([
        { dig: 'DigFailed: timed out', running: true, how: 'pf_busy' },
        { dig: 'DigFailed: timed out', running: true, how: 'pf_busy' }
      ])
    })

    it('keeps counting a bot.dig wrapper still at work after mineflayer\'s own dig settled, until it settles', async () => {
      const writes: string[] = []
      let wrapped: Promise<void> | null = null
      const { bot, pf, dig } = await digThenAsk((bot) => {
        const b = bot as unknown as { targetDigBlock: unknown, lastDigTime: unknown }
        b.targetDigBlock = null
        b.lastDigTime = null
        // Mineflayer's dig, finished and settled in 10 ms.
        const raw = (block: unknown): Promise<void> => {
          b.targetDigBlock = block
          return new Promise(resolve => setTimeout(() => {
            b.targetDigBlock = null
            b.lastDigTime = performance.now()
            bot.emit('diggingCompleted', block)
            resolve()
          }, 10))
        }
        Object.assign(bot, {
          // A wrapper installed before pf: it puts the held item back past pf's own timeout.
          dig: (block: unknown) => {
            wrapped = raw(block).then(async () => {
              await new Promise(resolve => setTimeout(resolve, 2500))
              writes.push('equip')
            })
            return wrapped
          },
          stopDigging: () => {},
          digTime: () => 10
        })
      })
      const during = { dig, running: reach.opsRunning(bot), how: await ask(pf), writes: [...writes] }
      await wrapped
      await flush()
      expect({ during, running: reach.opsRunning(bot), how: await ask(pf), writes })
        .to.deep.equal({
          during: { dig: 'DigFailed: timed out', running: true, how: 'pf_busy', writes: [] },
          running: false,
          how: 'admitted',
          writes: ['equip']
        })
    })

    it('reads no dig bookkeeping on a default instance, and a throwing getter only keeps a hosting one counted', async () => {
      /** Mineflayer's dig state as getters that throw, and a raw dig that never settles. */
      const throwing = (reads: string[]) => (bot: DriveableBot): void => {
        for (const k of ['targetDigBlock', 'lastDigTime']) {
          Object.defineProperty(bot, k, { configurable: true, get: () => { reads.push(k); throw new Error(`${k} getter`) } })
        }
        Object.assign(bot, { dig: () => new Promise(() => {}), stopDigging: () => {}, digTime: () => 10 })
      }
      const plain: string[] = []
      const def = await digThenAsk(throwing(plain), DEFAULT)
      const hosted: string[] = []
      const host = await digThenAsk(throwing(hosted))
      expect({ def: def.dig, plain, host: host.dig, read: hosted.length > 0, running: reach.opsRunning(host.bot), how: await ask(host.pf) })
        .to.deep.equal({ def: 'DigFailed: timed out', plain: [], host: 'DigFailed: timed out', read: true, running: true, how: 'pf_busy' })
    })
  })

  describe('R9: an auto-eat adapter that throws when dispose holds it or a route\'s end lets it go', () => {
    /** A hosting route bot with the bundled adapter, a route open on a script host of 40 wait ticks. */
    function eatingRoute (): { rb: RouteBot, going: Promise<unknown>, ends: number[] } {
      const rb = makeRouteBot(flat(), new Vec3(0.4, 0, 0.5), { ...ROUTE_OPTIONS, logger: { warn: () => {} } })
      Object.assign(rb.bot, { food: 20, autoEat: { isEating: false, disableAuto: () => {}, enableAuto: () => {}, eat: async () => {} } })
      rb.bot.loadPlugin(autoEatIntegration({ checkEveryTicks: 1 }) as unknown as (b: unknown) => void)
      const ends: number[] = []
      rb.bot.on('pathfinder:route_end' as never, ((e: { route: number }) => { ends.push(e.route) }) as never)
      const going = rb.pf.followRoute(scriptHost(rb.port, times(5, { keys: {}, step: { i: 0, kind: 'level', phase: 'wait' } })))
        .then((v) => v, (e: unknown) => e instanceof Error ? e.message : e)
      return { rb, going, ends }
    }

    it('a resume() that throws neither suppresses route_end nor replaces run\'s outcome', async () => {
      const { rb, going, ends } = eatingRoute()
      const ae = (rb.bot as unknown as { pathfinderAutoEat: { resume: () => void } }).pathfinderAutoEat
      ae.resume = () => { throw new Error('resume') }
      rb.tick(2)
      ;(rb.pf as unknown as { dispose: () => void }).dispose()
      rb.tick(6)
      const outcome = await going
      await flush()
      expect({ outcome, ends }).to.deep.equal({ outcome: { ok: false, reason: 'aborted' }, ends: [1] })
    })

    it('a getter or a suspend() that throws does not cut dispose short', async () => {
      for (const how of ['getter', 'suspend'] as const) {
        const { rb, going, ends } = eatingRoute()
        const ae = (rb.bot as unknown as { pathfinderAutoEat: { suspend: () => void } }).pathfinderAutoEat
        if (how === 'getter') Object.defineProperty(rb.bot, 'pathfinderAutoEat', { get () { throw new Error('getter') }, configurable: true })
        else ae.suspend = () => { throw new Error('suspend') }
        rb.tick(2)
        let thrown: unknown = null
        try { (rb.pf as unknown as { dispose: () => void }).dispose() } catch (e) { thrown = e }
        rb.tick(6)
        const outcome = await going
        await flush()
        expect({ how, thrown, gone: (rb.bot as unknown as { pathfinder?: unknown }).pathfinder === undefined, outcome, ends })
          .to.deep.equal({ how, thrown: null, gone: true, outcome: { ok: false, reason: 'aborted' }, ends: [1] })
      }
    })
  })

  describe('R12: auto-eat while a disposed instance\'s route is still open', () => {
    it('an adapter installed after the dispose takes no bite until the route has closed', async () => {
      const rb = makeRouteBot(flat(), new Vec3(0.4, 0, 0.5))
      const pf = rb.pf
      const bites: Array<number | null> = []
      Object.assign(rb.bot, { food: 10, autoEat: { isEating: false, disableAuto: () => {}, enableAuto: () => {}, eat: async () => { bites.push(pf.openRoute); Object.assign(rb.bot, { food: 20 }) } } })
      const going = pf.followRoute(scriptHost(rb.port, times(8, { keys: {}, step: { i: 0, kind: 'level', phase: 'wait' } })))
      rb.tick(2)
      ;(pf as unknown as { dispose: () => void }).dispose()
      rb.bot.loadPlugin(autoEatIntegration({ checkEveryTicks: 1 }) as unknown as (b: unknown) => void)
      rb.tick(3)
      await flush()
      const during = [...bites]
      rb.tick(6)
      await going.catch(() => {})
      rb.tick(2)
      await flush()
      expect({ during, after: bites }).to.deep.equal({ during: [], after: [null] })
    })

    it('an explicit eatNow() waits for that route to close too: it eats nothing and says so', async () => {
      const rb = makeRouteBot(flat(), new Vec3(0.4, 0, 0.5))
      const pf = rb.pf
      const bites: Array<number | null> = []
      Object.assign(rb.bot, { food: 20, autoEat: { isEating: false, disableAuto: () => {}, enableAuto: () => {}, eat: async () => { bites.push(pf.openRoute) } } })
      rb.bot.loadPlugin(autoEatIntegration({ checkEveryTicks: 1 }) as unknown as (b: unknown) => void)
      const going = pf.followRoute(scriptHost(rb.port, times(8, { keys: {}, step: { i: 0, kind: 'level', phase: 'wait' } })))
      rb.tick(2)
      ;(pf as unknown as { dispose: () => void }).dispose()
      const ae = (rb.bot as unknown as { pathfinderAutoEat: { eatNow: () => Promise<boolean> } }).pathfinderAutoEat
      const ate = await ae.eatNow()
      rb.tick(8)
      await going.catch(() => {})
      const later = await ae.eatNow()
      expect({ ate, later, bites }).to.deep.equal({ ate: false, later: true, bites: [null] })
    })
  })

  describe('R10: the signal option', () => {
    it('a plain object spread from a real signal is a TypeError, before anything opens', async () => {
      const { pf } = setup(flat())
      const fake = { ...new AbortController().signal, aborted: false, addEventListener () {}, removeEventListener () {} }
      const h = host()
      let error: unknown = null
      try {
        const going = pf.followRoute(h, { signal: fake as unknown as AbortSignal })
        h.finish()
        await going
      } catch (e) { error = e }
      expect({ type: error instanceof TypeError, runs: h.runs }).to.deep.equal({ type: true, runs: 0 })
    })

    it('a reason getter that throws still aborts the host, and throws nothing out of the process', async () => {
      const { pf } = setup(flat())
      const theirs = process.listeners('uncaughtException')
      process.removeAllListeners('uncaughtException')
      const seen: string[] = []
      const count = (e: Error): void => { seen.push(e.message) }
      process.on('uncaughtException', count)
      const ac = new AbortController()
      Object.defineProperty(ac.signal, 'reason', { get () { throw new Error('reason getter') }, configurable: true })
      let hostSignal: AbortSignal | null = null
      let done: () => void = () => {}
      const going = pf.followRoute({
        run: async (s: AbortSignal) => { hostSignal = s; await new Promise<void>(resolve => { done = resolve }); return { ok: true } },
        step: (): RouteStepInfo | null => null
      }, { signal: ac.signal })
      try {
        ac.abort(new Error('caller stops'))
        await new Promise(resolve => setTimeout(resolve, 10))
      } finally {
        process.removeListener('uncaughtException', count)
        for (const l of theirs) process.on('uncaughtException', l)
      }
      const aborted = (hostSignal as AbortSignal | null)?.aborted
      done()
      await going.catch(() => {})
      expect({ seen, aborted }).to.deep.equal({ seen: [], aborted: true })
    })

    it('a signal aborted by a getter admission reads (the owner\'s sneak) refuses the route aborted', async () => {
      const world = flat()
      world.fill(13, 0, -1, 13, 8, -1, STONE)
      world.fill(13, 0, 0, 13, 8, 0, LADDER_DRY)
      const { bot, pf } = setup(world)
      pf.setGoal(new GoalBlock(12, 0, 0))
      for (let i = 0; i < 8; i++) bot.tick()
      bot.frozen = true
      bot.entity.position.set(13.5, 2, 0.5)
      bot.entity.onGround = false
      bot.entity.velocity.set(0, 0, 0)
      pf.stop()
      bot.tick()
      bot.entity.position.set(5.5, 0, 0.5)
      bot.entity.onGround = true
      bot.setControlState('sneak', false)
      for (let i = 0; i < 3; i++) bot.tick()
      const ac = new AbortController()
      const real = bot.controlState
      bot.controlState = new Proxy(real, {
        get (target, key) {
          if (key === 'sneak') ac.abort(new Error('caller stops'))
          return Reflect.get(target, key)
        }
      })
      let hostAbortedAtRun: boolean | null = null
      const code = await pf.followRoute({ run: async (s: AbortSignal) => { hostAbortedAtRun = s.aborted; return { ok: true } }, step: () => null }, { signal: ac.signal })
        .then(() => 'admitted', (e: { code?: string }) => e.code)
      bot.controlState = real
      expect({ code, hostAbortedAtRun }).to.deep.equal({ code: 'aborted', hostAbortedAtRun: null })
    })
  })

  describe('R11: a put-back click the server rejects (tests after implementation B)', () => {
    /** A bucket in main slot 14; the first click (staging or the episode's swap) lands, every later one is refused. */
    async function rejected (planned: boolean): Promise<{ bot: DriveableBot, pf: Pathfinder, slots: Array<{ slot: number } | null>, warnings: string[], clicks: () => number, swap: () => void }> {
      const warnings: string[] = []
      const opts = { ...ROUTE_OPTIONS, logger: { warn: (s: string) => { warnings.push(s) } } }
      const { bot, pf } = planned ? setup(ledge(), opts, new Vec3(0.5, 14, 0.5)) : setup(flat(), opts, new Vec3(0.5, 20, 0.5))
      const slots: Array<{ slot: number } | null> = new Array(46).fill(null)
      slots[14] = bucketAt(14)
      const swap = (): void => {
        const item = slots[14] ?? slots[36]!
        item.slot = slots[14] !== null ? 36 : 14
        slots[14] = item.slot === 14 ? item : null
        slots[36] = item.slot === 36 ? item : null
      }
      let clicks = 0
      Object.assign(bot, {
        quickBarSlot: 0,
        currentWindow: null,
        inventory: { slots, items: () => slots.filter(Boolean) },
        clickWindow: async () => {
          if (++clicks === 1) swap()
          else throw new Error('server refused')
        },
        activateItem: () => {},
        setQuickBarSlot: () => {}
      })
      pf.fallRecovery.mode = 'recover'
      if (planned) {
        pf.movements.maxClutchDropDown = 30
        pf.setGoal(new GoalBlock(4, 2, 0))
        for (let i = 0; i < 300 && slots[36] === null; i++) {
          bot.tick()
          await flush()
        }
        pf.stop()
        for (let i = 0; i < 3; i++) bot.tick()
        pf.fallRecovery.mode = 'off'
        bot.tick()
      } else {
        bot.entity.onGround = false
        for (let i = 0; i < 200 && clicks < 2; i++) bot.tick()
      }
      await flush()
      expect(clicks, 'the put-back was sent').to.equal(2)
      return { bot, pf, slots, warnings, clicks: () => clicks, swap }
    }

    for (const planned of [true, false]) {
      const after = planned ? 'an unused staging' : 'a recovery'
      it(`after ${after}: warns, refuses fall_staged while the slot is unchanged, admits once it is put back by hand`, async () => {
        const { bot, pf, warnings, clicks, swap } = await rejected(planned)
        const pending = await ask(pf)
        bot.tick()
        const still = await ask(pf)
        swap()
        bot.tick()
        expect({ pending, still, warned: warnings.some(s => s.includes('server refused')), after: await ask(pf), clicks: clicks() })
          .to.deep.equal({ pending: 'fall_staged', still: 'fall_staged', warned: true, after: 'admitted', clicks: 2 })
      })
    }

    it('admits once the slot holds anything else, not only the old item (the owner emptied the bucket)', async () => {
      const { bot, pf, slots } = await rejected(true)
      expect(await ask(pf)).to.equal('fall_staged')
      const empty = new Item((mcData.itemsByName as Record<string, { id: number }>).bucket.id, 1)
      empty.slot = 36
      slots[36] = empty
      bot.tick()
      expect(await ask(pf)).to.equal('admitted')
    })
  })

  describe('R14: the route harness', () => {
    it('records pf\'s block, item and hand calls and direct slot and held-slot writes as strays', async () => {
      const rb = makeRouteBot(flat(), new Vec3(0.5, 0, 0.5))
      const b = rb.bot as unknown as Record<string, (...a: unknown[]) => unknown> & { quickBarSlot: number, inventory: { slots: unknown[] } }
      const calls = ['activateBlock', 'placeBlock', 'dig', 'swingArm', 'activateItem', 'deactivateItem', 'consume', 'toss', 'tossStack']
      expect(calls.map(c => typeof b[c])).to.deep.equal(calls.map(() => 'function'))
      for (const c of calls) await Promise.resolve(b[c]({ position: new Vec3(1, -1, 0), name: 'stone' })).catch(() => {})
      b.quickBarSlot = 5
      b.inventory.slots[38] = null
      expect(rb.strays.map(s => s.replace(/\(.*\)$/, '()'))).to.deep.equal([
        ...calls.map(c => `tick 0: ${c}()`), 'tick 0: quickBarSlot = 5', 'tick 0: inventory.slots[38] = null'
      ])
      expect(b.quickBarSlot).to.equal(5)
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
