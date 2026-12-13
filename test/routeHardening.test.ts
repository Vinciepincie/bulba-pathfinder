// Route hosting edge cases found in the merge review: each `it` names its finding (M1 to M21) and asserts what the
// route contract promises. pf writes nothing in a route, refuses one it cannot stand aside for, and tells every end.
import { EventEmitter } from 'node:events'
import { expect } from 'chai'
import { Vec3 } from 'vec3'
import prismarineItem from 'prismarine-item'
import { createPathfinder } from '../src/plugin.js'
import { Movements } from '../src/movements.js'
import { GoalBlock } from '../src/goals.js'
import { autoEatIntegration } from '../src/integrations/autoEat.js'
import { VoxelWorld, STONE, WATER, LADDER_DRY, applyProfile, mcData } from './helpers/voxelWorld.js'
import { makeDriveableBot, makeFakePhysics } from './helpers/fakeBot.js'
import type { DriveableBot } from './helpers/fakeBot.js'
import { flush, keepSharedWarn, makeRouteBot, scriptHost, times, ROUTE_OPTIONS } from './helpers/routeBot.js'
import type { Pathfinder, RouteHost, RouteRefusedError, RouteStepInfo } from '../src/api.js'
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

/** Counts key writes and body changes from here on. */
function spyWrites (bot: DriveableBot): { count: () => number, restore: () => void } {
  let n = 0
  const set = bot.setControlState
  const clear = bot.clearControlStates
  const pos = bot.entity.position.clone()
  const vel = bot.entity.velocity.clone()
  bot.setControlState = (k, v) => { n++; set(k, v) }
  bot.clearControlStates = () => { n++; clear() }
  return {
    count: () => n + (bot.entity.position.equals(pos) ? 0 : 1) + (bot.entity.velocity.equals(vel) ? 0 : 1),
    restore: () => { bot.setControlState = set; bot.clearControlStates = clear }
  }
}

const Item = (prismarineItem as unknown as (v: string) => new (type: number, count: number) => { slot: number, name: string })(mcData.version.minecraftVersion as string)
const bucketAt = (slot: number): { slot: number, name: string } => {
  const b = new Item((mcData.itemsByName as Record<string, { id: number }>).water_bucket.id, 1)
  b.slot = slot
  return b
}

describe('route hosting: merge review cases', function () {
  this.timeout(30000)
  // Some cases give pf a logger, which replaces the shared worker host's warn.
  keepSharedWarn()

  describe('M1: a climb hold whose sneak someone else let go of', () => {
    /** pf stops on a ladder (its climb hold sneaks); the owner takes the body off it and lets go of sneak. */
    function climbHoldThenOwner (): { bot: DriveableBot, pf: Pathfinder } {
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
      expect(bot.controlState.sneak).to.equal(true)
      bot.entity.position.set(5.5, 0, 0.5)
      bot.entity.onGround = true
      bot.setControlState('sneak', false)
      for (let i = 0; i < 3; i++) bot.tick()
      return { bot, pf }
    }

    /** Route 1, admitted, ends with the owner's sneak down (a builder's edge sneak). */
    async function routeEndingSneaking (bot: DriveableBot, pf: Pathfinder): Promise<void> {
      const h = host(() => { bot.setControlState('sneak', true) })
      const going = pf.followRoute(h)
      expect(h.runs).to.equal(1)
      h.finish()
      await going
      await flush()
      expect(bot.controlState.sneak).to.equal(true)
    }

    it('admits route 2 after route 1 ended sneaking', async () => {
      const { bot, pf } = climbHoldThenOwner()
      await routeEndingSneaking(bot, pf)
      bot.tick()
      expect(await ask(pf)).to.equal('admitted')
    })

    it('an interrupt granted between routes writes nothing to the owner\'s sneaking body', async () => {
      const { bot, pf } = climbHoldThenOwner()
      await routeEndingSneaking(bot, pf)
      bot.entity.velocity.set(0.05, 0, 0.02)
      const spy = spyWrites(bot)
      const asked = pf.interrupt('test')
      bot.tick()
      const handle = await asked
      spy.restore()
      expect({ active: handle.active, sneak: bot.controlState.sneak, writes: spy.count() }).to.deep.equal({ active: true, sneak: true, writes: 0 })
      handle.release()
    })

    it('a death between routes keeps the owner\'s sneak', async () => {
      const { bot, pf } = climbHoldThenOwner()
      await routeEndingSneaking(bot, pf)
      bot.emit('death')
      expect(bot.controlState.sneak).to.equal(true)
    })
  })

  describe('M3: a route asked for from inside a recovery\'s last writes', () => {
    it('is refused pf_busy from the restore click\'s inventory event, so no guard write lands in a route', async () => {
      const world = flat()
      const bot = makeDriveableBot(world, new Vec3(0.5, 20, 0.5))
      Object.assign(bot.physics, { playerHalfWidth: 0.3, playerHeight: 1.8 })
      bot.entity.onGround = false
      bot.loadPlugin(createPathfinder({ physicsFactory: () => makeFakePhysics(world, bot), ...ROUTE_OPTIONS }) as unknown as (b: unknown) => void)
      const pf = (bot as unknown as { pathfinder: Pathfinder }).pathfinder
      pf.setMovements(applyProfile(new Movements(bot as never) as never) as unknown as Movements)
      const slots: Array<{ slot: number, name: string } | null> = new Array(46).fill(null)
      slots[14] = bucketAt(14)
      const inv = Object.assign(new EventEmitter(), { slots, items: () => slots.filter(s => s !== null) })
      const inRoute: string[] = []
      const h = host()
      let clicks = 0
      let code = ''
      Object.assign(bot, {
        inventory: inv,
        quickBarSlot: 0,
        currentWindow: null,
        // As mineflayer on 1.17 and newer: the slots change and updateSlot fires synchronously, then the packet goes.
        clickWindow: async (slot: number, button: number, mode: number) => {
          clicks++
          const a = slots[slot]; const b = slots[36 + button]
          slots[slot] = b; slots[36 + button] = a
          if (a !== null) a.slot = 36 + button
          if (b !== null) b.slot = slot
          inv.emit('updateSlot', slot)
          if (pf.openRoute !== null) inRoute.push(`window_click ${slot},${button},${mode}`)
        },
        setQuickBarSlot: (i: number) => {
          if (pf.openRoute !== null) inRoute.push(`held_item_slot ${i}`)
          ;(bot as unknown as { quickBarSlot: number }).quickBarSlot = i
        },
        activateItem: () => { if (pf.openRoute !== null) inRoute.push('use_item') }
      })
      pf.fallRecovery.mode = 'recover'
      // The second click is the restore in the recovery's finish: a listener there asks for a route.
      inv.on('updateSlot', () => {
        if (clicks !== 2 || code !== '') return
        code = 'asked'
        pf.followRoute(h).then(() => { code = 'admitted' }, (e: RouteRefusedError) => { code = e.code })
      })
      let finished = false
      bot.on('pathfinder:fall_finish' as never, () => { finished = true })
      for (let i = 0; i < 200 && !finished; i++) bot.tick()
      if (h.runs > 0) h.finish()
      await flush()
      expect({ finished, clicks, runs: h.runs, code, inRoute }).to.deep.equal({ finished: true, clicks: 2, runs: 0, code: 'pf_busy', inRoute: [] })
    })
  })

  describe('M4: a put-back click the server has not confirmed yet', () => {
    it('refuses a route fall_staged until it lands, then admits one', async () => {
      const world = new VoxelWorld({ x0: -4, y0: 0, z0: -4, x1: 8, y1: 20, z1: 4 })
      world.fill(1, 1, -4, 8, 1, 4, STONE)
      world.fill(-4, 13, -4, 0, 13, 4, STONE)
      const { bot, pf } = setup(world, ROUTE_OPTIONS, new Vec3(0.5, 14, 0.5))
      const slots: Array<{ slot: number } | null> = new Array(46).fill(null)
      slots[20] = bucketAt(20)
      // A 1.16.5 click: applied only when the server confirms it (confirm()).
      const queue: Array<() => void> = []
      const clicks: Array<[number, number]> = []
      const swap = (slot: number, hb: number): void => {
        const a = slots[slot]; const b = slots[36 + hb]
        slots[slot] = b; slots[36 + hb] = a
        if (slots[slot] !== null) slots[slot]!.slot = slot
        if (slots[36 + hb] !== null) slots[36 + hb]!.slot = 36 + hb
      }
      const confirm = (): void => { const f = queue.shift(); if (f !== undefined) f() }
      Object.assign(bot, {
        inventory: { slots, items: () => slots.filter(s => s !== null) },
        quickBarSlot: 0,
        currentWindow: null,
        setQuickBarSlot: (i: number) => { (bot as unknown as { quickBarSlot: number }).quickBarSlot = i },
        clickWindow: async (slot: number, hb: number, mode: number) => {
          expect(mode).to.equal(2)
          clicks.push([slot, hb])
          await new Promise<void>((resolve) => { queue.push(() => { swap(slot, hb); resolve() }) })
        }
      })
      pf.fallRecovery.mode = 'recover'
      pf.movements.maxClutchDropDown = 30
      pf.setGoal(new GoalBlock(4, 2, 0))
      for (let i = 0; i < 300 && clicks.length === 0; i++) {
        bot.tick()
        await new Promise(resolve => setTimeout(resolve, 1))
      }
      expect(clicks).to.deep.equal([[20, 0]])
      confirm()
      await flush()
      pf.stop()
      for (let i = 0; i < 3; i++) bot.tick()
      pf.fallRecovery.mode = 'off'
      bot.tick()
      // The put-back is out, not confirmed: the bucket is still in the hotbar.
      expect(clicks).to.deep.equal([[20, 0], [20, 0]])
      expect(slots[36]).to.not.equal(null)
      const whileOut = await ask(pf)
      confirm()
      await flush()
      bot.tick()
      expect({ whileOut, after: await ask(pf), at20: slots[20] !== null, at36: slots[36] }).to.deep.equal({ whileOut: 'fall_staged', after: 'admitted', at20: true, at36: null })
    })
  })

  describe('M5: an aborted action whose mineflayer call still runs', () => {
    it('refuses a route pf_busy until the activation settles, so its click never lands in a route', async () => {
      const rb = makeRouteBot(flat(), new Vec3(0.4, 0, 0.5))
      const bot = rb.bot as unknown as { activateBlock: (b: unknown) => Promise<void> }
      let go: () => void = () => {}
      const clicks: Array<number | null> = []
      let entered = false
      // As mineflayer's activateBlock: await a look, then send block_place.
      bot.activateBlock = async () => {
        entered = true
        await new Promise<void>(resolve => { go = resolve })
        clicks.push(rb.pf.openRoute)
      }
      const cancel = new AbortController()
      const acting = rb.pf.activate(new Vec3(1, -1, 0), { approach: false, settle: false, signal: cancel.signal }).then(() => 'done', (e: Error) => e.name)
      for (let i = 0; i < 20 && !entered; i++) {
        rb.tick()
        await flush()
      }
      expect(entered, 'activateBlock started').to.equal(true)
      cancel.abort()
      expect(await acting).to.equal('ActionAborted')
      const during = await ask(rb.pf)
      go()
      await flush()
      expect({ during, after: await ask(rb.pf), clicks }).to.deep.equal({ during: 'pf_busy', after: 'admitted', clicks: [null] })
    })
  })

  describe('M7: a route event listener that throws', () => {
    function catchUncaught (): { seen: string[], restore: () => void } {
      const theirs = process.listeners('uncaughtException')
      process.removeAllListeners('uncaughtException')
      const seen: string[] = []
      const count = (e: Error): void => { seen.push(e.message) }
      process.on('uncaughtException', count)
      return {
        seen,
        restore: () => {
          process.removeListener('uncaughtException', count)
          for (const l of theirs) process.on('uncaughtException', l)
        }
      }
    }

    it('is warned about, not thrown out of the process, and the events after it still go in order', async () => {
      const warnings: string[] = []
      const { bot, pf } = setup(flat(), { ...ROUTE_OPTIONS, logger: { warn: m => { warnings.push(m) } } })
      const heard: string[] = []
      bot.once('pathfinder:route_start' as never, () => { throw new Error('listener bug') })
      bot.on('pathfinder:route_end' as never, () => { heard.push('route_end') })
      const uncaught = catchUncaught()
      try {
        const h = host()
        const going = pf.followRoute(h)
        await new Promise(resolve => setTimeout(resolve, 10))
        h.finish()
        await going
        await new Promise(resolve => setTimeout(resolve, 10))
      } finally { uncaught.restore() }
      expect({ seen: uncaught.seen, heard, warned: warnings.some(w => w.includes('listener bug')) })
        .to.deep.equal({ seen: [], heard: ['route_end'], warned: true })
    })

    it('route_end still comes before followRoute\'s caller goes on when a route_step end listener throws', async () => {
      const { bot, pf } = setup(flat(), { ...ROUTE_OPTIONS, logger: { warn: () => {} } })
      const order: string[] = []
      bot.on('pathfinder:route_step' as never, ((e: { edge: string }) => { if (e.edge === 'end') throw new Error('step bug') }) as never)
      bot.on('pathfinder:route_end' as never, (() => { order.push('route_end') }) as never)
      const uncaught = catchUncaught()
      try {
        const h = host()
        h.step = () => ({ i: 1, kind: 'level', phase: 'walk' })
        const going = pf.followRoute(h)
        bot.tick()
        await flush()
        h.finish()
        await going
        order.push('caller')
        await new Promise(resolve => setTimeout(resolve, 10))
      } finally { uncaught.restore() }
      expect({ order, seen: uncaught.seen }).to.deep.equal({ order: ['route_end', 'caller'], seen: [] })
    })
  })

  describe('M8: pf\'s own stop in deep water', () => {
    it('ends its brake afloat on a route-hosting instance: the next route is admitted, pf\'s float key up', async () => {
      const world = flat()
      world.fill(-8, 0, -8, 24, 8, 24, WATER)
      const rb = makeRouteBot(world, new Vec3(0.4, 0, 0.5))
      rb.pf.setGoal(new GoalBlock(12, 0, 0))
      rb.tick(10)
      rb.pf.stop()
      for (let i = 0; i < 300; i++) {
        rb.tick()
        if (i % 50 === 0) await flush()
      }
      let jumpAtRun: boolean | null = null
      const code = await rb.pf.followRoute({ run: async () => { jumpAtRun = rb.bot.controlState.jump; return { ok: true } }, step: () => null })
        .then(() => 'admitted', (err: { code?: string }) => err.code)
      expect({ code, jumpAtRun, inWater: (rb.bot.entity as { isInWater?: boolean }).isInWater }).to.deep.equal({ code: 'admitted', jumpAtRun: false, inWater: true })
    })

    it('pin: a default instance still floats there with jump held, as before route hosting', async () => {
      const world = flat()
      world.fill(-8, 0, -8, 24, 8, 24, WATER)
      const rb = makeRouteBot(world, new Vec3(0.4, 0, 0.5), { hitboxPrecisionFix: false, useWorkerThreads: false })
      rb.pf.setGoal(new GoalBlock(12, 0, 0))
      rb.tick(10)
      rb.pf.stop()
      for (let i = 0; i < 300; i++) {
        rb.tick()
        if (i % 50 === 0) await flush()
      }
      expect({ jump: rb.bot.controlState.jump, inWater: (rb.bot.entity as { isInWater?: boolean }).isInWater }).to.deep.equal({ jump: true, inWater: true })
    })
  })

  describe('M11: a route asked for from a synchronous search callback', () => {
    it('is refused pf_busy, and the search runs on with no route open', async () => {
      const rb = makeRouteBot(flat(), new Vec3(0.4, 0, 0.5))
      const h = host()
      let going: Promise<unknown> | null = null
      let inRoute = 0
      const movements = rb.pf.movements as unknown as { exclusionAreasStep: Array<(b: unknown) => number> }
      movements.exclusionAreasStep.push(() => {
        if (going === null) going = rb.pf.followRoute(h).then(() => 'admitted', (e: { code?: string }) => e.code)
        if (rb.pf.openRoute !== null) inRoute++
        return 0
      })
      rb.pf.setMovements(rb.pf.movements)
      let status = ''
      try {
        status = rb.pf.getPathTo(rb.pf.movements, new GoalBlock(8, 0, 0)).status
      } catch (e) { status = (e as { code?: string }).code ?? String(e) }
      const open = rb.pf.openRoute
      h.finish()
      const how = await going
      expect({ how, runs: h.runs, status, open, inRoute }).to.deep.equal({ how: 'pf_busy', runs: 0, status: 'success', open: null, inRoute: 0 })
    })
  })

  describe('M12: a caller abort', () => {
    it('reaches the host even when an earlier listener stops immediate propagation', async () => {
      const rb = makeRouteBot(flat(), new Vec3(0.5, 0, 0.5))
      const ac = new AbortController()
      ac.signal.addEventListener('abort', (e) => { e.stopImmediatePropagation() })
      let hostSignal: AbortSignal | null = null
      let done: () => void = () => {}
      const going = rb.pf.followRoute({
        run: async (s: AbortSignal) => { hostSignal = s; await new Promise<void>(resolve => { done = resolve; s.addEventListener('abort', () => resolve()) }); return { ok: true } },
        step: (): RouteStepInfo | null => null
      }, { signal: ac.signal })
      ac.abort(new Error('caller stops'))
      await flush()
      const hostAborted = (hostSignal as AbortSignal | null)?.aborted
      done()
      await going.catch(() => {})
      expect({ caller: ac.signal.aborted, host: hostAborted }).to.deep.equal({ caller: true, host: true })
    })
  })

  describe('M13: the signal option', () => {
    it('a plain EventTarget is a TypeError', async () => {
      const { pf } = setup(flat())
      let error: unknown = null
      const h = host()
      try {
        const going = pf.followRoute(h, { signal: new EventTarget() as unknown as AbortSignal })
        h.finish()
        await going
      } catch (e) { error = e }
      expect({ type: error instanceof TypeError, runs: h.runs }).to.deep.equal({ type: true, runs: 0 })
    })

    it('a getter on the signal cannot open a second route inside admission: each route gets its own route_end', async () => {
      const { bot, pf } = setup(flat())
      const events: string[] = []
      bot.on('pathfinder:route_start' as never, ((e: { route: number }) => { events.push(`start(${e.route})`) }) as never)
      bot.on('pathfinder:route_end' as never, ((e: { route: number }) => { events.push(`end(${e.route})`) }) as never)
      const inner = host()
      let innerGoing: Promise<End> | null = null
      const ac = new AbortController()
      Object.defineProperty(ac.signal, 'aborted', {
        get () {
          if (innerGoing === null) innerGoing = pf.followRoute(inner)
          return false
        }
      })
      const outer = host()
      const outerGoing = pf.followRoute(outer, { signal: ac.signal })
      inner.finish()
      outer.finish()
      await Promise.allSettled([innerGoing, outerGoing].filter(p => p !== null))
      await flush()
      expect({ events, inner: inner.runs }).to.deep.equal({ events: ['start(1)', 'end(1)'], inner: 0 })
    })
  })

  describe('M14: dispose with a route still open', () => {
    it('the bundled auto-eat adapter takes no bite until the disposed instance\'s route has closed', async () => {
      const rb = makeRouteBot(flat(), new Vec3(0.4, 0, 0.5))
      const pf = rb.pf
      const bites: Array<number | null> = []
      Object.assign(rb.bot, {
        food: 20,
        autoEat: { isEating: false, disableAuto: () => {}, enableAuto: () => {}, eat: async () => { bites.push(pf.openRoute) } }
      })
      rb.bot.loadPlugin(autoEatIntegration({ checkEveryTicks: 1 }) as unknown as (b: unknown) => void)
      const going = pf.followRoute(scriptHost(rb.port, times(40, { keys: {}, step: { i: 0, kind: 'level', phase: 'wait' } })))
      rb.tick(3)
      await flush()
      // dispose() inside a catch-up, and the food bar drops in the same tick.
      const at = rb.trace.length
      rb.bot.prependListener('physicsTick', () => { if (rb.trace.length === at + 1) { pf.dispose(); Object.assign(rb.bot, { food: 10 }) } })
      rb.tick(3)
      await going.catch(() => {})
      expect({ bites, open: pf.openRoute }).to.deep.equal({ bites: [], open: null })
      // Once the route has closed the adapter eats again.
      rb.tick(2)
      await flush()
      expect(bites).to.deep.equal([null])
    })
  })

  describe('M15: a jumpOnce that failed', () => {
    it('leaves no jump key of pf\'s down when the next route starts', async () => {
      const rb = makeRouteBot(flat(), new Vec3(0.5, 0, 0.5))
      ;(rb.bot as unknown as { waitForTicks: () => Promise<void> }).waitForTicks = async () => { throw new Error('the bot went away') }
      await rb.pf.jumpOnce().catch(() => {})
      let jumpAtStart: boolean | null = null
      const code = await rb.pf.followRoute({ run: async () => { jumpAtStart = rb.bot.controlState.jump; return { ok: true } }, step: () => null })
        .then(() => 'admitted', (e: { code?: string }) => e.code)
      expect({ code, jumpAtStart }).to.deep.equal({ code: 'admitted', jumpAtStart: false })
    })
  })

  describe('M17: a host that rejects with a value String() cannot print', () => {
    it('followRoute rejects with that same value, and the route closes', async () => {
      const rb = makeRouteBot(flat(), new Vec3(0.4, 0, 0.5))
      const odd = Object.create(null) as object
      const ends: Array<{ reason?: string, detail?: string }> = []
      rb.bot.on('pathfinder:route_end' as never, ((e: { reason?: string, detail?: string }) => { ends.push(e) }) as never)
      let caught: unknown = null
      await rb.pf.followRoute({ run: async () => { throw odd }, step: () => null }).catch((e: unknown) => { caught = e })
      await flush()
      expect({ same: caught === odd, open: rb.pf.openRoute, ends: ends.map(e => [e.reason, e.detail]) }).to.deep.equal({ same: true, open: null, ends: [['thrown', undefined]] })
    })
  })

  describe('M21: the route harness', () => {
    it('records pf\'s inventory and hotbar writes as strays, as it does its key and look writes', () => {
      const rb = makeRouteBot(flat(), new Vec3(0.5, 0, 0.5))
      const b = rb.bot as unknown as { setQuickBarSlot?: (i: number) => void, clickWindow?: (s: number, m: number, n: number) => Promise<void>, equip?: (i: unknown, d: string) => Promise<void> }
      expect([typeof b.setQuickBarSlot, typeof b.clickWindow, typeof b.equip]).to.deep.equal(['function', 'function', 'function'])
      b.setQuickBarSlot!(3)
      void b.clickWindow!(14, 0, 2)
      void b.equip!(null, 'hand')
      expect(rb.strays).to.deep.equal(['tick 0: setQuickBarSlot(3)', 'tick 0: clickWindow(14, 0, 2)', 'tick 0: equip(hand)'])
    })

    it('a script host lets go of its abort listener once it ends', async () => {
      const rb = makeRouteBot(flat(), new Vec3(0.5, 0, 0.5))
      const ac = new AbortController()
      const added: string[] = []
      const removed: string[] = []
      const add = ac.signal.addEventListener.bind(ac.signal)
      const remove = ac.signal.removeEventListener.bind(ac.signal)
      ac.signal.addEventListener = ((t: string, l: EventListener, o?: AddEventListenerOptions) => { added.push(t); add(t, l, o) }) as typeof ac.signal.addEventListener
      ac.signal.removeEventListener = ((t: string, l: EventListener) => { removed.push(t); remove(t, l) }) as typeof ac.signal.removeEventListener
      const h = scriptHost(rb.port, times(2, { keys: { forward: true } }))
      const going = h.run(ac.signal, 0)
      rb.tick(3)
      await going
      expect({ added, removed }).to.deep.equal({ added: ['abort'], removed: ['abort'] })
    })
  })
})
