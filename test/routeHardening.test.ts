// Route hosting edge cases found in the merge review: each `it` names its finding (M1 to M21) and asserts what the
// route contract promises. pf writes nothing in a route, refuses one it cannot stand aside for, and tells every end.
import { EventEmitter, getEventListeners } from 'node:events'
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
import { fakeTime, flush, keepSharedWarn, makeRouteBot, scriptHost, times, ROUTE_OPTIONS } from './helpers/routeBot.js'
import type { Pathfinder, RouteHost, RouteRefusedError, RouteStepInfo } from '../src/api.js'
import type { PathfinderOptions } from '../src/types.js'
import * as reach from '../src/actions/reach.js'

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

  describe('M2: a climb hold whose sneak someone else let go of', () => {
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

    it('R10 refuses an abort during the last control read without taking a route number', async () => {
      const { bot, pf } = climbHoldThenOwner()
      const ac = new AbortController()
      const controls = bot.controlState
      bot.controlState = new Proxy(controls, {
        get (target, key) {
          if (key === 'sneak') ac.abort()
          return Reflect.get(target, key)
        }
      })
      const h = host()
      const going = pf.followRoute(h, { signal: ac.signal }).then(() => 'admitted', (e: RouteRefusedError) => e.code)
      h.finish()
      bot.controlState = controls
      const result = await going
      const next = pf.followRoute(h)
      const id = pf.openRoute
      h.finish()
      await next
      expect({ result, id }).to.deep.equal({ result: 'aborted', id: 1 })
    })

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

  // Second round: holes a review (Codex astra) found in the first fixes.
  describe('M11b: a goal\'s heuristic called as the search starts', () => {
    it('opens no route either: refused pf_busy, and the goal is never asked with a route open', async () => {
      const rb = makeRouteBot(flat(), new Vec3(0.4, 0, 0.5))
      const h = host()
      let going: Promise<unknown> | null = null
      let inRoute = 0
      class Asking extends GoalBlock {
        heuristic (node: { x: number, y: number, z: number }): number {
          if (going === null) going = rb.pf.followRoute(h).then(() => 'admitted', (e: { code?: string }) => e.code)
          if (rb.pf.openRoute !== null) inRoute++
          return super.heuristic(node)
        }

        isEnd (node: { x: number, y: number, z: number }): boolean {
          if (rb.pf.openRoute !== null) inRoute++
          return super.isEnd(node)
        }
      }
      const status = rb.pf.getPathTo(rb.pf.movements, new Asking(8, 0, 0)).status
      const open = rb.pf.openRoute
      h.finish()
      expect({ how: await going, runs: h.runs, status, open, inRoute }).to.deep.equal({ how: 'pf_busy', runs: 0, status: 'success', open: null, inRoute: 0 })
    })
  })

  describe('M5b: an aborted pf.open whose mineflayer openBlock still clicks', () => {
    it('refuses a route pf_busy until that click settles', async () => {
      const rb = makeRouteBot(flat(), new Vec3(0.4, 0, 0.5))
      const bot = rb.bot as unknown as { activateBlock: (...a: unknown[]) => Promise<void>, openBlock: (...a: unknown[]) => Promise<unknown>, once: (e: string, l: (...a: unknown[]) => void) => void }
      let go: () => void = () => {}
      const clicks: Array<number | null> = []
      let entered = false
      bot.activateBlock = async () => {
        entered = true
        await new Promise<void>(resolve => { go = resolve })
        clicks.push(rb.pf.openRoute)
      }
      // As mineflayer's openBlock: the click is started, not awaited, then the window is waited for.
      bot.openBlock = async (...a: unknown[]) => {
        void bot.activateBlock(...a)
        return await new Promise(resolve => { bot.once('windowOpen', resolve) })
      }
      const cancel = new AbortController()
      const opening = rb.pf.open(new Vec3(1, -1, 0), { approach: false, signal: cancel.signal }).then(() => 'done', (e: Error) => e.name)
      // The open's aim waits on the clock as well as on ticks.
      for (let i = 0; i < 200 && !entered; i++) {
        rb.tick()
        await new Promise(resolve => setTimeout(resolve, 5))
      }
      expect(entered, 'activateBlock started').to.equal(true)
      cancel.abort()
      expect(await opening).to.equal('ActionAborted')
      const during = await ask(rb.pf)
      go()
      await flush()
      expect({ during, after: await ask(rb.pf), clicks }).to.deep.equal({ during: 'pf_busy', after: 'admitted', clicks: [null] })
    })
  })

  describe('M4b: a staging click the server never confirms', () => {
    it('refuses fall_staged while it is out, also after the staging itself is given up', async () => {
      const world = new VoxelWorld({ x0: -4, y0: 0, z0: -4, x1: 8, y1: 20, z1: 4 })
      world.fill(1, 1, -4, 8, 1, 4, STONE)
      world.fill(-4, 13, -4, 0, 13, 4, STONE)
      const { bot, pf } = setup(world, ROUTE_OPTIONS, new Vec3(0.5, 14, 0.5))
      const slots: Array<{ slot: number } | null> = new Array(46).fill(null)
      slots[20] = bucketAt(20)
      const queue: Array<() => void> = []
      let clicks = 0
      Object.assign(bot, {
        inventory: { slots, items: () => slots.filter(s => s !== null) },
        quickBarSlot: 0,
        currentWindow: null,
        setQuickBarSlot: (i: number) => { (bot as unknown as { quickBarSlot: number }).quickBarSlot = i },
        clickWindow: async (slot: number, hb: number) => {
          clicks++
          await new Promise<void>((resolve) => {
            queue.push(() => {
              const a = slots[slot]; const b = slots[36 + hb]
              slots[slot] = b; slots[36 + hb] = a
              resolve()
            })
          })
        }
      })
      pf.fallRecovery.mode = 'recover'
      pf.movements.maxClutchDropDown = 30
      pf.setGoal(new GoalBlock(4, 2, 0))
      for (let i = 0; i < 300 && clicks === 0; i++) {
        bot.tick()
        await new Promise(resolve => setTimeout(resolve, 1))
      }
      expect(clicks).to.equal(1)
      pf.stop()
      pf.fallRecovery.mode = 'off'
      // PREP_TICKS pass with the staging click unconfirmed: the guard gives the staging up.
      for (let i = 0; i < 110; i++) bot.tick()
      const whileOut = await ask(pf)
      queue.shift()?.()
      await flush()
      expect({ whileOut, after: await ask(pf), clicks }).to.deep.equal({ whileOut: 'fall_staged', after: 'admitted', clicks: 1 })
    })
  })

  describe('M15b: a jumpOnce that failed', () => {
    it('leaves no jump queued for the next route\'s first tick either', async () => {
      const rb = makeRouteBot(flat(), new Vec3(0.5, 0, 0.5))
      ;(rb.bot as unknown as { waitForTicks: () => Promise<void> }).waitForTicks = async () => { throw new Error('the bot went away') }
      await rb.pf.jumpOnce().catch(() => {})
      const queued = (rb.bot as unknown as { jumpQueued: boolean }).jumpQueued
      const going = rb.pf.followRoute(scriptHost(rb.port, times(3, { keys: {} })))
      rb.tick(4)
      await going
      expect({ queued, rose: Math.max(...rb.trace.map(t => t.pos[1])) > 0.01 }).to.deep.equal({ queued: false, rose: false })
    })
  })

  describe('M8b: a water brake that ends because a movement key is pressed', () => {
    it('lets go of the jump it held there too', async () => {
      const world = flat()
      world.fill(-8, 0, -8, 24, 8, 24, WATER)
      const rb = makeRouteBot(world, new Vec3(0.4, 0, 0.5))
      rb.pf.movements.allowStopSnap = false
      rb.pf.setGoal(new GoalBlock(12, 0, 0))
      rb.tick(10)
      rb.pf.stop()
      rb.tick(3)
      expect(rb.bot.controlState.jump, 'the brake holds jump').to.equal(true)
      // Someone presses forward, and only forward, while drift is left, then lets go of it.
      rb.bot.setControlState('forward', true)
      rb.tick()
      rb.bot.setControlState('forward', false)
      rb.tick()
      let jumpAtRun: boolean | null = null
      const code = await rb.pf.followRoute({ run: async () => { jumpAtRun = rb.bot.controlState.jump; return { ok: true } }, step: () => null })
        .then(() => 'admitted', (err: { code?: string }) => err.code)
      expect({ code, jumpAtRun }).to.deep.equal({ code: 'admitted', jumpAtRun: false })
    })
  })

  describe('M13b: a Proxy around a real AbortSignal', () => {
    it('cannot open a second route inside admission: every admitted route gets its route_end', async () => {
      const { bot, pf } = setup(flat())
      const events: string[] = []
      bot.on('pathfinder:route_start' as never, ((e: { route: number }) => { events.push(`start(${e.route})`) }) as never)
      bot.on('pathfinder:route_end' as never, ((e: { route: number }) => { events.push(`end(${e.route})`) }) as never)
      const inner = host()
      let innerGoing: Promise<End> | null = null
      const real = new AbortController().signal
      // Its traps run inside AbortSignal's own getter (three symbol reads a call): the fourth read opens a route.
      let reads = 0
      const proxy = new Proxy(real, {
        get (target, key) {
          if (typeof key === 'symbol' && ++reads === 4) innerGoing = pf.followRoute(inner)
          const v = Reflect.get(target, key, target) as unknown
          return typeof v === 'function' ? (v as (...a: unknown[]) => unknown).bind(target) : v
        }
      })
      const outer = host()
      const outerGoing = pf.followRoute(outer, { signal: proxy }).then(() => 'admitted', (e: { code?: string, name?: string }) => e.code ?? e.name)
      inner.finish()
      outer.finish()
      await Promise.allSettled([innerGoing, outerGoing].filter(p => p !== null))
      await flush()
      const starts = events.filter(e => e.startsWith('start')).length
      const ends = events.filter(e => e.startsWith('end')).length
      expect({ balanced: starts === ends, ran: inner.runs + outer.runs, starts }).to.deep.equal({ balanced: true, ran: starts, starts: 1 })
    })
  })

  describe('M17b: a signal whose listener cannot be removed', () => {
    it('followRoute still rejects with run\'s own error, and the route closes', async () => {
      const { pf } = setup(flat(), { ...ROUTE_OPTIONS, logger: { warn: () => {} } })
      const signal = new AbortController().signal
      signal.removeEventListener = () => { throw new Error('cleanup') }
      const original = new Error('original')
      const caught = await pf.followRoute({ run: async () => { throw original }, step: () => null }, { signal }).catch((e: unknown) => e)
      const ok = await pf.followRoute({ run: async () => ({ ok: true }), step: () => null }, { signal }).catch((e: unknown) => e)
      expect({ same: caught === original, ok, open: pf.openRoute }).to.deep.equal({ same: true, ok: { ok: true }, open: null })
    })
  })

  describe('M14b: dispose on a default instance', () => {
    it('pin: does not read the auto-eat adapter, so a getter that throws there cannot stop it', () => {
      const { bot, pf } = setup(flat(), { hitboxPrecisionFix: false, useWorkerThreads: false })
      Object.defineProperty(bot, 'pathfinderAutoEat', { get () { throw new Error('adapter getter') }, configurable: true })
      pf.dispose()
      expect((bot as unknown as { pathfinder?: unknown }).pathfinder).to.equal(undefined)
    })
  })

  describe('M1b: an unused staging and an aborted action still clicking', () => {
    it('is not put back while that mineflayer call runs, so the click keeps the slot it was aimed with', async () => {
      const world = new VoxelWorld({ x0: -4, y0: 0, z0: -4, x1: 8, y1: 20, z1: 4 })
      world.fill(1, 1, -4, 8, 1, 4, STONE)
      world.fill(-4, 13, -4, 0, 13, 4, STONE)
      const { bot, pf } = setup(world, ROUTE_OPTIONS, new Vec3(0.5, 14, 0.5))
      const slots: Array<{ slot: number } | null> = new Array(46).fill(null)
      slots[38] = bucketAt(38)
      const held: number[] = []
      let go: () => void = () => {}
      let entered = false
      const heldAtClick: number[] = []
      Object.assign(bot, {
        inventory: { slots, items: () => slots.filter(s => s !== null) },
        quickBarSlot: 0,
        currentWindow: null,
        setQuickBarSlot: (i: number) => { (bot as unknown as { quickBarSlot: number }).quickBarSlot = i; held.push(i) },
        activateBlock: async () => {
          entered = true
          await new Promise<void>(resolve => { go = resolve })
          heldAtClick.push((bot as unknown as { quickBarSlot: number }).quickBarSlot)
        }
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

  // Third round: a second review of the second round.
  describe('M11c: a callback of a query\'s setup', () => {
    it('opens no route from fall recovery\'s inventory read while computePath sets up its search', async () => {
      const rb = makeRouteBot(flat(), new Vec3(0.4, 0, 0.5))
      const slots: Array<{ slot: number, name: string } | null> = new Array(46).fill(null)
      slots[20] = bucketAt(20)
      Object.assign(rb.bot, { inventory: { slots, items: () => slots.filter(x => x !== null) } })
      const h = host()
      let going: Promise<unknown> | null = null
      rb.pf.fallRecovery.mode = 'recover'
      rb.pf.fallRecovery.inventory = () => {
        if (going === null) going = rb.pf.followRoute(h).then(() => 'admitted', (e: { code?: string }) => e.code)
        return slots
      }
      rb.pf.movements.maxClutchDropDown = 30
      const status = await rb.pf.computePath(new GoalBlock(8, 0, 0)).then(r => r.status, (e: { code?: string }) => e.code)
      h.finish()
      expect({ asked: going !== null, how: await going, runs: h.runs, status }).to.deep.equal({ asked: true, how: 'pf_busy', runs: 0, status: 'success' })
    })
  })

  describe('M13c: a getter read during admission (a Proxy around controlState)', () => {
    it('cannot open a second route inside admission either', async () => {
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
      const events: string[] = []
      bot.on('pathfinder:route_start' as never, ((e: { route: number }) => { events.push(`start(${e.route})`) }) as never)
      bot.on('pathfinder:route_end' as never, ((e: { route: number }) => { events.push(`end(${e.route})`) }) as never)
      const inner = host()
      let innerGoing: Promise<End> | null = null
      let armed = true
      const real = bot.controlState
      bot.controlState = new Proxy(real, {
        get (target, key) {
          if (armed && key === 'sneak') {
            armed = false
            innerGoing = pf.followRoute(inner)
          }
          return Reflect.get(target, key)
        }
      })
      const outer = host()
      const outerGoing = pf.followRoute(outer).catch(() => null)
      inner.finish()
      outer.finish()
      await Promise.allSettled([innerGoing, outerGoing].filter(p => p !== null))
      await flush()
      bot.controlState = real
      const starts = events.filter(e => e.startsWith('start')).length
      expect({ balanced: starts === events.length - starts, ran: inner.runs + outer.runs, starts }).to.deep.equal({ balanced: true, ran: 1, starts: 1 })
    })
  })

  describe('M5c: pf.open on a default instance', () => {
    it('pin: opens as before with a read-only activateBlock (the default path calls openBlock as it is)', async () => {
      const rb = makeRouteBot(flat(), new Vec3(0.4, 0, 0.5), { hitboxPrecisionFix: false, useWorkerThreads: false })
      const bot = rb.bot as unknown as { emit: (e: string, ...a: unknown[]) => boolean, once: (e: string, l: (...a: unknown[]) => void) => void, activateBlock: (...a: unknown[]) => Promise<void>, openBlock: (...a: unknown[]) => Promise<unknown> }
      const win = { id: 1, close: () => {} }
      Object.defineProperty(bot, 'activateBlock', { value: async () => { setImmediate(() => { bot.emit('windowOpen', win) }) }, writable: false, configurable: true })
      bot.openBlock = async (...a: unknown[]) => {
        void bot.activateBlock(...a)
        return await new Promise(resolve => { bot.once('windowOpen', resolve) })
      }
      let result = ''
      const opening = rb.pf.open(new Vec3(1, -1, 0), { approach: false }).then(() => { result = 'done' }, (e: Error) => { result = `${e.name}: ${e.message}` })
      for (let i = 0; i < 200 && result === ''; i++) {
        rb.tick()
        await new Promise(resolve => setTimeout(resolve, 5))
      }
      await opening
      expect(result).to.equal('done')
    })
  })

  describe('M8c: a shared pause in water right after pf\'s own stop', () => {
    it('lets go of the jump the pause held once the brake ends', async () => {
      const world = flat()
      world.fill(-8, 0, -8, 24, 8, 24, WATER)
      const rb = makeRouteBot(world, new Vec3(0.4, 0, 0.5))
      rb.pf.setGoal(new GoalBlock(12, 0, 0))
      rb.tick(10)
      rb.pf.stop()
      const asked = rb.pf.interrupt('watcher', { exclusive: false })
      rb.tick(2)
      const handle = await asked
      for (let i = 0; i < 80; i++) rb.tick()
      handle.release()
      rb.tick(3)
      let jumpAtRun: boolean | null = null
      const code = await rb.pf.followRoute({ run: async () => { jumpAtRun = rb.bot.controlState.jump; return { ok: true } }, step: () => null })
        .then(() => 'admitted', (err: { code?: string }) => err.code)
      expect({ code, jumpAtRun }).to.deep.equal({ code: 'admitted', jumpAtRun: false })
    })
  })

  describe('M15c: jumpOnce\'s bookkeeping', () => {
    it('pin: a default instance reads no jumpQueued, so a getter that throws there changes nothing', async () => {
      const { bot, pf } = setup(flat(), { hitboxPrecisionFix: false, useWorkerThreads: false })
      Object.defineProperty(bot, 'jumpQueued', { get () { throw new Error('jumpQueued getter') }, configurable: true })
      ;(bot as unknown as { waitForTicks: () => Promise<void> }).waitForTicks = async () => {}
      let sync: unknown = null
      let p: Promise<void> | null = null
      try { p = pf.jumpOnce() } catch (e) { sync = e }
      await p
      expect(sync).to.equal(null)
    })

    it('pin: a default instance\'s swimming meal reads no jumpQueued', async () => {
      const { bot } = setup(flat(), { hitboxPrecisionFix: false, useWorkerThreads: false })
      Object.defineProperty(bot, 'jumpQueued', { get () { throw new Error('jumpQueued getter') }, configurable: true })
      let ate = 0
      let jumpDuring = false
      Object.assign(bot, { autoEat: { isEating: false, disableAuto () {}, enableAuto () {}, eat: async () => { ate++; jumpDuring = bot.controlState.jump } } })
      bot.loadPlugin(autoEatIntegration({ checkEveryTicks: 1000 }) as unknown as (b: unknown) => void)
      const failed: unknown[] = []
      bot.on('pathfinder:autoeat_failed' as never, ((e: unknown) => { failed.push(e) }) as never)
      const eat = bot.pathfinderAutoEat as unknown as { eatNow: () => Promise<boolean> }
      // In water whatever the fake physics says: the meal presses jump to stay afloat.
      Object.defineProperty(bot.entity, 'isInWater', { get: () => true, set () {}, configurable: true })
      const pump = setInterval(() => { bot.tick() }, 2)
      let result: boolean
      try {
        result = await eat.eatNow()
      } finally {
        clearInterval(pump)
      }
      expect({ result, ate, jumpDuring, jump: bot.controlState.jump, failed: failed.length }).to.deep.equal({ result: true, ate: 1, jumpDuring: true, jump: false, failed: 0 })
    })

    it('a failed jumpOnce on a hosting instance keeps a jump someone else already held', async () => {
      const rb = makeRouteBot(flat(), new Vec3(0.5, 0, 0.5))
      ;(rb.bot as unknown as { waitForTicks: () => Promise<void> }).waitForTicks = async () => { throw new Error('the bot went away') }
      rb.port.write({ jump: true })
      await rb.pf.jumpOnce().catch(() => {})
      expect(rb.bot.controlState.jump).to.equal(true)
    })
  })

  // Fourth round: a third review of the third round.
  describe('M11d: a getter computePath reads', () => {
    it('opens no route from an options.movements getter', async () => {
      const rb = makeRouteBot(flat(), new Vec3(0.4, 0, 0.5))
      const h = host()
      let going: Promise<unknown> | null = null
      const movements = rb.pf.movements
      const options = {
        get movements () {
          if (going === null) going = rb.pf.followRoute(h).then(() => 'admitted', (e: { code?: string }) => e.code)
          return movements
        }
      }
      await rb.pf.computePath(new GoalBlock(8, 0, 0), options as never).catch(() => null)
      h.finish()
      expect({ how: await going, runs: h.runs }).to.deep.equal({ how: 'pf_busy', runs: 0 })
    })

    it('opens no route from its signal\'s aborted getter between two slices', async () => {
      const rb = makeRouteBot(flat(), new Vec3(0.4, 0, 0.5))
      // A slice every 32 nodes; the goal in the air keeps it searching.
      rb.pf.tickTimeout = -1
      const hows: Array<Promise<unknown>> = []
      const hosts: Array<ReturnType<typeof host>> = []
      let reads = 0
      const signal = {
        get aborted () {
          reads++
          if (reads > 1 && hows.length < 3) {
            const h = host()
            hosts.push(h)
            hows.push(rb.pf.followRoute(h).then(() => 'admitted', (e: { code?: string }) => e.code))
          }
          return false
        },
        addEventListener: () => {},
        removeEventListener: () => {}
      }
      await rb.pf.computePath(new GoalBlock(20, 6, 20), { signal: signal as never }).catch(() => null)
      for (const h of hosts) h.finish()
      const codes = await Promise.all(hows)
      expect({ asked: codes.length > 1 && reads > 2, admitted: codes.filter(c => c === 'admitted').length }).to.deep.equal({ asked: true, admitted: 0 })
    })
  })

  describe('M13d: pf work started by a getter during admission', () => {
    it('a jumpOnce a controlState getter starts refuses the route it is inside', async () => {
      const world = flat()
      world.fill(13, 0, -1, 13, 8, -1, STONE)
      world.fill(13, 0, 0, 13, 8, 0, LADDER_DRY)
      const { bot, pf } = setup(world)
      ;(bot as unknown as { waitForTicks: () => Promise<void> }).waitForTicks = async () => { await new Promise(resolve => setTimeout(resolve, 20)) }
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
      let jumping: Promise<void> | null = null
      const real = bot.controlState
      bot.controlState = new Proxy(real, {
        get (target, key) {
          if (jumping === null && key === 'sneak') jumping = pf.jumpOnce().catch(() => {})
          return Reflect.get(target, key)
        }
      })
      const outer = host()
      const going = pf.followRoute(outer).then(() => 'admitted', (e: { code?: string }) => e.code)
      outer.finish()
      const code = await going
      bot.controlState = real
      await jumping
      expect({ started: jumping !== null, code }).to.deep.equal({ started: true, code: 'pf_busy' })
    })
  })

  describe('M8d: the float jump after a reset of pf\'s own', () => {
    it('setMovements lets go of the float claim with the key, so a jump pressed after it stays', async () => {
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
      rb.pf.setMovements(rb.pf.movements)
      rb.bot.setControlState('jump', true)
      for (let i = 0; i < 80; i++) rb.tick()
      expect(rb.bot.controlState.jump).to.equal(true)
    })

    it('pin: a default instance reads no jump key in a shared pause in water', async () => {
      const world = flat()
      world.fill(-8, 0, -8, 24, 8, 24, WATER)
      const { bot, pf } = setup(world, { hitboxPrecisionFix: false, useWorkerThreads: false })
      pf.setGoal(new GoalBlock(12, 0, 0))
      for (let i = 0; i < 10; i++) bot.tick()
      const asked = pf.interrupt('watcher', { exclusive: false })
      for (let i = 0; i < 3; i++) bot.tick()
      const handle = await asked
      const cs = bot.controlState as unknown as Record<string, boolean>
      let jump = cs.jump
      // Armed only around pf's own physicsTick listener: the fake physics reads the key too.
      let armed = false
      const on = (): void => { armed = true }
      const off = (): void => { armed = false }
      const emitter = bot as unknown as EventEmitter
      emitter.prependListener('physicsTick', on)
      emitter.on('physicsTick', off)
      Object.defineProperty(cs, 'jump', {
        get () { if (armed) throw new Error('jump getter'); return jump },
        set (v: boolean) { jump = v },
        configurable: true
      })
      let thrown: unknown = null
      try { bot.tick() } catch (e) { thrown = e }
      armed = false
      emitter.removeListener('physicsTick', on)
      emitter.removeListener('physicsTick', off)
      Object.defineProperty(cs, 'jump', { value: jump, writable: true, configurable: true, enumerable: true })
      handle.release()
      expect({ thrown, jump }).to.deep.equal({ thrown: null, jump: true })
    })
  })

  describe('M15d: jumpOnce with a route open', () => {
    it('rejects with route_active and reads nothing of the bot first', async () => {
      const rb = makeRouteBot(flat(), new Vec3(0.5, 0, 0.5))
      const h = host()
      const going = rb.pf.followRoute(h)
      await flush()
      Object.defineProperty(rb.bot, 'jumpQueued', { get () { throw new Error('jumpQueued getter') }, configurable: true })
      let sync: unknown = null
      let code: unknown = null
      try {
        code = await rb.pf.jumpOnce().then(() => 'ran', (e: { code?: string }) => e.code)
      } catch (e) { sync = e }
      delete (rb.bot as unknown as { jumpQueued?: boolean }).jumpQueued
      h.finish()
      await going
      expect({ sync, code }).to.deep.equal({ sync: null, code: 'route_active' })
    })
  })

  describe('M5d: trackOp', () => {
    it('a promise whose own then throws neither throws nor stays counted', async () => {
      const bot = {}
      reach.bindLifecycle(bot, new AbortController().signal)
      const p = Promise.resolve()
      ;(p as unknown as { then: () => never }).then = () => { throw new Error('then') }
      let thrown: unknown = null
      try { reach.trackOp(bot, p) } catch (e) { thrown = e }
      expect(reach.opsRunning(bot)).to.equal(true)
      await flush()
      expect({ thrown, running: reach.opsRunning(bot) }).to.deep.equal({ thrown: null, running: false })
    })

    it('counts a call on any bot, a default instance\'s too (round 2, R2)', () => {
      const bot = {}
      reach.trackOp(bot, new Promise<void>(() => {}))
      expect(reach.opsRunning(bot)).to.equal(true)
    })
  })

  // Fifth round: a narrow check of the fourth round.
  describe('M8e: the float claim after other releases of pf\'s own', () => {
    async function pausedInWater (): Promise<ReturnType<typeof makeRouteBot>> {
      const world = flat()
      world.fill(-8, 0, -8, 24, 8, 24, WATER)
      const rb = makeRouteBot(world, new Vec3(0.4, 0, 0.5))
      ;(rb.bot as unknown as { waitForTicks: (n: number) => Promise<void> }).waitForTicks = async () => {}
      rb.pf.setGoal(new GoalBlock(12, 0, 0))
      rb.tick(10)
      rb.pf.stop()
      const asked = rb.pf.interrupt('watcher', { exclusive: false })
      rb.tick(2)
      const handle = await asked
      rb.tick(3)
      handle.release()
      return rb
    }

    for (const helper of ['unstick', 'centreInCell', 'jumpOnce']) {
      it('R5 keeps the brake jump through ' + helper + ' until the brake ends', async () => {
        const rb = await pausedInWater()
        expect(rb.bot.controlState.jump).to.equal(true)
        if (helper === 'unstick') await rb.pf.unstick()
        if (helper === 'centreInCell') await rb.pf.centreInCell(rb.bot.entity.position, 1)
        if (helper === 'jumpOnce') {
          Object.assign(rb.bot, { waitForTicks: async () => { throw new Error('no tick') } })
          expect(await rb.pf.jumpOnce().catch((e: Error) => e.message)).to.equal('no tick')
        }
        rb.tick(80)
        expect([await ask(rb.pf), rb.bot.controlState.jump]).to.deep.equal(['admitted', false])
      })
    }

    it('a jump pressed after a settle() stays when the brake ends', async () => {
      const rb = await pausedInWater()
      await rb.pf.settle().catch(() => false)
      rb.bot.setControlState('jump', true)
      for (let i = 0; i < 80; i++) rb.tick()
      expect(rb.bot.controlState.jump).to.equal(true)
    })

    it('a jump pressed after a death stays when the brake ends', async () => {
      const rb = await pausedInWater()
      ;(rb.bot as unknown as EventEmitter).emit('death')
      rb.bot.setControlState('jump', true)
      for (let i = 0; i < 80; i++) rb.tick()
      expect(rb.bot.controlState.jump).to.equal(true)
    })

    it('dispose lets go of the float jump pf still holds', async () => {
      const rb = await pausedInWater()
      const held = rb.bot.controlState.jump
      ;(rb.pf as unknown as { dispose: () => void }).dispose()
      expect({ held, after: rb.bot.controlState.jump }).to.deep.equal({ held: true, after: false })
    })
  })

  describe('M13e: dispose from a getter admission reads', () => {
    it('admits no route on an instance a sneak getter disposed', async () => {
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
      let disposed = false
      const real = bot.controlState
      bot.controlState = new Proxy(real, {
        get (target, key) {
          if (!disposed && key === 'sneak') {
            disposed = true
            ;(pf as unknown as { dispose: () => void }).dispose()
          }
          return Reflect.get(target, key)
        }
      })
      const outer = host()
      const going = pf.followRoute(outer).then(() => 'admitted', (e: { code?: string }) => e.code)
      outer.finish()
      const code = await going
      bot.controlState = real
      expect({ disposed, code, runs: outer.runs }).to.deep.equal({ disposed: true, code: 'ended', runs: 0 })
    })
  })
})

// The findings list's M1 (Vince's standing decision of 2026-12-02): the put-back waits for free hands in every mode,
// but pf's own actions back to back keep one in flight on every tick. That wait is bounded.
describe('M1: an unused staging and pf actions back to back, on a default instance', () => {
  it('is put back at most ACTION_WAIT_TICKS after it is due, between two actions, while the loop goes on', async () => {
    const world = new VoxelWorld({ x0: -4, y0: 0, z0: -4, x1: 8, y1: 20, z1: 4 })
    world.fill(1, 1, -4, 8, 1, 4, STONE)
    world.fill(-4, 13, -4, 0, 13, 4, STONE)
    const { bot, pf } = setup(world, { hitboxPrecisionFix: false, useWorkerThreads: false }, new Vec3(0.5, 14, 0.5))
    const slots: Array<{ slot: number } | null> = new Array(46).fill(null)
    slots[38] = bucketAt(38)
    const held: number[] = []
    let clicks = 0
    Object.assign(bot, {
      inventory: { slots, items: () => slots.filter(s => s !== null) },
      quickBarSlot: 0,
      currentWindow: null,
      setQuickBarSlot: (i: number) => { (bot as unknown as { quickBarSlot: number }).quickBarSlot = i; held.push(i) },
      activateBlock: async () => { clicks++ }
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
    // `for (const b of blocks) await pf.activate(b)`: the next action is asked for before any tick sees none.
    let looping = true
    const loop = (async () => {
      while (looping) await pf.activate(new Vec3(0, 13, 0), { approach: false, settle: false }).catch(() => { looping = false })
    })()
    // PREP_TICKS (100) to the put-back, then at most ACTION_WAIT_TICKS (100) more of actions alone.
    for (let i = 0; i < 230 && held.length === 1; i++) {
      bot.tick()
      await new Promise(resolve => setTimeout(resolve, 1))
    }
    const during = clicks
    const whileLooping = [...held]
    looping = false
    for (let i = 0; i < 5; i++) {
      bot.tick()
      await new Promise(resolve => setTimeout(resolve, 1))
    }
    await loop
    expect({ whileLooping, busy: during > 150 }).to.deep.equal({ whileLooping: [2, 0], busy: true })
  })
})

describe('route hosting and clutch restoration, round two', function () {
  keepSharedWarn()
  const defaults = { hitboxPrecisionFix: false, useWorkerThreads: false }

  function drop (slot: number, options: PathfinderOptions = defaults) {
    const world = new VoxelWorld({ x0: -4, y0: 0, z0: -4, x1: 8, y1: 20, z1: 4 })
    world.fill(1, 1, -4, 8, 1, 4, STONE)
    world.fill(-4, 13, -4, 0, 13, 4, STONE)
    const { bot, pf } = setup(world, options, new Vec3(0.5, 14, 0.5))
    const slots: Array<{ slot: number } | null> = new Array(46).fill(null)
    slots[slot] = bucketAt(slot)
    const held: number[] = []
    Object.assign(bot, {
      quickBarSlot: 0,
      inventory: { slots, items: () => slots.filter(Boolean) },
      setQuickBarSlot: (i: number) => { Object.assign(bot, { quickBarSlot: i }); held.push(i) }
    })
    pf.fallRecovery.mode = 'recover'
    pf.movements.maxClutchDropDown = 30
    const stage = async (): Promise<void> => {
      pf.setGoal(new GoalBlock(4, 2, 0))
      for (let i = 0; i < 300 && held.length === 0 && slots[36] === null; i++) {
        bot.tick()
        await flush()
      }
      pf.stop()
      for (let i = 0; i < 3; i++) bot.tick()
    }
    return { bot, pf, slots, held, stage }
  }

  it('R1 counts ten-tick activations and puts back in the first free gap', async () => {
    const { bot, pf, held, stage } = drop(38)
    await stage()
    expect(held).to.deep.equal([2])
    let remaining = 0
    let finish = (): void => {}
    bot.activateBlock = async () => await new Promise<void>(resolve => { remaining = 10; finish = resolve })
    let looping = true
    const loop = (async () => {
      while (looping) await pf.activate(new Vec3(0, 13, 0), { approach: false, settle: false })
    })()
    let elapsed = 0
    while (held.length === 1 && elapsed < 215) {
      bot.tick()
      elapsed++
      if (held.length === 2) expect(remaining).to.equal(0)
      if (remaining > 0 && --remaining === 0) finish()
      await flush()
    }
    const during = [...held]
    looping = false
    finish()
    await loop
    expect(during).to.deep.equal([2, 0])
    expect(elapsed).to.be.within(197, 211)
  })

  for (const mode of ['off', 'recover'] as const) {
    it('R2 keeps the default held slot until an aborted activation settles in ' + mode, async () => {
      const { bot, pf, held, stage } = drop(38)
      await stage()
      let finish: (() => void) | undefined
      let clicked = -1
      bot.activateBlock = async () => {
        await new Promise<void>(resolve => { finish = resolve })
        clicked = (bot as unknown as { quickBarSlot: number }).quickBarSlot
      }
      const ac = new AbortController()
      const action = pf.activate(new Vec3(0, 13, 0), { approach: false, settle: false, signal: ac.signal }).catch((e: Error) => e.name)
      for (let i = 0; i < 20 && !finish; i++) { bot.tick(); await flush() }
      expect(finish).to.be.a('function')
      ac.abort()
      expect(await action).to.equal('ActionAborted')
      pf.fallRecovery.mode = mode
      for (let i = 0; i < (mode === 'off' ? 1 : 110); i++) bot.tick()
      const pending = [...held]
      finish!()
      await flush()
      bot.tick()
      expect({ pending, clicked, held }).to.deep.equal({ pending: [2], clicked: 2, held: [2, 0] })
    })
  }

  // Only a route-hosting instance counts openBlock's click; a default one runs openBlock as main does (round 4, F2).
  for (const [label, options, expected] of [
    ['R2 waits for the click started by openBlock while staged, on a hosting instance', ROUTE_OPTIONS, [[2], [2, 0]]],
    ['R2 does not wait for the click started by a default openBlock while staged, as before', defaults, [[2, 0], [2, 0]]]
  ] as const) it(label, async () => {
    const { bot, pf, held, stage } = drop(38, options)
    await stage()
    let finish: (() => void) | undefined
    Object.assign(bot, {
      waitForTicks: async () => {},
      activateBlock: async () => await new Promise<void>(resolve => { finish = resolve }),
      openBlock: async (block: unknown) => {
        void bot.activateBlock(block)
        return await new Promise(resolve => bot.once('windowOpen', resolve))
      }
    })
    const ac = new AbortController()
    const action = pf.open(new Vec3(0, 13, 0), { approach: false, signal: ac.signal }).catch((e: Error) => e.name)
    for (let i = 0; i < 20 && !finish; i++) { bot.tick(); await flush() }
    expect(finish).to.be.a('function')
    ac.abort()
    expect(await action).to.equal('ActionAborted')
    pf.fallRecovery.mode = 'off'
    bot.tick()
    const pending = [...held]
    finish!()
    await flush()
    bot.tick()
    expect([pending, held]).to.deep.equal(expected)
  })

  it('R3 counts calls on a replacement default instance as on a fresh default', async () => {
    const { bot, pf } = setup(flat())
    const probe = async (target: object): Promise<boolean> => {
      reach.trackOp(target, Promise.resolve())
      const running = reach.opsRunning(target)
      await flush()
      return running
    }
    pf.dispose()
    bot.loadPlugin(createPathfinder(defaults) as unknown as (b: unknown) => void)
    const fresh = setup(flat(), defaults)
    expect(await probe(bot)).to.equal(await probe(fresh.bot))
  })

  it('R4 keeps the default generator arity', () => {
    expect(setup(flat(), defaults).pf.getPathFromTo.length).to.equal(3)
  })

  it('R6 refuses a route during the recovery start inventory read', async () => {
    const { bot, pf } = setup(flat(), ROUTE_OPTIONS, new Vec3(0.5, 20, 0.5))
    bot.entity.onGround = false
    pf.fallRecovery.mode = 'recover'
    let attempt: Promise<string> | undefined
    Object.defineProperty(bot, 'quickBarSlot', { get () { attempt ??= ask(pf); return 0 } })
    for (let i = 0; i < 80 && !attempt; i++) bot.tick()
    expect(await attempt).to.equal('pf_busy')
  })

  it('R7 protects the eager first slice after an exclusion clears the goal', async () => {
    const { pf } = setup(flat())
    let attempt: Promise<string> | undefined
    let overlap = 0
    pf.movements.exclusionAreasStep.push(() => {
      if (!attempt) { pf.setGoal(null); attempt = ask(pf) }
      if (pf.openRoute !== null) overlap++
      return 0
    })
    pf.setGoal(new GoalBlock(8, 0, 0))
    expect([await attempt, overlap, await ask(pf)]).to.deep.equal(['pf_busy', 0, 'admitted'])
  })

  it('R7 guards snapshot warming from the movements warning callback', async () => {
    let attempt: Promise<string> | undefined
    const { pf } = setup(flat(), { ...ROUTE_OPTIONS, logger: { warn: () => { attempt = ask(pf) } } })
    // Make the warning deterministic even if another suite used the once-only warning.
    pf.movements.assertSupported = warn => warn!('unsupported')
    pf.setMovements(pf.movements)
    expect([await attempt, await ask(pf)]).to.deep.equal(['pf_busy', 'admitted'])
  })

  it('R8 counts the raw dig after its abort and timeout: until it settles, or 5 s after the timeout', async () => {
    const out: unknown[] = []
    for (const settles of [true, false]) {
      const world = flat()
      const bot = makeDriveableBot(world, new Vec3(0.5, 0, 0.5))
      let finish: (() => void) | undefined
      Object.assign(bot, {
        waitForTicks: async () => {},
        dig: async () => await new Promise<void>(resolve => { finish = resolve }),
        // A 2 s timeout: 10 ms and its slack.
        digTime: () => 10
      })
      bot.loadPlugin(createPathfinder(ROUTE_OPTIONS) as unknown as (b: unknown) => void)
      const pf = bot.pathfinder as Pathfinder
      const ac = new AbortController()
      const clock = fakeTime()
      try {
        let failed = ''
        const dig = pf.dig(new Vec3(1, -1, 0), {
          signal: ac.signal, equipTool: false, pacing: 'none', requireCursor: false, allowGeometric: true
        }).catch((e: Error) => { failed = e.name })
        for (let i = 0; i < 20 && !finish; i++) { bot.tick(); await flush() }
        expect(finish).to.be.a('function')
        ac.abort()
        // The abort alone does not end the wait: its timeout does.
        for (let i = 0; i < 50 && failed === ''; i++) { clock.advance(100); await flush() }
        await dig
        const asked = [await ask(pf)]
        if (settles) {
          finish!()
        } else {
          clock.advance(4800)
          await flush()
          asked.push(await ask(pf))
          clock.advance(200)
        }
        await flush()
        asked.push(await ask(pf))
        out.push([failed, ...asked])
      } finally { clock.restore() }
    }
    expect(out).to.deep.equal([
      ['ActionAborted', 'pf_busy', 'admitted'],
      ['ActionAborted', 'pf_busy', 'pf_busy', 'admitted']
    ])
  })

  for (const failure of ['getter', 'suspend', 'resume']) {
    it('R9 finishes disposal and reports the original rejection despite a throwing ' + failure, async () => {
      const { bot, pf } = setup(flat(), { ...ROUTE_OPTIONS, logger: { warn: () => {} } })
      const fail = (): never => { throw new Error(failure) }
      Object.defineProperty(bot, 'pathfinderAutoEat', {
        get: () => failure === 'getter' ? fail() : {
          suspend: () => { if (failure === 'suspend') fail() },
          resume: () => { if (failure === 'resume') fail() }
        }
      })
      const original = new Error('host')
      let ends = 0
      bot.on('pathfinder:route_end' as never, () => { ends++ })
      const result = pf.followRoute({ run: async () => { throw original }, step: () => null }).catch((e: Error) => e.message)
      let threw = false
      try { pf.dispose() } catch { threw = true }
      expect({ threw, detached: !bot.pathfinder, result: await result, ends }).to.deep.equal({ threw: false, detached: true, result: 'host', ends: 1 })
    })
  }

  it('R10 rejects a spread signal before run', async () => {
    const { pf } = setup(flat())
    const signal = { ...new AbortController().signal, aborted: false, addEventListener () {}, removeEventListener () {} } as AbortSignal
    const h = host()
    const result = pf.followRoute(h, { signal }).catch((e: Error) => e.name)
    h.finish()
    expect([await result, h.runs]).to.deep.equal(['TypeError', 0])
  })

  it('R10 forwards abort even if the reason throws', async () => {
    const { pf } = setup(flat())
    const { signal } = new AbortController()
    Object.defineProperty(signal, 'reason', { get () { throw new Error('reason') } })
    const h = host()
    let received: AbortSignal | undefined
    const going = pf.followRoute({ step: h.step, run: (s, id) => { received = s; return h.run(s, id) } }, { signal })
    // Invoke directly so a broken listener fails here instead of crashing Node on nextTick.
    try {
      const [forward] = getEventListeners(signal, 'abort')
      forward()
      expect(received?.aborted).to.equal(true)
    } finally { h.finish(); await going }
  })

  it('R10 sees an abort during listener registration: run starts with its signal aborted', async () => {
    const { pf } = setup(flat())
    const ac = new AbortController()
    const add = ac.signal.addEventListener.bind(ac.signal)
    ac.signal.addEventListener = (...args) => { ac.abort(); add(...args) }
    let atEntry: boolean | null = null
    const h = host()
    const run = h.run
    h.run = async (signal?: AbortSignal) => { atEntry = signal?.aborted ?? null; return await run() }
    const result = pf.followRoute(h, { signal: ac.signal }).catch((e: Error) => e.name)
    h.finish()
    await result
    expect([h.runs, atEntry, pf.openRoute]).to.deep.equal([1, true, null])
  })

  for (const late of [false, true]) {
    it('R12 gates explicit and automatic eating with the adapter installed ' + (late ? 'after' : 'before') + ' disposal', async () => {
      const { bot, pf } = setup(flat())
      const bites: Array<number | null> = []
      Object.assign(bot, { food: 10, autoEat: { eat: async () => { bites.push(pf.openRoute) } } })
      const install = (): void => bot.loadPlugin(autoEatIntegration({ checkEveryTicks: 1 }) as unknown as (b: unknown) => void)
      if (!late) install()
      const h = host()
      const going = pf.followRoute(h)
      pf.dispose()
      if (late) install()
      const adapter = (bot as unknown as { pathfinderAutoEat: { eatNow: () => Promise<boolean> } }).pathfinderAutoEat
      bot.tick()
      await flush()
      const ate = await adapter.eatNow()
      h.finish()
      await going
      bot.tick()
      await flush()
      expect({ ate, bites }).to.deep.equal({ ate: false, bites: [null] })
    })
  }

  it('R14 records action calls and direct hotbar and inventory writes', async () => {
    const { bot, strays } = makeRouteBot(flat(), new Vec3(0.5, 0, 0.5))
    const b = bot as unknown as Record<string, (block: unknown) => unknown>
    const calls = ['activateBlock', 'placeBlock', 'dig', 'swingArm', 'activateItem', 'toss']
    for (const method of calls) await b[method]?.(bot.blockAt(new Vec3(1, -1, 0)))
    const inv = bot.inventory as { slots: unknown[] }
    inv.slots[38] = null
    Object.assign(bot, { quickBarSlot: 5 })
    expect(strays.map(s => s.slice(8).replace(/\(.*\)$/, '()'))).to.deep.equal([...calls.map(m => m + '()'), 'inventory.slots[38] = null', 'quickBarSlot = 5'])
  })
})
