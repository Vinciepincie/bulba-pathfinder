// Merge review round 3: each `it` names its item (number in the round-3 list) and what the route contract, or the
// default path, promises.
import { EventEmitter } from 'node:events'
import { expect } from 'chai'
import { Vec3 } from 'vec3'
import prismarineItem from 'prismarine-item'
import { createPathfinder } from '../src/plugin.js'
import { Movements } from '../src/movements.js'
import { GoalBlock } from '../src/goals.js'
import { VoxelWorld, STONE, WATER, applyProfile, mcData } from './helpers/voxelWorld.js'
import { makeDriveableBot, makeFakePhysics } from './helpers/fakeBot.js'
import type { DriveableBot } from './helpers/fakeBot.js'
import { flush, keepSharedWarn, makeRouteBot, ROUTE_OPTIONS } from './helpers/routeBot.js'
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

const DEFAULT: PathfinderOptions = { hitboxPrecisionFix: false, useWorkerThreads: false }

/** A clutch-drop world: a ledge at y 13, the floor at y 1. The bot starts on the ledge, a bucket in hotbar slot 2. */
function ledge (options: PathfinderOptions): { bot: DriveableBot, pf: Pathfinder, held: number[], stage: () => Promise<void> } {
  const world = new VoxelWorld({ x0: -4, y0: 0, z0: -4, x1: 8, y1: 20, z1: 4 })
  world.fill(1, 1, -4, 8, 1, 4, STONE)
  world.fill(-4, 13, -4, 0, 13, 4, STONE)
  const { bot, pf } = setup(world, options, new Vec3(0.5, 14, 0.5))
  const slots: Slot[] = new Array(46).fill(null)
  slots[38] = item('water_bucket', 38)
  const held: number[] = []
  Object.assign(bot, {
    quickBarSlot: 0,
    currentWindow: null,
    inventory: { slots, items: () => slots.filter(Boolean) },
    setQuickBarSlot: (i: number) => { Object.assign(bot, { quickBarSlot: i }); held.push(i) }
  })
  pf.fallRecovery.mode = 'recover'
  pf.movements.maxClutchDropDown = 30
  const stage = async (): Promise<void> => {
    pf.setGoal(new GoalBlock(4, 2, 0))
    for (let i = 0; i < 300 && held.length === 0; i++) {
      bot.tick()
      await flush()
    }
    pf.stop()
    for (let i = 0; i < 3; i++) bot.tick()
  }
  return { bot, pf, held, stage }
}

type Slot = { slot: number, name: string, count: number } | null
const Item = (prismarineItem as unknown as (v: string) => new (type: number, count: number) => NonNullable<Slot>)(mcData.version.minecraftVersion as string)
const item = (name: string, slot: number, count = 1): NonNullable<Slot> => {
  const b = new Item((mcData.itemsByName as Record<string, { id: number }>)[name].id, count)
  b.slot = slot
  return b
}

describe('route hosting: merge review round 3', function () {
  this.timeout(60000)
  keepSharedWarn()

  describe('1 (R11): a rejected put-back is judged by what the slot holds when the server says no', () => {
    /** An unplanned recovery in the air with a bucket in main slot 14; each click waits for `settle`. */
    function airborne (hotbar: Slot, routeHosting = true): { bot: DriveableBot, pf: Pathfinder, slots: Slot[], warnings: string[], clicks: Array<{ slot: number, settle: (ok: boolean) => void }> } {
      const warnings: string[] = []
      const { bot, pf } = setup(flat(), { ...ROUTE_OPTIONS, routeHosting, logger: { warn: (s: string) => { warnings.push(s) } } }, new Vec3(0.5, 20, 0.5))
      const slots: Slot[] = new Array(46).fill(null)
      slots[14] = item('water_bucket', 14)
      slots[36] = hotbar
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
                const a = slots[slot]
                const b = slots[36 + hb]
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
      return { bot, pf, slots, warnings, clicks }
    }

    it('staging still pending when recovery is switched off: confirmed, then the put-back is refused, routes wait', async () => {
      const { bot, pf, clicks } = airborne(null)
      for (let i = 0; i < 200 && clicks.length < 1; i++) bot.tick()
      expect(clicks.length, 'staged').to.equal(1)
      pf.fallRecovery.mode = 'off'
      bot.tick()
      expect(clicks.length, 'put-back sent').to.equal(2)
      clicks[0].settle(true)
      clicks[1].settle(false)
      await flush()
      bot.entity.onGround = true
      bot.tick()
      bot.tick()
      expect(await ask(pf)).to.equal('fall_staged')
    })

    it('the same item name on both sides (a stack of empty buckets held, the water poured): routes wait', async () => {
      const { bot, pf, slots, clicks, warnings } = airborne(item('bucket', 36, 16))
      for (let i = 0; i < 200 && clicks.length < 1; i++) bot.tick()
      expect(clicks.length, 'staged').to.equal(1)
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
      expect(warnings.length === 1 && warnings[0].includes('routes wait until that slot changes')).to.equal(true)
      slots[36] = item('bucket', 36, 17)
      bot.tick()
      expect(await ask(pf)).to.equal('admitted')
    })

    it('a bot that hosts no routes: the refused put-back warning does not mention routes', async () => {
      const { bot, pf, slots, clicks, warnings } = airborne(item('bucket', 36, 16), false)
      for (let i = 0; i < 200 && clicks.length < 1; i++) bot.tick()
      expect(clicks.length, 'staged').to.equal(1)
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
      expect(warnings.length).to.equal(1)
      expect(warnings[0]).to.not.include('routes')
    })

    it('staging and put-back both refused: the hotbar holds what it held before, nothing is stuck', async () => {
      const { bot, pf, clicks, warnings } = airborne(null)
      for (let i = 0; i < 200 && clicks.length < 1; i++) bot.tick()
      pf.fallRecovery.mode = 'off'
      bot.tick()
      expect(clicks.length, 'put-back sent').to.equal(2)
      clicks[0].settle(false)
      clicks[1].settle(false)
      await flush()
      bot.entity.onGround = true
      bot.tick()
      expect({ code: await ask(pf), warned: warnings.length }).to.deep.equal({ code: 'admitted', warned: 1 })
      expect(warnings[0], 'nothing to wait for').to.not.include('routes wait')
    })

    it('a resync that put the slots back before the refusal is read: nothing is stuck', async () => {
      const { bot, pf, slots, clicks } = airborne(item('stone', 36, 5))
      for (let i = 0; i < 200 && clicks.length < 1; i++) bot.tick()
      clicks[0].settle(true)
      await flush()
      pf.fallRecovery.mode = 'off'
      bot.tick()
      expect(clicks.length, 'put-back sent').to.equal(2)
      // window_items in the same turn as the rejection, before its continuation runs.
      const staged = slots[36]
      slots[36] = slots[14]; slots[14] = staged
      clicks[1].settle(false)
      await flush()
      bot.entity.onGround = true
      bot.tick()
      expect(await ask(pf)).to.equal('admitted')
    })
  })

  describe('2 (R2): openBlock\'s click is counted only on a route-hosting instance', () => {
    // Default instances run openBlock as main does: a click an aborted open left running does not hold the put-back.
    const cases = [
      ['a hosting instance: an aborted open\'s click holds a later staging\'s put-back', ROUTE_OPTIONS, [[2], [2, 0]]],
      ['a default instance in recover mode: the put-back does not wait for it, as before', DEFAULT, [[2, 0], [2, 0]]]
    ] as const
    for (const [label, options, expected] of cases) {
      it(label, async () => {
        const { bot, pf, held, stage } = ledge(options)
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
        for (let i = 0; i < 20 && finish === undefined; i++) { bot.tick(); await flush() }
        expect(finish).to.be.a('function')
        ac.abort()
        expect(await action).to.equal('ActionAborted')
        await stage()
        expect(held).to.deep.equal([2])
        pf.fallRecovery.mode = 'off'
        bot.tick()
        const pending = [...held]
        finish!()
        await flush()
        bot.tick()
        expect([pending, held]).to.deep.equal(expected)
      })
    }
  })

  /** Every fall mode on a default instance, a clutch staged or not: openBlock runs as on main 1a47089. */
  const DEFAULT_MODES = [
    ['observe', false], ['off', false], ['recover', false],
    ['observe', true], ['off', true], ['recover', true]
  ] as const
  const modeLabel = (mode: string, staged: boolean): string => `a default instance in ${mode} mode${staged ? ', a clutch staged first' : ''}`

  describe('8 (R2): a rejected activation inside openBlock', () => {
    // Policy: only a route-hosting instance counts the click, and so handles its rejection. A default instance leaves
    // openBlock as mineflayer has it, and a rejection it leaves stays unhandled, as on main.
    const cases = [
      ...DEFAULT_MODES.map(([mode, staged]) => [`${modeLabel(mode, staged)}: unhandled, as before`, DEFAULT, mode, staged, false, true] as const),
      ['a hosting instance: handled', ROUTE_OPTIONS, 'observe', false, false, false] as const,
      ['an activateBlock that handles its own click, in recover mode: no report', DEFAULT, 'recover', false, true, false] as const
    ]
    for (const [label, options, mode, staged, selfHandled, reported] of cases) {
      it(label, async () => {
        const { bot, pf, stage } = ledge(options)
        if (staged) await stage()
        pf.fallRecovery.mode = mode
        const seen: unknown[] = []
        let calls = 0
        const refused = new Error('activation refused')
        const onUnhandled = (reason: unknown): void => { seen.push(reason) }
        // Mocha re-emits what it traps: only this listener, for the test's span.
        const others = process.listeners('unhandledRejection')
        process.removeAllListeners('unhandledRejection')
        process.on('unhandledRejection', onUnhandled)
        try {
          Object.assign(bot, {
            waitForTicks: async () => {},
            activateBlock: () => {
              calls++
              const click = Promise.reject(refused)
              if (selfHandled) click.catch(() => {})
              return click
            },
            openBlock: async (block: unknown) => {
              void bot.activateBlock(block)
              return await new Promise(resolve => bot.once('windowOpen', resolve))
            }
          })
          const ac = new AbortController()
          const action = pf.open(new Vec3(0, 13, 0), { approach: false, signal: ac.signal }).catch((e: Error) => e.name)
          for (let i = 0; i < 3; i++) { bot.tick(); await flush() }
          ac.abort()
          await action
          await new Promise(resolve => setTimeout(resolve, 20))
        } finally {
          process.removeListener('unhandledRejection', onUnhandled)
          for (const l of others) process.on('unhandledRejection', l)
        }
        expect(calls).to.be.greaterThan(0)
        expect(seen.length).to.equal(reported ? calls : 0)
        for (const r of seen) expect(r).to.equal(refused)
      })
    }
  })

  describe('8 (R2): a one-shot activateBlock wrapper on a default instance', () => {
    // A plugin's wrapper that takes itself off after its first call, if it is still the bot's: it sees itself, as on main.
    for (const [mode, staged] of DEFAULT_MODES) {
      it(`${modeLabel(mode, staged)}: openBlock calls the bot's own function, and the wrapper takes itself off`, async () => {
        const { bot, pf, stage } = ledge(DEFAULT)
        if (staged) await stage()
        pf.fallRecovery.mode = mode
        const loose = bot as unknown as { activateBlock: (...a: unknown[]) => unknown }
        const base = async (): Promise<void> => {}
        let shots = 0
        const seenInOpen: boolean[] = []
        const oneShot = function (...a: unknown[]): unknown {
          shots++
          if (loose.activateBlock === oneShot) loose.activateBlock = base
          return base(...(a as []))
        }
        Object.assign(bot, {
          waitForTicks: async () => {},
          activateBlock: oneShot,
          openBlock: async (block: unknown) => {
            seenInOpen.push(loose.activateBlock === oneShot)
            void loose.activateBlock(block)
            return await new Promise(resolve => bot.once('windowOpen', resolve))
          }
        })
        const ac = new AbortController()
        const action = pf.open(new Vec3(0, 13, 0), { approach: false, signal: ac.signal }).catch((e: Error) => e.name)
        for (let i = 0; i < 3; i++) { bot.tick(); await flush() }
        ac.abort()
        await action
        expect({ first: seenInOpen[0], shots, after: loose.activateBlock === base }).to.deep.equal({ first: true, shots: 1, after: true })
      })
    }
  })

  describe('4 (R5/R8): the open action\'s resync jump when its tick wait fails', () => {
    const cases = [
      ['a hosting instance lets go of the jump and the queued jump it made', ROUTE_OPTIONS, false, { jump: false, queued: false }],
      ['a hosting instance keeps a jump that was down before', ROUTE_OPTIONS, true, { jump: true, queued: true }],
      ['a default instance is unchanged', DEFAULT, false, { jump: true, queued: true }]
    ] as const
    for (const [label, options, heldBefore, left] of cases) {
      it(label, async () => {
        const { bot, pf } = setup(flat(), options)
        const loose = bot as unknown as { jumpQueued: boolean, controlState: Record<string, boolean> }
        const set = bot.setControlState.bind(bot)
        let pressed = false
        // As mineflayer: a press queues a jump that only a physics tick takes.
        bot.setControlState = (k: never, v: boolean) => {
          if (k === 'jump' && v) { pressed = true; if (!loose.controlState.jump) loose.jumpQueued = true }
          set(k, v)
        }
        loose.jumpQueued = false
        Object.assign(bot, {
          // The resync's one-tick wait gets no physics tick: mineflayer's wait gives up.
          waitForTicks: async (n: number) => { if (n === 1 && pressed) throw new Error('Timeout waiting for 1 ticks after 5050ms') },
          activateBlock: async () => {},
          openBlock: async () => await new Promise(() => {})
        })
        if (heldBefore) bot.setControlState('jump', true)
        pressed = false
        let done = false
        const opening = pf.open(new Vec3(1, -1, 0), { approach: false, windowTimeout: 5 }).then(() => null, (e: Error) => e.message).finally(() => { done = true })
        for (let i = 0; i < 400 && !done; i++) { bot.tick(); loose.jumpQueued = heldBefore; await new Promise(resolve => setTimeout(resolve, 1)) }
        expect(await opening).to.match(/Timeout waiting/)
        expect({ jump: loose.controlState.jump, queued: loose.jumpQueued }).to.deep.equal(left)
      })
    }
  })


  describe('7: a self velocity packet on a version with lpVec3 velocity', () => {
    /** A hosting bot whose protocol carries velocity as lpVec3 (1.21.11 among them), with a packet client. */
    function lpBot (): { bot: DriveableBot, pf: Pathfinder, client: EventEmitter } {
      const world = flat()
      const bot = makeDriveableBot(world, new Vec3(0.5, 0, 0.5))
      Object.assign(bot.physics, { playerHalfWidth: 0.3, playerHeight: 1.8 })
      const client = new EventEmitter()
      const types = { packet_entity_velocity: ['container', [{ name: 'entityId', type: 'varint' }, { name: 'velocity', type: 'lpVec3' }]] }
      Object.assign(bot, { _client: client, registry: Object.assign(Object.create(bot.registry as object), { protocol: { play: { toClient: { types } } } }) })
      Object.assign(bot.entity, { id: 7 })
      bot.loadPlugin(createPathfinder({ physicsFactory: () => makeFakePhysics(world, bot), ...ROUTE_OPTIONS }) as unknown as (b: unknown) => void)
      const pf = (bot as unknown as { pathfinder: Pathfinder }).pathfinder
      pf.setMovements(applyProfile(new Movements(bot as never) as never) as unknown as Movements)
      return { bot, pf, client }
    }

    it('is applied with no route open, and left to the route owner inside one', async () => {
      const { bot, pf, client } = lpBot()
      client.emit('entity_velocity', { entityId: 7, velocity: { x: 0.25, y: 0.375, z: 0 } })
      const outside = bot.entity.velocity.toArray()
      bot.entity.velocity.set(0, 0, 0)
      const h = host()
      const going = pf.followRoute(h)
      await flush()
      expect(pf.openRoute).to.equal(1)
      client.emit('entity_velocity', { entityId: 7, velocity: { x: 0.25, y: 0.375, z: 0 } })
      const inside = bot.entity.velocity.toArray()
      h.finish()
      await going
      expect({ outside, inside }).to.deep.equal({ outside: [0.25, 0.375, 0], inside: [0, 0, 0] })
    })

    it('a knock told inside a route is still heard as one by fall recovery after it', async () => {
      const { bot, pf, client } = lpBot()
      const causes: string[] = []
      bot.on('pathfinder:fall_start', (info: { cause: string }) => { causes.push(info.cause) })
      const h = host()
      const going = pf.followRoute(h)
      await flush()
      client.emit('entity_velocity', { entityId: 7, velocity: { x: 0.25, y: 0.375, z: 0 } })
      h.finish()
      await going
      bot.entity.position.set(0.5, 20, 0.5)
      bot.entity.velocity.set(0.25, -0.2, 0)
      bot.entity.onGround = false
      for (let i = 0; i < 3 && causes.length === 0; i++) bot.tick()
      expect(causes).to.deep.equal(['knockback'])
    })
  })

  describe('5 (R7): the eager goal check in setGoal is a search callback', () => {
    it('a route asked for from that isEnd, after it cleared the goal, is refused pf_busy', async () => {
      const { bot, pf } = setup(flat())
      let code: string | null = null
      let calls = 0
      const goal = {
        isEnd: () => {
          if (calls++ === 0) {
            pf.setGoal(null)
            const h = host()
            const going = pf.followRoute(h)
            h.finish()
            going.then(() => { code = 'admitted' }, (e: RouteRefusedError) => { code = e.code })
          }
          return false
        },
        heuristic: () => 0,
        hasChanged: () => false,
        isValid: () => true
      }
      pf.setGoal(goal as never)
      await flush()
      bot.tick()
      expect(code).to.equal('pf_busy')
    })
  })

  describe('6: a forced move off the path', () => {
    it('a route asked for from its path_reset listener is refused, and no key of a route is let go of', async () => {
      const { bot, pf } = setup(flat())
      pf.setGoal(new GoalBlock(12, 0, 0))
      for (let i = 0; i < 100 && !pf.isMoving(); i++) { bot.tick(); await flush() }
      for (let i = 0; i < 3; i++) { bot.tick(); await flush() }
      expect(pf.isMoving(), 'walking').to.equal(true)
      const real = bot.setControlState.bind(bot)
      const inRoute: string[] = []
      bot.setControlState = (k: never, v: boolean) => { if (pf.openRoute !== null) inRoute.push(`${String(k)}=${String(v)}`); real(k, v) }
      let code: string | null = null
      const h = host(() => { bot.setControlState('forward', true) })
      bot.once('path_reset', () => {
        pf.setGoal(null)
        const going = pf.followRoute(h)
        going.then(() => { code = 'admitted' }, (e: RouteRefusedError) => { code = e.code })
      })
      bot.entity.position.set(0.5, 0, 8.5)
      bot.entity.velocity.set(0, 0, 0)
      bot.entity.onGround = true
      bot.emit('forcedMove')
      await flush()
      h.finish()
      await flush()
      expect({ code, inRoute }).to.deep.equal({ code: 'pf_busy', inRoute: [] })
    })
  })

  describe('3 (R5): a float jump pressed for a goal during a shared pause', () => {
    it('is let go of when unstick clears that goal, so a route after the pause does not start with it', async () => {
      const world = flat()
      world.fill(-8, 0, -8, 24, 8, 24, WATER)
      const rb = makeRouteBot(world, new Vec3(0.5, 2, 0.5))
      rb.tick(40)
      expect(rb.bot.controlState.jump, 'idle, nothing pressed').to.equal(false)
      const asked = rb.pf.interrupt('watcher', { exclusive: false })
      rb.tick(2)
      const handle = await asked
      rb.pf.setGoal(new GoalBlock(0, 2, 0))
      rb.tick()
      expect(rb.bot.controlState.jump, 'pressed for the goal').to.equal(true)
      expect(await rb.pf.unstick()).to.equal(true)
      handle.release()
      await flush()
      const queued = (): boolean => (rb.bot as unknown as { jumpQueued?: boolean }).jumpQueued === true
      let atRun: { jump: boolean, queued: boolean } | null = null
      const route = async (): Promise<string> => await rb.pf.followRoute({ run: async () => { atRun = { jump: rb.bot.controlState.jump, queued: queued() }; return { ok: true } }, step: () => null })
        .then(() => 'admitted', (err: { code?: string }) => err.code ?? String(err))
      // The press queued a jump in mineflayer that letting go of the key does not clear: the next tick takes it.
      const sameTick = { code: await route(), queued: queued() }
      rb.tick()
      expect({ sameTick, code: await route(), atRun }).to.deep.equal({ sameTick: { code: 'pf_leftover', queued: true }, code: 'admitted', atRun: { jump: false, queued: false } })
    })

    it('a claim whose jump someone let go of is dropped when the goal ends: a later press is the owner\'s', async () => {
      const world = flat()
      world.fill(-8, 0, -8, 24, 8, 24, WATER)
      const rb = makeRouteBot(world, new Vec3(0.5, 2, 0.5))
      rb.tick(40)
      const asked = rb.pf.interrupt('watcher', { exclusive: false })
      rb.tick(2)
      const handle = await asked
      rb.pf.setGoal(new GoalBlock(0, 2, 0))
      rb.tick()
      expect(rb.bot.controlState.jump, 'pressed for the goal').to.equal(true)
      rb.bot.setControlState('jump', false)
      // unstick clears the goal at once; the owner presses jump before it settles.
      const unstuck = rb.pf.unstick()
      rb.bot.setControlState('jump', true)
      expect(await unstuck).to.equal(true)
      handle.release()
      await flush()
      for (let i = 0; i < 30; i++) rb.bot.emit('physicsTick')
      expect(rb.bot.controlState.jump, 'the owner\'s jump stays').to.equal(true)
    })
  })
})
