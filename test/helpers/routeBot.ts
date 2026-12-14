// A fake bot for route tests: makeDriveableBot's surface with real prismarine-physics behind it, mineflayer's tick
// order run by a synchronous pump, and a port that drives keys from its own wrap of simulatePlayer, as the builder's
// walker does. Every body write that is not the port's is recorded as a stray.
import { EventEmitter } from 'node:events'
import { createRequire } from 'node:module'
import { performance } from 'node:perf_hooks'
import { Vec3 } from 'vec3'
import { createPathfinder } from '../../src/plugin.js'
import { HopOracle } from '../../src/hopOracle.js'
import { PhysicsSim } from '../../src/physics.js'
import { PlayerSim } from '../../src/playerSim.js'
import { Snapshot } from '../../src/snapshot.js'
import { Solver } from '../../src/solver.js'
import { SolverWorkerHost, getSharedWorkerHost } from '../../src/worker/host.js'
import type { Pathfinder, RouteHost, RouteStepInfo } from '../../src/api.js'
import type { PathfinderOptions } from '../../src/types.js'
import { VoxelWorld, mcData } from './voxelWorld.js'
import { makeDriveableBot } from './fakeBot.js'
import type { DriveableBot } from './fakeBot.js'

const require = createRequire(import.meta.url)

export type Key = 'forward' | 'back' | 'left' | 'right' | 'jump' | 'sprint' | 'sneak'
export const KEYS: readonly Key[] = ['forward', 'back', 'left', 'right', 'jump', 'sprint', 'sneak']
const MOVE_KEYS = KEYS.filter(k => k !== 'sneak')

interface SimState { pos: Vec3, vel: Vec3, yaw: number, onGround: boolean, control: Record<Key, boolean>, jumpQueued: boolean }
const { Physics, PlayerState } = require('prismarine-physics') as {
  Physics: (data: unknown, world: unknown) => { simulatePlayer: (state: unknown, world: unknown) => unknown, playerHalfWidth: number, playerHeight: number }
  PlayerState: new (bot: unknown, control: unknown) => SimState & { apply: (bot: unknown) => void }
}

export const ROUTE_OPTIONS: PathfinderOptions = { routeHosting: true, hitboxPrecisionFix: false, useWorkerThreads: false }

/** The keys of one tick: an absent move key is up, an absent sneak stays as it is. */
export type TickKeys = Partial<Record<Key, boolean>>

/** Called inside every real tick: `pre` right before its simulation, `post` right after it. */
export interface TickHook { pre: (state: SimState) => void, post: (state: SimState) => void }

/** What the route's owner needs of the body. `state`: inside a tick, the state it simulates. */
export interface RoutePort {
  hook: (h: TickHook | null) => void
  write: (keys: TickKeys, state?: SimState) => void
  face: (yaw: number, state?: SimState) => void
  /** Every move key up; the shift key as it is. */
  release: (state?: SimState) => void
}

/** One simulated tick: the keys it ran with, then the keys and body its physicsTick listeners left. */
export interface TickRecord {
  ran: string
  after: string
  pos: [number, number, number]
  vel: [number, number, number]
  yaw: number
  onGround: boolean
}

export interface RouteBot {
  bot: DriveableBot
  pf: Pathfinder
  port: RoutePort
  /** n mineflayer ticks in one synchronous call, as a catch-up runs them. */
  tick: (n?: number) => void
  trace: TickRecord[]
  /** Body writes that are not the port's (so pf's), with the number of the last tick begun. */
  strays: string[]
  /** simulatePlayer calls since the port wrapped it: the pump's own, and anyone else's. */
  calls: { real: number, copies: number }
}

const held = (c: Record<string, boolean>): string => KEYS.filter(k => c[k]).join('+')

/** `client`: give the bot a packet client (an emitter), so pf listens for entity_velocity and explosion on it.
 * `before`: runs just before pf loads, as a plugin loaded ahead of it. */
export function makeRouteBot (world: VoxelWorld, start: Vec3, options: PathfinderOptions = ROUTE_OPTIONS, extra: { client?: boolean, before?: (bot: DriveableBot) => void } = {}): RouteBot {
  const bot = makeDriveableBot(world, start)
  if (extra.client === true) Object.assign(bot, { _client: new EventEmitter() })
  const physWorld = { getBlock: (pos: Vec3) => bot.blockAt(pos, false) }
  const physics = Physics(mcData, physWorld)
  const live = bot.controlState as Record<Key, boolean>
  const loose = bot as unknown as Record<string, unknown>
  // A body standing still keeps one tick of gravity, which is what finds its floor again each tick.
  bot.entity.velocity.y = -0.0784
  Object.assign(bot.entity, {
    pitch: 0, isInWater: false, isInLava: false, isInWeb: false, isCollidedHorizontally: false, isCollidedVertically: false,
    elytraFlying: false, attributes: {}
  })
  Object.assign(bot, {
    physics, jumpTicks: 0, jumpQueued: false, fireworkRocketDuration: 0,
    inventory: { slots: new Array(46).fill(null), items: () => [] },
    getControlState: (k: Key) => live[k]
  })

  // The body's write surface, each call credited to the port or recorded as a stray.
  const trace: TickRecord[] = []
  const strays: string[] = []
  let ticks = 0
  const stray = (what: string): void => { strays.push(`tick ${ticks}: ${what}`) }
  let mine = false
  const asPort = (fn: () => void): void => {
    mine = true
    try { fn() } finally { mine = false }
  }
  bot.setControlState = (k, value) => {
    if (!mine) stray(`setControlState(${k}, ${String(value)})`)
    if (live[k as Key] === value) return
    live[k as Key] = value
    if (k === 'jump' && value) loose.jumpQueued = true
  }
  bot.clearControlStates = () => {
    if (!mine) stray(`clearControlStates() with ${held(live) || 'no key'} held`)
    for (const k of KEYS) live[k] = false
  }
  bot.look = async (yaw, pitch) => {
    if (!mine) stray(`look(${yaw}, ${pitch})`)
    Object.assign(bot.entity, { yaw, pitch })
  }
  bot.lookAt = async () => { if (!mine) stray('lookAt()') }
  // Inventory and hotbar writes: the port makes none, so each one is a stray.
  let heldSlot = 0
  Object.defineProperty(bot, 'quickBarSlot', {
    get: () => heldSlot,
    set: (i: number) => { stray(`quickBarSlot = ${i}`); heldSlot = i },
    configurable: true,
    enumerable: true
  })
  Object.assign(bot, {
    setQuickBarSlot: (i: number) => {
      stray(`setQuickBarSlot(${i})`)
      heldSlot = i
    },
    clickWindow: async (slot: number, button: number, mode: number) => { stray(`clickWindow(${slot}, ${button}, ${mode})`) },
    equip: async (_item: unknown, destination: string) => { stray(`equip(${destination})`) }
  })
  const inventory = (bot as unknown as { inventory: { slots: unknown[] } }).inventory
  inventory.slots = new Proxy(inventory.slots, {
    set: (target, key, value) => {
      if (typeof key === 'string' && /^\d+$/.test(key)) stray(`inventory.slots[${key}] = ${value === null ? 'null' : 'an item'}`)
      return Reflect.set(target, key, value)
    }
  })
  // Block, item and hand calls: the port makes none either. The fake bot's own behaviour, where it has one, stays.
  for (const name of ['activateBlock', 'placeBlock', 'dig', 'swingArm', 'activateItem', 'deactivateItem', 'consume', 'toss', 'tossStack']) {
    const real = loose[name] as ((...a: unknown[]) => unknown) | undefined
    loose[name] = (...a: unknown[]): unknown => {
      stray(`${name}(${a.map(x => (x as { position?: Vec3 })?.position?.toString() ?? String(x)).join(', ')})`)
      return real !== undefined ? real.apply(bot, a) : Promise.resolve()
    }
  }

  extra.before?.(bot)
  // pf first, as the builder requires: its vine probe at load is never taken for a real tick.
  bot.loadPlugin(createPathfinder(options) as unknown as (b: unknown) => void)
  const pf = (bot as unknown as { pathfinder: Pathfinder }).pathfinder

  let hook: TickHook | null = null
  const calls = { real: 0, copies: 0 }
  const simulate = physics.simulatePlayer
  physics.simulatePlayer = function (this: unknown, state: unknown, w: unknown): unknown {
    // The real tick hands in the bot's own control object; anyone else's rollout has its own.
    if ((state as SimState).control !== live) {
      calls.copies++
      return simulate.call(this, state, w)
    }
    calls.real++
    hook?.pre(state as SimState)
    const result = simulate.call(this, state, w)
    hook?.post(state as SimState)
    return result
  }

  const port: RoutePort = {
    hook: (h) => {
      if (h !== null && hook !== null) throw new Error('a step program already runs on this body')
      hook = h
    },
    write: (keys, state) => {
      asPort(() => {
        for (const k of MOVE_KEYS) bot.setControlState(k, keys[k] === true)
        if (keys.sneak !== undefined) bot.setControlState('sneak', keys.sneak)
      })
      if (state !== undefined) state.jumpQueued = loose.jumpQueued as boolean
    },
    face: (yaw, state) => {
      asPort(() => { void bot.look(yaw, 0, true) })
      if (state !== undefined) state.yaw = yaw
    },
    release: (state) => { port.write({}, state) }
  }

  const body = (): string => {
    const e = bot.entity
    return JSON.stringify([e.position, e.velocity, e.yaw, (e as unknown as { pitch: number }).pitch, held(live)])
  }
  /** Position, velocity and look as the last pump left them: only a direct write moves them between pumps. */
  const still = (): string => JSON.stringify([bot.entity.position, bot.entity.velocity])
  let left = still()
  const tick = (n = 1): void => {
    if (still() !== left) stray(`body moved between pumps: ${left} -> ${still()}`)
    for (let i = 0; i < n; i++) {
      ticks++
      const state = new PlayerState(bot, live)
      physics.simulatePlayer(state, physWorld)
      const ran = held(state.control)
      state.apply(bot)
      const before = body()
      bot.emit('physicsTick')
      const e = bot.entity
      trace.push({
        ran, after: held(live), pos: [e.position.x, e.position.y, e.position.z], vel: [e.velocity.x, e.velocity.y, e.velocity.z],
        yaw: e.yaw, onGround: e.onGround
      })
      if (body() !== before) stray(`body changed in physicsTick: ${before} -> ${body()}`)
    }
    left = still()
  }
  return { bot, pf, port, tick, trace, strays, calls }
}

export interface RouteEnd { ok: boolean, reason?: string, detail?: string, thrown?: true }

/** One tick of a script: its keys, its yaw if it turns, and the step it belongs to. */
export interface ScriptTick { keys: TickKeys, yaw?: number, step?: RouteStepInfo }

/** The same tick `n` times. */
export const times = (n: number, t: ScriptTick): ScriptTick[] => new Array<ScriptTick>(n).fill(t)

export interface ScriptHost extends RouteHost<RouteEnd> {
  /** How often step() was read. */
  reads: () => number
  signal: () => AbortSignal | null
}

/**
 * A program as the builder's runProgram runs one: keys in `pre`, its end in `post`, the move keys up on every way
 * out, the promise settled after the synchronous run of ticks. An abort ends it at the next `pre`, or between runs of
 * ticks with no tick at all (its wait for the next tick rejects). step() is the step the last tick ran in, so null only
 * on a tick after the program's end. Each run starts the script again.
 */
export function scriptHost (port: RoutePort, script: readonly ScriptTick[], end: RouteEnd = { ok: true }): ScriptHost {
  let reads = 0
  let given: AbortSignal | null = null
  let now: RouteStepInfo | null = null
  return {
    reads: () => reads,
    signal: () => given,
    step: () => { reads++; return now },
    run: async (signal: AbortSignal): Promise<RouteEnd> => {
      given = signal
      now = null
      let at = -1
      let result: RouteEnd | null = null
      let released = false
      let finish = (): void => {}
      const done = new Promise<void>(resolve => { finish = resolve })
      const onAbort = (): void => { finish() }
      signal.addEventListener('abort', onAbort, { once: true })
      port.hook({
        pre: (state) => {
          if (result === null && signal.aborted) {
            result = { ok: false, reason: 'aborted' }
            finish()
          }
          if (result !== null) {
            now = null
            if (!released) port.release(state)
            released = true
            return
          }
          const t = script[++at]
          now = t.step ?? { i: 0, kind: 'level', phase: 'walk' }
          port.write(t.keys, state)
          if (t.yaw !== undefined) port.face(t.yaw, state)
        },
        post: () => {
          if (result !== null || at < script.length - 1) return
          result = end
          finish()
        }
      })
      try {
        await done
        return result ?? { ok: false, reason: 'aborted' }
      } finally {
        signal.removeEventListener('abort', onAbort)
        now = null
        port.hook(null)
        port.release()
      }
    }
  }
}

/** Runs a script on the port with no route: the owner's own moves around a travel (the builder's adjust). */
export async function drive (port: RoutePort, script: readonly ScriptTick[]): Promise<RouteEnd> {
  return await scriptHost(port, script).run(new AbortController().signal, 0)
}

/** Puts the shared worker host's warn back after each test of the suite this is called in: a pf given a logger
 * replaces it for the whole process. */
export function keepSharedWarn (): void {
  let before: SolverWorkerHost['warn'] | null = null
  beforeEach(() => { before = getSharedWorkerHost().warn })
  afterEach(() => { if (before !== null) getSharedWorkerHost().warn = before })
}

/** Lets promise continuations run. */
export async function flush (): Promise<void> {
  await new Promise(resolve => setImmediate(resolve))
}

/** The route branch's own counters (plugin.ts ROUTE_STATS), undefined where there is no branch. */
export function routeStats (pf: Pathfinder): { entered: number, ticks: number } | undefined {
  return (pf as unknown as Record<symbol, { entered: number, ticks: number } | undefined>)[Symbol.for('bulba-pathfinder.routeStats')]
}

/** setTimeout and performance.now on a clock the test moves. */
export function fakeTime (): { advance: (ms: number) => void, restore: () => void } {
  const realSet = globalThis.setTimeout
  const realClear = globalThis.clearTimeout
  const realNow = performance.now
  let ahead = 0
  const now = (): number => realNow.call(performance) + ahead
  interface Timer { at: number, fn: () => void, unref: () => Timer }
  let timers: Timer[] = []
  performance.now = now
  globalThis.setTimeout = ((fn: () => void, ms = 0) => {
    const t: Timer = { at: now() + ms, fn, unref: () => t }
    timers.push(t)
    return t
  }) as unknown as typeof setTimeout
  globalThis.clearTimeout = ((t: unknown) => { timers = timers.filter(x => x !== t) }) as typeof clearTimeout
  return {
    advance: (ms) => {
      ahead += ms
      const due = timers.filter(t => t.at <= now())
      timers = timers.filter(t => t.at > now())
      for (const t of due) t.fn()
    },
    restore: () => {
      delete (performance as unknown as { now?: unknown }).now
      globalThis.setTimeout = realSet
      globalThis.clearTimeout = realClear
    }
  }
}

/**
 * Counts pf's own work by name: solver slices, worker requests (the hop pipeline runs only there), world columns read
 * (a snapshot build), snapshot cells looked up (a block update patched in), resets and soft replans (both clear the collision index), kernel steps and hop searches.
 * 'tick opened' is the monitor's own tick: idle ticks have it, route ticks do not.
 */
export function spyWork (rb: RouteBot): { count: () => Record<string, number>, restore: () => void } {
  const counts: Record<string, number> = {}
  const undo: Array<() => void> = []
  const wrap = (name: string, target: object, method: string): void => {
    const t = target as Record<string, (...args: unknown[]) => unknown>
    const own = Object.prototype.hasOwnProperty.call(t, method)
    const real = t[method]
    if (typeof real !== 'function') throw new Error(`nothing to spy on: ${name}`)
    counts[name] = 0
    t[method] = function (this: unknown, ...args: unknown[]) {
      counts[name]++
      return real.apply(this, args)
    }
    undo.push(() => { if (own) t[method] = real; else delete t[method] })
  }
  wrap('solver slice', Solver.prototype, 'compute')
  wrap('worker solve', SolverWorkerHost.prototype, 'solve')
  wrap('worker prewarm', SolverWorkerHost.prototype, 'prewarm')
  wrap('snapshot column', rb.bot.world as object, 'getColumn')
  wrap('snapshot cell', Snapshot.prototype, 'index')
  wrap('reset or replan', rb.pf.movements, 'clearCollisionIndex')
  wrap('profile read', rb.pf.movements, 'toConfig')
  wrap('kernel step', PlayerSim.prototype, 'step')
  wrap('tick opened', PhysicsSim.prototype, 'beginTick')
  wrap('hop search', HopOracle.prototype, 'stands')
  return { count: () => ({ ...counts }), restore: () => { for (const u of undo) u() } }
}
