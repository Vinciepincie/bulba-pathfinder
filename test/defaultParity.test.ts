// The default stays the default (route-hosting plan, F6). Without routeHosting the fixtures give the F0 golden, pf
// registers the same listeners in the same order, the route branch never runs, and nothing else can open a route.
import { spawn } from 'node:child_process'
import { EventEmitter } from 'node:events'
import { readdirSync, readFileSync } from 'node:fs'
import { dirname, join } from 'node:path'
import { fileURLToPath } from 'node:url'
import { expect } from 'chai'
import { Vec3 } from 'vec3'
import { createPathfinder } from '../src/plugin.js'
import { Movements } from '../src/movements.js'
import { GoalBlock } from '../src/goals.js'
import prismarineItem from 'prismarine-item'
import { VoxelWorld, STONE, WATER, applyProfile, mcData } from './helpers/voxelWorld.js'
import { makeDriveableBot, makeFakePhysics } from './helpers/fakeBot.js'
import { makeRouteBot } from './helpers/routeBot.js'
import type { DriveableBot } from './helpers/fakeBot.js'
import type { Pathfinder, RouteStepInfo } from '../src/api.js'
import type { PathfinderOptions } from '../src/types.js'

const root = join(dirname(fileURLToPath(import.meta.url)), '..')
/** The fixtures the golden covers: parity.test.ts's FIXTURES, not imported so its root hooks stay out of this file. */
const FIXTURES = ['executor', 'pause', 'interrupt', 'physicalStop', 'fallRecovery']
const DEFAULT: PathfinderOptions = { useWorkerThreads: false }
const ROUTE: PathfinderOptions = { routeHosting: true, hitboxPrecisionFix: false, useWorkerThreads: false }

function flat (): VoxelWorld {
  const world = new VoxelWorld({ x0: -8, y0: -12, z0: -8, x1: 24, y1: 24, z1: 24 })
  world.fill(-8, -1, -8, 24, -1, 24, STONE)
  return world
}

function makeBot (world: VoxelWorld): DriveableBot {
  const bot = makeDriveableBot(world, new Vec3(0.5, 0, 0.5))
  Object.assign(bot.physics, { playerHalfWidth: 0.3, playerHeight: 1.8 })
  return bot
}

function load (bot: DriveableBot, world: VoxelWorld, options: PathfinderOptions): Pathfinder {
  bot.loadPlugin(createPathfinder({ physicsFactory: () => makeFakePhysics(world, bot), ...options }) as unknown as (b: unknown) => void)
  const pf = (bot as unknown as { pathfinder: Pathfinder }).pathfinder
  pf.setMovements(applyProfile(new Movements(bot as never) as never) as unknown as Movements)
  return pf
}

function routeStats (pf: Pathfinder): { entered: number, ticks: number } | undefined {
  return (pf as unknown as Record<symbol, { entered: number, ticks: number } | undefined>)[Symbol.for('bulba-pathfinder.routeStats')]
}

/** A listener's name, or `anon`: what the order pin compares. */
const label = (fn: unknown): string => typeof fn === 'function' && fn.name !== '' ? fn.name : 'anon'

/** Every listener added on the bot and its client, in order, while `fn` runs. */
function registrations (bot: DriveableBot, fn: () => void): string[] {
  const seen: string[] = []
  const undo: Array<() => void> = []
  for (const [who, em] of [['bot', bot], ['client', (bot as unknown as { _client: EventEmitter })._client]] as const) {
    const e = em as unknown as Record<string, (...a: unknown[]) => unknown>
    for (const m of ['on', 'addListener', 'prependListener', 'once', 'prependOnceListener']) {
      const orig = e[m]
      e[m] = function (this: unknown, name: unknown, f: unknown) {
        seen.push(`${who}.${m} ${String(name)} ${label(f)}`)
        return orig.call(this, name, f)
      }
      undo.push(() => { e[m] = orig })
    }
  }
  try { fn() } finally { for (const u of undo) u() }
  return seen
}

/** A bot with a packet client, as a real one has; nothing in these tests sends on it. */
function clientBot (world: VoxelWorld): DriveableBot {
  const bot = makeBot(world)
  ;(bot as unknown as { _client: EventEmitter })._client = new EventEmitter()
  return bot
}

/** What pf registers at inject, at 1a47089 (before route hosting), checked against that commit's src. */
const INJECT = [
  'bot.on blockUpdate anon',
  'bot.on death anon',
  'bot.on respawn anon',
  'bot.on end anon',
  'bot.on forcedMove anon',
  'bot.on chunkColumnLoad anon',
  'bot.on physicsTick anon',
  'bot.on physicsTick anon',
  'bot.on physicsTick monitorMovement',
  'bot.on move anon',
  'bot.on spawn anon',
  'bot.on physicsTick anon',
  'client.on entity_velocity anon',
  'client.on explosion anon'
]

describe('the default stays the default (route hosting, F6)', function () {
  this.timeout(30000)

  it('the five default fixtures give the F0 golden, entry for entry', async function () {
    // A recording run writes the golden itself; checking it then would race the write.
    if (process.env.PF_GOLDEN === 'record') this.skip()
    this.timeout(300000)
    const dir = join(root, 'test', 'golden')
    const jsons = readdirSync(dir).filter(f => f.endsWith('.json')).sort()
    expect(jsons).to.deep.equal(FIXTURES.map(f => f + '.json').sort())
    const want = jsons.reduce((n, f) => n + Object.keys(JSON.parse(readFileSync(join(dir, f), 'utf8')) as object).length, 0)
    // Its own process: the recorder patches EventEmitter and the solver for every test it runs.
    const args = [
      join(root, 'node_modules', 'mocha', 'bin', 'mocha.js'), '--no-config', '--require', 'tsx/esm', '--extension', 'ts',
      '--timeout', '30000', '--exit', 'test/golden/parity.test.ts', ...FIXTURES.map(f => `test/${f}.test.ts`)
    ]
    const check = async (): Promise<{ clean: boolean, text: string }> => {
      const { code, text } = await new Promise<{ code: number | null, text: string }>((resolve, reject) => {
        const child = spawn(process.execPath, args, { cwd: root, env: { ...process.env, PF_GOLDEN: 'check' } })
        let text = ''
        child.stdout.on('data', (d: Buffer) => { text += d.toString() })
        child.stderr.on('data', (d: Buffer) => { text += d.toString() })
        child.on('error', reject)
        child.on('close', (c) => { resolve({ code: c, text }) })
      })
      const clean = text.includes(`[golden] checked ${want} tests, 0 differences`) &&
        new RegExp(`\\b${want} passing`).test(text) && !/\d+ failing/.test(text) && code === 0
      return { clean, text }
    }
    // Some fixtures are timed by the wall clock and can fail on a loaded machine. A change to the default path
    // differs every time, so a second run decides; both runs are shown when it fails too.
    // Known limits: partial solver slices and runs of identical ticks are left out of the comparison (canon, collapse).
    const first = await check()
    if (first.clean) return
    const second = await check()
    expect(second.clean, `first run:\n${first.text.slice(-4000)}\n\nsecond run:\n${second.text.slice(-4000)}`).to.equal(true)
    // Clean on the retry: the first run's differences are still shown, so an intermittent one does not go unseen.
    console.warn(`[golden] the first run was not clean, the retry was. First run:\n${first.text.slice(-4000)}`)
  })

  it('pin: pf registers the same listeners in the same order as before route hosting, with or without it', () => {
    for (const options of [DEFAULT, ROUTE]) {
      const world = flat()
      const bot = clientBot(world)
      const seen = registrations(bot, () => { load(bot, world, options) })
      expect(seen, JSON.stringify(options)).to.deep.equal(INJECT)
      const ticks = bot.listeners('physicsTick').map(label)
      expect(ticks).to.deep.equal(['anon', 'anon', 'monitorMovement', 'anon'])
    }
    // The goal path adds and removes its own the same way on both.
    const goals = [DEFAULT, ROUTE].map(options => {
      const world = flat()
      const bot = clientBot(world)
      const pf = load(bot, world, options)
      return registrations(bot, () => {
        void pf.goto(new GoalBlock(6, 0, 0)).catch(() => {})
        for (let i = 0; i < 6; i++) bot.tick()
        pf.stop()
        bot.tick()
      })
    })
    expect(goals[1]).to.deep.equal(goals[0])
  })

  it('pin: dispose takes every listener off again, with or without route hosting', () => {
    for (const options of [DEFAULT, ROUTE]) {
      const world = flat()
      const bot = clientBot(world)
      const client = (bot as unknown as { _client: EventEmitter })._client
      const before = new Map([...bot.eventNames(), ...client.eventNames()].map(n => [n, bot.listenerCount(n) + client.listenerCount(n)]))
      const pf = load(bot, world, options)
      pf.dispose()
      for (const n of new Set([...bot.eventNames(), ...client.eventNames(), ...before.keys()])) {
        expect(bot.listenerCount(n) + client.listenerCount(n), `${String(n)} ${JSON.stringify(options)}`).to.equal(before.get(n) ?? 0)
      }
    }
  })

  it('pin: the route branch never runs on a default instance: a walk, a grant, a stop, a death and a respawn', async () => {
    const world = flat()
    const bot = makeBot(world)
    const pf = load(bot, world, DEFAULT)
    const stats = routeStats(pf)
    expect(stats).to.deep.equal({ entered: 0, ticks: 0 })
    pf.setGoal(new GoalBlock(8, 0, 0))
    for (let i = 0; i < 6; i++) bot.tick()
    expect(bot.entity.position.x).to.be.greaterThan(0.6)
    const asked = pf.interrupt('another plugin')
    bot.tick()
    const handle = await asked
    expect(handle.active).to.equal(true)
    bot.tick()
    handle.release()
    for (let i = 0; i < 4; i++) bot.tick()
    pf.stop()
    for (let i = 0; i < 4; i++) bot.tick()
    bot.emit('death')
    bot.emit('respawn')
    bot.emit('spawn')
    for (let i = 0; i < 4; i++) bot.tick()
    // A refused route opens nothing either.
    let runs = 0
    const host = { run: async () => { runs++; return { ok: true } }, step: (): RouteStepInfo => ({ i: 0, kind: 'level', phase: 'walk' }) }
    const refused = await pf.followRoute(host).then(() => null, (e: { code?: string }) => e.code)
    expect(refused).to.equal('route_hosting_off')
    for (let i = 0; i < 4; i++) bot.tick()
    expect(runs).to.equal(0)
    expect(routeStats(pf)).to.deep.equal({ entered: 0, ticks: 0 })
  })

  it('pin: a death on a default instance lets go of every key: idle, and with a goal kept by stopOnDeath off', () => {
    const world = flat()
    const bot = makeBot(world)
    const pf = load(bot, world, DEFAULT)
    // Keys someone else holds while pf is idle.
    bot.setControlState('forward', true)
    bot.setControlState('sneak', true)
    bot.emit('death')
    expect(Object.values(bot.controlState).some(v => v)).to.equal(false)
    pf.stopOnDeath = false
    pf.setGoal(new GoalBlock(8, 0, 0))
    for (let i = 0; i < 6; i++) bot.tick()
    expect(bot.controlState.forward).to.equal(true)
    bot.emit('death')
    expect(pf.goal).to.not.equal(null)
    expect(Object.values(bot.controlState).some(v => v)).to.equal(false)
  })

  it('pin: an idle default instance in a shared pause still holds jump in water', async () => {
    const world = flat()
    world.fill(-8, 0, -8, 24, 2, 24, WATER)
    const rb = makeRouteBot(world, new Vec3(0.5, 0, 0.5), DEFAULT)
    rb.tick(3)
    void rb.pf.interrupt('watcher', { exclusive: false })
    rb.tick()
    expect(rb.pf.motion.paused).to.equal(true)
    rb.tick()
    expect((rb.bot.entity as { isInWater?: boolean }).isInWater).to.equal(true)
    expect(rb.bot.controlState.jump).to.equal(true)
  })

  it('pin: the plugin\'s fall guard opens an episode on a default instance', () => {
    const world = flat()
    const bot = makeDriveableBot(world, new Vec3(0.5, 20, 0.5))
    Object.assign(bot.physics, { playerHalfWidth: 0.3, playerHeight: 1.8 })
    const pf = load(bot, world, DEFAULT)
    expect(pf.fallRecovery.mode).to.equal('observe')
    let started = false
    bot.on('pathfinder:fall_start', () => { started = true })
    for (let i = 0; i < 10 && !started; i++) bot.tick()
    expect(started).to.equal(true)
  })

  it('changed by ruling 2: on a default instance, a bucket staged for a clutch drop is put back on the first tick after fall recovery is turned off', async () => {
    // A ledge 12 up (stand y 14) over a stone floor (stand y 2), the goal down on the floor.
    const world = new VoxelWorld({ x0: -4, y0: 0, z0: -4, x1: 8, y1: 20, z1: 4 })
    world.fill(1, 1, -4, 8, 1, 4, STONE)
    world.fill(-4, 13, -4, 0, 13, 4, STONE)
    const bot = makeDriveableBot(world, new Vec3(0.5, 14, 0.5))
    Object.assign(bot.physics, { playerHalfWidth: 0.3, playerHeight: 1.8 })
    const pf = load(bot, world, DEFAULT)
    const Item = (prismarineItem as unknown as (v: string) => new (type: number, count: number) => { slot: number })(mcData.version.minecraftVersion as string)
    const slots: unknown[] = new Array(46).fill(null)
    const bucket = new Item((mcData.itemsByName as Record<string, { id: number }>).water_bucket.id, 1)
    bucket.slot = 38
    slots[38] = bucket
    const held: number[] = []
    Object.assign(bot, {
      inventory: { slots, items: () => slots.filter(s => s !== null) },
      quickBarSlot: 0,
      currentWindow: null,
      setQuickBarSlot: (i: number) => { (bot as unknown as { quickBarSlot: number }).quickBarSlot = i; held.push(i) }
    })
    pf.fallRecovery.mode = 'recover'
    pf.movements.maxClutchDropDown = 30
    pf.setGoal(new GoalBlock(4, 2, 0))
    for (let i = 0; i < 200 && held.length === 0; i++) {
      bot.tick()
      await new Promise(resolve => setTimeout(resolve, 1))
    }
    expect(held).to.deep.equal([2])
    pf.stop()
    for (let i = 0; i < 3; i++) bot.tick()
    expect(held).to.deep.equal([2])
    pf.fallRecovery.mode = 'off'
    bot.tick()
    expect(held).to.deep.equal([2, 0])
    for (let i = 0; i < 150; i++) bot.tick()
    expect(held).to.deep.equal([2, 0])
  })

  it('pin: a helper\'s rejection its caller drops still reaches unhandledRejection, as before route hosting', async () => {
    const world = flat()
    const bot = makeBot(world)
    const pf = load(bot, world, DEFAULT)
    ;(bot as unknown as { waitForTicks: () => Promise<void> }).waitForTicks = async () => { throw new Error('the bot went away') }
    // Mocha's own listener would fail the test: counted here instead, then put back.
    const theirs = process.listeners('unhandledRejection')
    process.removeAllListeners('unhandledRejection')
    const seen: string[] = []
    const count = (reason: unknown): void => { seen.push((reason as Error).message) }
    process.on('unhandledRejection', count)
    try {
      void pf.jumpOnce()
      void pf.settle()
      await new Promise(resolve => setTimeout(resolve, 50))
    } finally {
      process.removeListener('unhandledRejection', count)
      for (const l of theirs) process.on('unhandledRejection', l)
    }
    expect(seen).to.deep.equal(['the bot went away', 'the bot went away'])
  })

  it('pin: a helper\'s promise settles in the same microtask order as before route hosting', async () => {
    const world = flat()
    const bot = makeBot(world)
    const pf = load(bot, world, DEFAULT)
    const log: string[] = []
    // The bot is already centred, so centreInCell's promise is settled when it returns.
    const p = pf.centreInCell(new Vec3(0, 0, 0)).then(() => { log.push('centred') })
    queueMicrotask(() => { log.push('other') })
    await p
    await new Promise(resolve => setImmediate(resolve))
    expect(log).to.deep.equal(['centred', 'other'])
  })

  // Text guards on src/plugin.ts: a reformat or a rename can turn them red with no change in behaviour. The
  // behavioural pins above cover the same ground; these only make a new way to open a route visible in review.
  describe('no entry: a route opens only through followRoute, on an instance created with routeHosting', () => {
    const src = readFileSync(join(root, 'src', 'plugin.ts'), 'utf8').replace(/\r\n/g, '\n')
    /** The text of the body that starts at the first `opener` after `head`. */
    const body = (head: string, opener = '{'): string => {
      const at = src.indexOf(head)
      expect(at, head).to.be.greaterThan(-1)
      expect(src.indexOf(head, at + 1), `${head} once`).to.equal(-1)
      const open = src.indexOf(opener, at + head.length) + opener.length - 1
      let depth = 0
      for (let i = open; i < src.length; i++) {
        if (src[i] === '{') depth++
        else if (src[i] === '}' && --depth === 0) return src.slice(open, i + 1)
      }
      throw new Error(`no end to ${head}`)
    }

    it('`route` is declared null and assigned in two places only: a session in followRoute, null in endRoute', () => {
      expect(src.match(/\blet route\b[^\n]*/g)).to.deep.equal(['let route: RouteSession | null = null'])
      const writes = [...src.matchAll(/(?<![\w$.])route\s*(\?\?|\|\||&&|[-+*/])?=(?!=)\s*([^\n;]*)/g)].map(m => m[0])
      expect(writes).to.deep.equal(['route = null', 'route = session'])
      expect(body('function endRoute (')).to.include('route = null')
      expect(body('pf.followRoute = async', '=> {')).to.include('route = session')
    })

    it('followRoute assigns it only after routeRefusal came back null, with no await between', () => {
      const f = body('pf.followRoute = async', '=> {')
      const ask = f.indexOf('const refused = routeRefusal(')
      const refuse = f.indexOf('if (refused !== null) throw routeRefusedError(refused)')
      const set = f.indexOf('route = session')
      expect(ask).to.be.greaterThan(-1)
      expect(refuse).to.be.greaterThan(ask)
      expect(set).to.be.greaterThan(refuse)
      expect(f.slice(0, set).replace(/\/\/[^\n]*/g, '')).to.not.match(/\bawait\b|\breturn\b/)
    })

    it('routeRefusal refuses first of all when routeHosting is off, and routeHosting is false unless asked for', () => {
      const r = body('function routeRefusal (')
      expect(r.split('\n')[1].trim()).to.equal("if (opts.routeHosting !== true) return 'route_hosting_off'")
      expect(src).to.match(/const DEFAULT_OPTIONS[^]*?\n {2}routeHosting: false\n\}/)
      // Made once, from the defaults and the options given, and never written after.
      expect([...src.matchAll(/(?<![\w$.])opts\s*=(?!=)[^\n]*/g)].map(m => m[0])).to.deep.equal(['opts = { ...DEFAULT_OPTIONS, ...given }'])
      expect(src).to.not.match(/\bopts(\.\w+|\[[^\]]+\])\s*(\?\?|\|\||&&|[-+*/])?=(?!=)/)
    })
  })
})
