// The yaw in a movement packet is the yaw its step was simulated with, on mineflayer's own physics loop.
import { expect } from 'chai'
import { EventEmitter } from 'node:events'
import { createRequire } from 'node:module'
import { Vec3 } from 'vec3'
import { StepYaw } from '../src/stepYaw.js'

const require = createRequire(import.meta.url)
const registry = require('prismarine-registry')('1.21.4')
const Block = require('prismarine-block')(registry)
const inject = require('mineflayer/lib/plugins/physics')

const DEGREES = (yaw: number): number => 180 - yaw * 180 / Math.PI
const apart = (a: number, b: number): number => Math.abs(((a - b) % 360 + 540) % 360 - 180)

/** Walks forward on a flat floor for `ticks` ticks, turning as `turns` says. Pairs of [step yaw, sent yaw] in degrees. */
async function walk (ticks: number, turns: (tick: number, step: StepYaw, bot: any) => void, pin = true, wrap?: (bot: any) => void): Promise<{ pairs: Array<[number, number]>, bot: any }> {
  const client: any = new EventEmitter()
  const bot: any = new EventEmitter()
  const pairs: Array<[number, number]> = []
  let used = 0
  let wire = NaN
  client.write = (name: string, p: any): void => {
    if (typeof p?.yaw === 'number') wire = p.yaw
    if (name === 'position' || name === 'position_look') pairs.push([used, wire])
  }
  const air = Block.fromStateId(0, 0)
  const stone = Block.fromStateId(registry.blocksByName.stone.defaultState, 0)
  const at = (p: Vec3): any => {
    const b = Object.create(p.y < 0 ? stone : air)
    b.position = p.floored()
    return b
  }
  Object.assign(bot, {
    _client: client, registry, version: '1.21.4', game: { gameMode: 'survival' }, isAlive: true, jumpTicks: 0, fireworkRocketDuration: 0,
    supportFeature: (f: string) => registry.supportFeature(f), blockAt: at, world: { getBlock: at }, inventory: { slots: [] },
    getEquipmentDestSlot: () => 8,
    entity: { position: new Vec3(0.5, 0, 0.5), velocity: new Vec3(0, 0, 0), yaw: 0, pitch: 0, onGround: true, attributes: {}, effects: {}, height: 1.8, eyeHeight: 1.62, metadata: [] }
  })
  inject(bot, { physicsEnabled: true })
  const simulate = bot.physics.simulatePlayer
  bot.physics.simulatePlayer = (state: any, world: any) => { used = DEGREES(state.yaw); return simulate.call(bot.physics, state, world) }
  bot.emit('login')
  client.emit('position', { x: 0.5, y: 0, z: 0.5, dx: 0, dy: 0, dz: 0, yaw: 180, pitch: 0, flags: 0, teleportId: 1 })
  pairs.length = 0
  bot.setControlState('forward', true)
  const step = new StepYaw(bot)
  wrap?.(bot)
  let n = 0
  await new Promise<void>(resolve => {
    bot.on('physicsTick', () => {
      if (pin) step.begin()
      if (n < ticks) turns(n, step, bot)
      if (pin) step.end()
      if (++n === ticks + 3) setImmediate(resolve)
    })
  })
  bot.emit('end')
  return { pairs, bot }
}
const worst = (pairs: Array<[number, number]>): number => Math.max(...pairs.map(([a, b]) => apart(a, b)))

describe('stepYaw: a movement packet carries the yaw of its own step', () => {
  for (const force of [true, undefined]) {
    it(`through a sharp turn and a curve, ${force === true ? 'forced' : 'unforced'}`, async () => {
      const { pairs, bot } = await walk(8, (t, step) => { step.turn(t < 3 ? 1.9 : 1.9 + t * 0.07, 0, force) })
      expect(pairs.length).to.be.above(8)
      expect(worst(pairs)).to.be.below(1e-3)
      expect([bot.physics.yawSpeed, bot.physics.pitchSpeed].every(v => v > 0), 'turning speed is given back').to.equal(true)
    })
  }

  it('the check above sees a turn that went out a step early', async () => {
    const { pairs } = await walk(4, (t, step) => { step.turn(1.9, 0, true) }, false)
    expect(worst(pairs)).to.be.above(45)
  })

  it('a look limiter put on later sees one look a tick, and keeps the turn that waits in it', async () => {
    let calls = 0
    let waiting: [number, number, boolean?] | null = null
    const turns = 12
    const { pairs, bot } = await walk(turns, (t, step) => { step.turn(0.2 + t * 0.1, 0, true) }, true, bot => {
      const look = bot.look
      // Lets a look through every other tick; the newest one that waits replaces the one before it.
      bot.look = async (...args: [number, number, boolean?]) => { calls++; waiting = args }
      let n = 0
      bot.on('physicsTick', () => { if (n++ % 2 === 0 && waiting !== null) { void look(...waiting); waiting = null } })
    })
    expect(calls).to.equal(turns)
    expect(apart(DEGREES(bot.entity.yaw), DEGREES(0.2 + (turns - 1) * 0.1)), 'the last turn arrived').to.be.below(0.2)
    expect(pairs.length).to.be.above(turns)
  })

  it('a look someone else makes after ours in the tick goes out as made', async () => {
    const seen: number[] = []
    const { pairs } = await walk(4, (t, step, bot) => {
      step.turn(0.5, 0)
      if (t === 2) { bot.look(-1, 0, true); seen.push(DEGREES(-1)) }
    })
    expect(pairs.some(([, sent]) => apart(sent, seen[0]) < 0.1)).to.equal(true)
  })
})
