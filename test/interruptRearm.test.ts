// An expired request behind a head waiter that is cancelled: granted by a timer, without a physics tick, on every
// instance. Its own file: interrupt.test.ts is a golden fixture.
import { expect } from 'chai'
import { EventEmitter } from 'node:events'
import { Vec3 } from 'vec3'
import { InterruptController } from '../src/interrupt.js'
import { createPathfinder } from '../src/plugin.js'
import { VoxelWorld, STONE } from './helpers/voxelWorld.js'
import { makeDriveableBot, makeFakePhysics } from './helpers/fakeBot.js'
import type { Pathfinder } from '../src/api.js'

interface Harness { ctl: InterruptController, pauses: string[][], tick: () => boolean }

/** A controller on a bare bot whose body is never safe; `extra` adds hooks. */
function harness (extra: { blocked?: () => boolean }): Harness {
  const pauses: string[][] = []
  const ctl = new InterruptController(new EventEmitter() as never, {
    isSafe: () => false,
    onPause: (reasons) => { pauses.push(reasons) },
    onResume: () => {},
    ...extra
  })
  return { ctl, pauses, tick: () => ctl.gate() }
}

/** A: indefinite and safe-only at the head; B: timed, behind it, its deadline passed with no tick. Then A aborts. */
async function expiredBehindAborted (acquire: (reason: string, o: { timeout: number, signal?: AbortSignal }) => Promise<unknown>, wanted: () => boolean, beforeAbort: () => Promise<void> | void = () => {}): Promise<{ b: unknown, a: string }> {
  const ac = new AbortController()
  const a = acquire('a', { timeout: 0, signal: ac.signal }).then(() => 'granted', (e: Error) => e.name)
  const b = acquire('b', { timeout: 20 })
  let bSettled = false
  void b.then(() => { bSettled = true }, () => { bSettled = true })
  await new Promise(resolve => setTimeout(resolve, 60))
  expect({ bSettled, wanted: wanted() }).to.deep.equal({ bSettled: false, wanted: true })
  await beforeAbort()
  ac.abort()
  const raced = await Promise.race([b.then(() => 'granted'), new Promise(resolve => setTimeout(() => resolve('pending'), 200))])
  return { b: raced, a: await a }
}

describe('interrupts: an expired request behind a cancelled one', () => {
  it('is granted with no tick', async () => {
    const h = harness({})
    const { b, a } = await expiredBehindAborted((r, o) => h.ctl.acquire(r, o), () => h.ctl.wanted)
    expect({ a, b, paused: h.ctl.paused, pauses: h.pauses, wanted: h.ctl.wanted })
      .to.deep.equal({ a: 'InterruptAborted', b: 'granted', paused: true, pauses: [['b']], wanted: false })
  })

  it('is granted with no tick after the blocked hook turned false and rearm()\'s timer was used up behind the head', async () => {
    let blocked = true
    const h = harness({ blocked: () => blocked })
    const { b } = await expiredBehindAborted((r, o) => h.ctl.acquire(r, o), () => h.ctl.wanted, async () => {
      blocked = false
      h.ctl.rearm()
      // That timer runs gate() with A still at the head, and is used up.
      await new Promise(resolve => setTimeout(resolve, 20))
    })
    expect({ b, pauses: h.pauses }).to.deep.equal({ b: 'granted', pauses: [['b']] })
  })

  it('is granted with no tick on a default pf instance too, not on the next tick as in 0.2.0', async () => {
    const world = new VoxelWorld({ x0: -8, y0: -12, z0: -8, x1: 8, y1: 8, z1: 8 })
    world.fill(-8, -12, -8, 8, -12, 8, STONE)
    // In the air, frozen: never safe, and no tick runs unless the test calls one.
    const bot = makeDriveableBot(world, new Vec3(0.5, 0, 0.5))
    bot.loadPlugin(createPathfinder({ useWorkerThreads: false, physicsFactory: () => makeFakePhysics(world, bot) }) as unknown as (b: unknown) => void)
    const pf = (bot as unknown as { pathfinder: Pathfinder }).pathfinder
    bot.frozen = true
    ;(bot.entity as { onGround: boolean }).onGround = false
    const { b, a } = await expiredBehindAborted((r, o) => pf.interrupt(r, o), () => true)
    expect({ a, b }).to.deep.equal({ a: 'InterruptAborted', b: 'granted' })
  })
})
