// An expired request behind a head waiter that is cancelled: granted by a timer, without a physics tick, on a
// route-hosting instance (rearmOnDrop). Its own file: interrupt.test.ts is a golden fixture.
import { expect } from 'chai'
import { EventEmitter } from 'node:events'
import { InterruptController } from '../src/interrupt.js'

interface Harness { ctl: InterruptController, pauses: string[][], tick: () => boolean }

/** A controller on a bare bot whose body is never safe; `extra` adds hooks. */
function harness (extra: { rearmOnDrop?: boolean, blocked?: () => boolean }): Harness {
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
async function expiredBehindAborted (extra: { rearmOnDrop?: boolean, blocked?: () => boolean }, beforeAbort: (h: Harness) => Promise<void> | void = () => {}): Promise<{ h: Harness, b: unknown, a: string }> {
  const h = harness(extra)
  const ac = new AbortController()
  const a = h.ctl.acquire('a', { timeout: 0, signal: ac.signal }).then(() => 'granted', (e: Error) => e.name)
  const b = h.ctl.acquire('b', { timeout: 20 })
  let bSettled = false
  void b.then(() => { bSettled = true }, () => { bSettled = true })
  await new Promise(resolve => setTimeout(resolve, 60))
  expect({ bSettled, wanted: h.ctl.wanted }).to.deep.equal({ bSettled: false, wanted: true })
  await beforeAbort(h)
  ac.abort()
  const raced = await Promise.race([b.then(() => 'granted'), new Promise(resolve => setTimeout(() => resolve('pending'), 200))])
  return { h, b: raced, a: await a }
}

describe('interrupts: an expired request behind a cancelled one', () => {
  it('is granted with no tick when rearmOnDrop is set (route hosting)', async () => {
    const { h, b, a } = await expiredBehindAborted({ rearmOnDrop: true })
    expect({ a, b, paused: h.ctl.paused, pauses: h.pauses, wanted: h.ctl.wanted })
      .to.deep.equal({ a: 'InterruptAborted', b: 'granted', paused: true, pauses: [['b']], wanted: false })
  })

  it('is granted with no tick after the blocked hook turned false and rearm()\'s timer was used up behind the head', async () => {
    let blocked = true
    const { h, b } = await expiredBehindAborted({ rearmOnDrop: true, blocked: () => blocked }, async (h) => {
      blocked = false
      h.ctl.rearm()
      // That timer runs gate() with A still at the head, and is used up.
      await new Promise(resolve => setTimeout(resolve, 20))
    })
    expect({ b, pauses: h.pauses }).to.deep.equal({ b: 'granted', pauses: [['b']] })
  })

  it('pin: without rearmOnDrop it waits for the next tick, as before', async () => {
    const { h, b, a } = await expiredBehindAborted({})
    expect({ a, b, pauses: h.pauses }).to.deep.equal({ a: 'InterruptAborted', b: 'pending', pauses: [] })
    h.tick()
    expect(h.pauses).to.deep.equal([['b']])
  })
})
