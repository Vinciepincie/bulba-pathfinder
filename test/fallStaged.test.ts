// A bucket staged for a planned clutch drop, then fall recovery turned 'off': no drop can come any more, so the
// staging is put back once the body stands, the way an unused staging is put back in the other modes.
// Its own file: fallRecovery.test.ts is a golden fixture, and a new test there would be missing from the golden.
import { expect } from 'chai'
import { EventEmitter } from 'node:events'
import { Vec3 } from 'vec3'
import prismarineItem from 'prismarine-item'
import { FallGuard } from '../src/fall/guard.js'
import type { FallRecoveryOptions } from '../src/fall/guard.js'
import { defaultFallItems } from '../src/fall/items.js'
import { mcData } from './helpers/voxelWorld.js'

const Item = prismarineItem(mcData.version.minecraftVersion as string) as unknown as new (type: number, count: number) => { name: string, type: number, count: number, slot: number }
const id = (name: string): number => (mcData.itemsByName as Record<string, { id: number }>)[name].id

interface Rig {
  bot: Record<string, any>
  guard: FallGuard
  options: FallRecoveryOptions
  /** Every write to the bot, in order. */
  writes: string[]
  /** The user's exclusive hold, any exclusive hold (busy), an action of pf's in flight (acting), and an open route
   * (the guard suspended). */
  state: { holds: boolean, busy: boolean, acting: boolean, suspended: boolean }
  tick: (n?: number) => void
  stand: () => void
  fly: () => void
  slot: (i: number) => string | null
}

/** A guard on a bare bot standing on the ground; the body only moves when a test says so. */
function rig (items: Array<[number, string]>, mode: FallRecoveryOptions['mode'] = 'recover'): Rig {
  const writes: string[] = []
  const state = { holds: false, busy: false, acting: false, suspended: false }
  const slots: any[] = new Array(46).fill(null)
  for (const [slot, name] of items) {
    const it = new Item(id(name), 1)
    it.slot = slot
    slots[slot] = it
  }
  const bot = Object.assign(new EventEmitter(), {
    entity: { position: new Vec3(0.5, 1, 0.5), velocity: new Vec3(0, 0, 0), onGround: true, isInWater: false, yaw: 0, pitch: 0, effects: {} },
    health: 20,
    food: 20,
    quickBarSlot: 0,
    currentWindow: null as unknown,
    game: { dimension: 'overworld', minY: -64, height: 384 },
    registry: mcData,
    inventory: { slots },
    world: { getColumn: () => null },
    blockAt: () => null
  }) as Record<string, any>
  for (const k of ['look', 'lookAt', 'activateItem', 'deactivateItem', 'swingArm', 'equip', 'clearControlStates']) bot[k] = (...a: unknown[]) => { writes.push(`${k} ${a.join(' ')}`) }
  bot.setControlState = (k: string, v: boolean) => { writes.push(`key ${k} ${String(v)}`) }
  bot.setQuickBarSlot = (i: number) => { writes.push(`held ${i}`); bot.quickBarSlot = i }
  bot.clickWindow = async (slot: number, button: number, mode: number) => {
    writes.push(`click ${slot} ${button} ${mode}`)
    const a = slots[slot]; const b = slots[36 + button]
    slots[slot] = b; slots[36 + button] = a
    if (a !== null) a.slot = 36 + button
    if (b !== null) b.slot = slot
  }
  bot._client = { write: (name: string) => { writes.push(`packet ${name}`) } }
  const options: FallRecoveryOptions = { mode, items: defaultFallItems, pickUpWater: true, equipTotem: true }
  const guard = new FallGuard({
    bot: bot as never,
    options,
    tables: () => null,
    wholeFall: () => true,
    minHealth: () => 0,
    flight: () => ({ driving: false, floorY: null, clutch: null }),
    userHolds: () => state.holds,
    handsBusy: () => state.busy,
    acting: () => state.acting,
    takeOver: () => { writes.push('takeOver') },
    released: () => { writes.push('released') },
    warn: () => {},
    suspended: () => state.suspended
  })
  return {
    bot,
    guard,
    options,
    writes,
    state,
    tick: (n = 1) => { for (let i = 0; i < n; i++) guard.tick() },
    stand: () => { bot.entity.onGround = true; bot.entity.position.y = 1 },
    fly: () => { bot.entity.onGround = false; bot.entity.position.y = 1.5 },
    slot: (i) => slots[i]?.name ?? null
  }
}

/** Stands two ticks, then stages the bucket as the executor does at a clutch drop's edge. */
function staged (items: Array<[number, string]>): Rig {
  const r = rig(items)
  r.tick(2)
  r.guard.prepareClutch()
  expect(r.guard.staged()).to.equal(true)
  r.writes.length = 0
  return r
}

describe('a clutch staged for a planned drop, then fall recovery off', () => {
  it('clicks a bucket swapped in from the main inventory back on the next supported tick', () => {
    const r = rig([[14, 'water_bucket']])
    r.tick(2)
    expect(r.guard.prepareClutch()).to.equal('staging')
    expect({ writes: r.writes, at36: r.slot(36) }).to.deep.equal({ writes: ['click 14 0 2'], at36: 'water_bucket' })
    r.writes.length = 0
    r.options.mode = 'off'
    r.tick()
    expect({ staged: r.guard.staged(), writes: r.writes, at14: r.slot(14), at36: r.slot(36) })
      .to.deep.equal({ staged: false, writes: ['click 14 0 2'], at14: 'water_bucket', at36: null })
    r.tick(5)
    expect(r.writes).to.deep.equal(['click 14 0 2'])
  })

  it('selects the held slot again for a bucket that was already in the hotbar', () => {
    const r = staged([[38, 'water_bucket']])
    expect(r.bot.quickBarSlot).to.equal(2)
    r.options.mode = 'off'
    r.tick()
    expect({ staged: r.guard.staged(), writes: r.writes, held: r.bot.quickBarSlot }).to.deep.equal({ staged: false, writes: ['held 0'], held: 0 })
  })

  it('clicks back only while the staged item, or its emptied bucket, is still where staging put it', () => {
    const moved = staged([[14, 'water_bucket']])
    const stone = new Item(id('stone'), 1)
    stone.slot = 36
    moved.bot.inventory.slots[36] = stone
    moved.options.mode = 'off'
    moved.tick()
    expect({ staged: moved.guard.staged(), writes: moved.writes }).to.deep.equal({ staged: false, writes: [] })
    const emptied = staged([[14, 'water_bucket']])
    const bucket = emptied.bot.inventory.slots[36]
    bucket.name = 'bucket'
    bucket.type = id('bucket')
    emptied.options.mode = 'off'
    emptied.tick()
    expect({ staged: emptied.guard.staged(), writes: emptied.writes, at14: emptied.slot(14) }).to.deep.equal({ staged: false, writes: ['click 14 0 2'], at14: 'bucket' })
  })

  it('waits for the body to stand, the user\'s hold to end and the window to close, then puts it back', () => {
    const r = staged([[14, 'water_bucket']])
    r.options.mode = 'off'
    r.fly()
    r.tick(3)
    r.stand()
    r.state.holds = true
    r.bot.currentWindow = {}
    r.tick(3)
    r.state.holds = false
    r.tick(3)
    r.state.holds = true
    r.bot.currentWindow = null
    r.tick(3)
    expect({ staged: r.guard.staged(), writes: r.writes }).to.deep.equal({ staged: true, writes: [] })
    r.state.holds = false
    r.tick()
    expect({ staged: r.guard.staged(), writes: r.writes }).to.deep.equal({ staged: false, writes: ['click 14 0 2'] })
  })

  it('waits while any exclusive hold, auto-eat\'s included, has the hands, in every mode', () => {
    for (const mode of ['off', 'observe', 'recover'] as const) {
      const r = staged([[38, 'water_bucket']])
      r.options.mode = mode
      r.state.busy = true
      r.tick(400)
      expect({ mode, staged: r.guard.staged(), writes: r.writes }).to.deep.equal({ mode, staged: true, writes: [] })
      r.state.busy = false
      r.tick()
      expect({ mode, staged: r.guard.staged(), writes: r.writes }).to.deep.equal({ mode, staged: false, writes: ['held 0'] })
    }
  })

  it('waits while an action of pf\'s is in flight, at most ACTION_WAIT_TICKS (100) ticks of it, held or not, in every mode', () => {
    for (const mode of ['off', 'observe', 'recover'] as const) {
      const due = mode === 'off' ? 0 : 100
      // An action ending lets it go at once.
      const ends = staged([[38, 'water_bucket']])
      ends.options.mode = mode
      ends.state.acting = true
      ends.tick(due + 60)
      ends.state.acting = false
      ends.tick()
      expect({ mode, staged: ends.guard.staged(), writes: ends.writes }).to.deep.equal({ mode, staged: false, writes: ['held 0'] })
      // Actions back to back never end on a tick: it goes back between two of them, on the 101st tick.
      const loop = staged([[38, 'water_bucket']])
      loop.options.mode = mode
      loop.state.acting = true
      loop.tick(due + 100)
      expect({ mode, staged: loop.guard.staged(), writes: loop.writes }).to.deep.equal({ mode, staged: true, writes: [] })
      loop.tick()
      expect({ mode, staged: loop.guard.staged(), writes: loop.writes }).to.deep.equal({ mode, staged: false, writes: ['held 0'] })
      // Ticks an action's own hold or the air keeps it count too (R1): a multi-tick action is in flight on each.
      // Past the bound it goes on the first tick the bot stands with no hold, between two actions.
      const held = staged([[38, 'water_bucket']])
      held.options.mode = mode
      held.state.acting = true
      held.state.busy = true
      held.tick(due + 60)
      held.fly()
      held.tick(60)
      held.stand()
      held.tick(5)
      expect({ mode, staged: held.guard.staged(), writes: held.writes }).to.deep.equal({ mode, staged: true, writes: [] })
      held.state.busy = false
      held.tick()
      expect({ mode, staged: held.guard.staged(), writes: held.writes }).to.deep.equal({ mode, staged: false, writes: ['held 0'] })
      // A hold of the user's still keeps it past the bound, an action in flight or not.
      const user = staged([[38, 'water_bucket']])
      user.options.mode = mode
      user.state.acting = true
      user.state.holds = true
      user.state.busy = true
      user.tick(due + 300)
      expect({ mode, staged: user.guard.staged(), writes: user.writes }).to.deep.equal({ mode, staged: true, writes: [] })
      user.state.holds = false
      user.state.busy = false
      user.tick()
      expect({ mode, staged: user.guard.staged(), writes: user.writes }).to.deep.equal({ mode, staged: false, writes: ['held 0'] })
    }
  })

  it('selects the old held slot again only if staging selected one and nobody changed it since, in every mode', () => {
    for (const mode of ['off', 'recover'] as const) {
      const wait = mode === 'off' ? 1 : 101
      // A hotbar bucket: staging selected 2, then the user selected 5.
      const hot = staged([[38, 'water_bucket']])
      hot.bot.quickBarSlot = 5
      hot.options.mode = mode
      hot.tick(wait)
      expect({ mode, staged: hot.guard.staged(), writes: hot.writes, held: hot.bot.quickBarSlot }).to.deep.equal({ mode, staged: false, writes: [], held: 5 })
      // Swapped from slot 14 into the held slot 0, then the user selected 4.
      const swap = staged([[14, 'water_bucket']])
      swap.bot.quickBarSlot = 4
      swap.options.mode = mode
      swap.tick(wait)
      expect({ mode, staged: swap.guard.staged(), writes: swap.writes, held: swap.bot.quickBarSlot }).to.deep.equal({ mode, staged: false, writes: ['click 14 0 2'], held: 4 })
      // Already in the offhand: staging selected nothing.
      const offhand = staged([[45, 'water_bucket']])
      offhand.bot.quickBarSlot = 4
      offhand.options.mode = mode
      offhand.tick(wait)
      expect({ mode, staged: offhand.guard.staged(), writes: offhand.writes, held: offhand.bot.quickBarSlot }).to.deep.equal({ mode, staged: false, writes: [], held: 4 })
    }
  })

  it('keeps the staging while a window is open in observe and recover too, and puts it back once it closes', () => {
    for (const mode of ['observe', 'recover'] as const) {
      const r = staged([[14, 'water_bucket']])
      r.options.mode = mode
      r.bot.currentWindow = {}
      r.tick(150)
      expect({ mode, staged: r.guard.staged(), writes: r.writes }).to.deep.equal({ mode, staged: true, writes: [] })
      r.bot.currentWindow = null
      r.tick()
      expect({ mode, staged: r.guard.staged(), writes: r.writes, at14: r.slot(14) }).to.deep.equal({ mode, staged: false, writes: ['click 14 0 2'], at14: 'water_bucket' })
    }
  })

  it('puts back as one of the guard\'s own events: inEvent() holds through each write, staged() clears after', () => {
    const seen: string[] = []
    const swap = staged([[14, 'water_bucket']])
    const click = swap.bot.clickWindow
    swap.bot.clickWindow = async (...a: [number, number, number]) => {
      seen.push(`click inEvent ${String(swap.guard.inEvent())}`)
      return await click(...a)
    }
    swap.options.mode = 'off'
    swap.tick()
    const hot = staged([[38, 'water_bucket']])
    const select = hot.bot.setQuickBarSlot
    hot.bot.setQuickBarSlot = (i: number) => {
      seen.push(`held inEvent ${String(hot.guard.inEvent())}`)
      select(i)
    }
    hot.options.mode = 'off'
    hot.tick()
    expect({ seen, staged: [swap.guard.staged(), hot.guard.staged()], inEvent: [swap.guard.inEvent(), hot.guard.inEvent()] })
      .to.deep.equal({ seen: ['click inEvent true', 'held inEvent true'], staged: [false, false], inEvent: [false, false] })
  })

  it('waits for a staging click the server has not confirmed yet (1.16.5 and older), at most PREP_TICKS', () => {
    const late = rig([[14, 'water_bucket']])
    const click = late.bot.clickWindow
    const queued: Array<() => void> = []
    late.bot.clickWindow = async (...a: [number, number, number]) => { queued.push(() => { void click(...a) }) }
    late.tick(2)
    expect(late.guard.prepareClutch()).to.equal('staging')
    late.bot.clickWindow = click
    late.options.mode = 'off'
    late.tick(5)
    expect({ staged: late.guard.staged(), writes: late.writes, at36: late.slot(36) }).to.deep.equal({ staged: true, writes: [], at36: null })
    queued.shift()?.()
    late.writes.length = 0
    late.tick()
    expect({ staged: late.guard.staged(), writes: late.writes, at14: late.slot(14), at36: late.slot(36) })
      .to.deep.equal({ staged: false, writes: ['click 14 0 2'], at14: 'water_bucket', at36: null })
    // A click the server never confirms: the staging is dropped once PREP_TICKS have passed since it, nothing clicked.
    const lost = rig([[14, 'water_bucket']])
    lost.bot.clickWindow = async () => {}
    lost.tick(2)
    lost.guard.prepareClutch()
    lost.options.mode = 'off'
    lost.tick(100)
    expect(lost.guard.staged()).to.equal(true)
    lost.tick()
    expect({ staged: lost.guard.staged(), writes: lost.writes }).to.deep.equal({ staged: false, writes: [] })
  })

  it('waits for an unconfirmed staging when the held slot had empty buckets, and never reverses one that did not land', () => {
    const late = rig([[14, 'water_bucket'], [36, 'bucket']])
    const click = late.bot.clickWindow
    const queued: Array<() => void> = []
    late.bot.clickWindow = async (...a: [number, number, number]) => { queued.push(() => { void click(...a) }) }
    late.tick(2)
    expect(late.guard.prepareClutch()).to.equal('staging')
    late.bot.clickWindow = click
    late.options.mode = 'off'
    late.writes.length = 0
    late.tick(5)
    expect({ staged: late.guard.staged(), writes: late.writes, at36: late.slot(36), at14: late.slot(14) })
      .to.deep.equal({ staged: true, writes: [], at36: 'bucket', at14: 'water_bucket' })
    queued.shift()?.()
    late.writes.length = 0
    late.tick()
    expect({ staged: late.guard.staged(), writes: late.writes, at14: late.slot(14), at36: late.slot(36) })
      .to.deep.equal({ staged: false, writes: ['click 14 0 2'], at14: 'water_bucket', at36: 'bucket' })
    const lost = rig([[14, 'water_bucket'], [36, 'bucket']])
    lost.bot.clickWindow = async () => {}
    lost.tick(2)
    lost.guard.prepareClutch()
    lost.options.mode = 'off'
    lost.writes.length = 0
    lost.tick(100)
    expect(lost.guard.staged()).to.equal(true)
    lost.tick()
    expect({ staged: lost.guard.staged(), writes: lost.writes, at36: lost.slot(36) }).to.deep.equal({ staged: false, writes: [], at36: 'bucket' })
  })

  it('keeps a recovery\'s swap that ends under an open window as a staging, and puts it back once the window closes', () => {
    /** A planned drop's episode holding the staging swap, ended with a window open. */
    const endUnderWindow = (): Rig => {
      const r = staged([[14, 'water_bucket']])
      const g = r.guard as unknown as { prep: { swap: unknown } | null, episode: unknown }
      g.episode = { id: 1, cause: 'planned', planned: true, owning: false, executed: false, swap: g.prep?.swap ?? null, prevQuickBar: 0, emittedStart: false, startHealth: 20, plan: null, clutched: false, pickup: 'none' }
      g.prep = null
      r.bot.currentWindow = {}
      r.guard.abort('landed')
      return r
    }
    const r = endUnderWindow()
    r.tick(150)
    expect({ staged: r.guard.staged(), writes: r.writes }).to.deep.equal({ staged: true, writes: [] })
    r.bot.currentWindow = null
    r.tick()
    expect({ staged: r.guard.staged(), writes: r.writes, at14: r.slot(14), at36: r.slot(36) })
      .to.deep.equal({ staged: false, writes: ['click 14 0 2'], at14: 'water_bucket', at36: null })
    // Changed in the window (the bucket moved away): nothing is clicked, and the staging is dropped.
    const moved = endUnderWindow()
    moved.bot.inventory.slots[36] = null
    moved.bot.currentWindow = null
    moved.tick()
    expect({ staged: moved.guard.staged(), writes: moved.writes }).to.deep.equal({ staged: false, writes: [] })
  })

  it('never reverses a recovery\'s swap under a window that did not land, and puts back one that lands late', () => {
    /** A recovery's swap of water from slot 14 into empty held slot 0, its click not applied, ended under a window. */
    const unlanded = (): Rig => {
      const r = rig([[14, 'water_bucket']])
      r.tick(2)
      r.bot.currentWindow = {}
      const g = r.guard as unknown as { restoreInventory: (ep: unknown) => void }
      g.restoreInventory({ swap: { slot: 14, hotbar: 0, held: '' }, prevQuickBar: 0 })
      r.bot.currentWindow = null
      return r
    }
    const lost = unlanded()
    lost.tick(3)
    expect({ staged: lost.guard.staged(), writes: lost.writes, at14: lost.slot(14), at36: lost.slot(36) })
      .to.deep.equal({ staged: false, writes: [], at14: 'water_bucket', at36: null })
    // Applied after the window closed (1.16.5 and older): the swap is put back.
    const late = unlanded()
    const slots = late.bot.inventory.slots
    slots[36] = slots[14]
    slots[14] = null
    late.tick()
    expect({ staged: late.guard.staged(), writes: late.writes, at14: late.slot(14), at36: late.slot(36) })
      .to.deep.equal({ staged: false, writes: ['click 14 0 2'], at14: 'water_bucket', at36: null })
  })

  it('keeps a recovery\'s swap under a window ahead of a staging still pending, and puts both back in turn', () => {
    // A bucket staged into held slot 0, then a knockback whose recovery swapped hay from slot 15 over it.
    const r = staged([[14, 'water_bucket'], [15, 'hay_block']])
    void r.bot.clickWindow(15, 0, 2)
    r.writes.length = 0
    r.bot.currentWindow = {}
    const g = r.guard as unknown as { restoreInventory: (ep: unknown) => void }
    g.restoreInventory({ swap: { slot: 15, hotbar: 0, held: 'water_bucketx1' }, prevQuickBar: 0 })
    r.tick(150)
    expect({ staged: r.guard.staged(), writes: r.writes }).to.deep.equal({ staged: true, writes: [] })
    r.bot.currentWindow = null
    r.tick(3)
    expect({ staged: r.guard.staged(), writes: r.writes, at14: r.slot(14), at15: r.slot(15), at36: r.slot(36) })
      .to.deep.equal({ staged: false, writes: ['click 15 0 2', 'click 14 0 2'], at14: 'water_bucket', at15: 'hay_block', at36: null })
  })

  it('a clutch staging puts a recovery\'s kept swap back first, never adopts it, and is put back itself', async () => {
    // A recovery swapped water from slot 14 over the pickaxe, poured it, and ended under a window.
    const r = rig([[14, 'water_bucket'], [15, 'water_bucket'], [36, 'diamond_pickaxe']])
    r.tick(2)
    await r.bot.clickWindow(14, 0, 2)
    r.bot.inventory.slots[36] = new Item(id('bucket'), 1)
    r.bot.currentWindow = {}
    const g = r.guard as unknown as { restoreInventory: (ep: unknown) => void }
    g.restoreInventory({ swap: { slot: 14, hotbar: 0, held: 'diamond_pickaxex1' }, prevQuickBar: 0 })
    r.bot.currentWindow = null
    // An action of pf's in flight holds the put-back on the tick; the executor reaches a clutch edge.
    r.state.acting = true
    r.tick()
    r.writes.length = 0
    const first = r.guard.prepareClutch()
    await Promise.all(r.guard.pendingClicks())
    const second = r.guard.prepareClutch()
    expect({ first, second, writes: r.writes, at36: r.slot(36) })
      .to.deep.equal({ first: 'staging', second: 'staging', writes: ['click 14 0 2', 'click 15 0 2'], at36: 'water_bucket' })
    // No drop follows: the staging goes back too.
    r.state.acting = false
    r.writes.length = 0
    r.tick(101)
    expect({ staged: r.guard.staged(), writes: r.writes, at14: r.slot(14), at15: r.slot(15), at36: r.slot(36) })
      .to.deep.equal({ staged: false, writes: ['click 15 0 2'], at14: 'bucket', at15: 'water_bucket', at36: 'diamond_pickaxe' })
  })

  describe('pins', () => {
    it('pin: nothing is put back while the body is not supported', () => {
      const r = staged([[14, 'water_bucket']])
      r.options.mode = 'off'
      r.fly()
      r.tick(150)
      expect({ staged: r.guard.staged(), writes: r.writes, at36: r.slot(36) }).to.deep.equal({ staged: true, writes: [], at36: 'water_bucket' })
    })

    it('pin: nothing is put back while the user holds the controls', () => {
      const r = staged([[14, 'water_bucket']])
      r.options.mode = 'off'
      r.state.holds = true
      r.tick(150)
      expect({ staged: r.guard.staged(), writes: r.writes, at36: r.slot(36) }).to.deep.equal({ staged: true, writes: [], at36: 'water_bucket' })
    })

    it('pin: nothing is put back, nor the staging dropped, while a window is open', () => {
      const r = staged([[14, 'water_bucket']])
      r.options.mode = 'off'
      r.bot.currentWindow = {}
      r.tick(150)
      expect({ staged: r.guard.staged(), writes: r.writes, at36: r.slot(36) }).to.deep.equal({ staged: true, writes: [], at36: 'water_bucket' })
    })

    it('pin: nothing is put back while a route is open (the guard suspended)', () => {
      const r = staged([[14, 'water_bucket']])
      r.options.mode = 'off'
      r.state.suspended = true
      r.tick(150)
      expect({ staged: r.guard.staged(), writes: r.writes, at36: r.slot(36) }).to.deep.equal({ staged: true, writes: [], at36: 'water_bucket' })
    })

    it('pin: mode off with nothing staged writes nothing, standing, flying and landing', () => {
      const r = rig([[14, 'water_bucket'], [38, 'water_bucket']], 'off')
      r.tick(5)
      r.fly()
      r.tick(5)
      r.stand()
      r.tick(150)
      expect({ staged: r.guard.staged(), writes: r.writes }).to.deep.equal({ staged: false, writes: [] })
    })

    it('pin: observe and recover still wait PREP_TICKS (100) before an unused staging is put back', () => {
      for (const mode of ['observe', 'recover'] as const) {
        const r = staged([[14, 'water_bucket']])
        r.options.mode = mode
        r.tick(100)
        expect({ mode, staged: r.guard.staged(), writes: r.writes }).to.deep.equal({ mode, staged: true, writes: [] })
        r.tick()
        expect({ mode, staged: r.guard.staged(), writes: r.writes }).to.deep.equal({ mode, staged: false, writes: ['click 14 0 2'] })
      }
    })
  })
})
