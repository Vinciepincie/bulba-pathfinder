// Doors that move by themselves: opened or shut by someone else, a pressure plate or a button, before, while and after
// the walk goes through. The fake server answers late in both directions, as a real one does.
import { expect } from 'chai'
import { Vec3 } from 'vec3'
import { createPathfinder } from '../src/plugin.js'
import { Movements } from '../src/movements.js'
import { GoalBlock } from '../src/goals.js'
import { createRequire } from 'node:module'
import { markIronDoors, openerOf } from '../src/redstoneDoor.js'
import { buildSnapshot, findIronDoors, applySnapshotBlockUpdate } from '../src/snapshot.js'
import { LutFlags } from '../src/types.js'
import { SolverWorkerHost } from '../src/worker/host.js'
import { WasmSolver } from '../src/wasm/wasmSolver.js'
import { VoxelWorld, STONE, LAVA, Block, TEST_VERSION, makeFakeBot, makeOurMovements, mcData, lutFor, snapshotFromWorld } from './helpers/voxelWorld.js'
import { makeDriveableBot, makeFakePhysics } from './helpers/fakeBot.js'
import type { DriveableBot } from './helpers/fakeBot.js'

type Props = Record<string, unknown>
const propsOf = (state: number): Props => (Block.fromStateId(state, 0) as unknown as { getProperties: () => Props }).getProperties()
function stateOf (name: string, want: Record<string, string>): number {
  const { minStateId, maxStateId } = mcData.blocksByName[name] as unknown as { minStateId: number, maxStateId: number }
  for (let s = minStateId; s <= maxStateId; s++) {
    const p = propsOf(s)
    const all = { ...('powered' in p ? { powered: 'false' } : {}), ...('waterlogged' in p ? { waterlogged: 'false' } : {}), ...want }
    if (Object.entries(all).every(([k, v]) => String(p[k]) === v)) return s
  }
  throw new Error(`no ${name} ${JSON.stringify(want)}`)
}

const DOOR = 6
type XYZ = [number, number, number]
interface Options {
  kind?: string
  facing?: string
  open?: boolean
  /** Ticks a packet takes, each way. */
  lag?: number
  /** Cells with a pressure plate, by x. */
  plates?: number[]
  buttons?: Array<{ at: XYZ, facing: string }>
  /** What the plates and buttons do to the door. */
  wired?: boolean
  closeBehind?: boolean
  start?: number
  world?: (w: VoxelWorld) => void
  each?: (s: Scene) => void
  core?: 'js' | 'wasm'
  /** Ticks the door's own update comes after the plate's. */
  doorLate?: number
}

/** Answers the plugin's worker requests with the real wasm core, on this thread. */
let wasm: WasmSolver
let wasmSolves = 0
function wasmWorker (): () => void {
  const hp = SolverWorkerHost.prototype as unknown as Record<string, unknown>
  const real = { solve: hp.solve, reach: hp.reach, prewarm: hp.prewarm }
  const answer = (run: (flag: Int32Array) => unknown): unknown => {
    const flag = new Int32Array(1)
    // After the caller has gone on, as a thread's answer would.
    return { promise: Promise.resolve().then(() => run(flag)), cancel: () => { flag[0] = 1 } }
  }
  hp.prewarm = () => {}
  // Another test file in this process may have used up the real worker's starts.
  const off = Object.getOwnPropertyDescriptor(hp, 'unavailable') as PropertyDescriptor
  Object.defineProperty(hp, 'unavailable', { configurable: true, get: () => false })
  hp.solve = async (q: any) => answer(cancelFlag => {
    wasmSolves++
    return wasm.solve(q.snapshot, q.cfg, q.goal, q.start, null, { timeout: q.timeout, searchRadius: q.searchRadius, sliceMs: 1e9, cancelFlag, onPartial: () => {} })
  })
  hp.reach = async (q: any) => answer(cancelFlag => {
    wasmSolves++
    return wasm.solveReach(q.snapshot, q.cfg, q.targets, q.start, null, { timeout: 5000, exact: q.exact, maxCost: q.maxCost, cancelFlag })
  })
  return () => { Object.assign(hp, real); Object.defineProperty(hp, 'unavailable', off) }
}
interface Scene {
  bot: DriveableBot
  pf: any
  world: VoxelWorld
  tick: number
  /** Clicks on the door and on buttons, as the bot made them. */
  clicks: string[]
  serverOpen: () => boolean
  /** Someone else, or a wire, moves the door on the server. */
  move: (open: boolean, powered?: boolean) => void
  /** From now on plates and buttons do move the door. */
  wire: () => void
  /** Ticks the body stood still before it was through the door. */
  stood: number
}

/** A corridor along x with a wall at x = 6 and a door in it at z = 0, on a server `lag` ticks away. */
function scene (o: Options = {}): Scene {
  const { kind = 'oak_door', facing = 'west', lag = 1, plates = [], buttons = [], doorLate = 0 } = o
  let wired = o.wired !== false
  const gate = kind.endsWith('gate')
  const world = new VoxelWorld({ x0: -1, y0: -3, z0: -6, x1: 15, y1: 6, z1: 6 })
  world.fill(-1, -1, -6, 15, -1, 6, STONE)
  world.fill(DOOR, 0, -6, DOOR, 4, 6, STONE)
  if (gate) world.set(DOOR, 1, 0, 0)
  o.world?.(world)
  const bot = makeDriveableBot(world, new Vec3((o.start ?? 1) + 0.5, 0, 0.5))
  const queue: Array<{ at: number, run: () => void }> = []
  const later = (ticks: number, run: () => void): void => { queue.push({ at: s.tick + ticks, run }) }
  const seen = (at: XYZ, state: number): void => {
    const pos = new Vec3(...at)
    const old = bot.blockAt(pos)
    world.set(...at, state)
    bot.emit('blockUpdate', old, bot.blockAt(pos))
  }
  const server = { open: o.open === true, powered: false }
  const halves = (): Array<[XYZ, number]> => {
    const now = { facing, open: String(server.open), powered: String(server.powered) }
    if (gate) return [[[DOOR, 0, 0], stateOf(kind, { ...now, in_wall: 'false' })]]
    return ([[0, 'lower'], [1, 'upper']] as const).map(([y, half]) => [[DOOR, y, 0], stateOf(kind, { ...now, hinge: 'left', half })])
  }
  const plate = (pressed: boolean): number => stateOf('oak_pressure_plate', { powered: String(pressed) })
  const button = (facing: string, pressed: boolean): number => stateOf('stone_button', { face: 'wall', facing, powered: String(pressed) })
  const s: Scene = {
    bot,
    pf: null,
    world,
    tick: 0,
    clicks: [],
    stood: 0,
    serverOpen: () => server.open,
    wire: () => { wired = true },
    move: (open, powered = false) => {
      server.open = open
      server.powered = powered
      const now = halves()
      later(lag + doorLate, () => { for (const [at, state] of now) seen(at, state) })
    }
  }
  for (const [at, state] of halves()) world.set(...at, state)
  for (const x of plates) world.set(x, 0, 0, plate(false))
  for (const b of buttons) world.set(...b.at, button(b.facing, false))

  // As mineflayer's: game ticks, not wall time.
  ;(bot as unknown as { waitForTicks: (n: number) => Promise<void> }).waitForTicks = async n => {
    for (let i = 0; i < n; i++) await new Promise(resolve => bot.once('physicsTick', resolve))
  }
  bot.activateBlock = async b => {
    const { position: p, name } = b as { position: Vec3, name: string }
    s.clicks.push(name === kind ? 'door' : name)
    const hit = buttons.find(b => b.at[0] === p.x && b.at[1] === p.y && b.at[2] === p.z)
    later(lag, () => {
      if (hit !== undefined) {
        const press = (on: boolean): void => {
          later(lag, () => { seen(hit.at, button(hit.facing, on)) })
          if (wired) s.move(on, on)
        }
        press(true)
        later(20, () => { press(false) })
      } else if (kind !== 'iron_door') s.move(!server.open, server.powered)
    })
  }

  // Each plate as the server has it: pressed `lag` ticks after the body steps on, let go 20 ticks after it left.
  const down = new Map<number, { left: number }>()
  const step = (): void => {
    const x = bot.entity.position.x
    for (const at of plates) {
      const on = x + 0.3 > at + 0.0625 && x - 0.3 < at + 0.9375
      const press = (pressed: boolean): void => {
        later(lag, () => {
          later(lag, () => { seen([at, 0, 0], plate(pressed)) })
          // Redstone moves a door only when its power changes.
          const power = down.size > 0
          if (wired && power !== server.powered) s.move(power, power)
        })
      }
      const d = down.get(at)
      if (on && d === undefined) { down.set(at, { left: 0 }); press(true) } else if (on && d !== undefined) d.left = 0
      else if (d !== undefined && ++d.left > 20) { down.delete(at); press(false) }
    }
  }

  bot.loadPlugin(createPathfinder({ useWorkerThreads: o.core === 'wasm', core: o.core, physicsFactory: () => makeFakePhysics(world, bot) }) as unknown as (b: unknown) => void)
  s.pf = (bot as unknown as { pathfinder: unknown }).pathfinder
  const m = new Movements(bot as never)
  m.canOpenDoors = true
  m.allowStopSnap = false
  m.closeDoorsBehind = o.closeBehind === true
  s.pf.setMovements(m)
  ;(s as Scene & { advance: () => void }).advance = () => {
    s.tick++
    clock += 50
    o.each?.(s)
    for (const q of queue.splice(0)) { if (q.at <= s.tick) q.run(); else queue.push(q) }
    const before = bot.entity.position.x
    bot.tick()
    // The panel of a shut door that faces west stands on the east side of its cell.
    const wall = DOOR + 1 - 3 / 16 - 0.3
    if (kind === 'iron_door' && facing === 'west' && Math.floor(bot.entity.position.z) === 0 && !server.open && before <= wall && bot.entity.position.x > wall) bot.entity.position.x = wall
    if (Math.abs(bot.entity.position.x - before) < 0.01 && before < DOOR + 1) s.stood++
    step()
  }
  return s
}

/** Game time: a tick is 50 ms, so the pathfinder's own timers run as they would. */
let clock = 0
const realNow = performance.now

async function advance (s: Scene, ticks: number, until: () => boolean = () => false): Promise<void> {
  for (let i = 0; i < ticks && !until(); i++) {
    (s as Scene & { advance: () => void }).advance()
    // One real millisecond for timers and promises; setTimeout(1) takes 15 on Windows.
    const from = realNow.call(performance)
    do await new Promise(resolve => setImmediate(resolve)); while (realNow.call(performance) - from < 1.2)
  }
}

/** Walks to x, z and gives the ticks from its first step on, or the name of the error. */
async function walk (s: Scene, x: number, z = 0): Promise<number | string> {
  let out: number | string | null = null
  const at = s.bot.entity.position.x
  let from = 0
  s.pf.goto(new GoalBlock(x, 0, z)).then(() => { out = s.tick - from }, (e: Error) => { out = e.name })
  await advance(s, 600, () => {
    if (from === 0 && Math.abs(s.bot.entity.position.x - at) > 0.01) from = s.tick
    return out !== null
  })
  return out ?? `still walking at x=${s.bot.entity.position.x.toFixed(2)}`
}
const settle = async (s: Scene): Promise<void> => { await advance(s, 60) }

const WEST: Options['buttons'] = [{ at: [DOOR - 1, 1, 1], facing: 'west' }]
const EAST: Options['buttons'] = [{ at: [DOOR + 1, 1, -1], facing: 'east' }]
/** Ticks for the plain walk through a shut door, plus this much for an answer or a turn: far under the 70 of a stall. */
const PLAIN = 50

describe('doors that move by themselves', () => {
  let restore = (): void => {}
  before(async () => {
    const core = await WasmSolver.create()
    if (core === null) throw new Error('no wasm core')
    wasm = core
    restore = wasmWorker()
    clock = realNow.call(performance)
    performance.now = () => clock
  })
  after(() => { performance.now = realNow; restore() })

  for (const kind of ['oak_door', 'oak_fence_gate']) {
    describe(kind, () => {
      it('shut: one click, as before', async () => {
        const s = scene({ kind })
        expect(await walk(s, 12)).to.be.below(PLAIN)
        expect(s.clicks).to.deep.equal(['door'])
      })

      it('opened by someone else on the way there: no click, no stop', async () => {
        const s = scene({ kind, each: s => { if (s.tick === 6) s.move(true) } })
        expect(await walk(s, 12)).to.be.below(PLAIN)
        expect(s.clicks).to.deep.equal([])
        expect(s.serverOpen()).to.equal(true)
      })

      it('shut by someone else on the way there: opened with one click, without a stall', async () => {
        const s = scene({ kind, open: true, each: s => { if (s.tick === 8) s.move(false) } })
        expect(await walk(s, 12)).to.be.below(PLAIN + 10)
        expect(s.clicks).to.deep.equal(['door'])
      })

      it('shut in the face of the body: opened again, without a stall', async () => {
        let done = false
        const s = scene({ kind, open: true, each: s => { if (!done && s.bot.entity.position.x > 5) { done = true; s.move(false) } } })
        expect(await walk(s, 12)).to.be.below(PLAIN + 10)
        expect(s.clicks).to.deep.equal(['door'])
      })
    })
  }

  for (const lag of [0, 1, 2, 4]) {
    it(`a wooden door with plates on both sides, ${lag * 100} ms round trip: the plate opens it, nobody clicks, it shuts behind`, async () => {
      for (const closeBehind of [false, true]) {
        const s = scene({ plates: [5, 7], lag, closeBehind })
        expect(await walk(s, 12), String(closeBehind)).to.be.below(PLAIN + 2 * lag)
        await settle(s)
        expect(s.clicks, String(closeBehind)).to.deep.equal([])
        expect(s.serverOpen(), String(closeBehind)).to.equal(false)
      }
    })
  }

  it('a start on the plate, half a second from the server, or with the door a little behind its plate: still no click', async () => {
    for (const o of [{ lag: 5 }, { lag: 1, doorLate: 2 }, { lag: 5, doorLate: 13 }]) {
      const s = scene({ plates: [5, 7], start: 5, ...o })
      expect(await walk(s, 12), JSON.stringify(o)).to.be.a('number')
      await settle(s)
      expect(s.clicks, JSON.stringify(o)).to.deep.equal([])
      expect(s.serverOpen(), JSON.stringify(o)).to.equal(false)
    }
  })

  it('a gate at head height that shuts on the way there: a new path at once, not after a stall', async () => {
    const gate = (open: boolean): number => stateOf('oak_fence_gate', { facing: 'west', open: String(open), in_wall: 'false' })
    let replans = 0
    const s = scene({
      kind: 'oak_fence_gate',
      open: true,
      world: w => { w.set(DOOR, 1, 0, gate(true)); w.fill(DOOR, 0, 4, DOOR, 1, 4, 0) },
      each: s => {
        if (s.tick !== 8) return
        const at = new Vec3(DOOR, 1, 0)
        const old = s.bot.blockAt(at)
        s.world.set(DOOR, 1, 0, gate(false))
        s.bot.on('path_reset' as never, (() => { replans++ }) as never)
        s.bot.emit('blockUpdate', old, s.bot.blockAt(at))
      }
    })
    expect(await walk(s, 12)).to.be.below(PLAIN + 40)
    expect(replans).to.be.at.least(1)
  })

  it('a plate that does not open the door: the bot clicks it, once', async () => {
    const s = scene({ plates: [5], wired: false })
    expect(await walk(s, 12)).to.be.below(PLAIN + 20)
    expect(s.clicks).to.deep.equal(['door'])
  })

  it('an answer that comes when no path waits for it: the next goal clicks at once', async () => {
    for (const kind of ['oak_door', 'oak_fence_gate']) {
      const s = scene({ kind, lag: 0, start: 5 })
      s.pf.setGoal(new GoalBlock(12, 0, 0))
      await advance(s, 20, () => s.clicks.length > 0)
      s.pf.setGoal(null)
      await advance(s, 1)
      expect(s.serverOpen(), kind).to.equal(true)
      s.move(false)
      await advance(s, 1)
      s.pf.setGoal(new GoalBlock(12, 0, 0))
      await advance(s, 5)
      expect(s.clicks, kind).to.deep.equal(['door', 'door'])
    }
  })

  it('a click that ends after its answer leaves no wait behind', async () => {
    for (const kind of ['oak_door', 'oak_fence_gate']) {
      const s = scene({ kind, lag: 0, start: 5 })
      const { activate } = s.pf.actions
      s.pf.actions.activate = async (...a: unknown[]) => { await activate(...a); await (s.bot as any).waitForTicks(4) }
      s.pf.setGoal(new GoalBlock(12, 0, 0))
      await advance(s, 20, () => s.clicks.length > 0)
      s.pf.setGoal(null)
      await advance(s, 1)
      s.move(false)
      await advance(s, 5)
      s.pf.setGoal(new GoalBlock(12, 0, 0))
      await advance(s, 5)
      expect(s.clicks, kind).to.deep.equal(['door', 'door'])
    }
  })

  it('a slow answer to a click is waited for: a new path does not click a second time', async () => {
    const s = scene({ lag: 5, each: s => { if (s.clicks.length === 1 && s.tick % 3 === 0) s.pf.setGoal(new GoalBlock(12, 0, s.tick % 2)) } })
    s.pf.setGoal(new GoalBlock(12, 0, 0))
    await advance(s, 120, () => s.bot.entity.position.x > 8)
    expect(s.bot.entity.position.x).to.be.above(8)
    expect(s.clicks).to.deep.equal(['door'])
  })

  describe('closeDoorsBehind', () => {
    it('a door that shuts as the bot turns to it is left shut', async () => {
      let done = false
      const s = scene({ lag: 0, closeBehind: true, each: s => { if (!done && s.serverOpen() && s.bot.entity.position.x >= 7.3) { done = true; s.move(false) } } })
      expect(await walk(s, 12)).to.be.below(PLAIN + 10)
      await settle(s)
      expect(s.clicks).to.deep.equal(['door'])
      expect(s.serverOpen()).to.equal(false)
    })

    it('a door it opened that a plate then holds is left to the plate', async () => {
      const s = scene({ plates: [7], closeBehind: true })
      expect(await walk(s, 12)).to.be.below(PLAIN + 10)
      await settle(s)
      expect(s.clicks).to.deep.equal(['door'])
      expect(s.serverOpen()).to.equal(false)
    })
  })

  describe('iron doors', () => {
    const iron = (o: Options = {}): Scene => scene({ kind: 'iron_door', ...o })

    for (const core of ['js', 'wasm'] as const) {
      for (const lag of [0, 1, 3]) {
        it(`plates on both sides, there and back (${core}, ${lag * 100} ms round trip)`, async () => {
          const s = iron({ plates: [5, 7], lag, core })
          expect(await walk(s, 12)).to.be.below(PLAIN + 10)
          await settle(s)
          expect(s.serverOpen()).to.equal(false)
          expect(await walk(s, 1)).to.be.below(PLAIN + 10)
          expect(s.clicks).to.deep.equal([])
          if (core === 'wasm') expect(wasmSolves).to.be.above(0)
        })

        it(`a button beside it on both sides, there and back (${core}, ${lag * 100} ms round trip)`, async () => {
          const s = iron({ buttons: [...WEST, ...EAST], lag, core })
          expect(await walk(s, 12)).to.be.below(PLAIN + 25)
          await settle(s)
          expect(await walk(s, 1)).to.be.below(PLAIN + 25)
          expect(s.clicks).to.deep.equal(['stone_button', 'stone_button'])
        })
      }
    }

    it('a button outside, a plate inside', async () => {
      const s = iron({ buttons: WEST, plates: [7] })
      expect(await walk(s, 12)).to.be.a('number')
      await settle(s)
      expect(await walk(s, 1)).to.be.a('number')
      expect(s.clicks).to.deep.equal(['stone_button'])
    })

    it('a button above the door', async () => {
      const s = iron({ buttons: [{ at: [DOOR - 1, 2, 0], facing: 'west' }] })
      expect(await walk(s, 12)).to.be.a('number')
      expect(s.clicks).to.deep.equal(['stone_button'])
    })

    it('standing open: walked through; shut on the way there: its button is pressed', async () => {
      const s = iron({ open: true })
      expect(await walk(s, 12)).to.be.below(PLAIN)
      expect(s.clicks).to.deep.equal([])
      const t = iron({ open: true, buttons: WEST, each: s => { if (s.tick === 8) s.move(false) } })
      expect(await walk(t, 12)).to.be.below(PLAIN + 30)
      expect(t.clicks).to.deep.equal(['stone_button'])
    })

    it('nothing opens it, or only from the far side: a wall, as before, and nothing is clicked', async () => {
      for (const o of [{}, { buttons: EAST }, { plates: [7] }, { buttons: [{ at: [DOOR - 1, 1, 2] as XYZ, facing: 'west' }] }]) {
        const s = iron(o)
        expect(await walk(s, 12), JSON.stringify(o)).to.equal('NoPath')
        expect(s.clicks).to.deep.equal([])
      }
    })

    it('opens only from the far side: takes the way around', async () => {
      const s = iron({ buttons: EAST, world: w => { w.fill(DOOR, 0, 4, DOOR, 1, 4, 0) } })
      expect(await walk(s, 12)).to.be.a('number')
      expect(s.clicks).to.deep.equal([])
    })

    it('a button that does not open it: pressed once, then no path instead of trying for ever', async () => {
      const s = iron({ buttons: WEST, wired: false })
      const errors: string[] = []
      s.bot.on('pathfinder:activate_error', (e: Error) => { errors.push(e.message) })
      expect(await walk(s, 12)).to.equal('NoPath')
      expect(s.clicks).to.deep.equal(['stone_button'])
      expect(errors).to.deep.equal(['The iron door at 6,0,0 does not open.'])
    })

    it('without canOpenDoors or canOpenRealDoors it is a wall', async () => {
      for (const flag of ['canOpenDoors', 'canOpenRealDoors']) {
        const s = iron({ plates: [5, 7] })
        s.pf.movements[flag] = false
        expect(await walk(s, 12), flag).to.equal('NoPath')
      }
    })

    describe('canOpenIronDoors', () => {
      const only = (...at: XYZ) => (door: Vec3) => door.equals(new Vec3(...at))
      const walls: Array<[string, unknown]> = [['false', false], ['another door', only(DOOR, 1, 0)], ['a promise', async () => true], ['no value', undefined]]

      it('allows every door by default', () => {
        expect(new Movements(scene().bot as never).canOpenIronDoors).to.equal(true)
      })

      it('a door that is not allowed is a wall, by plate, by button and standing open; nothing is clicked', async () => {
        for (const [what, rule] of walls) {
          for (const o of [{ plates: [5, 7] }, { buttons: WEST }, { open: true }] as Options[]) {
            const s = iron(o)
            s.pf.movements.canOpenIronDoors = rule
            expect(await walk(s, 12), `${what} ${JSON.stringify(o)}`).to.equal('NoPath')
            expect(s.bot.entity.position.x).to.be.below(3)
            expect(s.clicks).to.deep.equal([])
          }
        }
      })

      it('a door that is allowed works as without the rule, and the rule gets its lower half', async () => {
        const asked = new Set<string>()
        for (const o of [{ plates: [5, 7] }, { buttons: WEST }, { open: true }] as Options[]) {
          const s = iron(o)
          s.pf.movements.canOpenIronDoors = (door: Vec3) => { asked.add(String(door)); return only(DOOR, 0, 0)(door) }
          expect(await walk(s, 12), JSON.stringify(o)).to.be.a('number')
          expect(s.clicks).to.deep.equal(o.buttons === undefined ? [] : ['stone_button'])
        }
        // Also for a body in the air in the doorway.
        const s = iron({ buttons: WEST, start: DOOR, world: w => { w.fill(DOOR, 2, 0, DOOR, 4, 0, 0) } })
        s.bot.entity.position.y = 1.1
        s.pf.movements.canOpenIronDoors = (door: Vec3) => { asked.add(String(door)); return true }
        s.pf.setGoal(new GoalBlock(12, 0, 0))
        await advance(s, 3)
        expect([...asked]).to.deep.equal([String(new Vec3(DOOR, 0, 0))])
      })

      it('of two doors only the allowed one is used', async () => {
        const second = (w: VoxelWorld): void => {
          for (const [y, half] of [[0, 'lower'], [1, 'upper']] as const) w.set(DOOR, y, 4, stateOf('iron_door', { facing: 'west', open: 'true', hinge: 'left', half }))
        }
        for (const [z, clicks] of [[4, []], [0, ['stone_button']]] as Array<[number, string[]]>) {
          const s = iron({ buttons: WEST, world: second })
          s.pf.movements.canOpenIronDoors = only(DOOR, 0, z)
          const through = new Set<number>()
          s.bot.on('physicsTick', () => { const p = s.bot.entity.position; if (Math.floor(p.x) === DOOR) through.add(Math.floor(p.z)) })
          expect(await walk(s, 12), `door at z=${z}`).to.be.a('number')
          expect([...through]).to.deep.equal([z])
          expect(s.clicks).to.deep.equal(clicks)
        }
      })

      it('taken back while the bot turns to the button: not pressed, and no path', async () => {
        const s = iron({ buttons: WEST })
        let end = ''
        s.pf.goto(new GoalBlock(12, 0, 0)).then(() => { end = 'there' }, (e: Error) => { end = e.name })
        await whileAiming(s, () => { s.pf.movements.canOpenIronDoors = false })
        await advance(s, 100, () => end !== '')
        expect([end, s.clicks]).to.deep.equal(['NoPath', []])
      })

      it('a rule that calls the pathfinder is refused there: the door is not used, and nothing breaks', async () => {
        const calls: Array<(pf: any) => unknown> = [
          pf => pf.setGoal(null), pf => pf.setGoal(new GoalBlock(1, 0, 0)), pf => pf.setMovements(pf.movements), pf => pf.replan(),
          pf => pf.getPathTo(pf.movements, new GoalBlock(1, 0, 0)), pf => pf.reachable([new GoalBlock(1, 0, 0)])
        ]
        const real = console.warn
        console.warn = () => {}
        try {
          for (const [i, call] of calls.entries()) {
            for (const start of [1, DOOR]) {
              const s = iron({ buttons: WEST, start })
              let deep = 0
              let deepest = 0
              s.pf.movements.canOpenIronDoors = () => {
                deepest = Math.max(deepest, ++deep)
                try { call(s.pf) } finally { deep-- }
                return false
              }
              expect(await walk(s, 12), `call ${i} from ${start}`).to.equal('NoPath')
              expect([deepest, s.clicks, s.pf.isBuilding()]).to.deep.equal([1, [], false])
            }
          }
        } finally {
          console.warn = real
        }
      })

      it('a promise that fails, or a value that cannot be printed, thrown at the door: no crash, and the bot can click again', async () => {
        const lost: unknown[] = []
        const onLost = (e: unknown): void => { lost.push(e) }
        const real = console.warn
        process.on('unhandledRejection', onLost)
        console.warn = () => { throw new Error('a logger that throws') }
        try {
          // eslint-disable-next-line @typescript-eslint/no-throw-literal
          for (const bad of [async () => { throw new Error('bad') }, () => { throw Object.create(null) }]) {
            const s = iron({ buttons: WEST })
            let bads = 0
            s.pf.movements.canOpenIronDoors = () => s.bot.entity.position.x < DOOR - 1 ? true : (bads++, (bad as () => unknown)())
            expect(await walk(s, 12)).to.equal('NoPath')
            expect([bads > 0, s.clicks, s.pf.isBuilding()]).to.deep.equal([true, [], false])
            s.pf.movements.canOpenIronDoors = true
            expect(await walk(s, 12)).to.be.a('number')
            expect(s.clicks).to.deep.equal(['stone_button'])
          }
          await new Promise(resolve => setTimeout(resolve, 20))
        } finally {
          process.off('unhandledRejection', onLost)
          console.warn = real
        }
        expect(lost).to.deep.equal([])
      })

      it('the answer changes on the way to a plate: after replan() the bot goes no further that way', async () => {
        const s = iron({ plates: [5, 7] })
        let end = ''
        s.pf.goto(new GoalBlock(12, 0, 0)).then(() => { end = 'there' }, (e: Error) => { end = e.name })
        await advance(s, 60, () => s.bot.entity.position.x > 2.5)
        s.pf.movements.canOpenIronDoors = () => false
        s.pf.replan({ hold: true })
        await advance(s, 100, () => end !== '')
        expect([end, s.serverOpen(), s.bot.entity.position.x < 4.7]).to.deep.equal(['NoPath', false, true])
      })

      it('shut in behind a door that is not allowed: its button is not pressed', async () => {
        const s = iron({ buttons: WEST, start: DOOR })
        s.pf.movements.canOpenIronDoors = false
        await walk(s, 12)
        expect(s.clicks).to.deep.equal([])
      })

      it('a rule that throws allows nothing, and is told once', async () => {
        const told: string[] = []
        const real = console.warn
        console.warn = (m: string) => { told.push(String(m)) }
        try {
          const s = iron({ buttons: [...WEST as [], ...EAST as []] })
          s.pf.movements.canOpenIronDoors = () => { throw new Error('no map') }
          expect(await walk(s, 12)).to.equal('NoPath')
          expect(s.clicks).to.deep.equal([])
        } finally {
          console.warn = real
        }
        expect(told.filter(m => m.includes('canOpenIronDoors threw') && m.includes('no map'))).to.have.length(1)
      })

      it('leaves wooden doors and gates alone', async () => {
        for (const kind of ['oak_door', 'oak_fence_gate']) {
          const s = scene({ kind })
          s.pf.movements.canOpenIronDoors = false
          expect(await walk(s, 12), kind).to.be.a('number')
          expect(s.clicks).to.deep.equal(['door'])
        }
      })
    })

    for (const core of ['js', 'wasm'] as const) {
      /** What computePath, getPathTo and reachable say about the way to x = 12. */
      const answers = async (o: Options, setUp: (pf: any) => void = () => {}): Promise<unknown[]> => {
        const { pf } = iron({ core, ...o })
        setUp(pf)
        const goal = new GoalBlock(12, 0, 0)
        const before = wasmSolves
        const { targets } = await pf.reachable([goal])
        const status = (await pf.computePath(goal)).status
        if (core === 'wasm') expect(wasmSolves).to.equal(before + 2)
        return [status, pf.getPathTo(pf.movements, goal).status, targets[0].state]
      }
      const YES = ['success', 'success', 'reached']
      const NO = ['noPath', 'noPath', 'unreachable']
      const plate = stateOf('oak_pressure_plate', { powered: 'false' })

      it(`every query knows by which side a door opens (${core})`, async () => {
        expect(await answers({ buttons: [...WEST, ...EAST] })).to.deep.equal(YES)
        expect(await answers({ buttons: WEST })).to.deep.equal(YES)
        expect(await answers({ buttons: EAST })).to.deep.equal(NO)
        expect(await answers({ open: true })).to.deep.equal(YES)
        for (const [rule, answer] of [[false, NO], [() => false, NO], [(d: Vec3) => d.x === DOOR && d.y === 0, YES]] as Array<[unknown, unknown[]]>) {
          expect(await answers({ buttons: WEST }, pf => { pf.movements.canOpenIronDoors = rule })).to.deep.equal(answer)
          expect(await answers({ open: true }, pf => { pf.movements.canOpenIronDoors = rule })).to.deep.equal(answer)
        }
        // Inside a shut one the panel is ahead, however it is refused.
        for (const rule of [false, () => false]) expect(await answers({ start: DOOR }, pf => { pf.movements.canOpenIronDoors = rule })).to.deep.equal(NO)
        // Plates north and south of the door, walled off from the way in.
        const beside = (w: VoxelWorld): void => { w.set(DOOR, 0, 1, plate); w.set(DOOR, 0, -1, plate) }
        expect(await answers({ world: beside })).to.deep.equal(NO)
      })

      it(`an open door with its panel across the way is a wall: nobody can shut it by hand (${core})`, async () => {
        for (const facing of ['north', 'south']) expect(await answers({ open: true, facing }), facing).to.deep.equal(NO)
      })

      it(`a door that opens only by its third side is reached around the corner (${core})`, async () => {
        const world = (w: VoxelWorld): void => { w.fill(DOOR, 0, 1, DOOR, 1, 2, 0); w.set(DOOR, 0, 1, plate); w.fill(DOOR + 1, 0, 1, DOOR + 1, 1, 3, STONE) }
        expect(await answers({ world, facing: 'east' })).to.deep.equal(YES)
      })

      it(`no jump, drop or diagonal goes past a panel (${core})`, async () => {
        const hole = (x: number) => (w: VoxelWorld): void => { w.fill(x, -1, -6, x, -1, 6, 0) }
        const cliff = (w: VoxelWorld): void => { w.fill(DOOR + 1, -1, -6, 15, -1, 6, 0); w.fill(DOOR + 1, -2, -6, 15, -2, 6, STONE) }
        for (const facing of ['north', 'south']) {
          for (const world of [hole(5), hole(7), cliff]) expect(await answers({ open: true, facing, world }), facing).to.deep.equal(NO)
        }
        // From inside a shut door: the panel is ahead, and there is nothing else beside it.
        for (const world of [undefined, hole(7), cliff]) expect(await answers({ start: DOOR, world })).to.deep.equal(NO)
        // From inside an open one that stands across the way.
        expect(await answers({ open: true, start: DOOR, facing: 'south' })).to.deep.equal(NO)
        // Nor up onto a block behind the panel.
        const ledge = (w: VoxelWorld): void => { w.set(DOOR + 1, 0, 0, STONE); w.fill(DOOR, 2, 0, DOOR, 4, 0, 0) }
        expect(await answers({ open: true, start: DOOR, facing: 'south', world: ledge })).to.deep.equal(NO)
        expect(await answers({ start: DOOR, world: ledge })).to.deep.equal(NO)
        // Nor over that block once the one on top of it is dug away.
        const dig = (pf: any): void => {
          pf.movements.canDig = true
          for (const name of ['stone', 'iron_door']) pf.movements.blocksCantBreak.add(mcData.blocksByName[name].id)
        }
        const dirt = (w: VoxelWorld): void => { ledge(w); w.set(DOOR + 1, 1, 0, mcData.blocksByName.dirt.defaultState as number) }
        for (const o of [{}, { open: true, facing: 'south' }]) expect(await answers({ start: DOOR, world: dirt, ...o }, dig)).to.deep.equal(NO)
        // Standing open the right way, the same drop is fine.
        expect(await answers({ open: true, world: w => { w.fill(DOOR + 1, -1, -6, DOOR + 1, -1, 6, 0); w.fill(DOOR + 1, -2, -6, DOOR + 1, -2, 6, STONE) } })).to.deep.equal(YES)
      })

      it(`a profile that digs still digs where a door opens from one side only (${core})`, async () => {
        for (const [o, breaks, opens] of [[{}, 2, 0], [{ buttons: EAST }, 2, 0], [{ buttons: WEST }, 2, 0], [{ buttons: [...WEST, ...EAST] }, 0, 1]] as Array<[Options, number, number]>) {
          const { pf } = iron({ core, ...o })
          pf.movements.canDig = true
          pf.movements.blocksCantBreak.add(mcData.blocksByName.stone.id)
          // No pickaxe in this bag.
          pf.movements.digCost = 0.1
          const r = await pf.computePath(new GoalBlock(12, 0, 0))
          const count = (key: string): number => r.path.reduce((n: number, m: any) => n + m[key].length, 0)
          expect([r.status, count('toBreak'), count('toPlace')], JSON.stringify(o)).to.deep.equal(['success', breaks, opens])
        }
      })
    }

    it('a query without time never answers with a way through a door that does not open', async () => {
      const { pf } = iron({ buttons: EAST })
      expect((await pf.computePath(new GoalBlock(12, 0, 0), { timeout: 0 })).status).to.not.equal('success')
    })

    it('a press that is refused: a few tries, then no path', async () => {
      const s = iron({ buttons: WEST })
      let tries = 0
      s.pf.actions.activate = async () => { tries++; throw new Error('out of reach') }
      expect(await walk(s, 12)).to.equal('NoPath')
      expect(tries).to.equal(3)
    })

    it('a press that is refused late, each time: the tries still count', async () => {
      const s = iron({ buttons: WEST })
      let tries = 0
      s.pf.actions.activate = async () => {
        tries++
        await (s.bot as any).waitForTicks(205)
        throw new Error('out of reach')
      }
      let end = ''
      s.pf.goto(new GoalBlock(12, 0, 0)).then(() => { end = 'there' }, (e: Error) => { end = e.name })
      await advance(s, 750, () => end !== '')
      expect([end, tries]).to.deep.equal(['NoPath', 3])
    })

    it('tries count by side, also when the sides take turns', async () => {
      const at: XYZ = [DOOR, 1, 1]
      const west = (WEST as Array<{ at: XYZ, facing: string }>)[0]
      let tries = 0
      const s = iron({
        facing: 'east',
        // Room to the south of the door, with a button there on some ticks and one to the west on the others.
        world: w => { w.fill(DOOR, 0, 1, DOOR, 1, 2, 0); w.fill(DOOR + 1, 0, 1, DOOR + 1, 1, 3, STONE) },
        each: s => {
          const on = tries % 2 === 0
          s.world.set(...west.at, on ? stateOf('stone_button', { face: 'wall', facing: 'west' }) : 0)
          s.world.set(...at, on ? 0 : stateOf('stone_button', { face: 'wall', facing: 'west' }))
        }
      })
      s.pf.actions.activate = async () => { tries++; throw new Error('out of reach') }
      expect(await walk(s, 12)).to.equal('NoPath')
      expect(tries).to.be.at.most(6)
    })

    it('a press that never ends is called off, and counts as a try', async () => {
      const s = iron({ buttons: WEST })
      let tries = 0
      s.pf.actions.activate = async () => { tries++; await new Promise(() => {}) }
      let end = ''
      s.pf.goto(new GoalBlock(12, 0, 0)).then(() => { end = 'there' }, (e: Error) => { end = e.name })
      await advance(s, 1100, () => end !== '')
      expect([end, tries]).to.deep.equal(['NoPath', 3])
    })

    it('a button that goes in but opens nothing, with a call that ends late: no endless pressing', async () => {
      const s = iron({ buttons: WEST, wired: false })
      const { activate } = s.pf.actions
      s.pf.actions.activate = async (...a: unknown[]) => { await activate(...a); await (s.bot as any).waitForTicks(14) }
      expect(await walk(s, 12)).to.equal('NoPath')
      expect(s.clicks.length).to.be.at.most(3)
    })

    it('there and back many times with one goal: a press that worked is no failed try', async () => {
      const s = iron({ buttons: [...WEST, ...EAST] })
      const goal = new GoalBlock(12, 0, 0)
      s.pf.setGoal(goal, true)
      for (let i = 0; i < 10; i++) {
        const x = i % 2 === 0 ? 12 : 1
        Object.assign(goal, { x })
        s.pf.replan({ hold: true })
        await advance(s, 90, () => Math.abs(s.bot.entity.position.x - x - 0.5) < 0.4)
        expect(Math.abs(s.bot.entity.position.x - x - 0.5), `walk ${i}`).to.be.below(0.5)
        await advance(s, 25)
      }
      expect(s.clicks.length).to.equal(10)
    })

    it('a detour past the door is no way through it: the tries stay counted', async () => {
      let tries = 0
      const s = iron({ buttons: WEST, world: w => { w.fill(DOOR, 0, 2, DOOR, 1, 2, 0) } })
      s.pf.actions.activate = async () => { tries++; throw new Error('out of reach') }
      const goal = new GoalBlock(12, 0, 0)
      s.pf.setGoal(goal, true)
      for (let i = 0; i < 5; i++) {
        const [n, before] = [tries, s.bot.entity.position.x]
        Object.assign(goal, { x: 12, z: 0 })
        s.pf.replan({ hold: true })
        await advance(s, 60, () => tries > n || s.bot.entity.position.x > 11)
        Object.assign(goal, { x: 7, z: 2 })
        s.pf.replan({ hold: true })
        await advance(s, 60, () => s.bot.entity.position.x > 7 && s.bot.entity.position.x < 7.9)
        Object.assign(goal, { x: 1, z: 0 })
        s.pf.replan({ hold: true })
        await advance(s, 90, () => s.bot.entity.position.x < 1.9)
        expect(s.bot.entity.position.x, `round ${i} from ${before}`).to.be.below(2)
      }
      expect(tries).to.equal(3)
    })

    it('a listener that sets the next goal on a refused press: that goal has all its tries', async () => {
      const s = iron({ buttons: WEST })
      let tries = 0
      let end = ''
      s.pf.actions.activate = async () => { tries++; throw new Error('out of reach') }
      ;(s.bot as any).once('pathfinder:activate_error', () => {
        s.pf.goto(new GoalBlock(12, 0, 0)).then(() => { end = 'there' }, (e: Error) => { end = e.name })
      })
      expect(await walk(s, 12)).to.equal('GoalChanged')
      await advance(s, 200, () => end !== '')
      expect([end, tries]).to.deep.equal(['NoPath', 4])
    })

    it('one side fails: the door is still used from another', async () => {
      // A button to the west that cannot be pressed, and a plate south of the door.
      const at: XYZ = [DOOR, 0, 1]
      const s = iron({
        buttons: WEST,
        facing: 'east',
        world: w => {
          w.fill(DOOR, 0, 1, DOOR, 1, 2, 0)
          w.set(...at, stateOf('oak_pressure_plate', { powered: 'false' }))
          w.fill(DOOR + 1, 0, 1, DOOR + 1, 1, 3, STONE)
        },
        each: s => {
          const p = s.bot.entity.position
          if (!s.serverOpen() && Math.floor(p.x) === at[0] && Math.floor(p.z) === at[2]) s.move(true, true)
        }
      })
      let tries = 0
      s.pf.actions.activate = async () => { tries++; throw new Error('out of reach') }
      expect(await walk(s, 12)).to.be.a('number')
      expect(tries).to.be.at.most(3)
    })

    /** Runs until the bot turns to the button, calls `then`, and gives the scene some ticks after. */
    const whileAiming = async (s: Scene, then: () => void): Promise<void> => {
      let aiming = false
      const lookAt = (s.bot as any).lookAt
      ;(s.bot as any).lookAt = async (...a: unknown[]) => { aiming = true; return lookAt?.apply(s.bot, a) }
      await advance(s, 200, () => aiming)
      expect(aiming, 'it turned to the button').to.equal(true)
      expect(s.clicks).to.deep.equal([])
      then()
      await advance(s, 40)
    }

    it('a goal replaced or stopped while the bot turns to the button: it is not pressed', async () => {
      for (const next of [(s: Scene) => { s.pf.setGoal(new GoalBlock(0, 0, 0)) }, (s: Scene) => { s.pf.setGoal(null) }]) {
        const s = iron({ buttons: WEST })
        s.pf.setGoal(new GoalBlock(12, 0, 0))
        await whileAiming(s, () => { next(s) })
        expect(s.clicks).to.deep.equal([])
      }
    })

    it('in and out again on the far side is no way through it either: the tries stay counted', async () => {
      let tries = 0
      const s = iron({ buttons: WEST, world: w => { w.fill(DOOR, 0, 2, DOOR, 1, 2, 0) } })
      s.pf.actions.activate = async () => { tries++; throw new Error('out of reach') }
      const goal = new GoalBlock(12, 0, 0)
      s.pf.setGoal(goal, true)
      const p = s.bot.entity.position
      const to = async (x: number, z: number): Promise<void> => {
        Object.assign(goal, { x, z })
        s.pf.replan({ hold: true })
        await advance(s, 120, () => Math.hypot(p.x - x - 0.5, p.z - z - 0.5) < 0.35)
        expect([Math.floor(p.x), Math.floor(p.z)]).to.deep.equal([x, z])
      }
      for (let i = 0; i < 5; i++) {
        const n = tries
        Object.assign(goal, { x: 12, z: 0 })
        s.pf.replan({ hold: true })
        await advance(s, 60, () => tries > n || p.x > 8)
        await to(8, 2)
        s.move(true, true)
        await advance(s, 3)
        await to(8, 0)
        await to(DOOR, 0)
        await to(8, 0)
        s.move(false)
        await advance(s, 3)
        await to(8, 2)
        await to(2, 0)
      }
      expect(tries).to.equal(3)
    })

    it('a hop in the doorway is no way through it: the tries stay counted', async () => {
      let tries = 0
      const s = iron({ buttons: WEST, world: w => { w.fill(DOOR, 2, 0, DOOR, 4, 0, 0) } })
      s.pf.actions.activate = async () => { tries++; throw new Error('out of reach') }
      s.pf.setGoal(new GoalBlock(12, 0, 0), true)
      const p = s.bot.entity.position
      for (let i = 0; i < 5; i++) {
        const n = tries
        await advance(s, 60, () => tries > n)
        for (const [x, y] of [[DOOR + 0.4, 0], [DOOR + 0.4, 1.1], [DOOR + 0.4, 0], [DOOR - 0.5, 0]]) {
          p.set(x, y, 0.5)
          await advance(s, 1)
        }
      }
      expect(tries).to.equal(3)
    })

    it('a new path goes in by another side while the bot turns to the button: that side\'s button is pressed', async () => {
      // The way in from the north: a gap in the wall, with its button over the cell in front of the door.
      const north: Options['buttons'] = [{ at: [DOOR, 1, -1], facing: 'east' }]
      const s = iron({ buttons: [...WEST as [], ...north as []], world: w => { w.fill(DOOR, 0, -2, DOOR, 1, -1, 0) } })
      const pressed: string[] = []
      const { activateBlock } = s.bot
      s.bot.activateBlock = async (b: any) => { pressed.push(String(b.position)); return activateBlock.call(s.bot, b) }
      s.pf.setGoal(new GoalBlock(12, 0, 0))
      await whileAiming(s, () => {
        // The server puts the body elsewhere. The other gap leads nowhere but to the door.
        s.world.fill(DOOR + 1, 0, -2, DOOR + 1, 1, -1, STONE)
        s.bot.entity.position.set(DOOR + 0.5, 0, -0.5)
        s.pf.replan({ hold: true })
      })
      await advance(s, 60)
      expect(pressed).to.deep.equal([String(new Vec3(DOOR, 1, -1))])
      expect(s.bot.entity.position.x).to.be.above(11)
    })

    it('the button is replaced, or the profile stops opening doors, while the bot turns to it: nothing is clicked', async () => {
      const chest = mcData.blocksByName.chest.minStateId as number
      for (const change of [
        (s: Scene) => {
          const at = new Vec3(...(WEST as Array<{ at: XYZ }>)[0].at)
          const old = s.bot.blockAt(at)
          s.world.set(at.x, at.y, at.z, chest)
          s.bot.emit('blockUpdate', old, s.bot.blockAt(at))
        },
        // The same kind of button, hung elsewhere.
        (s: Scene) => {
          const at = new Vec3(...(WEST as Array<{ at: XYZ }>)[0].at)
          const old = s.bot.blockAt(at)
          s.world.set(at.x, at.y, at.z, stateOf('stone_button', { face: 'wall', facing: 'north' }))
          s.bot.emit('blockUpdate', old, s.bot.blockAt(at))
        },
        (s: Scene) => { s.pf.movements.canOpenDoors = false; s.pf.replan({ hold: true }) },
        (s: Scene) => { s.pf.movements.canOpenIronDoors = false },
        (s: Scene) => { s.pf.movements.canOpenIronDoors = () => false },
        // No path wants it any more: the next search goes elsewhere.
        (s: Scene) => { s.pf.movements.costVolumes = [{ cost: 'forbidden', cells: [{ x: DOOR, y: 0, z: 0 }] }]; s.pf.replan({ hold: true }) }
      ]) {
        const s = iron({ buttons: WEST })
        s.pf.setGoal(new GoalBlock(12, 0, 0))
        await whileAiming(s, () => { change(s) })
        expect(s.clicks).to.deep.equal([])
      }
    })

    it('a plate takes the place of the button while the bot turns to it: nothing is clicked', async () => {
      const s = iron({ buttons: [{ at: [DOOR - 1, 0, 0], facing: 'west' }] })
      s.pf.setGoal(new GoalBlock(12, 0, 0))
      await whileAiming(s, () => {
        const at = new Vec3(DOOR - 1, 0, 0)
        const old = s.bot.blockAt(at)
        s.world.set(at.x, at.y, at.z, stateOf('stone_pressure_plate', { powered: 'false' }))
        s.bot.emit('blockUpdate', old, s.bot.blockAt(at))
      })
      expect(s.clicks).to.deep.equal([])
    })

    it('the wall behind the button goes while the bot turns to it: the other button is pressed', async () => {
      const s = iron({ buttons: [...WEST as [], { at: [DOOR - 1, 1, -1], facing: 'west' }] })
      const pressed: string[] = []
      const { activateBlock } = s.bot
      s.bot.activateBlock = async (b: any) => { pressed.push(String(b.position)); return activateBlock.call(s.bot, b) }
      const first = openerOf(p => s.bot.blockAt(p) as never, new Vec3(DOOR, 0, 0), [-1, 0])!.block.position
      s.pf.setGoal(new GoalBlock(12, 0, 0))
      await whileAiming(s, () => { s.world.set(DOOR, 1, first.z, mcData.blocksByName.glass.minStateId as number); s.pf.replan({ hold: true }) })
      await advance(s, 60)
      expect(pressed).to.deep.equal([String(new Vec3(first.x, first.y, -first.z))])
      expect(s.bot.entity.position.x).to.be.above(11)
    })

    it('a called-off press that never ends holds up neither the next goal nor a pause', async () => {
      const s = iron({ buttons: WEST })
      const { activate } = s.pf.actions
      let first = true
      s.pf.actions.activate = async (...a: unknown[]) => {
        if (!first) return activate(...a)
        first = false
        await new Promise(() => {})
      }
      s.pf.setGoal(new GoalBlock(12, 0, 0))
      await advance(s, 100, () => !first)
      s.pf.setGoal(null)
      await advance(s, 1)
      expect(await walk(s, 12)).to.be.below(PLAIN + 25)
      expect(s.clicks).to.deep.equal(['stone_button'])
    })

    it('a new path of the same goal while the bot turns to the button: pressed once', async () => {
      const s = iron({ buttons: WEST })
      s.pf.setGoal(new GoalBlock(12, 0, 0))
      await whileAiming(s, () => { s.pf.replan({ hold: true }) })
      await advance(s, 60)
      expect(s.clicks).to.deep.equal(['stone_button'])
      expect(s.bot.entity.position.x).to.be.above(11)
    })

    it('the door opens while the bot turns to the button: not pressed, walked through', async () => {
      const s = iron({ buttons: WEST, lag: 0 })
      s.pf.setGoal(new GoalBlock(12, 0, 0))
      await whileAiming(s, () => { s.move(true) })
      expect(s.clicks).to.deep.equal([])
      expect(s.bot.entity.position.x).to.be.above(8)
    })

    it('a press that went unanswered for an old goal says nothing about the next one', async () => {
      const o: Options = { buttons: WEST, wired: false }
      const s = iron(o)
      s.pf.setGoal(new GoalBlock(12, 0, 0))
      await advance(s, 200, () => s.clicks.length > 0)
      await advance(s, 4)
      s.pf.setGoal(null)
      await advance(s, 60)
      expect(s.clicks).to.deep.equal(['stone_button'])
      s.wire()
      expect(await walk(s, 12)).to.be.a('number')
      expect(s.clicks).to.deep.equal(['stone_button', 'stone_button'])
    })

    it('shuts around the body: back to its plate or button, and through', async () => {
      for (const o of [{ plates: [5] }, { buttons: WEST }] as Options[]) {
        let stuck = 0
        const s = iron({ ...o, each: s => {
          if (stuck === 0 && s.bot.entity.position.x > 6.25) stuck = s.tick
          s.bot.frozen = stuck > 0 && s.tick < stuck + 28
        } })
        expect(await walk(s, 12), JSON.stringify(o)).to.be.a('number')
        expect(s.clicks, JSON.stringify(o)).to.deep.equal(o.buttons !== undefined ? ['stone_button', 'stone_button'] : [])
      }
    })

    it('shut in: the way back is a normal search, so nothing forbidden or deadly is stepped on', async () => {
      const forbidden = [{ cost: 'forbidden', cells: [{ x: 5, y: 0, z: 0 }] }]
      for (const o of [{ costVolumes: forbidden }, { world: (w: VoxelWorld): void => { w.set(5, 0, 0, LAVA) } }] as Array<{ costVolumes?: unknown, world?: Options['world'] }>) {
        const s = iron({ buttons: WEST, start: DOOR, world: o.world })
        let end = ''
        s.pf.goto(new GoalBlock(12, 0, 0), { costVolumes: o.costVolumes }).then(() => { end = 'there' }, (e: Error) => { end = e.name })
        await advance(s, 200, () => end !== '')
        expect(end).to.equal('NoPath')
        expect(s.clicks).to.deep.equal([])
        expect(s.bot.entity.position.x).to.be.above(6)
      }
    })

    it('shut in: a goal one block above the way back is not reached there', async () => {
      const s = iron({ buttons: WEST, start: DOOR })
      let end = ''
      s.pf.goto(new GoalBlock(5, 1, 0)).then(() => { end = 'there' }, (e: Error) => { end = e.name })
      await advance(s, 200, () => end !== '')
      expect(end).to.equal('NoPath')
    })

    it('shut in: nor after a new search during the step back', async () => {
      const hp = SolverWorkerHost.prototype as unknown as Record<string, unknown>
      const real = hp.solve as (q: unknown) => Promise<{ promise: Promise<unknown>, cancel: () => void }>
      const s = iron({ buttons: WEST, start: DOOR, core: 'wasm' })
      let solves = 0
      hp.solve = async (q: unknown) => {
        const late = ++solves > 1
        const h = await real.call(hp, q)
        return { ...h, promise: h.promise.then(async raw => { if (late) await (s.bot as any).waitForTicks(6); return raw }) }
      }
      try {
        let end = ''
        s.pf.goto(new GoalBlock(5, 1, 0)).then(() => { end = 'there' }, (e: Error) => { end = e.name })
        await advance(s, 20, () => s.bot.entity.position.x < 6.4)
        s.pf.replan()
        await advance(s, 200, () => end !== '')
        expect(end).to.equal('NoPath')
      } finally { hp.solve = real }
    })

    it('shut in, with a map that is always too small: an end, not the two ways in turns for ever', async () => {
      const hp = SolverWorkerHost.prototype as unknown as Record<string, unknown>
      const real = hp.solve
      let solves = 0
      hp.solve = async (q: any) => {
        const raw = wasm.solve(q.snapshot, q.cfg, { ...q.goal, x: 6, y: 5 }, q.start, null, { timeout: 5, searchRadius: 1, sliceMs: 1e9, cancelFlag: new Int32Array(1), onPartial: () => {} })
        solves++
        return { promise: Promise.resolve({ ...raw, path: [], status: 'noPath', boundaryLimited: true }), cancel: () => {} }
      }
      try {
        const s = iron({ buttons: WEST, start: DOOR, core: 'wasm' })
        expect(await walk(s, 12)).to.equal('NoPath')
        expect(solves).to.be.at.most(12)
      } finally { hp.solve = real }
    })

    it('shut in: a way back that was forbidden is tried again on a replan', async () => {
      const s = iron({ buttons: WEST, start: DOOR })
      s.pf.movements.costVolumes = [{ cost: 'forbidden', cells: [{ x: 5, y: 0, z: 0 }] }]
      s.pf.setGoal(new GoalBlock(12, 0, 0), true)
      await advance(s, 20)
      expect(s.clicks).to.deep.equal([])
      s.pf.movements.costVolumes = []
      s.pf.replan({ hold: true })
      await advance(s, 100)
      expect(s.clicks).to.deep.equal(['stone_button'])
      expect(s.bot.entity.position.x).to.be.above(11)
    })

    it('shut in beside a closed-off pocket: that leads nowhere, so back to the button', async () => {
      const s = iron({ buttons: WEST, start: DOOR, world: w => { w.fill(DOOR, 0, -1, DOOR, 1, -1, 0); w.fill(5, 0, -1, 5, 1, -1, STONE); w.fill(7, 0, -1, 7, 1, -1, STONE) } })
      expect(await walk(s, 12)).to.be.a('number')
      expect(s.clicks).to.deep.equal(['stone_button'])
    })

    it('a jump out of a shut doorway: its button is pressed first', async () => {
      for (const core of ['js', 'wasm'] as const) {
        const s = iron({ buttons: WEST, core, world: w => { w.fill(7, -1, -6, 7, -1, 6, 0); w.fill(DOOR, 2, 0, DOOR, 4, 0, 0) } })
        const r = await s.pf.computePath(new GoalBlock(12, 0, 0))
        expect(r.status, core).to.equal('success')
        const door = r.path.find((n: any) => Math.floor(n.x) === DOOR)
        expect(door.toPlace.length, core).to.equal(1)
      }
    })

    it('shut in, but on the goal, or with a free cell beside the door: no step back', async () => {
      const s = iron({ buttons: WEST, start: DOOR })
      expect(await walk(s, DOOR)).to.be.a('number')
      expect(s.bot.entity.position.x).to.be.above(6)
      const t = iron({ buttons: WEST, wired: false, start: DOOR, world: w => { w.fill(DOOR, 0, -1, DOOR, 1, -1, 0) } })
      expect(await walk(t, 12)).to.be.a('number')
      expect(t.clicks).to.deep.equal([])
    })

    it('a result that comes after the door is passed does not turn the bot around', async () => {
      const hp = SolverWorkerHost.prototype as unknown as Record<string, unknown>
      const real = hp.solve
      let back = 0
      let late = 0
      const s = iron({ buttons: WEST, start: DOOR, core: 'wasm', each: s => { if (late > 0) back = Math.max(back, late - s.bot.entity.position.x) } })
      hp.solve = async (q: any) => {
        const cancelFlag = new Int32Array(1)
        const raw = wasm.solve(q.snapshot, q.cfg, q.goal, q.start, null, { timeout: q.timeout, searchRadius: q.searchRadius, sliceMs: 1e9, cancelFlag, onPartial: () => {} })
        const promise = (async () => {
          if (q.start.x === DOOR) return raw
          await Promise.resolve()
          q.onPartial({ ...raw, status: 'partial' })
          while (s.bot.entity.position.x < 9 && s.tick < 400) await (s.bot as any).waitForTicks(1)
          late = s.bot.entity.position.x
          return raw
        })()
        return { promise, cancel: () => { cancelFlag[0] = 1 } }
      }
      try {
        expect(await walk(s, 12)).to.be.a('number')
      } finally { hp.solve = real }
      expect(late).to.be.above(8.9)
      expect(back).to.be.below(0.1)
      expect(s.clicks).to.deep.equal(['stone_button'])
    })

    it('failed once, then opened by someone: the same goal walks through', async () => {
      const s = iron({ buttons: WEST, wired: false })
      s.pf.setGoal(new GoalBlock(12, 0, 0), true)
      await advance(s, 120)
      expect(s.bot.entity.position.x).to.be.below(6)
      s.move(true)
      await advance(s, 3)
      s.pf.replan()
      await advance(s, 60)
      expect(s.bot.entity.position.x).to.be.above(11)
    })

    it('a profile that lists it in `doors` clicks it like any door, as before', async () => {
      const s = iron()
      s.pf.movements.doors.add(mcData.blocksByName.iron_door.id)
      const r = await s.pf.computePath(new GoalBlock(12, 0, 0))
      expect(r.status).to.equal('success')
      s.pf.setGoal(new GoalBlock(12, 0, 0))
      await advance(s, 60)
      expect(s.clicks[0]).to.equal('door')
    })

    it('a door whose chunk went away is no longer a way through', () => {
      const s = iron({ open: true })
      const lut = lutFor(s.bot as never, s.pf.movements)
      const snap = snapshotFromWorld(s.world, lut)
      const at = snap.index(DOOR, 0, 0)
      snap.ironDoors = [[DOOR, 0, 0]]
      markIronDoors(snap, lut, p => s.bot.blockAt(p) as never, { use: true })
      expect(snap.flags[at] & LutFlags.DOOR_CLOSED).to.not.equal(0)
      const { patchCount } = snap.meta
      markIronDoors(snap, lut, () => null, { use: true })
      expect(snap.flags[at] & LutFlags.DOOR_CLOSED).to.equal(0)
      expect(snap.meta.patchCount).to.equal(patchCount + 1)
    })

    it('finds every iron door in real chunk sections, and those placed later', () => {
      const ChunkColumn = createRequire(import.meta.url)('prismarine-chunk')(TEST_VERSION)
      const { minStateId, maxStateId } = mcData.blocksByName.iron_door as unknown as { minStateId: number, maxStateId: number }
      const column = new ChunkColumn({ minY: -64, worldHeight: 384 })
      const bot = makeFakeBot(new VoxelWorld({ x0: 0, y0: 0, z0: 0, x1: 1, y1: 1, z1: 1 })) as any
      bot.world = { getColumn: (cx: number, cz: number) => cx === 0 && cz === 0 ? column : null }
      const want: string[] = []
      const put = (x: number, y: number, z: number, state: number): void => {
        column.setBlockStateId({ x, y, z }, state)
        if (x >= 2 && y >= -60 && y <= 60 && state >= minStateId && state <= maxStateId) want.push(`${x},${y},${z}`)
      }
      // Few states (a palette), over 256 (none), and one section of iron doors only.
      for (let i = 0; i < 16; i++) put(i, -50 + (i % 2), i, i % 5 === 0 ? minStateId + i : 1)
      for (let i = 0; i < 1024; i++) put(i & 15, 2 + (i >> 8), (i >> 4) & 15, i % 97 === 0 ? maxStateId - (i % 3) : 100 + i)
      for (let y = 48; y < 64; y++) for (let z = 0; z < 16; z++) for (let x = 0; x < 16; x++) put(x, y, z, minStateId)
      const lut = lutFor(bot, makeOurMovements(bot))
      const snap = buildSnapshot(bot, lut, { x0: 2, y0: -60, z0: 0, x1: 20, y1: 60, z1: 15 } as never, false)
      expect(snap.ironDoors).to.equal(null)
      snap.ironDoors = findIronDoors(bot, lut, snap.meta)
      expect(snap.ironDoors.map(String).sort()).to.deep.equal(want.sort())
      const n = want.length
      for (let i = 0; i < 2; i++) applySnapshotBlockUpdate(snap, lut, 3, 30, 3, minStateId)
      applySnapshotBlockUpdate(snap, lut, 4, 30, 3, 1)
      expect(snap.ironDoors.slice(n)).to.deep.equal([[3, 30, 3]])
    })

    it('openerOf: only what powers the door in the game', () => {
      const at = (cells: Record<string, number>) => (p: Vec3): never => Block.fromStateId(cells[`${p.x},${p.y},${p.z}`] ?? 0, 0) as never
      const button = (facing: string, face = 'wall'): number => stateOf('stone_button', { face, facing })
      const find = (cells: Record<string, number>): boolean => openerOf(at(cells), new Vec3(0, 0, 0), [-1, 0]) !== null
      const glass = mcData.blocksByName.glass.minStateId as number
      expect(find({ '-1,1,1': button('west'), '0,1,1': STONE }), 'on the wall beside it').to.equal(true)
      expect(find({ '-1,1,1': button('west'), '0,1,1': glass }), 'on glass').to.equal(false)
      const glowstone = mcData.blocksByName.glowstone.minStateId as number
      expect(find({ '-1,1,1': button('west'), '0,1,1': glowstone }), 'on glowstone').to.equal(false)
      expect(find({ '-1,1,1': button('north'), '-1,1,2': STONE }), 'on another wall').to.equal(false)
      expect(find({ '-1,1,0': button('south'), '-1,1,-1': STONE }), 'right in front of it').to.equal(true)
      expect(find({ '-1,1,2': button('west'), '0,1,2': STONE }), 'two blocks aside').to.equal(false)
      expect(find({ '-1,0,0': stateOf('light_weighted_pressure_plate', {}) }), 'a gold plate').to.equal(true)
    })
  })
})
