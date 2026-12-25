// Doors that move by themselves: opened or shut by someone else, a pressure plate or a button, before, while and after
// the walk goes through. The fake server answers late in both directions, as a real one does.
import { expect } from 'chai'
import { Vec3 } from 'vec3'
import { createPathfinder } from '../src/plugin.js'
import { Movements } from '../src/movements.js'
import { GoalBlock } from '../src/goals.js'
import { markIronDoors, openerOf } from '../src/redstoneDoor.js'
import { LutFlags } from '../src/types.js'
import { SolverWorkerHost } from '../src/worker/host.js'
import { WasmSolver } from '../src/wasm/wasmSolver.js'
import { VoxelWorld, STONE, Block, mcData, lutFor, snapshotFromWorld } from './helpers/voxelWorld.js'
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
  hp.solve = async (q: any) => answer(cancelFlag => {
    wasmSolves++
    return wasm.solve(q.snapshot, q.cfg, q.goal, q.start, null, { timeout: q.timeout, searchRadius: q.searchRadius, sliceMs: 1e9, cancelFlag, onPartial: () => {} })
  })
  hp.reach = async (q: any) => answer(cancelFlag => {
    wasmSolves++
    return wasm.solveReach(q.snapshot, q.cfg, q.targets, q.start, null, { timeout: 5000, exact: q.exact, maxCost: q.maxCost, cancelFlag })
  })
  return () => { Object.assign(hp, real) }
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
  const world = new VoxelWorld({ x0: -1, y0: -2, z0: -6, x1: 15, y1: 6, z1: 6 })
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
    await new Promise(resolve => setTimeout(resolve, 1))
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
    for (const o of [{ lag: 5 }, { lag: 1, doorLate: 2 }]) {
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
    expect(await walk(s, 12)).to.be.below(PLAIN + 10)
    expect(s.clicks).to.deep.equal(['door'])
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

    for (const core of ['js', 'wasm'] as const) {
      /** What computePath, getPathTo and reachable say about the way to x = 12. */
      const answers = async (o: Options): Promise<unknown[]> => {
        const { pf } = iron({ core, ...o })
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
      snap.ironDoors.push([DOOR, 0, 0])
      markIronDoors(snap, lut, p => s.bot.blockAt(p) as never, { use: true })
      expect(snap.flags[at] & LutFlags.DOOR_OPEN).to.not.equal(0)
      const { patchCount } = snap.meta
      markIronDoors(snap, lut, () => null, { use: true })
      expect(snap.flags[at] & LutFlags.DOOR_OPEN).to.equal(0)
      expect(snap.meta.patchCount).to.equal(patchCount + 1)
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
