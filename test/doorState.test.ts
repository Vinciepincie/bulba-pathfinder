// Doors that move by themselves: opened or shut by someone else, a pressure plate or a button, before, while and after
// the walk goes through. The fake server answers late in both directions, as a real one does.
import { expect } from 'chai'
import { Vec3 } from 'vec3'
import { createPathfinder } from '../src/plugin.js'
import { Movements } from '../src/movements.js'
import { GoalBlock } from '../src/goals.js'
import { openerOf } from '../src/redstoneDoor.js'
import { VoxelWorld, STONE, Block, mcData } from './helpers/voxelWorld.js'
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
  /** Ticks the body stood still before it was through the door. */
  stood: number
}

/** A corridor along x with a wall at x = 6 and a door in it at z = 0, on a server `lag` ticks away. */
function scene (o: Options = {}): Scene {
  const { kind = 'oak_door', facing = 'west', lag = 1, plates = [], buttons = [], wired = true } = o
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
    move: (open, powered = false) => {
      server.open = open
      server.powered = powered
      const now = halves()
      later(lag, () => { for (const [at, state] of now) seen(at, state) })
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

  bot.loadPlugin(createPathfinder({ useWorkerThreads: false, core: o.core, physicsFactory: () => makeFakePhysics(world, bot) }) as unknown as (b: unknown) => void)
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
  before(() => { clock = realNow.call(performance); performance.now = () => clock })
  after(() => { performance.now = realNow })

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

    it('computePath checks the side; getPathTo and reachable count a door only when it opens both ways', async () => {
      const goal = new GoalBlock(12, 0, 0)
      const answers = async (o: Options): Promise<unknown[]> => {
        const { pf } = iron(o)
        const { targets } = await pf.reachable([goal])
        return [(await pf.computePath(goal)).status, pf.getPathTo(pf.movements, goal).status, targets[0].state]
      }
      expect(await answers({ buttons: [...WEST, ...EAST] })).to.deep.equal(['success', 'success', 'reached'])
      const [there, ...rest] = await answers({ buttons: WEST })
      expect(there).to.equal('success')
      expect(rest).to.deep.equal(['noPath', 'unreachable'])
      expect((await answers({ buttons: EAST }))[0]).to.equal('noPath')
    })

    it('openerOf: only what powers the door in the game', () => {
      const at = (cells: Record<string, number>) => (p: Vec3): never => Block.fromStateId(cells[`${p.x},${p.y},${p.z}`] ?? 0, 0) as never
      const button = (facing: string, face = 'wall'): number => stateOf('stone_button', { face, facing })
      const find = (cells: Record<string, number>): boolean => openerOf(at(cells), new Vec3(0, 0, 0), [-1, 0]) !== null
      const glass = mcData.blocksByName.glass.minStateId as number
      expect(find({ '-1,1,1': button('west'), '0,1,1': STONE }), 'on the wall beside it').to.equal(true)
      expect(find({ '-1,1,1': button('west'), '0,1,1': glass }), 'on glass').to.equal(false)
      expect(find({ '-1,1,1': button('north'), '-1,1,2': STONE }), 'on another wall').to.equal(false)
      expect(find({ '-1,1,0': button('south'), '-1,1,-1': STONE }), 'right in front of it').to.equal(true)
      expect(find({ '-1,1,2': button('west'), '0,1,2': STONE }), 'two blocks aside').to.equal(false)
      expect(find({ '-1,0,0': stateOf('light_weighted_pressure_plate', {}) }), 'a gold plate').to.equal(true)
    })
  })
})
