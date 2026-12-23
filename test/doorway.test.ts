// Doors on a path. Before the fix a closed door and every node behind it kept the block's corner as their target, and an
// open door was aimed at the top of its panel: the bot walked into the doorpost, or jumped at the door.
import { expect } from 'chai'
import { Vec3 } from 'vec3'
import { createPathfinder } from '../src/plugin.js'
import { Movements } from '../src/movements.js'
import { GoalBlock } from '../src/goals.js'
import { doorwayAim, openPanelSide } from '../src/doorway.js'
import { VoxelWorld, STONE, Block, mcData, applyProfile } from './helpers/voxelWorld.js'
import { makeDriveableBot, makeFakePhysics } from './helpers/fakeBot.js'
import type { DriveableBot } from './helpers/fakeBot.js'

type Door = { shapes: number[][], getProperties: () => Record<string, unknown> }
const door = mcData.blocksByName.oak_door as unknown as { id: number, minStateId: number, maxStateId: number }
const FACINGS = ['north', 'south', 'west', 'east']
const HINGES = ['left', 'right']

function doorState (want: Record<string, string>): number {
  for (let s = door.minStateId; s <= door.maxStateId; s++) {
    const p = (Block.fromStateId(s, 0) as unknown as Door).getProperties()
    if (Object.entries({ powered: 'false', ...want }).every(([k, v]) => String(p[k]) === v)) return s
  }
  throw new Error(`no oak_door ${JSON.stringify(want)}`)
}
const blockOf = (state: number): Door => Block.fromStateId(state, 0) as unknown as Door

/** A room split by a wall at x = 4 with its doorway at z = 0. */
function setup (facing: string, hinge: string, open: boolean, startZ: number): { bot: DriveableBot, pf: any } {
  const world = new VoxelWorld({ x0: -1, y0: -2, z0: -4, x1: 9, y1: 5, z1: 4 })
  world.fill(-1, -1, -4, 9, -1, 4, STONE)
  world.fill(4, 0, -4, 4, 3, 4, STONE)
  for (const [y, half] of [[0, 'lower'], [1, 'upper']] as const) world.set(4, y, 0, doorState({ facing, hinge, open: String(open), half }))
  const bot = makeDriveableBot(world, new Vec3(2.5, 0, startZ + 0.5))
  bot.loadPlugin(createPathfinder({ useWorkerThreads: false, physicsFactory: () => makeFakePhysics(world, bot) }) as unknown as (b: unknown) => void)
  const pf = (bot as unknown as { pathfinder: any }).pathfinder
  const m = applyProfile(new Movements(bot as never) as never, { canOpenDoors: true } as never) as unknown as Movements
  m.canOpenDoors = true
  m.canOpenRealDoors = true
  pf.setMovements(m)
  return { bot, pf }
}

describe('doorway: where a body walks through a door', () => {
  it('a closed door is known to open to the side its open state has, for every facing and hinge', () => {
    for (const facing of FACINGS) {
      for (const hinge of HINGES) {
        const closed = openPanelSide(blockOf(doorState({ facing, hinge, open: 'false', half: 'lower' })))
        const open = openPanelSide(blockOf(doorState({ facing, hinge, open: 'true', half: 'lower' })))
        expect(closed, `${facing} ${hinge}`).to.not.equal(null)
        expect(closed, `${facing} ${hinge}`).to.deep.equal(open)
      }
    }
  })

  it('the aim leaves the body the same room on both sides of an open doorway', () => {
    for (const facing of FACINGS) {
      for (const hinge of HINGES) {
        const b = blockOf(doorState({ facing, hinge, open: 'true', half: 'lower' }))
        const [x0, , z0, x1, , z1] = b.shapes[0]
        const aim = doorwayAim(b)
        const across = x1 - x0 < 0.5 ? aim.x : aim.z
        const [lo, hi] = x1 - x0 < 0.5 ? [x0, x1] : [z0, z1]
        const [from, to] = lo > 0.5 ? [0, lo] : [hi, 1]
        expect(across - 0.3 - from, `${facing} ${hinge}`).to.be.closeTo(to - across - 0.3, 1e-9)
        expect(across - 0.3 - from).to.be.above(0.1)
      }
    }
  })

  it('a block that cannot say how it opens is walked through its centre', () => {
    expect(doorwayAim({ shapes: [], getProperties: () => ({}) })).to.deep.equal({ x: 0.5, z: 0.5 })
  })

  for (const open of [false, true]) {
    for (const hinge of HINGES) {
      it(`every node of a path through ${open ? 'an open' : 'a closed'} door, hinge ${hinge}, is aimed on the floor of its own cell`, async () => {
        const { bot, pf } = setup('west', hinge, open, 0)
        let nodes: Array<{ x: number, y: number, z: number, cell: readonly number[] }> = []
        bot.on('path_update', (r: any) => { if (nodes.length === 0 && r.status === 'success') nodes = r.path.map((n: any) => ({ x: n.x, y: n.y, z: n.z, cell: n.cell })) })
        pf.setGoal(new GoalBlock(7, 0, 0))
        for (let i = 0; i < 50 && nodes.length === 0; i++) { bot.tick(); await new Promise(resolve => setTimeout(resolve, 1)) }
        pf.stop()
        expect(nodes.map(n => n.cell[0])).to.include.members([4, 5, 6, 7])
        for (const n of nodes) {
          const [cx, cy, cz] = n.cell
          const at = cx === 4 ? 0.5 + (hinge === 'left' ? -1 : 1) * 3 / 32 : 0.5
          expect([n.x - cx, n.y - cy, n.z - cz], `cell ${String(n.cell)}`).to.deep.equal([0.5, 0, at])
        }
      })
    }
  }
})
