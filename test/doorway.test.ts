// Doors on a path. Before the fix a closed door and every node behind it kept the block's corner as their target, and an
// open door was aimed at the top of its panel: the bot walked into the doorpost, or jumped at the door.
import { expect } from 'chai'
import { Vec3 } from 'vec3'
import { createPathfinder } from '../src/plugin.js'
import { Movements } from '../src/movements.js'
import { GoalBlock } from '../src/goals.js'
import { doorway, panelSide } from '../src/doorway.js'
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
  const sideOf = ([x0, , z0, x1, , z1]: number[]): number[] => x1 - x0 < 0.5 ? [x0 > 0.5 ? 1 : -1, 0] : [0, z0 > 0.5 ? 1 : -1]

  it('the panel stands where its state\'s shape has it, known from either state, for every facing and hinge', () => {
    for (const facing of FACINGS) {
      for (const hinge of HINGES) {
        for (const now of ['true', 'false']) {
          for (const then of ['true', 'false']) {
            const shape = blockOf(doorState({ facing, hinge, open: then, half: 'lower' })).shapes[0]
            expect(panelSide(blockOf(doorState({ facing, hinge, open: now, half: 'lower' })), then === 'true'), `${facing} ${hinge} ${then}`).to.deep.equal(sideOf(shape))
          }
        }
      }
    }
  })

  it('walked through along x or z, the panel ends up beside the body, with the same room on both sides', () => {
    for (const facing of FACINGS) {
      for (const hinge of HINGES) {
        for (const open of ['true', 'false']) {
          for (const way of [[1, 0], [0, 1]]) {
            const b = blockOf(doorState({ facing, hinge, open, half: 'lower' }))
            const walk = doorway(b, [-way[0] || 0, -way[1] || 0], [way[0], way[1]])
            const after = walk.click ? String(open !== 'true') : open
            const [x0, , z0, x1, , z1] = blockOf(doorState({ facing, hinge, open: after, half: 'lower' })).shapes[0]
            const name = `${facing} ${hinge} open ${open} way ${String(way)}`
            const across = way[0] !== 0 ? walk.z : walk.x
            const [lo, hi, thin] = way[0] !== 0 ? [z0, z1, z1 - z0] : [x0, x1, x1 - x0]
            expect(thin, name).to.be.below(0.5)
            const [from, to] = lo > 0.5 ? [0, lo] : [hi, 1]
            expect(across - 0.3 - from, name).to.be.closeTo(to - across - 0.3, 1e-9)
            expect(across - 0.3 - from, name).to.be.above(0.1)
          }
        }
      }
    }
  })

  it('without a known way, a closed door is opened and an open one left', () => {
    for (const open of ['true', 'false']) expect(doorway(blockOf(doorState({ facing: 'north', hinge: 'left', open, half: 'lower' })), null, null).click).to.equal(open === 'false')
    expect(doorway({ shapes: [], getProperties: () => ({}) }, [1, 0], null)).to.deep.equal({ click: true, x: 0.5, z: 0.5 })
  })

  for (const open of [false, true]) {
    it(`a door standing sideways is ${open ? 'closed before' : 'passed closed, not opened across'} the walk`, async () => {
      const { bot, pf } = setup('north', 'left', open, 0)
      let clicks: number | null = null
      bot.on('path_update', (r: any) => { if (clicks === null && r.status === 'success') clicks = r.path.reduce((n: number, m: any) => n + (m.toPlace.length as number), 0) })
      pf.setGoal(new GoalBlock(7, 0, 0))
      for (let i = 0; i < 50 && clicks === null; i++) { bot.tick(); await new Promise(resolve => setTimeout(resolve, 1)) }
      pf.stop()
      expect(clicks).to.equal(open ? 1 : 0)
    })
  }

  it('no path cuts a corner into, out of or past a doorway', async () => {
    for (const facing of FACINGS) {
      for (const open of [false, true]) {
        const { pf } = setup(facing, 'left', open, 2)
        const { status, path } = await pf.computePath(new GoalBlock(6, 0, -2))
        expect(status).to.equal('success')
        const at = path.findIndex((n: any) => n.cell[0] === 4)
        expect([path[at - 1].cell, path[at].cell, path[at + 1].cell].map((c: number[]) => c[2]), `${facing} ${String(open)}`).to.deep.equal([0, 0, 0])
      }
    }
  })

  it('a bot that stands in the doorway behind its closed panel opens that door first', async () => {
    const { bot, pf } = setup('west', 'left', false, 0)
    bot.entity.position = new Vec3(4.3, 0, 0.5)
    let first: any = null
    bot.on('path_update', (r: any) => { if (first === null && r.status === 'success') first = r.path[0].toPlace.map((e: any) => [e.x, e.y, e.z, e.useOne]) })
    pf.setGoal(new GoalBlock(7, 0, 0))
    for (let i = 0; i < 50 && first === null; i++) { bot.tick(); await new Promise(resolve => setTimeout(resolve, 1)) }
    pf.stop()
    expect(first).to.deep.equal([[4, 0, 0, true]])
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
