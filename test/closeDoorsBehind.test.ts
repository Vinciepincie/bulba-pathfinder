// movements.closeDoorsBehind: a walk closes the doors and gates it opened, once the body is out of them.
import { expect } from 'chai'
import { Vec3 } from 'vec3'
import { createPathfinder } from '../src/plugin.js'
import { Movements } from '../src/movements.js'
import { GoalBlock } from '../src/goals.js'
import { DoorsBehind } from '../src/doorsBehind.js'
import { VoxelWorld, STONE, Block, mcData, applyProfile } from './helpers/voxelWorld.js'
import { makeDriveableBot, makeFakePhysics } from './helpers/fakeBot.js'
import type { DriveableBot } from './helpers/fakeBot.js'

/** Ticks between a click and the door's new state. */
const LAG = 3

type States = { minStateId: number, maxStateId: number }
type Props = { getProperties: () => Record<string, unknown> }

function stateOf (name: string, want: Record<string, string>): number {
  const { minStateId, maxStateId } = mcData.blocksByName[name] as unknown as States
  for (let s = minStateId; s <= maxStateId; s++) {
    const p = (Block.fromStateId(s, 0) as unknown as Props).getProperties()
    if (Object.entries({ powered: 'false', ...want }).every(([k, v]) => String(p[k]) === v)) return s
  }
  throw new Error(`no ${name} ${JSON.stringify(want)}`)
}

interface Scene { bot: DriveableBot, pf: any, open: (x: number) => boolean, clicks: Array<{ door: number, at: number }> }

/** Rooms along x, split by a wall with a doorway at z = 0 for each of `doors`. */
function scene (on: boolean, doors: number[] = [4], { kind = 'oak_door', open = 'false', facing = 'west' } = {}): Scene {
  const world = new VoxelWorld({ x0: -1, y0: -2, z0: -4, x1: 13, y1: 5, z1: 4 })
  world.fill(-1, -1, -4, 13, -1, 4, STONE)
  for (const x of doors) {
    world.fill(x, 0, -4, x, 3, 4, STONE)
    if (kind === 'oak_door') for (const [y, half] of [[0, 'lower'], [1, 'upper']] as const) world.set(x, y, 0, stateOf(kind, { facing, hinge: 'left', open, half }))
    else { world.set(x, 0, 0, stateOf(kind, { facing, open, in_wall: 'false' })); world.set(x, 1, 0, 0) }
  }
  const bot = makeDriveableBot(world, new Vec3(1.5, 0, 0.5))
  bot.loadPlugin(createPathfinder({ useWorkerThreads: false, physicsFactory: () => makeFakePhysics(world, bot) }) as unknown as (b: unknown) => void)
  const pf = (bot as unknown as { pathfinder: any }).pathfinder
  const m = applyProfile(new Movements(bot as never) as never, { canOpenDoors: true } as never) as unknown as Movements
  m.canOpenDoors = true
  m.canOpenRealDoors = true
  m.allowStopSnap = false
  m.closeDoorsBehind = on
  pf.setMovements(m)
  const clicks: Scene['clicks'] = []
  const click = bot.activateBlock
  const answer = async (b: unknown): Promise<void> => {
    const { x, y, z } = (b as { position: Vec3 }).position
    // A server answers a click some ticks later, and the click does not wait for it.
    for (let i = 0; i < LAG; i++) await new Promise(resolve => bot.once('physicsTick', resolve))
    await click(b)
    // The fake flips the clicked half only.
    if (kind !== 'oak_door') return
    const p = (Block.fromStateId(world.stateAt(x, y, z) as number, 0) as unknown as Props).getProperties()
    world.set(x, y + 1, z, stateOf(kind, { facing, hinge: 'left', open: String(p.open), half: 'upper' }))
  }
  bot.activateBlock = async b => {
    clicks.push({ door: (b as { position: Vec3 }).position.x, at: bot.entity.position.x })
    void answer(b)
  }
  const isOpen = (x: number): boolean => String((Block.fromStateId(world.stateAt(x, 0, 0) as number, 0) as unknown as Props).getProperties().open) === 'true'
  return { bot, pf, open: isOpen, clicks }
}

async function walk ({ bot, pf }: Scene, x: number, z = 0, ticks = 400): Promise<void> {
  let there = false
  bot.once('goal_reached', () => { there = true })
  pf.setGoal(new GoalBlock(x, 0, z))
  for (let i = 0; i < ticks && !there; i++) { bot.tick(); await new Promise(resolve => setTimeout(resolve, 1)) }
  expect(there, 'arrived').to.equal(true)
  for (let i = 0; i < LAG + 1; i++) { bot.tick(); await new Promise(resolve => setTimeout(resolve, 1)) }
}

describe('movements.closeDoorsBehind', () => {
  it('is off by default', () => {
    expect(new Movements(scene(false).bot as never).closeDoorsBehind).to.equal(false)
  })

  it('off: the door stays open', async () => {
    const s = scene(false)
    await walk(s, 9)
    expect(s.open(4)).to.equal(true)
    expect(s.clicks).to.have.length(1)
  })

  for (const kind of ['oak_door', 'oak_fence_gate']) {
    it(`on: closes the ${kind} it opened, with the body out of it, and still arrives`, async () => {
      const s = scene(true, [4], { kind })
      await walk(s, 9)
      expect(s.open(4)).to.equal(false)
      expect(s.clicks.map(c => c.door)).to.deep.equal([4, 4])
      expect(s.clicks[1].at).to.be.within(5.3, 8.5)
    })
  }

  it('closes the door when the goal is the cell right behind it', async () => {
    const s = scene(true)
    await walk(s, 5)
    expect(s.open(4)).to.equal(false)
    expect(s.clicks[1].at).to.be.at.least(5.3)
  })

  it('leaves a door it found open', async () => {
    const s = scene(true, [4], { open: 'true' })
    await walk(s, 9)
    expect(s.open(4)).to.equal(true)
    expect(s.clicks).to.have.length(0)
  })

  it('leaves a door it closed to get past', async () => {
    const s = scene(true, [4], { open: 'true', facing: 'north' })
    // The fake body cannot pass a closed door, so only the clicks count.
    s.pf.setGoal(new GoalBlock(9, 0, 0))
    for (let i = 0; i < 80; i++) { s.bot.tick(); await new Promise(resolve => setTimeout(resolve, 1)) }
    s.pf.stop()
    expect(s.clicks).to.have.length(1)
    expect(s.open(4)).to.equal(false)
    expect(new DoorsBehind(s.bot).opening({ ...(s.bot.blockAt(new Vec3(4, 0, 0)) as any), position: new Vec3(4, 0, 0), getProperties: () => ({ open: true }) })).to.equal(undefined)
  })

  it('closes each of two doors in a row', async () => {
    const s = scene(true, [4, 6])
    await walk(s, 11)
    expect([s.open(4), s.open(6)]).to.deep.equal([false, false])
    expect(s.clicks.map(c => c.door).sort()).to.deep.equal([4, 4, 6, 6])
  })

  it('a goal in the doorway leaves it open; the next walk out of it closes it', async () => {
    const s = scene(true, [4], { facing: 'east' })
    await walk(s, 4)
    expect(s.open(4)).to.equal(true)
    await walk(s, 9)
    expect(s.open(4)).to.equal(false)
  })

  it('does not close it on someone who stands in it', async () => {
    const s = scene(true)
    s.bot.entities = { 7: { position: new Vec3(4.5, 0, 0.5), width: 0.6 } }
    await walk(s, 12)
    expect(s.open(4)).to.equal(true)
  })

  it('a click that fails does not end the walk', async () => {
    const s = scene(true)
    const click = s.bot.activateBlock
    s.bot.activateBlock = async b => { if (s.bot.entity.position.x > 5) throw new Error('no'); await click(b) }
    await walk(s, 9)
    expect(s.open(4)).to.equal(true)
  })
})
