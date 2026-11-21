import { expect } from 'chai'
import { Vec3 } from 'vec3'
import { createPathfinder } from '../src/plugin.js'
import { Movements } from '../src/movements.js'
import { GoalBlock } from '../src/goals.js'
import { VoxelWorld, STONE, LADDER_DRY, applyProfile, mcData, Block } from './helpers/voxelWorld.js'
import { makeDriveableBot, makeFakePhysics } from './helpers/fakeBot.js'

/** A dry oak fence with no arms: only the 0.375..0.625 post. */
const LONE_POST = ((): number => {
  const t = mcData.blocksByName.oak_fence
  for (let s = t.minStateId as number; s <= (t.maxStateId as number); s++) {
    const p = (Block.fromStateId(s, 0) as { getProperties: () => Record<string, unknown> }).getProperties()
    if ([p.east, p.north, p.south, p.west, p.waterlogged].every(v => v === false || v === 'false')) return s
  }
  throw new Error('no lone oak fence post state')
})()

describe('physical stops', () => {
  for (const allowStopSnap of [false, true]) {
    it(allowStopSnap ? 'preserves the default stop behavior' : 'releases controls without rewriting position or momentum', () => {
      const world = new VoxelWorld({ x0: -8, y0: -2, z0: -8, x1: 8, y1: 8, z1: 8 })
      world.fill(-8, -1, -8, 8, -1, 8, STONE)
      const bot = makeDriveableBot(world, new Vec3(0.95, 0, 0.95))
      bot.loadPlugin(createPathfinder({ useWorkerThreads: false, physicsFactory: () => makeFakePhysics(world, bot) }) as never)
      const pf = bot.pathfinder as any
      const moves = applyProfile(new Movements(bot as never) as never) as unknown as Movements
      if (!allowStopSnap) (moves as any).allowStopSnap = false
      pf.setMovements(moves)
      pf.setGoal(new GoalBlock(5, 0, 5))
      bot.entity.position.set(0.95, 0, 0.95)
      bot.entity.velocity.set(0.2, 0, 0.1)
      bot.setControlState('forward', true)
      bot.setControlState('jump', true)
      bot.setControlState('sprint', true)
      pf.stop()
      // Execute the stop without advancing fake physics: detect direct state writes.
      bot.emit('physicsTick')
      expect(Object.values(bot.controlState).some(Boolean)).to.equal(false)
      expect(bot.entity.position.toArray()).to.deep.equal(allowStopSnap ? [0.5, 0, 0.5] : [0.95, 0, 0.95])
      expect(bot.entity.velocity.toArray()).to.deep.equal(allowStopSnap ? [0, 0, 0] : [0.2, 0, 0.1])
      expect(pf.isMoving()).to.equal(false)
    })
  }

  it('does not centre onto a ladder whose plate is not under the centred hitbox', () => {
    const world = new VoxelWorld({ x0: -8, y0: -2, z0: -8, x1: 8, y1: 8, z1: 8 })
    world.set(0, -1, 1, STONE) // the support the bot overhangs onto
    world.set(0, -1, 0, LADDER_DRY) // facing north: the plate hugs z = 1, top level with the feet
    const bot = makeDriveableBot(world, new Vec3(0.5, 0, 0.98))
    bot.loadPlugin(createPathfinder({ useWorkerThreads: false, physicsFactory: () => makeFakePhysics(world, bot) }) as never)
    const pf = bot.pathfinder as any
    pf.setMovements(applyProfile(new Movements(bot as never) as never))
    pf.setGoal(new GoalBlock(0, 0, 3))
    bot.entity.position.set(0.5, 0, 0.98)
    ;(bot.entity as any).onGround = true
    pf.stop()
    bot.emit('physicsTick')
    expect(bot.entity.position.toArray()).to.deep.equal([0.5, 0, 0.98])
  })

  it('does not centre into a fence post standing in the same cell', () => {
    const world = new VoxelWorld({ x0: -8, y0: -2, z0: -8, x1: 8, y1: 8, z1: 8 })
    world.fill(-8, -1, -8, 8, -1, 8, STONE)
    world.set(0, 0, 0, LONE_POST) // 0.375..0.625 in x and z
    const bot = makeDriveableBot(world, new Vec3(0.95, 0, 0.5))
    bot.loadPlugin(createPathfinder({ useWorkerThreads: false, physicsFactory: () => makeFakePhysics(world, bot) }) as never)
    const pf = bot.pathfinder as any
    pf.setMovements(applyProfile(new Movements(bot as never) as never))
    pf.setGoal(new GoalBlock(5, 0, 5))
    bot.entity.position.set(0.95, 0, 0.5)
    ;(bot.entity as any).onGround = true
    pf.stop()
    bot.emit('physicsTick')
    expect(bot.entity.position.toArray()).to.deep.equal([0.95, 0, 0.5])
  })
})
