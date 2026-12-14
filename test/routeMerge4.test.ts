// Merge review round 4: each `it` names its item (F1-F3 in the round-4 list) and what the route contract, or the
// default path, promises.
import { expect } from 'chai'
import { Vec3 } from 'vec3'
import { GoalBlock } from '../src/goals.js'
import { VoxelWorld, STONE, LAVA } from './helpers/voxelWorld.js'
import { flush, keepSharedWarn, makeRouteBot } from './helpers/routeBot.js'
import type { RouteBot } from './helpers/routeBot.js'

function flat (): VoxelWorld {
  const world = new VoxelWorld({ x0: -8, y0: -12, z0: -8, x1: 24, y1: 30, z1: 24 })
  world.fill(-8, -1, -8, 24, -1, 24, STONE)
  return world
}

const queued = (rb: RouteBot): boolean => (rb.bot as unknown as { jumpQueued?: boolean }).jumpQueued === true

/** A route asked for now: its refusal code, or 'admitted' with the keys run saw and the first route tick's vy. */
async function routeNow (rb: RouteBot): Promise<{ code: string, atRun?: { jump: boolean, queued: boolean }, vy?: number }> {
  let atRun: { jump: boolean, queued: boolean } | undefined
  let finish = (): void => {}
  const going = rb.pf.followRoute({
    run: async () => {
      atRun = { jump: rb.bot.controlState.jump, queued: queued(rb) }
      await new Promise<void>(resolve => { finish = resolve })
      return { ok: true }
    },
    step: () => null
  }).then(() => 'admitted', (err: { code?: string }) => err.code ?? String(err))
  await flush()
  if (atRun === undefined) return { code: await going }
  rb.tick()
  const vy = rb.bot.entity.velocity.y
  finish()
  return { code: await going, atRun, vy }
}

describe('route hosting: merge review round 4', function () {
  this.timeout(60000)
  keepSharedWarn()

  describe('F1: a jump pf queued and let go of keeps a route waiting until the next tick', () => {
    it('a walk climbing a step, its goal cleared on the tick pf pressed jump', async () => {
      const world = flat()
      world.fill(3, 0, -8, 24, 0, 24, STONE)
      const rb = makeRouteBot(world, new Vec3(0.5, 0, 0.5))
      rb.tick(5)
      await flush()
      rb.pf.setGoal(new GoalBlock(6, 1, 0))
      let found = -1
      for (let i = 0; i < 200; i++) {
        rb.tick()
        await flush()
        if (queued(rb) && rb.bot.controlState.jump && rb.bot.entity.onGround) { found = i; break }
      }
      expect(found, 'pf pressed jump on the ground').to.be.greaterThan(-1)
      rb.pf.setGoal(null)
      const sameTick = await routeNow(rb)
      // The next tick takes pf's queued jump, outside any route.
      rb.tick()
      await flush()
      const next = await routeNow(rb)
      expect({ sameTick, next: { code: next.code, atRun: next.atRun } }).to.deep.equal({
        sameTick: { code: 'pf_leftover' },
        next: { code: 'admitted', atRun: { jump: false, queued: false } }
      })
    })

    it('a hazard escape in lava, recovery off, its goal cleared before the next tick', async () => {
      const world = flat()
      world.fill(-8, 0, -8, 24, 1, 24, LAVA)
      const rb = makeRouteBot(world, new Vec3(0.5, 0, 0.5))
      rb.pf.fallRecovery.mode = 'off'
      rb.tick(5)
      await flush()
      rb.pf.setGoal(new GoalBlock(0, 0, 0))
      let found = -1
      for (let i = 0; i < 20; i++) {
        rb.tick()
        await flush()
        if (queued(rb) && rb.bot.controlState.jump) { found = i; break }
      }
      expect(found, 'pf pressed jump in lava').to.be.greaterThan(-1)
      rb.pf.setGoal(null)
      expect(rb.bot.controlState.jump, 'resetPath let go of jump').to.equal(false)
      const sameTick = await routeNow(rb)
      rb.tick()
      await flush()
      const next = await routeNow(rb)
      expect({ sameTick, next: { code: next.code, atRun: next.atRun } }).to.deep.equal({
        sameTick: { code: 'pf_leftover' },
        next: { code: 'admitted', atRun: { jump: false, queued: false } }
      })
    })
  })
})
