// Route hosting edge cases found in the merge review: each `it` names its finding (M1 to M21) and asserts what the
// route contract promises. pf writes nothing in a route, refuses one it cannot stand aside for, and tells every end.
import { EventEmitter } from 'node:events'
import { expect } from 'chai'
import { Vec3 } from 'vec3'
import prismarineItem from 'prismarine-item'
import { createPathfinder } from '../src/plugin.js'
import { Movements } from '../src/movements.js'
import { GoalBlock } from '../src/goals.js'
import { autoEatIntegration } from '../src/integrations/autoEat.js'
import { VoxelWorld, STONE, WATER, LADDER_DRY, applyProfile, mcData } from './helpers/voxelWorld.js'
import { makeDriveableBot, makeFakePhysics } from './helpers/fakeBot.js'
import type { DriveableBot } from './helpers/fakeBot.js'
import { flush, makeRouteBot, scriptHost, times, ROUTE_OPTIONS } from './helpers/routeBot.js'
import type { Pathfinder, RouteHost, RouteRefusedError, RouteStepInfo } from '../src/api.js'
import type { PathfinderOptions } from '../src/types.js'

function flat (): VoxelWorld {
  const world = new VoxelWorld({ x0: -8, y0: -12, z0: -8, x1: 24, y1: 30, z1: 24 })
  world.fill(-8, -1, -8, 24, -1, 24, STONE)
  return world
}

function setup (world: VoxelWorld, options: PathfinderOptions = ROUTE_OPTIONS, start = new Vec3(0.5, 0, 0.5)): { bot: DriveableBot, pf: Pathfinder } {
  const bot = makeDriveableBot(world, start)
  Object.assign(bot.physics, { playerHalfWidth: 0.3, playerHeight: 1.8 })
  bot.loadPlugin(createPathfinder({ physicsFactory: () => makeFakePhysics(world, bot), ...options }) as unknown as (b: unknown) => void)
  const pf = (bot as unknown as { pathfinder: Pathfinder }).pathfinder
  pf.setMovements(applyProfile(new Movements(bot as never) as never) as unknown as Movements)
  return { bot, pf }
}

interface End { ok: boolean }
/** A host whose run waits for finish(); `during` runs inside run, before the wait. */
function host (during: () => void = () => {}): RouteHost<End> & { runs: number, finish: () => void } {
  let resolve: (e: End) => void = () => {}
  const h = {
    runs: 0,
    run: async (): Promise<End> => {
      h.runs++
      during()
      return await new Promise<End>((res) => { resolve = res })
    },
    step: (): RouteStepInfo | null => null,
    finish: () => { resolve({ ok: true }) }
  }
  return h
}

/** The refusal code of a route asked for now, or 'admitted' (that route is then ended at once). */
async function ask (pf: Pathfinder): Promise<string> {
  const h = host()
  try {
    const going = pf.followRoute(h)
    h.finish()
    await going
    return 'admitted'
  } catch (e) { return (e as RouteRefusedError).code }
}

/** Counts key writes and body changes from here on. */
function spyWrites (bot: DriveableBot): { count: () => number, restore: () => void } {
  let n = 0
  const set = bot.setControlState
  const clear = bot.clearControlStates
  const pos = bot.entity.position.clone()
  const vel = bot.entity.velocity.clone()
  bot.setControlState = (k, v) => { n++; set(k, v) }
  bot.clearControlStates = () => { n++; clear() }
  return {
    count: () => n + (bot.entity.position.equals(pos) ? 0 : 1) + (bot.entity.velocity.equals(vel) ? 0 : 1),
    restore: () => { bot.setControlState = set; bot.clearControlStates = clear }
  }
}

const Item = (prismarineItem as unknown as (v: string) => new (type: number, count: number) => { slot: number, name: string })(mcData.version.minecraftVersion as string)
const bucketAt = (slot: number): { slot: number, name: string } => {
  const b = new Item((mcData.itemsByName as Record<string, { id: number }>).water_bucket.id, 1)
  b.slot = slot
  return b
}

describe('route hosting: merge review cases', function () {
  this.timeout(30000)

  describe('M15: a jumpOnce that failed', () => {
    it('leaves no jump key of pf\'s down when the next route starts', async () => {
      const rb = makeRouteBot(flat(), new Vec3(0.5, 0, 0.5))
      ;(rb.bot as unknown as { waitForTicks: () => Promise<void> }).waitForTicks = async () => { throw new Error('the bot went away') }
      await rb.pf.jumpOnce().catch(() => {})
      let jumpAtStart: boolean | null = null
      const code = await rb.pf.followRoute({ run: async () => { jumpAtStart = rb.bot.controlState.jump; return { ok: true } }, step: () => null })
        .then(() => 'admitted', (e: { code?: string }) => e.code)
      expect({ code, jumpAtStart }).to.deep.equal({ code: 'admitted', jumpAtStart: false })
    })
  })
})
