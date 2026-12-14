// Merge review round 3: each `it` names its item (number in the round-3 list) and what the route contract, or the
// default path, promises.
import { expect } from 'chai'
import { Vec3 } from 'vec3'
import prismarineItem from 'prismarine-item'
import { createPathfinder } from '../src/plugin.js'
import { Movements } from '../src/movements.js'
import { VoxelWorld, STONE, applyProfile, mcData } from './helpers/voxelWorld.js'
import { makeDriveableBot, makeFakePhysics } from './helpers/fakeBot.js'
import type { DriveableBot } from './helpers/fakeBot.js'
import { flush, keepSharedWarn, ROUTE_OPTIONS } from './helpers/routeBot.js'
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

type Slot = { slot: number, name: string, count: number } | null
const Item = (prismarineItem as unknown as (v: string) => new (type: number, count: number) => NonNullable<Slot>)(mcData.version.minecraftVersion as string)
const item = (name: string, slot: number, count = 1): NonNullable<Slot> => {
  const b = new Item((mcData.itemsByName as Record<string, { id: number }>)[name].id, count)
  b.slot = slot
  return b
}

describe('route hosting: merge review round 3', function () {
  this.timeout(60000)
  keepSharedWarn()

  describe('1 (R11): a rejected put-back is judged by what the slot holds when the server says no', () => {
    /** An unplanned recovery in the air with a bucket in main slot 14; each click waits for `settle`. */
    function airborne (hotbar: Slot): { bot: DriveableBot, pf: Pathfinder, slots: Slot[], warnings: string[], clicks: Array<{ slot: number, settle: (ok: boolean) => void }> } {
      const warnings: string[] = []
      const { bot, pf } = setup(flat(), { ...ROUTE_OPTIONS, logger: { warn: (s: string) => { warnings.push(s) } } }, new Vec3(0.5, 20, 0.5))
      const slots: Slot[] = new Array(46).fill(null)
      slots[14] = item('water_bucket', 14)
      slots[36] = hotbar
      const clicks: Array<{ slot: number, settle: (ok: boolean) => void }> = []
      Object.assign(bot, {
        quickBarSlot: 0,
        currentWindow: null,
        inventory: { slots, items: () => slots.filter(Boolean) },
        clickWindow: async (slot: number, hb: number) => {
          await new Promise<void>((resolve, reject) => {
            clicks.push({
              slot,
              settle: (ok) => {
                if (!ok) { reject(new Error('server refused')); return }
                const a = slots[slot]
                const b = slots[36 + hb]
                slots[slot] = b; slots[36 + hb] = a
                if (a !== null) a.slot = 36 + hb
                if (b !== null) b.slot = slot
                resolve()
              }
            })
          })
        },
        activateItem: () => {},
        setQuickBarSlot: () => {}
      })
      pf.fallRecovery.mode = 'recover'
      bot.entity.onGround = false
      return { bot, pf, slots, warnings, clicks }
    }

    it('staging still pending when recovery is switched off: confirmed, then the put-back is refused, routes wait', async () => {
      const { bot, pf, clicks } = airborne(null)
      for (let i = 0; i < 200 && clicks.length < 1; i++) bot.tick()
      expect(clicks.length, 'staged').to.equal(1)
      pf.fallRecovery.mode = 'off'
      bot.tick()
      expect(clicks.length, 'put-back sent').to.equal(2)
      clicks[0].settle(true)
      clicks[1].settle(false)
      await flush()
      bot.entity.onGround = true
      bot.tick()
      bot.tick()
      expect(await ask(pf)).to.equal('fall_staged')
    })

    it('the same item name on both sides (a stack of empty buckets held, the water poured): routes wait', async () => {
      const { bot, pf, slots, clicks } = airborne(item('bucket', 36, 16))
      for (let i = 0; i < 200 && clicks.length < 1; i++) bot.tick()
      expect(clicks.length, 'staged').to.equal(1)
      clicks[0].settle(true)
      await flush()
      slots[36] = item('bucket', 36)
      pf.fallRecovery.mode = 'off'
      bot.tick()
      expect(clicks.length, 'put-back sent').to.equal(2)
      clicks[1].settle(false)
      await flush()
      bot.entity.onGround = true
      bot.tick()
      expect(await ask(pf)).to.equal('fall_staged')
      slots[36] = item('bucket', 36, 17)
      bot.tick()
      expect(await ask(pf)).to.equal('admitted')
    })
  })
})
