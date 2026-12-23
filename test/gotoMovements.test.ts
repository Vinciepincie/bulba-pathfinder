// A movement profile per goal: goto(goal, { movements }) plans and walks with it and leaves the installed profile
// alone; pf.activeMovements is the one in effect. Released only where the goal really ends.
import { expect } from 'chai'
import { Vec3 } from 'vec3'
import { createPathfinder } from '../src/plugin.js'
import type { ComputedPathResult } from '../src/plugin.js'
import { Movements } from '../src/movements.js'
import { GoalBlock } from '../src/goals.js'
import { getLut } from '../src/lut.js'
import { Block, VoxelWorld, STONE, STONE_SLAB_BOTTOM, applyProfile, mcData } from './helpers/voxelWorld.js'
import { makeDriveableBot, makeFakePhysics } from './helpers/fakeBot.js'
import type { DriveableBot } from './helpers/fakeBot.js'
import { flush, makeRouteBot } from './helpers/routeBot.js'
import type { InvalidMovementsError, NoPathError, PathStoppedError, Pathfinder } from '../src/api.js'
import type { PathfinderOptions } from '../src/types.js'

function flat (): VoxelWorld {
  const world = new VoxelWorld({ x0: -8, y0: -12, z0: -8, x1: 24, y1: 8, z1: 24 })
  world.fill(-8, -1, -8, 24, -1, 24, STONE)
  return world
}

function setup (world: VoxelWorld, options: PathfinderOptions = {}): { bot: DriveableBot, pf: Pathfinder, base: Movements } {
  const bot = makeDriveableBot(world, new Vec3(0.5, 0, 0.5))
  bot.loadPlugin(createPathfinder({ useWorkerThreads: false, physicsFactory: () => makeFakePhysics(world, bot), ...options }) as unknown as (b: unknown) => void)
  const pf = (bot as unknown as { pathfinder: Pathfinder }).pathfinder
  const base = profile(bot)
  pf.setMovements(base)
  return { bot, pf, base }
}

function profile (bot: unknown, overrides: Record<string, unknown> = {}): Movements {
  return applyProfile(new Movements(bot as never) as never, overrides as never) as unknown as Movements
}

async function settle<T> (bot: DriveableBot, promise: Promise<T>, maxTicks = 1500, onTick?: () => void): Promise<{ resolved: boolean, error?: Error }> {
  let out: { resolved: boolean, error?: Error } | null = null
  promise.then(() => { out = { resolved: true } }, (error: Error) => { out = { resolved: false, error } })
  for (let i = 0; i < maxTicks && out === null; i++) {
    bot.tick()
    onTick?.()
    await new Promise(resolve => setTimeout(resolve, 1))
  }
  if (out === null) throw new Error('did not settle')
  return out
}

function ticks (bot: DriveableBot, n: number): void {
  for (let i = 0; i < n; i++) bot.tick()
}

/** A closed oak door (west-facing, left hinge) as its two halves. */
function closedDoor (): { lower: number, upper: number } {
  const door = mcData.blocksByName.oak_door
  let lower = -1
  let upper = -1
  for (let s = door.minStateId as number; s <= (door.maxStateId as number); s++) {
    const p = Block.fromStateId(s, 0).getProperties() as Record<string, unknown>
    if (String(p.open) !== 'false' || String(p.facing) !== 'west' || String(p.hinge) !== 'left' || String(p.powered) !== 'false') continue
    if (String(p.half) === 'lower' && lower < 0) lower = s
    if (String(p.half) === 'upper' && upper < 0) upper = s
  }
  return { lower, upper }
}

/** A wall across the world at x = 4, its only way through a closed door at (4, 0, 0). */
function doorWorld (): VoxelWorld {
  const world = flat()
  world.fill(4, 0, -8, 4, 8, 24, STONE)
  const door = closedDoor()
  world.set(4, 0, 0, door.lower)
  world.set(4, 1, 0, door.upper)
  return world
}

const BEHIND_DOOR = new GoalBlock(7, 0, 0)
const doorsOn = { canOpenDoors: true, canOpenRealDoors: true }
const doorsOff = { canOpenDoors: false, canOpenRealDoors: false }

describe('goto with its own movements', function () {
  this.timeout(60000)

  it('leaves pf.movements alone before, during and after; activeMovements is the goal\'s while it runs', async () => {
    const { bot, pf, base } = setup(flat())
    const own = profile(bot)
    expect(pf.activeMovements).to.equal(base)
    const going = pf.goto(new GoalBlock(6, 0, 0), { movements: own })
    expect(pf.movements).to.equal(base)
    expect(pf.activeMovements).to.equal(own)
    let during = 0
    const outcome = await settle(bot, going, 1500, () => {
      if (pf.goal !== null) {
        expect(pf.movements).to.equal(base)
        expect(pf.activeMovements).to.equal(own)
        during++
      }
    })
    expect(outcome.resolved).to.equal(true)
    expect(during).to.be.greaterThan(3)
    expect(pf.movements).to.equal(base)
    expect(pf.activeMovements).to.equal(base)
  })

  it('a plain goto and setGoal drive with the default, as before', async () => {
    const { bot, pf, base } = setup(flat())
    const going = pf.goto(new GoalBlock(3, 0, 0))
    expect(pf.activeMovements).to.equal(base)
    expect((await settle(bot, going)).resolved).to.equal(true)
    pf.setGoal(new GoalBlock(5, 0, 0))
    expect(pf.activeMovements).to.equal(base)
  })

  it('walks with the goal\'s profile: no sprint, where the default sprints', async () => {
    const sprinted = async (own: boolean): Promise<boolean> => {
      const { bot, pf } = setup(flat())
      let seen = false
      const going = pf.goto(new GoalBlock(14, 0, 0), own ? { movements: profile(bot, { allowSprinting: false }) } : {})
      expect((await settle(bot, going, 1500, () => { seen ||= bot.controlState.sprint })).resolved).to.equal(true)
      return seen
    }
    expect(await sprinted(false), 'the default sprints').to.equal(true)
    expect(await sprinted(true), 'the goal\'s profile does not').to.equal(false)
  })

  it('plans with the goal\'s profile and its own block table: through a door the default cannot open', async () => {
    const { bot, pf, base } = setup(doorWorld())
    pf.setMovements(profile(bot, doorsOff))
    const own = profile(bot, doorsOn)
    expect(getLut(bot as never, own)).to.not.equal(getLut(bot as never, pf.movements))
    expect((await pf.computePath(BEHIND_DOOR)).status, 'the default has no way through').to.equal('noPath')
    void base
    const updates: ComputedPathResult[] = []
    bot.on('path_update', (r: ComputedPathResult) => updates.push(r))
    const going = pf.goto(BEHIND_DOOR, { movements: own })
    going.catch(() => {})
    for (let i = 0; i < 40 && !updates.some(u => u.status === 'success'); i++) {
      bot.tick()
      await flush()
    }
    const first = updates.find(u => u.status === 'success')
    expect(first, 'a path through the door').to.not.equal(undefined)
    expect(first!.path.some(n => Math.floor(n.x) === 4 && Math.floor(n.z) === 0)).to.equal(true)
    // A query during the goal plans with the default, never with the goal's profile.
    expect((await pf.computePath(BEHIND_DOOR)).status).to.equal('noPath')
    expect((await pf.computePath(BEHIND_DOOR, { movements: own })).status).to.equal('success')
    pf.stop()
    await settle(bot, going)
  })

  describe('the default comes back where the goal ends', () => {
    it('on arrival, before goal_reached is told', async () => {
      const { bot, pf, base } = setup(flat())
      let atReached: Movements | null = null
      bot.on('goal_reached', () => { atReached = pf.activeMovements })
      expect((await settle(bot, pf.goto(new GoalBlock(3, 0, 0), { movements: profile(bot) }))).resolved).to.equal(true)
      expect(atReached).to.equal(base)
    })

    it('on GoalChanged: a plain setGoal drives with the default, another goto with its own', async () => {
      const { bot, pf, base } = setup(flat())
      const first = pf.goto(new GoalBlock(20, 0, 0), { movements: profile(bot) })
      ticks(bot, 5)
      pf.setGoal(new GoalBlock(10, 0, 0))
      expect(pf.activeMovements).to.equal(base)
      expect((await settle(bot, first)).error?.name).to.equal('GoalChanged')
      const other = profile(bot)
      const second = pf.goto(new GoalBlock(3, 0, 0), { movements: other })
      expect(pf.activeMovements).to.equal(other)
      expect((await settle(bot, second)).resolved).to.equal(true)
      expect(pf.activeMovements).to.equal(base)
    })

    it('on stop(), before path_stop is told', async () => {
      const { bot, pf, base } = setup(flat())
      let atStop: Movements | null = null
      bot.on('path_stop', () => { atStop = pf.activeMovements })
      const going = pf.goto(new GoalBlock(20, 0, 0), { movements: profile(bot) })
      ticks(bot, 5)
      pf.stop()
      expect((await settle(bot, going)).error?.name).to.equal('PathStopped')
      expect(atStop).to.equal(base)
      expect(pf.activeMovements).to.equal(base)
    })

    it('on NoPath only once the pending stop runs, after the landing', async () => {
      const world = flat()
      world.fill(5, 0, -8, 5, 8, 24, STONE)
      const { bot, pf, base } = setup(world)
      const own = profile(bot)
      let atNoPath: Movements | null = null
      const stops: unknown[] = []
      const going = pf.goto(new GoalBlock(9, 0, 0), { movements: own })
      bot.on('path_update', (r: ComputedPathResult) => { if (r.status === 'noPath' && atNoPath === null) atNoPath = pf.activeMovements })
      bot.on('path_stop', (reason: unknown) => { stops.push([reason, pf.activeMovements === base]) })
      expect((await settle(bot, going)).error?.name).to.equal('NoPath')
      expect(atNoPath).to.equal(own)
      bot.tick()
      expect(stops).to.deep.equal([['no_path', true]])
      expect(pf.activeMovements).to.equal(base)
    })

    it('on death, and not with stopOnDeath off', async () => {
      const { bot, pf, base } = setup(flat())
      const going = pf.goto(new GoalBlock(20, 0, 0), { movements: profile(bot) })
      ticks(bot, 3)
      bot.emit('death')
      expect(((await settle(bot, going)).error as PathStoppedError).reason).to.equal('death')
      expect(pf.activeMovements).to.equal(base)

      pf.stopOnDeath = false
      const own = profile(bot)
      const kept = pf.goto(new GoalBlock(20, 0, 0), { movements: own })
      kept.catch(() => {})
      ticks(bot, 3)
      bot.emit('death')
      expect(pf.activeMovements).to.equal(own)
      pf.stop()
      await settle(bot, kept)
      expect(pf.activeMovements).to.equal(base)
    })

    it('on an abort', async () => {
      const { bot, pf, base } = setup(flat())
      const controller = new AbortController()
      const going = pf.goto(new GoalBlock(20, 0, 0), { movements: profile(bot), signal: controller.signal })
      ticks(bot, 3)
      controller.abort()
      expect((await settle(bot, going)).error?.name).to.equal('AbortError')
      expect(pf.activeMovements).to.equal(base)
    })

    it('on a disconnect and on dispose', async () => {
      for (const end of ['end', 'dispose']) {
        const { bot, pf, base } = setup(flat())
        const going = pf.goto(new GoalBlock(20, 0, 0), { movements: profile(bot) })
        going.catch(() => {})
        ticks(bot, 3)
        if (end === 'end') bot.emit('end', 'socketClosed')
        else pf.dispose()
        expect(pf.activeMovements, end).to.equal(base)
        expect(pf.movements, end).to.equal(base)
      }
    })

    it('not on a replan', async () => {
      const world = flat()
      const { bot, pf } = setup(world)
      const own = profile(bot)
      const resets: unknown[] = []
      bot.on('path_reset', (r: unknown) => resets.push(r))
      const going = pf.goto(new GoalBlock(14, 0, 0), { movements: own })
      ticks(bot, 5)
      // Near the path, not on it.
      const at = new Vec3(13, 1, 1)
      const before = bot.blockAt(at)
      world.set(13, 1, 1, STONE)
      bot.emit('blockUpdate', before as never, bot.blockAt(at) as never)
      ticks(bot, 2)
      expect(resets).to.include('block_updated')
      expect(pf.activeMovements).to.equal(own)
      expect((await settle(bot, going)).resolved).to.equal(true)
    })
  })

  it('setMovements during the goal changes only the default: no path_reset, and it drives after', async () => {
    const { bot, pf, base } = setup(flat())
    const own = profile(bot)
    const later = profile(bot)
    const resets: unknown[] = []
    bot.on('path_reset', (r: unknown) => resets.push(r))
    const going = pf.goto(new GoalBlock(14, 0, 0), { movements: own })
    ticks(bot, 6)
    expect(pf.isMoving()).to.equal(true)
    pf.setMovements(later)
    expect(resets).to.deep.equal([])
    expect(pf.movements).to.equal(later)
    expect(pf.activeMovements).to.equal(own)
    expect(pf.isMoving()).to.equal(true)
    expect((await settle(bot, going)).resolved).to.equal(true)
    expect(pf.activeMovements).to.equal(later)
    void base
  })

  it('setMovements during a plain goto still resets the path, as before', async () => {
    const { bot, pf } = setup(flat())
    const later = profile(bot)
    const resets: unknown[] = []
    bot.on('path_reset', (r: unknown) => resets.push(r))
    const going = pf.goto(new GoalBlock(14, 0, 0))
    ticks(bot, 6)
    pf.setMovements(later)
    expect(resets).to.deep.equal(['movements_updated'])
    expect(pf.activeMovements).to.equal(later)
    expect((await settle(bot, going)).resolved).to.equal(true)
  })

  it('the same goal object in two gotos, the first with a profile: it is replaced, and its abort leaves the second alone', async () => {
    const { bot, pf, base } = setup(flat())
    const goal = new GoalBlock(10, 0, 0)
    const controller = new AbortController()
    const first = pf.goto(goal, { movements: profile(bot), signal: controller.signal })
    const firstOut = first.then(() => null, (e: Error) => e)
    ticks(bot, 3)
    const second = pf.goto(goal)
    expect(pf.activeMovements).to.equal(base)
    controller.abort()
    expect((await firstOut)?.name).to.equal('GoalChanged')
    expect(pf.goal).to.equal(goal)
    expect((await settle(bot, second)).resolved).to.equal(true)
    expect(pf.activeMovements).to.equal(base)
  })

  it('refuses a profile of another bot with InvalidMovements, before touching the goal', async () => {
    const { bot, pf, base } = setup(flat())
    const running = new GoalBlock(20, 0, 0)
    pf.setGoal(running)
    const other = makeDriveableBot(flat(), new Vec3(0.5, 0, 0.5))
    for (const bad of [profile(other), {} as Movements]) {
      const err = await pf.goto(new GoalBlock(3, 0, 0), { movements: bad }).then(() => null, (e: InvalidMovementsError) => e)
      expect(err?.name).to.equal('InvalidMovements')
      expect(err?.code).to.equal('invalid_movements')
      expect(err).to.be.instanceOf(TypeError)
      expect(pf.goal).to.equal(running)
      expect(pf.activeMovements).to.equal(base)
    }
    void bot
  })

  it('a route host opens its route on the default after a goal with its own profile', async () => {
    const rb = makeRouteBot(flat(), new Vec3(0.5, 0, 0.5))
    rb.pf.setMovements(profile(rb.bot))
    const base = rb.pf.movements
    const going = rb.pf.goto(new GoalBlock(3, 0, 0), { movements: profile(rb.bot) })
    let out: string | null = null
    going.then(() => { out = 'resolved' }, (e: Error) => { out = e.name })
    for (let i = 0; i < 400 && out === null; i++) {
      rb.tick()
      await flush()
    }
    expect(out).to.equal('resolved')
    rb.tick(20)
    let inRoute: Movements | null = null
    const route = rb.pf.followRoute({
      run: async () => { inRoute = rb.pf.activeMovements; return { ok: true } },
      step: () => null
    })
    expect(await route).to.deep.equal({ ok: true })
    expect(inRoute).to.equal(base)
  })

  describe('ownership and lifetime edges', () => {
    /** A scoped goto that fails while the body is in the air. */
    function failInTheAir (): { bot: DriveableBot, pf: Pathfinder, base: Movements, own: Movements, going: Promise<void>, stops: unknown[] } {
      const { bot, pf, base } = setup(flat())
      const own = profile(bot)
      const going = pf.goto(new GoalBlock(20, 0, 0), { movements: own })
      going.catch(() => {})
      ticks(bot, 10)
      const stops: unknown[] = []
      bot.on('path_stop', (r: unknown) => stops.push([r, pf.activeMovements === base]))
      bot.frozen = true
      bot.entity.onGround = false
      bot.emit('path_update', { status: 'noPath', path: [] })
      return { bot, pf, base, own, going, stops }
    }

    it('a goto that fails in the air keeps its profile after the rejection, until it lands', async () => {
      const { bot, pf, base, own, going, stops } = failInTheAir()
      expect((await going.then(() => null, (e: Error) => e))?.name).to.equal('NoPath')
      for (let i = 0; i < 5; i++) {
        bot.tick()
        await flush()
      }
      expect(stops).to.deep.equal([])
      expect(pf.activeMovements).to.equal(own)
      bot.entity.onGround = true
      bot.tick()
      expect(stops).to.deep.equal([['no_path', true]])
      expect(pf.activeMovements).to.equal(base)
      expect(pf.goal).to.equal(null)
    })

    it('death with stopOnDeath off keeps a failed goto\'s pending stop: it ends at the landing after the respawn', async () => {
      const { bot, pf, base, going, stops } = failInTheAir()
      pf.stopOnDeath = false
      expect((await going.then(() => null, (e: Error) => e))?.name).to.equal('NoPath')
      bot.emit('death')
      bot.emit('respawn')
      bot.entity.onGround = true
      ticks(bot, 3)
      expect(stops).to.deep.equal([['no_path', true]])
      expect(pf.goal).to.equal(null)
      expect(pf.activeMovements).to.equal(base)
    })

    it('err.result.path is the search\'s path, not the queue the executor keeps walking', async () => {
      const world = flat()
      world.fill(5, 0, -8, 5, 8, 24, STONE)
      const { bot, pf } = setup(world)
      const adopted: ComputedPathResult[] = []
      bot.on('path_update', (r: ComputedPathResult) => {
        if (r.status !== 'noPath') return
        adopted.push(r)
        // In the air: the pending stop waits, so the executor walks on.
        bot.frozen = true
        bot.entity.onGround = false
      })
      const err = (await settle(bot, pf.goto(new GoalBlock(9, 0, 0), { movements: profile(bot) }))).error as NoPathError
      expect(err.name).to.equal('NoPath')
      const before = err.result.path.map(n => [n.x, n.y, n.z])
      expect(before.length).to.be.greaterThan(1)
      // Step the body onto each node in turn, still airborne: the executor retires them.
      for (const n of adopted[0].path.slice()) {
        bot.entity.position.set(n.x, n.y, n.z)
        bot.tick()
      }
      expect(err.result.path.map(n => [n.x, n.y, n.z])).to.deep.equal(before)
    })

    it('err.result.path holds its own moves: the executor consuming a node\'s actions leaves them', async () => {
      const world = flat()
      world.fill(5, 0, -8, 5, 8, 24, STONE)
      const { bot, pf } = setup(world)
      const adopted: ComputedPathResult[] = []
      bot.on('path_update', (r: ComputedPathResult) => {
        if (r.status !== 'noPath') return
        adopted.push(r)
        r.path[0].toPlace.push({ x: 1, y: 0, z: 0, dx: 0, dy: -1, dz: 0, useOne: true } as never)
        r.path[0].toBreak.push(new Vec3(1, 1, 0) as never)
        bot.frozen = true
        bot.entity.onGround = false
      })
      const err = (await settle(bot, pf.goto(new GoalBlock(9, 0, 0), { movements: profile(bot) }))).error as NoPathError
      expect(err.name).to.equal('NoPath')
      const walked = adopted[0].path[0]
      // What the executor does with a node it walks: it takes the actions off.
      walked.toPlace.length = 0
      walked.toBreak.length = 0
      expect(err.result.path[0]).to.not.equal(walked)
      expect(err.result.path[0].toPlace.length).to.equal(1)
      expect(err.result.path[0].toBreak.length).to.equal(1)
    })

    it('a goto started from the onNoPath hook is not failed by the old search\'s result', async () => {
      const world = flat()
      world.fill(-2, 0, -2, 2, 1, 2, STONE)
      world.fill(-1, 0, -1, 1, 1, 1, 0)
      let pf!: Pathfinder
      let second: Promise<void> | null = null
      const { bot, pf: made } = setup(world, {
        onNoPath: () => { if (second === null) second = pf.goto(new GoalBlock(-1, 0, 0), { movements: profile(bot) }) }
      })
      pf = made
      const first = pf.goto(new GoalBlock(9, 0, 0), { movements: profile(bot) })
      first.catch(() => {})
      for (let i = 0; i < 200 && second === null; i++) {
        bot.tick()
        await flush()
      }
      expect(second).to.not.equal(null)
      expect((await settle(bot, second!)).error?.name).to.equal(undefined)
    })

    it('a scoped goto that starts on its goal atop a slab ends its goal and its profile', async () => {
      const world = flat()
      world.set(0, 0, 0, STONE_SLAB_BOTTOM)
      const { bot, pf, base } = setup(world)
      bot.entity.position.set(0.5, 0.5, 0.5)
      bot.entity.onGround = true
      const own = profile(bot)
      expect((await settle(bot, pf.goto(new GoalBlock(0, 1, 0), { movements: own }))).resolved).to.equal(true)
      ticks(bot, 5)
      expect(pf.goal).to.equal(null)
      expect(pf.activeMovements).to.equal(base)
    })

    it('one goal object in two gotos with different profiles: the first rejects GoalChanged, not with the second\'s result', async () => {
      const { bot, pf } = setup(doorWorld())
      const goal = new GoalBlock(7, 0, 0)
      const first = pf.goto(goal, { movements: profile(bot, doorsOn) })
      const firstOut = first.then(() => null, (e: Error) => e)
      const second = pf.goto(goal, { movements: profile(bot, doorsOff) })
      expect((await settle(bot, second)).error?.name).to.equal('NoPath')
      expect((await firstOut)?.name).to.equal('GoalChanged')
    })

    it('two plain gotos of one goal object share it as before: the first one\'s abort stops it', async () => {
      const { bot, pf } = setup(flat())
      const goal = new GoalBlock(10, 0, 0)
      const controller = new AbortController()
      const first = pf.goto(goal, { signal: controller.signal })
      const firstOut = first.then(() => null, (e: Error) => e)
      ticks(bot, 3)
      const second = pf.goto(goal)
      controller.abort()
      expect((await firstOut)?.name).to.equal('AbortError')
      expect((await settle(bot, second)).error?.name).to.equal('PathStopped')
      expect(pf.goal).to.equal(null)
    })

    it('a profile whose callback throws during the install rejects and leaves no goal, profile or listener behind', async () => {
      const { bot, pf, base } = setup(flat())
      const own = profile(bot)
      own.exclusionAreasStep.push(() => { throw new Error('region data unavailable') })
      const before = bot.listenerCount('path_update')
      const err = await pf.goto(new GoalBlock(6, 0, 0), { movements: own }).then(() => null, (e: Error) => e)
      expect(err?.message).to.equal('region data unavailable')
      expect(pf.goal).to.equal(null)
      expect(pf.activeMovements).to.equal(base)
      expect(bot.listenerCount('path_update')).to.equal(before)
      expect(() => ticks(bot, 5)).to.not.throw()
    })
  })
})
