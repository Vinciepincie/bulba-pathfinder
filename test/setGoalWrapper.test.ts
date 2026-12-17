// goto installs its goal through the public pf.setGoal, as before plans: a wrapper of setGoal sees (or swallows)
// every goto's goal, and a scoped goto's plan reaches only the original setGoal installing that same goal.
import { expect } from 'chai'
import { Vec3 } from 'vec3'
import { createPathfinder } from '../src/plugin.js'
import { Movements } from '../src/movements.js'
import { Goal, GoalBlock } from '../src/goals.js'
import type { Move } from '../src/move.js'
import type { PathCheckInfo, PathVerdict } from '../src/pathCheck.js'
import type { CostVolume } from '../src/volumes.js'
import { VoxelWorld, STONE, applyProfile } from './helpers/voxelWorld.js'
import { makeDriveableBot, makeFakePhysics } from './helpers/fakeBot.js'
import type { DriveableBot } from './helpers/fakeBot.js'
import type { Pathfinder } from '../src/api.js'

type SetGoal = (goal: Goal | null, dynamic?: boolean) => void

function floor (): VoxelWorld {
  const world = new VoxelWorld({ x0: -8, y0: -2, z0: -8, x1: 24, y1: 8, z1: 24 })
  world.fill(-8, -1, -8, 24, -1, 24, STONE)
  return world
}

const profile = (bot: DriveableBot, overrides: Record<string, unknown> = {}): Movements =>
  applyProfile(new Movements(bot as never) as never, overrides as never) as unknown as Movements

function setup (): { bot: DriveableBot, pf: Pathfinder, base: Movements, original: SetGoal } {
  const world = floor()
  const bot = makeDriveableBot(world, new Vec3(0.5, 0, 0.5))
  bot.loadPlugin(createPathfinder({ useWorkerThreads: false, physicsFactory: () => makeFakePhysics(world, bot) }) as unknown as (b: unknown) => void)
  const pf = (bot as unknown as { pathfinder: Pathfinder }).pathfinder
  const base = profile(bot)
  pf.setMovements(base)
  return { bot, pf, base, original: pf.setGoal.bind(pf) as SetGoal }
}

/** Replaces pf.setGoal with `wrap`, recording every goal it is called with. */
function wrapSetGoal (pf: Pathfinder, wrap: (goal: Goal | null, original: SetGoal, dynamic?: boolean) => void): Array<Goal | null> {
  const original = pf.setGoal as SetGoal
  const seen: Array<Goal | null> = []
  ;(pf as unknown as { setGoal: SetGoal }).setGoal = (goal, dynamic) => {
    seen.push(goal)
    wrap(goal, original, dynamic)
  }
  return seen
}

const cell = (x: number, y: number, z: number): { min: { x: number, y: number, z: number }, max: { x: number, y: number, z: number } } =>
  ({ min: { x, y, z }, max: { x, y: y + 1, z } })
const forbid = (x: number, y: number, z: number): CostVolume => ({ cost: 'forbidden', box: cell(x, y, z) })
const key = (n: Readonly<Move>): string => n.cell.join(',')

/** Ticks until `promise` settles; null when it resolved. */
async function drive (bot: DriveableBot, promise: Promise<unknown>, onTick: () => void = () => {}, maxTicks = 1500): Promise<Error | null> {
  let out: { error: Error | null } | null = null
  promise.then(() => { out = { error: null } }, (error: Error) => { out = { error } })
  for (let i = 0; i < maxTicks && out === null; i++) {
    onTick()
    bot.tick()
    await new Promise(resolve => setTimeout(resolve, 1))
  }
  if (out === null) throw new Error(`did not settle (bot at ${bot.entity.position.toString()})`)
  return (out as { error: Error | null }).error
}

/** Ticks `n` times and reports whether `promise` is still pending. */
async function pendingAfter (bot: DriveableBot, promise: Promise<unknown>, n: number): Promise<boolean> {
  let done = false
  promise.then(() => { done = true }, () => { done = true })
  for (let i = 0; i < n; i++) {
    bot.tick()
    await new Promise(resolve => setTimeout(resolve, 1))
  }
  return !done
}

const LISTENED = ['goal_updated', 'path_update', 'goal_reached', 'path_stop'] as const
const counts = (bot: DriveableBot): number[] => LISTENED.map(e => bot.listenerCount(e))

describe('goto through a wrapped pf.setGoal', function () {
  this.timeout(60000)

  it('a wrapper sees a plain goto\'s goal, and the goto arrives', async () => {
    const { bot, pf } = setup()
    const seen = wrapSetGoal(pf, (g, original, d) => original(g, d))
    const goal = new GoalBlock(6, 0, 0)
    expect(await drive(bot, pf.goto(goal))).to.equal(null)
    expect(seen).to.deep.equal([goal])
    expect(bot.entity.position.distanceTo(new Vec3(6.5, 0, 0.5))).to.be.lessThan(0.5)
  })

  it('a wrapper sees a goto\'s goal with its own movements, and the profile still drives it', async () => {
    const { bot, pf, base } = setup()
    const seen = wrapSetGoal(pf, (g, original, d) => original(g, d))
    const own = profile(bot, { allowSprinting: false })
    const goal = new GoalBlock(14, 0, 0)
    const going = pf.goto(goal, { movements: own })
    expect(seen).to.deep.equal([goal])
    expect(pf.activeMovements).to.equal(own)
    let sprinted = false
    expect(await drive(bot, going, () => { sprinted ||= bot.controlState.sprint })).to.equal(null)
    expect(sprinted).to.equal(false)
    expect(pf.activeMovements).to.equal(base)
  })

  it('a wrapper sees a goto\'s goal with its own costVolumes, and they still hold', async () => {
    const { bot, pf } = setup()
    const seen = wrapSetGoal(pf, (g, original, d) => original(g, d))
    const goal = new GoalBlock(6, 0, 0)
    const err = await drive(bot, pf.goto(goal, { costVolumes: [forbid(6, 0, 0)] }))
    expect(seen).to.deep.equal([goal])
    expect(err?.name).to.equal('NoPath')
  })

  it('a wrapper sees a goto\'s goal with a checkPath, and the check still decides', async () => {
    const { bot, pf } = setup()
    const seen = wrapSetGoal(pf, (g, original, d) => original(g, d))
    const goal = new GoalBlock(9, 0, 0)
    const paths: string[][] = []
    const checkPath = (path: ReadonlyArray<Readonly<Move>>, _info: PathCheckInfo): PathVerdict => {
      paths.push(path.map(key))
      return { action: 'reject', reason: 'not today' }
    }
    const start = bot.entity.position.clone()
    const err = await drive(bot, pf.goto(goal, { checkPath }))
    expect(seen).to.deep.equal([goal])
    expect(err?.name).to.equal('PathRejected')
    expect(paths.length).to.equal(1)
    expect(bot.entity.position.distanceTo(start)).to.be.lessThan(0.01)
    expect(pf.goal).to.equal(null)
  })

  it('a wrapper that installs another goal: no plan leaks onto it, and the goto rejects GoalChanged', async () => {
    const { bot, pf, base } = setup()
    const other = new GoalBlock(4, 0, 0)
    const asked = new GoalBlock(9, 0, 0)
    wrapSetGoal(pf, (g, original, d) => original(g === asked ? other : g, d))
    let checked = 0
    const own = profile(bot, { allowSprinting: false })
    const before = counts(bot)
    const going = pf.goto(asked, { movements: own, costVolumes: [forbid(4, 0, 0)], checkPath: () => { checked++; return { action: 'reject', reason: 'no' } } })
    expect((await drive(bot, going))?.name).to.equal('GoalChanged')
    expect(pf.goal).to.equal(other)
    expect(pf.activeMovements).to.equal(base)
    expect(counts(bot)).to.deep.equal(before)
    // The other goal walks with the default, its forbidden cell (the goto's) and its check (the goto's) not applied.
    for (let i = 0; i < 400 && pf.goal !== null; i++) {
      bot.tick()
      await new Promise(resolve => setTimeout(resolve, 1))
    }
    expect(pf.goal).to.equal(null)
    expect(checked).to.equal(0)
    expect(bot.entity.position.distanceTo(new Vec3(4.5, 0, 0.5))).to.be.lessThan(0.5)
  })

  it('a wrapper that swallows a plain goto: the goal is never installed and the goto waits, as on main', async () => {
    const { bot, pf, base, original } = setup()
    const seen = wrapSetGoal(pf, () => {})
    const goal = new GoalBlock(6, 0, 0)
    const updates: unknown[] = []
    bot.on('path_update' as never, ((r: unknown) => updates.push(r)) as never)
    const going = pf.goto(goal)
    expect(seen).to.deep.equal([goal])
    expect(await pendingAfter(bot, going, 30)).to.equal(true)
    expect(pf.goal).to.equal(null)
    expect(pf.activeMovements).to.equal(base)
    expect(updates).to.deep.equal([])
    expect(bot.entity.position.distanceTo(new Vec3(0.5, 0, 0.5))).to.be.lessThan(0.01)
    // Another goal ends it, as any goal change does.
    original(new GoalBlock(2, 0, 0))
    expect((await drive(bot, going))?.name).to.equal('GoalChanged')
  })

  it('a wrapper that swallows a scoped goto leaves no plan active; a later plain setGoal of that goal ends it', async () => {
    const { bot, pf, base, original } = setup()
    wrapSetGoal(pf, () => {})
    const own = profile(bot, { allowSprinting: false })
    const goal = new GoalBlock(9, 0, 0)
    let checked = 0
    const before = counts(bot)
    const going = pf.goto(goal, { movements: own, costVolumes: [forbid(5, 0, 0)], checkPath: () => { checked++; return { action: 'accept' } } })
    expect(await pendingAfter(bot, going, 30)).to.equal(true)
    expect(pf.goal).to.equal(null)
    expect(pf.activeMovements).to.equal(base)
    // The same goal object, installed plain, is not the scoped goto's goal.
    original(goal)
    expect(pf.activeMovements).to.equal(base)
    expect((await drive(bot, going))?.name).to.equal('GoalChanged')
    expect(counts(bot)).to.deep.equal(before)
    for (let i = 0; i < 600 && pf.goal !== null; i++) {
      bot.tick()
      await new Promise(resolve => setTimeout(resolve, 1))
    }
    expect(checked).to.equal(0)
    expect(pf.goal).to.equal(null)
  })

  it('a swallowed scoped goto still ends on its abort', async () => {
    const { bot, pf, base } = setup()
    wrapSetGoal(pf, () => {})
    const controller = new AbortController()
    const before = counts(bot)
    const going = pf.goto(new GoalBlock(9, 0, 0), { movements: profile(bot), signal: controller.signal })
    expect(await pendingAfter(bot, going, 5)).to.equal(true)
    controller.abort()
    expect((await drive(bot, going))?.name).to.equal('AbortError')
    expect(pf.activeMovements).to.equal(base)
    expect(counts(bot)).to.deep.equal(before)
  })

  it('an install that throws through the wrapper rejects and leaves no goal, profile or listener behind', async () => {
    const { bot, pf, base } = setup()
    const seen = wrapSetGoal(pf, (g, original, d) => original(g, d))
    const own = profile(bot)
    own.exclusionAreasStep.push(() => { throw new Error('region data unavailable') })
    const before = counts(bot)
    const err = await pf.goto(new GoalBlock(6, 0, 0), { movements: own }).then(() => null, (e: Error) => e)
    expect(seen.length).to.equal(1)
    expect(err?.message).to.equal('region data unavailable')
    expect(pf.goal).to.equal(null)
    expect(pf.activeMovements).to.equal(base)
    expect(counts(bot)).to.deep.equal(before)
    expect(() => { for (let i = 0; i < 5; i++) bot.tick() }).to.not.throw()
  })

  it('a wrapper that throws before calling through rejects the goto and stops nothing running', async () => {
    const { bot, pf, original } = setup()
    const goal = new GoalBlock(9, 0, 0)
    original(goal)
    wrapSetGoal(pf, () => { throw new Error('not now') })
    const before = counts(bot)
    const err = await pf.goto(goal).then(() => null, (e: Error) => e)
    expect(err?.message).to.equal('not now')
    expect(counts(bot)).to.deep.equal(before)
    expect(pf.goal).to.equal(goal)
    for (let i = 0; i < 5; i++) bot.tick()
    expect(pf.goal).to.equal(goal)
  })

  it('a setGoal from a goal_updated listener does not inherit the goto\'s plan', async () => {
    const { bot, pf, base } = setup()
    const asked = new GoalBlock(9, 0, 0)
    const next = new GoalBlock(3, 0, 0)
    const seen = wrapSetGoal(pf, (g, original, d) => original(g, d))
    let once = true
    bot.on('goal_updated' as never, ((g: Goal) => {
      if (g === asked && once) {
        once = false
        pf.setGoal(next)
      }
    }) as never)
    let checked = 0
    const own = profile(bot, { allowSprinting: false })
    const going = pf.goto(asked, { movements: own, checkPath: () => { checked++; return { action: 'accept' } } })
    expect(seen).to.deep.equal([asked, next])
    expect(pf.goal).to.equal(next)
    expect(pf.activeMovements).to.equal(base)
    expect((await drive(bot, going))?.name).to.equal('GoalChanged')
    for (let i = 0; i < 400 && pf.goal !== null; i++) {
      bot.tick()
      await new Promise(resolve => setTimeout(resolve, 1))
    }
    expect(checked).to.equal(0)
    expect(pf.goal).to.equal(null)
  })

  it('a re-entrant setGoal of the same goal object installs it plain: the scoped goto rejects GoalChanged', async () => {
    const { bot, pf, base } = setup()
    const asked = new GoalBlock(9, 0, 0)
    let once = true
    bot.on('goal_updated' as never, ((g: Goal) => {
      if (g === asked && once) {
        once = false
        pf.setGoal(asked)
      }
    }) as never)
    const going = pf.goto(asked, { movements: profile(bot), costVolumes: [forbid(5, 0, 0)] })
    expect(pf.goal).to.equal(asked)
    expect(pf.activeMovements).to.equal(base)
    expect((await drive(bot, going))?.name).to.equal('GoalChanged')
  })
})
