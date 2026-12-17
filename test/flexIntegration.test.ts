// Cross-feature checks of the flex work: cost volumes in reachable as in goto and computePath, a goal's own volumes
// and checkPath avoids kept out of queries, and a goal with its own profile, volumes and a check together.
import { expect } from 'chai'
import { Vec3 } from 'vec3'
import { createPathfinder } from '../src/plugin.js'
import { Movements } from '../src/movements.js'
import { GoalBlock } from '../src/goals.js'
import type { Move } from '../src/move.js'
import type { PathCheckInfo, PathVerdict } from '../src/pathCheck.js'
import type { CostVolume } from '../src/volumes.js'
import { VoxelWorld, STONE, STONE_SLAB_BOTTOM, applyProfile } from './helpers/voxelWorld.js'
import { makeDriveableBot, makeFakePhysics } from './helpers/fakeBot.js'
import type { DriveableBot } from './helpers/fakeBot.js'
import type { NoPathError, Pathfinder } from '../src/api.js'
import type { ComputedPathResult } from '../src/plugin.js'
import type { ReachableResult } from '../src/types.js'

function floor (x1 = 24, z1 = 24): VoxelWorld {
  const world = new VoxelWorld({ x0: -8, y0: -2, z0: -8, x1, y1: 8, z1 })
  world.fill(-8, -1, -8, x1, -1, z1, STONE)
  return world
}

function setup (world: VoxelWorld): { bot: DriveableBot, pf: Pathfinder } {
  const bot = makeDriveableBot(world, new Vec3(0.5, 0, 0.5))
  bot.loadPlugin(createPathfinder({ useWorkerThreads: false, physicsFactory: () => makeFakePhysics(world, bot) }) as unknown as (b: unknown) => void)
  const pf = (bot as unknown as { pathfinder: Pathfinder }).pathfinder
  pf.setMovements(profile(bot))
  return { bot, pf }
}

const profile = (bot: DriveableBot): Movements => applyProfile(new Movements(bot as never) as never) as unknown as Movements

const cell = (x: number, y: number, z: number): { min: { x: number, y: number, z: number }, max: { x: number, y: number, z: number } } =>
  ({ min: { x, y, z }, max: { x, y: y + 1, z } })
const forbid = (x: number, y: number, z: number): CostVolume => ({ cost: 'forbidden', box: cell(x, y, z) })
const key = (n: Readonly<Move>): string => n.cell.join(',')
const FROM = (): Vec3 => new Vec3(0.5, 0, 0.5)

async function rejection (p: Promise<unknown>): Promise<Error> {
  return await p.then(() => { throw new Error('resolved') }, (e: Error) => e)
}

/** Ticks until `promise` settles, calling `onTick` before each tick. */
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

function states (r: ReachableResult): string[] {
  return r.targets.map(t => t.state + (t.why !== undefined ? `:${t.why}` : ''))
}

describe('flex features together', function () {
  this.timeout(60000)

  it('reachable honours profile and query volumes as goto and computePath do', async () => {
    // A world the box covers whole, so a noPath is a proof.
    const { bot, pf } = setup(floor(16, 8))
    const priced: CostVolume = { cost: 5, box: cell(8, 0, 4) }
    const plain = await pf.reachable([new GoalBlock(8, 0, 4)], { exact: true })

    pf.movements.costVolumes = [forbid(6, 0, 0), priced]
    const byProfile = await pf.reachable([new GoalBlock(6, 0, 0), new GoalBlock(8, 0, 4)], { exact: true })
    expect(states(byProfile)).to.deep.equal(['unreachable', 'reached'])
    expect(byProfile.targets[1].cost).to.equal(plain.targets[0].cost! + 5)
    const probe = await pf.computePath(new GoalBlock(6, 0, 0))
    expect([probe.status, probe.boundaryLimited, probe.unloadedLimited, probe.radiusLimited]).to.deep.equal(['noPath', false, false, false])
    expect((await pf.computePath(new GoalBlock(8, 0, 4))).cost).to.be.at.least(byProfile.targets[1].cost!)
    const walked = await drive(bot, pf.goto(new GoalBlock(6, 0, 0))) as NoPathError
    expect([walked?.name, walked?.boundaryLimited, walked?.unloadedLimited, walked?.radiusLimited]).to.deep.equal(['NoPath', false, false, false])

    // The same list per query gives the same answers; per goal, the same refusal.
    pf.movements.costVolumes = []
    const byQuery = await pf.reachable([new GoalBlock(6, 0, 0), new GoalBlock(8, 0, 4)], { exact: true, costVolumes: [forbid(6, 0, 0), priced] })
    expect(states(byQuery)).to.deep.equal(states(byProfile))
    expect(byQuery.targets[1].cost).to.equal(byProfile.targets[1].cost)
    expect((await drive(bot, pf.goto(new GoalBlock(6, 0, 0), { costVolumes: [forbid(6, 0, 0)] })))?.name).to.equal('NoPath')
  })

  it('reachable rejects a bad volume list wherever computePath does', async () => {
    const { pf } = setup(floor())
    const target = new GoalBlock(2, 0, 0)
    const both = async (): Promise<Array<[string, unknown]>> => {
      const a = await rejection(pf.computePath(target)) as Error & { index?: number }
      const b = await rejection(pf.reachable([target])) as Error & { index?: number }
      return [[a.name, a.index], [b.name, b.index]]
    }
    const asQuery = async (list: unknown): Promise<string[]> => [
      (await rejection(pf.computePath(target, { costVolumes: list as never }))).name,
      (await rejection(pf.reachable([target], { costVolumes: list as never }))).name
    ]
    expect(await asQuery(null)).to.deep.equal(['InvalidCostVolume', 'InvalidCostVolume'])
    expect(await asQuery({ cost: 1 })).to.deep.equal(['InvalidCostVolume', 'InvalidCostVolume'])
    ;(pf.movements as unknown as { costVolumes: unknown }).costVolumes = { cost: 1, box: cell(0, 0, 0) }
    expect(await both()).to.deep.equal([['InvalidCostVolume', 0], ['InvalidCostVolume', 0]])
    pf.movements.costVolumes = [forbid(9, 0, 9), { cost: -1, box: cell(0, 0, 0) }]
    expect(await both()).to.deep.equal([['InvalidCostVolume', 1], ['InvalidCostVolume', 1]])
    // An empty call checks the lists too.
    expect((await rejection(pf.reachable([]))).name).to.equal('InvalidCostVolume')
    // No list on the profile is none.
    ;(pf.movements as unknown as { costVolumes: unknown }).costVolumes = null
    expect((await pf.reachable([target])).targets[0].state).to.equal('reached')
    expect((await pf.reachable([])).targets).to.deep.equal([])
  })

  it('reachable reads each option once, as search work: a signal getter cannot open a route', async () => {
    const world = floor()
    const bot = makeDriveableBot(world, new Vec3(0.5, 0, 0.5))
    bot.loadPlugin(createPathfinder({ useWorkerThreads: false, routeHosting: true, hitboxPrecisionFix: false, physicsFactory: () => makeFakePhysics(world, bot) }) as unknown as (b: unknown) => void)
    const pf = (bot as unknown as { pathfinder: Pathfinder }).pathfinder
    pf.setMovements(profile(bot))
    let reads = 0
    let routeError: Error | null = null
    const options = {
      exact: true,
      get signal () {
        // From the second read on, try to open a route that never ends.
        if (reads++ > 0) {
          pf.followRoute({ run: async () => await new Promise<never>(() => {}) } as never).catch((e: Error) => { routeError = e })
        }
        return undefined
      }
    }
    const r = await pf.reachable([new GoalBlock(2, 0, 0)], options)
    expect(r.targets[0].state).to.equal('reached')
    expect(reads).to.equal(1)
    expect(routeError).to.equal(null)
    expect(pf.openRoute).to.equal(null)
  })

  it('a goal\'s volumes and its check\'s avoids never reach computePath or reachable', async () => {
    const { bot, pf } = setup(floor())
    const own = forbid(3, 0, 0)
    const GOAL = new GoalBlock(9, 0, 0)
    let avoided: readonly number[] | null = null
    const checks: Array<{ path: string[], info: PathCheckInfo }> = []
    const checkPath = (path: ReadonlyArray<Readonly<Move>>, info: PathCheckInfo): PathVerdict => {
      checks.push({ path: path.map(key), info })
      if (info.round > 0) return { action: 'accept' }
      avoided = path[Math.floor(path.length / 2)].cell
      return { action: 'replan', reason: 'mob', avoid: [{ cost: 'forbidden', box: cell(avoided[0], avoided[1], avoided[2]) }] }
    }
    const before = await pf.reachable([new GoalBlock(3, 0, 0), new GoalBlock(6, 0, 0)], { exact: true, from: FROM() })
    let queries: Promise<[ComputedPathResult, ComputedPathResult, ReachableResult]> | null = null
    const err = await drive(bot, pf.goto(GOAL, { costVolumes: [own], checkPath }), () => {
      // Once the avoid is in force, while the goal still runs.
      if (queries !== null || checks.length < 2 || pf.goal === null) return
      const a = avoided as readonly number[]
      queries = Promise.all([
        pf.computePath(new GoalBlock(3, 0, 0), { from: FROM() }),
        pf.computePath(new GoalBlock(a[0], a[1], a[2]), { from: FROM() }),
        pf.reachable([new GoalBlock(3, 0, 0), new GoalBlock(a[0], a[1], a[2]), new GoalBlock(6, 0, 0)], { exact: true, from: FROM() })
      ])
    })
    expect(err, String(err)).to.equal(null)
    expect(queries, 'the queries ran during the goal').to.not.equal(null)
    const a = (avoided as unknown as number[]).join(',')
    expect(checks[0].path).to.not.include('3,0,0')
    expect(checks[1].path).to.not.include(a)
    const [toOwn, toAvoided, reach] = await (queries as unknown as Promise<[ComputedPathResult, ComputedPathResult, ReachableResult]>)
    expect([toOwn.status, toAvoided.status]).to.deep.equal(['success', 'success'])
    expect(states(reach)).to.deep.equal(['reached', 'reached', 'reached'])
    expect(reach.targets[0].cost).to.equal(before.targets[0].cost)
    expect(reach.targets[2].cost).to.equal(before.targets[1].cost)
  })

  it('goto with its own profile, volumes and a check: all three apply, and only to that goal', async () => {
    const { bot, pf } = setup(floor(16, 8))
    const GOAL = new GoalBlock(9, 0, 0)
    const control = await pf.computePath(GOAL)
    const straight = control.path.map(key)
    expect(straight).to.include.members(['2,0,0', '5,0,0'])

    // The base forbids the goal itself: a goal with its own profile must not paint it.
    const base = pf.movements
    base.costVolumes = [forbid(9, 0, 0)]
    const scoped = profile(bot)
    scoped.costVolumes = [forbid(2, 0, 0)]
    const wall: CostVolume = { cost: 'forbidden', box: { min: { x: 5, y: 0, z: -1 }, max: { x: 5, y: 1, z: 1 } } }
    let avoided: readonly number[] | null = null
    const checks: Array<{ path: string[], info: PathCheckInfo }> = []
    const checkPath = (path: ReadonlyArray<Readonly<Move>>, info: PathCheckInfo): PathVerdict => {
      checks.push({ path: path.map(key), info })
      if (info.round > 0) return { action: 'accept' }
      avoided = path[Math.floor(path.length / 2)].cell
      return { action: 'replan', reason: 'mob', avoid: [{ cost: 'forbidden', box: cell(avoided[0], avoided[1], avoided[2]) }] }
    }
    const visited = new Set<string>()
    const active: Movements[] = []
    let during: Promise<[ComputedPathResult, ReachableResult]> | null = null
    const err = await drive(bot, pf.goto(GOAL, { movements: scoped, costVolumes: [wall], checkPath }), () => {
      const p = bot.entity.position.floored()
      visited.add(`${p.x},${p.y},${p.z}`)
      if (pf.goal !== null) active.push(pf.activeMovements)
      if (during === null && pf.goal !== null) {
        during = Promise.all([pf.computePath(GOAL, { from: FROM() }), pf.reachable([GOAL, new GoalBlock(2, 0, 0)], { from: FROM() })])
      }
    })
    expect(err, String(err)).to.equal(null)
    expect(checks.length).to.equal(2)
    expect(checks.every(c => c.info.movements === scoped)).to.equal(true)
    expect(checks.map(c => c.info.round)).to.deep.equal([0, 1])
    const wallCells = ['5,0,-1', '5,0,0', '5,0,1']
    for (const c of checks) for (const w of ['2,0,0', ...wallCells]) expect(c.path).to.not.include(w)
    const a = (avoided as unknown as number[]).join(',')
    expect(checks[0].path).to.include(a)
    expect(checks[1].path).to.not.include(a)
    // The wall's end cells are left out: a diagonal past a forbidden corner may brush it (documented).
    for (const w of ['2,0,0', '5,0,0', a]) expect(visited.has(w), w).to.equal(false)
    expect(bot.entity.position.floored().toString()).to.equal(new Vec3(9, 0, 0).toString())

    // The goal's profile was active for the goal only; the base and its list are untouched.
    expect(active.length).to.be.greaterThan(0)
    expect(active.every(m => m === scoped)).to.equal(true)
    expect(pf.movements).to.equal(base)
    expect(pf.activeMovements).to.equal(base)
    expect(base.costVolumes).to.deep.equal([forbid(9, 0, 0)])
    // Queries during the goal planned with the base: its forbidden goal, none of the goal's own volumes.
    const [probe, reach] = await (during as unknown as Promise<[ComputedPathResult, ReachableResult]>)
    expect(probe.status).to.equal('noPath')
    expect(states(reach)).to.deep.equal(['unreachable', 'reached'])
  })
})

describe('flex integration review repairs', function () {
  this.timeout(30000)

  it('reachable rejects a start that is not finite instead of hanging in the box', async () => {
    const { pf } = setup(floor())
    for (const from of [new Vec3(Infinity, 0, 0), new Vec3(0, NaN, 0), new Vec3(0, 0, -Infinity)]) {
      const err = await rejection(pf.reachable([new GoalBlock(4, 0, 0)], { from, timeout: 1 })) as Error & { code?: string }
      expect(err.name).to.equal('InvalidReachability')
      expect(err.code).to.equal('invalid_from')
    }
  })

  it('computePath with a start that is not finite rejects instead of hanging in the box', async () => {
    const { pf } = setup(floor())
    const err = await rejection(pf.computePath(new GoalBlock(4, 0, 0), { from: new Vec3(Infinity, 0, 0), timeout: 1 }))
    expect(err).to.be.instanceOf(RangeError)
  })

  it('options read through a prototype getter count in reachable as in computePath', async () => {
    const { pf } = setup(floor())
    class Options { get costVolumes (): CostVolume[] { return [forbid(4, 0, 0)] } }
    const reach = await pf.reachable([new GoalBlock(4, 0, 0), new GoalBlock(2, 0, 0)], new Options() as never)
    expect(reach.targets[0].state).to.not.equal('reached')
    expect(reach.targets[1].state).to.equal('reached')
    const probe = await pf.computePath(new GoalBlock(4, 0, 0), new Options() as never)
    expect(probe.status).to.equal('noPath')
  })

  it('a check that forbids the cell of a Move over a slab gets a path around it on the next round', async () => {
    const world = floor()
    world.fill(2, 0, -8, 2, 0, 24, STONE_SLAB_BOTTOM)
    const { bot, pf } = setup(world)
    const seen: Array<{ round: number, overSlab: Readonly<Move> | undefined }> = []
    const checkPath = (path: ReadonlyArray<Readonly<Move>>, info: PathCheckInfo): PathVerdict => {
      const overSlab = path.find(m => Math.floor(m.x) === 2 && Math.floor(m.z) === 0)
      seen.push({ round: info.round, overSlab })
      if (overSlab === undefined) return { action: 'accept' }
      return { action: 'replan', reason: 'slab', avoid: [{ cost: 'forbidden', cells: [{ x: overSlab.x, y: overSlab.y, z: overSlab.z }] }] }
    }
    const err = await drive(bot, pf.goto(new GoalBlock(4, 0, 0), { checkPath }), () => {
      if (seen.some(s => s.overSlab === undefined) && pf.goal !== null) pf.stop()
    })
    expect(seen[0].overSlab?.y, 'the first path stands on the slab').to.equal(0.5)
    expect(seen.map(s => s.overSlab === undefined), (err ?? '').toString()).to.deep.equal([false, true])
  })

  it('computePath and getPathFromTo read costVolumes once: a consuming getter still forbids', async () => {
    const { bot, pf } = setup(floor())
    const consuming = (): object => {
      let pending: CostVolume[] = [forbid(4, 0, 0)]
      return { get costVolumes () { const v = pending; pending = []; return v } }
    }
    const probe = await pf.computePath(new GoalBlock(4, 0, 0), consuming() as never)
    expect(probe.status).to.equal('noPath')
    const gen = pf.getPathFromTo(pf.movements, bot.entity.position, new GoalBlock(4, 0, 0), consuming() as never)
    let last: ComputedPathResult | null = null
    for (const step of gen) last = step.result
    expect(last?.status).to.equal('noPath')
  })
})
