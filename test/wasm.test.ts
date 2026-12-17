// wasm core ↔ JS solver differential: the Rust port must produce IDENTICAL
// statuses, costs, paths, toBreak lists and visited counts on identical
// inputs — the JS solver is the reference implementation. Runs whenever the
// embedded wasm payload instantiates (skips otherwise).
import { expect } from 'chai'
import { WasmSolver } from '../src/wasm/wasmSolver.js'
import { Solver } from '../src/solver.js'
import type { RawSolveResult } from '../src/solver.js'
import { GoalAdapter } from '../src/goalAdapter.js'
import { fastEvaluator } from '../src/fastEvaluator.js'
import { serializeGoal } from '../src/goalSerde.js'
import { GoalBlock, GoalNear, GoalXZ, GoalY, GoalGetToBlock, GoalCompositeAny } from '../src/goals.js'
import type { Goal } from '../src/goals.js'
import { computeDigData } from '../src/digData.js'
import { applySnapshotBlockUpdate } from '../src/snapshot.js'
import type { DigData } from '../src/types.js'
import { rasterizeVolumes, volumeAt } from '../src/volumes.js'
import { VOL_FORBIDDEN } from '../src/volumeGrid.js'
import type { SnapshotMeta as BoxMeta } from '../src/types.js'
import type { CostVolume } from '../src/volumes.js'
import {
  VoxelWorld, makeFakeBot, makeOurMovements, lutFor, snapshotFromWorld,
  AIR, STONE, DIRT, WATER, OAK_LEAVES, LADDER, LADDER_DRY, OAK_FENCE_DRY, SLIME, CREEPER_HEAD, STONE_SLAB_BOTTOM, MANGROVE_STAIRS,
  mcData, Block
} from './helpers/voxelWorld.js'

function mulberry32 (seed: number): () => number {
  let a = seed >>> 0
  return function () {
    a |= 0
    a = (a + 0x6D2B79F5) | 0
    let t = Math.imul(a ^ (a >>> 15), 1 | a)
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296
  }
}

function genWorld (seed: number): VoxelWorld {
  const rand = mulberry32(seed)
  const world = new VoxelWorld({ x0: 0, y0: 0, z0: 0, x1: 22, y1: 12, z1: 22 })
  world.fill(0, 0, 0, 22, 0, 22, STONE)
  for (let x = 0; x <= 22; x++) {
    for (let z = 0; z <= 22; z++) {
      const r = rand()
      if (r < 0.14) world.fill(x, 1, z, x, 1 + Math.floor(rand() * 3), z, rand() < 0.6 ? STONE : DIRT)
      else if (r < 0.18) world.set(x, 1, z, OAK_LEAVES)
      else if (r < 0.2 && world.stateAt(x, 1, z) === AIR) world.set(x, 1, z, WATER)
      else if (r < 0.21) world.set(x, 1, z, LADDER)
      // Narrow supports and slime, so the extended repertoire's fence
      // stands, catch credits and bounces are exercised by the fuzz too.
      else if (r < 0.225) world.fill(x, 1, z, x, 1 + Math.floor(rand() * 2), z, OAK_FENCE_DRY)
      else if (r < 0.235) world.set(x, 1 + Math.floor(rand() * 2), z, CREEPER_HEAD)
      else if (r < 0.25) world.fill(x, 0, z, x, Math.floor(rand() * 2), z, SLIME)
      else if (r < 0.26) world.set(x, 1, z, MANGROVE_STAIRS)
    }
  }
  world.fill(0, 1, 0, 2, 3, 2, AIR)
  return world
}

/** The first state of block `name` with the given properties. */
function stateWhere (name: string, want: Record<string, string>): number {
  const b = mcData.blocksByName[name]
  for (let s = b.minStateId as number; s <= (b.maxStateId as number); s++) {
    const p = (Block.fromStateId(s, 0) as { getProperties: () => Record<string, unknown> }).getProperties()
    if (Object.entries(want).every(([k, v]) => String(p[k]) === v)) return s
  }
  throw new Error(`no ${name} ${JSON.stringify(want)}`)
}
/** Lid bytes (LID_TAG | k): a top slab (k 8), a closed top trapdoor (k 13). */
const TOP_SLAB = stateWhere('stone_slab', { type: 'top', waterlogged: 'false' })
const TOP_TRAPDOOR = stateWhere('oak_trapdoor', { half: 'top', open: 'false', waterlogged: 'false', powered: 'false', facing: 'north' })
/** An open bottom trapdoor: a 3/16 panel on one face of the cell. */
function openTrapdoor (facing: string): number {
  return stateWhere('oak_trapdoor', { half: 'bottom', open: 'true', waterlogged: 'false', powered: 'false', facing })
}

/** genWorld with lids over it: graded blocks at head+1 of the floor's stands, stone a block higher. */
function lidWorld (seed: number): VoxelWorld {
  const world = genWorld(seed)
  const rand = mulberry32(seed * 7 + 1)
  const lids = [TOP_SLAB, TOP_TRAPDOOR, openTrapdoor('north'), openTrapdoor('east'), openTrapdoor('south'), openTrapdoor('west'), STONE]
  for (let x = 0; x <= 22; x++) {
    for (let z = 0; z <= 22; z++) {
      if (world.stateAt(x, 3, z) !== AIR) continue
      const r = rand()
      if (r < 0.14) world.set(x, 3, z, lids[Math.floor(rand() * lids.length)])
      else if (r < 0.18 && world.stateAt(x, 4, z) === AIR) world.set(x, 4, z, STONE)
    }
  }
  world.fill(0, 1, 0, 2, 3, 2, AIR)
  return world
}

/** A one-wide tunnel with a `gap`-block gap, `lid` over every cell at head+1 (y 3). */
function lidTunnel (lid: number, gap: number): VoxelWorld {
  const w = new VoxelWorld({ x0: -3, y0: -6, z0: -3, x1: gap + 8, y1: 6, z1: 3 })
  w.fill(-2, 0, 0, 0, 0, 0, STONE)
  w.fill(gap + 1, 0, 0, gap + 5, 0, 0, STONE)
  w.fill(-2, 0, -1, gap + 5, 4, -1, STONE)
  w.fill(-2, 0, 1, gap + 5, 4, 1, STONE)
  w.fill(-2, 3, 0, gap + 5, 3, 0, lid)
  return w
}

interface Pair {
  js: RawSolveResult
  wasm: RawSolveResult
  /** The search's volume grid, when it had volumes. */
  grid?: { data: Uint16Array, meta: BoxMeta }
}

function pathKey (r: RawSolveResult): string {
  return r.path.map(n =>
    `${n.x},${n.y},${n.z},${n.parkour ? 1 : 0},${n.useOne ? 1 : 0},` +
    `${n.via ? `v${n.via.x},${n.via.y},${n.via.z}` : '-'}${n.chain ? 'c' : ''},` +
    `[${(n.toBreak ?? []).map(b => `${b.x},${b.y},${b.z}`).join(';')}]`
  ).join('|')
}


/** A dry ladder facing north: its panel at z 0.8125..1, against a wall on +z. */
const LADDER_NORTH = ((): number => {
  const b = mcData.blocksByName.ladder
  for (let s = b.minStateId as number; s <= (b.maxStateId as number); s++) {
    const p = Block.fromStateId(s, 0).getProperties() as Record<string, unknown>
    if (String(p.facing) === 'north' && String(p.waterlogged) === 'false') return s
  }
  return -1
})()
const LAVA = mcData.blocksByName.lava.minStateId as number

/** An open, dry, unpowered bottom birch trapdoor facing `facing`: a 3/16 panel against the opposite face. */
function birchTrapdoor (facing: string): number {
  const b = mcData.blocksByName.birch_trapdoor
  for (let s = b.minStateId as number; s <= (b.maxStateId as number); s++) {
    const p = Block.fromStateId(s, 0).getProperties() as Record<string, unknown>
    if (String(p.facing) === facing && String(p.open) === 'true' && String(p.half) === 'bottom' && String(p.waterlogged) === 'false' && String(p.powered) === 'false') return s
  }
  throw new Error('no birch trapdoor facing ' + facing)
}

/**
 * A trapdoor-ladder shaft (arena mcc-8-3): plates against three walls in a
 * period-3 spiral, each under the same plate three up (a lid 0.2 over the
 * head of a body standing on it). Start (4,3,0) on the first S plate; the
 * top platform's stand is (-1,21,0).
 */
function trapShaftWorld (): VoxelWorld {
  const S = birchTrapdoor('south')
  const N = birchTrapdoor('north')
  const E = birchTrapdoor('east')
  const w = new VoxelWorld({ x0: -3, y0: -2, z0: -3, x1: 8, y1: 26, z1: 4 })
  w.fill(-1, 0, -2, 7, 0, 3, STONE)
  w.fill(0, 1, -1, 4, 19, -1, STONE)
  w.fill(0, 1, 2, 4, 19, 2, STONE)
  w.fill(0, 1, 0, 0, 19, 1, STONE)
  for (let k = 0; k < 6; k++) {
    const y = 2 + 3 * k
    w.set(3, y, 0, S); w.set(4, y, 0, S)
    w.set(3, y + 1, 1, N); w.set(4, y + 1, 1, N)
    w.set(1, y + 2, 0, E); w.set(1, y + 2, 1, E)
  }
  w.fill(-2, 20, 0, 0, 20, 1, STONE)
  return w
}

/**
 * A one-cell ladder one above the take-off's feet (arena opk2-1's moss
 * pillar to the ladder over the next): post (0,0,0), stand (0,1,0); the
 * ladder at (0,2,-2) on its wall (0,2,-3), open air under it, and (with
 * `net`) a floor two under flight level that a missed catch falls onto.
 */
function upCatchWorld (net: boolean): VoxelWorld {
  const b = mcData.blocksByName.ladder
  let south = -1
  for (let s = b.minStateId as number; s <= (b.maxStateId as number); s++) {
    const p = Block.fromStateId(s, 0).getProperties() as Record<string, unknown>
    if (String(p.facing) === 'south' && String(p.waterlogged) === 'false') south = s
  }
  const w = new VoxelWorld({ x0: -3, y0: -6, z0: -6, x1: 3, y1: 6, z1: 3 })
  w.set(0, 0, 0, STONE)
  w.set(0, 2, -3, STONE)
  w.set(0, 2, -2, south)
  if (net) w.set(0, -2, -2, STONE)
  return w
}

/** A row of 1-high ladders on a wall too tall to walk on, over a void: only ladder-top take-offs cross it. */
function ladderRowWorld (): VoxelWorld {
  const w = new VoxelWorld({ x0: -2, y0: -8, z0: -2, x1: 10, y1: 8, z1: 2 })
  w.fill(-1, -6, 1, 9, 6, 1, STONE)
  w.set(0, 1, 0, LADDER_NORTH)
  w.set(3, 1, 0, LADDER_NORTH)
  w.set(6, 1, 0, LADDER_NORTH)
  return w
}

/** A 1-wide ledge between two lava cells on the straight line, and a dry way round further off. */
function lavaLedgeWorld (): VoxelWorld {
  const w = new VoxelWorld({ x0: -2, y0: -4, z0: -3, x1: 10, y1: 5, z1: 5 })
  w.fill(0, 0, -1, 1, 0, 1, STONE)
  w.set(3, 0, 0, STONE)
  w.set(3, 0, -1, STONE)
  w.set(3, 0, 1, STONE)
  w.set(3, 1, -1, LAVA)
  w.set(3, 1, 1, LAVA)
  w.fill(5, 0, -1, 7, 0, 1, STONE)
  w.set(2, 0, 3, STONE)
  w.set(4, 0, 3, STONE)
  return w
}

describe('wasm ↔ JS solver differential', function () {
  this.timeout(120000)
  let wasm: WasmSolver | null = null

  before(async function () {
    wasm = await WasmSolver.create()
    if (!wasm) {
      console.warn('[wasm.test] SKIPPING — wasm payload missing or failed to instantiate')
      this.skip()
    }
  })

  type Cell = { x: number, y: number, z: number }
  function solveBoth (world: VoxelWorld, goal: Goal, opts: { canDig?: boolean, doors?: boolean, searchRadius?: number, parkourExtended?: boolean, momentum?: boolean, banned?: Array<[Cell, Cell]>, volumes?: CostVolume[], entities?: Array<[Cell, number]> } = {}, start: { x: number, y: number, z: number } = { x: 1, y: 1, z: 1 }): Pair {
    const bot = makeFakeBot(world)
    const overrides: Record<string, unknown> = {}
    if (opts.canDig) overrides.canDig = true
    if (opts.parkourExtended || opts.momentum) overrides.allowParkourExtended = true
    if (opts.momentum) overrides.allowParkourMomentum = true
    if (opts.doors) {
      overrides.canOpenDoors = true
      overrides.canOpenRealDoors = true
    }
    const movements = makeOurMovements(bot, overrides)
    if (opts.doors) (movements as { canOpenRealDoors: boolean }).canOpenRealDoors = true
    const lut = lutFor(bot, movements)
    const needStates = Boolean(opts.canDig)
    const snap = snapshotFromWorld(world, lut, needStates)
    const bannedEdges = opts.banned !== undefined ? Int32Array.from(opts.banned.flatMap(([a, b]) => [snap.index(a.x, a.y, a.z), snap.index(b.x, b.y, b.z)])) : null
    ;(snap as { bannedEdges?: Int32Array | null }).bannedEdges = bannedEdges
    if (opts.entities !== undefined) {
      // In list order, repeats included (applyBans appends a ban after an entity's weight).
      snap.entityIdx = Int32Array.from(opts.entities.map(([c]) => snap.index(c.x, c.y, c.z)))
      snap.entityWeight = Int32Array.from(opts.entities.map(([, w]) => w))
    }
    const grid = opts.volumes !== undefined ? rasterizeVolumes(snap.meta, opts.volumes, { start }) : null
    snap.volume = grid?.data ?? null
    snap.volumeKey = grid?.key ?? ''
    const digData = opts.canDig ? computeDigData(bot as never, movements, lut) : null
    const digCtx = opts.canDig
      ? { data: digData!, states: snap.allocStates(), breakExclusion: null }
      : null
    const searchRadius = opts.searchRadius ?? -1

    const descriptor = serializeGoal(goal)
    expect(descriptor).to.not.equal(null)
    const evaluator = fastEvaluator(descriptor!) ?? new GoalAdapter(goal)
    const solver = new Solver(snap, movements.toConfig(), evaluator, start, {
      timeout: 30000,
      searchRadius
    }, null, digCtx)
    let js = solver.compute(1e9)
    while (js.status === 'partial') js = solver.compute(1e9)

    const wasmResult = wasm!.solve(
      {
        meta: snap.meta,
        flags: snap.flags,
        heights: snap.heights,
        states: snap.states,
        special: snap.special,
        thin: snap.thin,
        entityIdx: snap.entityIdx,
        entityWeight: snap.entityWeight,
        bannedEdges,
        volume: snap.volume,
        volumeKey: snap.volumeKey
      },
      movements.toConfig(),
      descriptor!,
      start,
      digData,
      { timeout: 30000, searchRadius, sliceMs: 1e9, cancelFlag: null, onPartial: () => {} }
    )
    return { js, wasm: wasmResult, ...(grid !== null ? { grid: { data: grid.data, meta: snap.meta } } : {}) }
  }

  function assertIdentical (p: Pair, label: string): void {
    expect(p.wasm.status).to.equal(p.js.status, `${label}: status`)
    expect(Math.abs(p.wasm.cost - p.js.cost)).to.be.at.most(1e-9, `${label}: cost js=${p.js.cost} wasm=${p.wasm.cost}`)
    expect(pathKey(p.wasm)).to.equal(pathKey(p.js), `${label}: path`)
    expect(p.wasm.visitedNodes).to.equal(p.js.visitedNodes, `${label}: visitedNodes`)
    expect(p.wasm.boundaryLimited).to.equal(p.js.boundaryLimited, `${label}: boundaryLimited`)
    expect(p.wasm.radiusLimited).to.equal(p.js.radiusLimited, `${label}: radiusLimited`)
    const chunkSet = (r: RawSolveResult): string => r.touchedChunks.map(c => c.join(',')).sort().join(';')
    expect(chunkSet(p.wasm)).to.equal(chunkSet(p.js), `${label}: touchedChunks`)
  }

  /** Costs compared bit for bit, the whole path's and every edge's. */
  function assertExact (p: Pair, label: string): void {
    assertIdentical(p, label)
    expect(Object.is(p.wasm.cost, p.js.cost)).to.equal(true, `${label}: cost bits js=${p.js.cost} wasm=${p.wasm.cost}`)
    expect(p.wasm.path.map(n => n.cost)).to.deep.equal(p.js.path.map(n => n.cost), `${label}: edge costs`)
  }

  /** 1-4 random boxes, spheres and capsules over the fuzz world: costs, forbidden, now and then a clear. */
  function randomVolumes (seed: number): CostVolume[] {
    const rand = mulberry32(seed)
    const p = (): { x: number, y: number, z: number } => ({ x: rand() * 23, y: rand() * 6, z: rand() * 23 })
    const costs: Array<CostVolume['cost']> = [0.5, 3, 12.25, 'forbidden', 'forbidden', 1 / 3]
    const out: CostVolume[] = []
    const n = 1 + Math.floor(rand() * 4)
    for (let i = 0; i < n; i++) {
      const cost = rand() < 0.12 ? 'clear' : costs[Math.floor(rand() * costs.length)]
      const r = rand()
      if (r < 0.4) {
        const a = p()
        out.push({ cost, box: { min: a, max: { x: a.x + rand() * 6, y: a.y + rand() * 4, z: a.z + rand() * 6 } } })
      } else if (r < 0.75) {
        out.push({ cost, sphere: { center: p(), radius: 0.8 + rand() * 3 } })
      } else {
        out.push({ cost, capsule: { from: p(), to: p(), radius: 0.6 + rand() * 1.5 } })
      }
    }
    return out
  }

  const CASES = Number(process.env.PF_WASM_FUZZ_CASES ?? 40)
  for (let i = 0; i < CASES; i++) {
    const seed = 5000 + i
    it(`walk world ${i} (seed ${seed}) — GoalBlock identical`, () => {
      const world = genWorld(seed)
      const rand = mulberry32(seed * 7 + 1)
      const gx = 4 + Math.floor(rand() * 18)
      const gz = 4 + Math.floor(rand() * 18)
      world.set(gx, 0, gz, STONE)
      world.fill(gx, 1, gz, gx, 2, gz, AIR)
      assertIdentical(solveBoth(world, new GoalBlock(gx, 1, gz)), `seed ${seed}`)
    })
  }

  for (let i = 0; i < Math.max(10, CASES / 2); i++) {
    const seed = 6000 + i
    it(`dig world ${i} (seed ${seed}) — canDig identical incl. toBreak`, () => {
      const world = genWorld(seed)
      const rand = mulberry32(seed * 13 + 5)
      const gx = 4 + Math.floor(rand() * 18)
      const gz = 4 + Math.floor(rand() * 18)
      world.set(gx, 0, gz, STONE)
      world.fill(gx, 1, gz, gx, 2, gz, AIR)
      assertIdentical(solveBoth(world, new GoalBlock(gx, 1, gz), { canDig: true }), `seed ${seed}`)
    })
  }

  it('extended parkour course identical (diag jumps, up, drop, ladder catch)', () => {
    // Void-gapped course: knight (2,1), full (2,2), up-jump (+1), drop-jump
    // (-1), then a cardinal gap-jump to a wall ladder. y0 sits below the
    // pillars (the landing scan cannot land on the world-box bottom layer).
    const world = new VoxelWorld({ x0: 0, y0: -2, z0: 0, x1: 12, y1: 8, z1: 12 })
    world.set(1, 0, 1, STONE) // stand y=1
    world.set(3, 0, 2, STONE) // knight (2,1)
    world.set(5, 0, 4, STONE) // full (2,2)
    world.set(7, 1, 5, STONE) // up-jump (2,1): flight-level block, stand y=2
    world.set(9, 0, 6, STONE) // drop-jump (2,1) back down to y=1
    world.set(9, 1, 8, LADDER) // cardinal (0,2) jump into the ladder...
    world.set(9, 2, 8, LADDER)
    world.fill(9, 1, 9, 9, 2, 9, STONE) // ...mounted on this wall
    const pair = solveBoth(world, new GoalBlock(9, 2, 8), { parkourExtended: true })
    expect(pair.js.status).to.equal('success')
    expect(pair.js.path.filter(n => n.parkour).length).to.be.at.least(4)
    assertIdentical(pair, 'ext course')
    assertIdentical(solveBoth(world, new GoalBlock(9, 2, 8), { momentum: true }), 'ext course momentum')
    // Flag off: both must agree it is unreachable.
    assertIdentical(solveBoth(world, new GoalBlock(9, 2, 8)), 'ext course flag off')
  })

  it('banned edges: a banned move is never taken, its cells stay open, the same in both engines', () => {
    const world = new VoxelWorld({ x0: 0, y0: -2, z0: 0, x1: 12, y1: 8, z1: 12 })
    world.set(1, 0, 1, STONE)
    world.set(3, 0, 2, STONE)
    world.set(5, 0, 4, STONE)
    world.set(7, 1, 5, STONE)
    world.set(9, 0, 6, STONE)
    world.set(9, 1, 8, LADDER)
    world.set(9, 2, 8, LADDER)
    world.fill(9, 1, 9, 9, 2, 9, STONE)
    const goal = new GoalBlock(9, 2, 8)
    const free = solveBoth(world, goal, { parkourExtended: true })
    expect(free.js.status).to.equal('success')
    // the path's first jump, banned
    const at = free.js.path.findIndex(n => n.parkour === true)
    expect(at).to.be.at.least(0)
    const from: Cell = at === 0 ? { x: 1, y: 1, z: 1 } : free.js.path[at - 1]
    const to: Cell = free.js.path[at]
    const pair = solveBoth(world, goal, { parkourExtended: true, banned: [[from, to]] })
    assertIdentical(pair, 'banned jump')
    const steps = (r: RawSolveResult): string[] => {
      const out: string[] = []
      let p: Cell = { x: 1, y: 1, z: 1 }
      for (const n of r.path) { out.push(`${p.x},${p.y},${p.z}>${n.x},${n.y},${n.z}`); p = n }
      return out
    }
    const key = `${from.x},${from.y},${from.z}>${to.x},${to.y},${to.z}`
    expect(steps(pair.js)).to.not.include(key)
    expect(pathKey(pair.js)).to.not.equal(pathKey(free.js))
    // the landing cell itself is still a goal the planner can reach (only the move is gone)
    const toCell = solveBoth(world, new GoalBlock(to.x, to.y, to.z), { parkourExtended: true, banned: [[from, to]] })
    assertIdentical(toCell, 'banned jump, its landing as goal')
    // random worlds: the first move of each path banned, both engines alike
    for (let i = 0; i < 12; i++) {
      const seed = 9100 + i
      const w = genWorld(seed)
      const rand = mulberry32(seed * 3 + 7)
      const gx = 4 + Math.floor(rand() * 18)
      const gz = 4 + Math.floor(rand() * 18)
      w.set(gx, 0, gz, STONE)
      w.fill(gx, 1, gz, gx, 2, gz, AIR)
      const g = new GoalBlock(gx, 1, gz)
      const open = solveBoth(w, g, { parkourExtended: true })
      if (open.js.path.length === 0) continue
      const ban: [Cell, Cell] = [{ x: 1, y: 1, z: 1 }, open.js.path[0]]
      const banned = solveBoth(w, g, { parkourExtended: true, banned: [ban] })
      assertIdentical(banned, `seed ${seed} banned first move`)
      expect(steps(banned.js)[0] ?? '').to.not.equal(`1,1,1>${ban[1].x},${ban[1].y},${ban[1].z}`)
    }
  })

  it('a diagonal past a fire\'s corner is not taken in the extended profile, past a fence post it is, the same in both engines', () => {
    const FIRE = mcData.blocksByName.fire.minStateId as number
    const corner = (st: number): VoxelWorld => {
      const w = new VoxelWorld({ x0: 0, y0: -2, z0: 0, x1: 5, y1: 5, z1: 5 })
      w.fill(1, 0, 1, 3, 0, 3, STONE)
      w.set(1, 1, 2, st)
      return w
    }
    const firstStep = (r: RawSolveResult): string => r.path.length > 0 ? `${r.path[0].x},${r.path[0].y},${r.path[0].z}` : ''
    const goal = new GoalBlock(2, 1, 2)
    // upstream mode stays exact: the diagonal past the fire, as upstream takes it
    const upstream = solveBoth(corner(FIRE), goal)
    assertIdentical(upstream, 'fire corner, upstream')
    expect(firstStep(upstream.js)).to.equal('2,1,2')
    // extended: round the fire's corner, not through it
    const ext = solveBoth(corner(FIRE), goal, { parkourExtended: true })
    assertIdentical(ext, 'fire corner, extended')
    expect(ext.js.status).to.equal('success')
    expect(firstStep(ext.js)).to.equal('2,1,1')
    // a fence post's box turns the body off it: the diagonal stands
    const fence = solveBoth(corner(OAK_FENCE_DRY), goal, { parkourExtended: true })
    assertIdentical(fence, 'fence corner, extended')
    expect(firstStep(fence.js)).to.equal('2,1,2')
  })

  it('of two lines that cost the same, the extended planner takes the one off a fire, the same in both engines', () => {
    const FIRE = mcData.blocksByName.fire.minStateId as number
    // a two-wide lane (x 1..2), a fire beside its x=1 side at z 3; start on x=1, goal on x=2:
    // where the one diagonal step goes is a tie, but cells beside the fire are dearer
    const w = new VoxelWorld({ x0: -2, y0: -2, z0: -2, x1: 5, y1: 5, z1: 9 })
    w.fill(0, 0, 0, 3, 0, 7, STONE)
    w.set(0, 1, 3, FIRE)
    const goal = new GoalBlock(2, 1, 7)
    const ext = solveBoth(w, goal, { parkourExtended: true }, { x: 1, y: 1, z: 0 })
    assertIdentical(ext, 'fire beside the lane, extended')
    expect(ext.js.status).to.equal('success')
    const beside = ext.js.path.filter(n => n.x === 1 && n.z >= 2 && n.z <= 4)
    expect(beside.map(n => `${n.x},${n.z}`), 'no cell beside the fire').to.deep.equal([])
  })

  it('ladder-top take-offs and lava-flanked landings identical', () => {
    const ladders = solveBoth(ladderRowWorld(), new GoalBlock(6, 2, 0), { momentum: true }, { x: 0, y: 2, z: 0 })
    expect(ladders.js.status).to.equal('success')
    assertIdentical(ladders, 'ladder row')
    assertIdentical(solveBoth(ladderRowWorld(), new GoalBlock(6, 2, 0), { parkourExtended: true }, { x: 0, y: 2, z: 0 }), 'ladder row, no momentum')
    const lava = solveBoth(lavaLedgeWorld(), new GoalBlock(7, 1, 0), { momentum: true }, { x: 0, y: 1, z: 0 })
    expect(lava.js.status).to.equal('success')
    assertIdentical(lava, 'lava ledge')
  })

  it('+1 climbable catch at head height identical', () => {
    const up = solveBoth(upCatchWorld(true), new GoalBlock(0, 2, -2), { momentum: true }, { x: 0, y: 1, z: 0 })
    expect(up.js.status).to.equal('success')
    assertIdentical(up, 'up catch')
    assertIdentical(solveBoth(upCatchWorld(false), new GoalBlock(0, 2, -2), { momentum: true }, { x: 0, y: 1, z: 0 }), 'up catch, no net')
  })

  /** A roofed 1-wide corridor along x, shut at x=4 by `lower`/`upper` (an upper of AIR for a gate). */
  function shutCorridor (lower: number, upper: number): VoxelWorld {
    const w = new VoxelWorld({ x0: 0, y0: -1, z0: 0, x1: 8, y1: 4, z1: 2 })
    w.fill(0, 0, 0, 8, 0, 2, STONE)
    w.fill(0, 1, 0, 8, 2, 0, STONE)
    w.fill(0, 1, 2, 8, 2, 2, STONE)
    w.fill(0, 3, 0, 8, 3, 2, STONE)
    w.set(4, 1, 1, lower)
    w.set(4, 2, 1, upper)
    return w
  }

  it('registry doors and gates: both cores open a cherry door and a bamboo gate with canOpenDoors, wall without', () => {
    const door = (half: string): number => stateWhere('cherry_door', { half, open: 'false', facing: 'east', hinge: 'left', powered: 'false' })
    const gate = stateWhere('bamboo_fence_gate', { open: 'false', facing: 'east', in_wall: 'false', powered: 'false' })
    for (const [label, world] of [['cherry door', shutCorridor(door('lower'), door('upper'))], ['bamboo gate', shutCorridor(gate, AIR)]] as const) {
      const goal = new GoalBlock(7, 1, 1)
      const on = solveBoth(world, goal, { doors: true })
      expect(on.js.status, label).to.equal('success')
      expect(on.js.path.some(n => n.useOne !== null && n.useOne.x === 4 && n.useOne.y === 1 && n.useOne.z === 1), `${label}: opens it`).to.equal(true)
      assertIdentical(on, `${label}, doors on`)
      const off = solveBoth(world, goal)
      expect(off.js.status, label).to.equal('noPath')
      assertIdentical(off, `${label}, doors off`)
    }
  })

  it('extended profile: neither core stands on open gates over a pit, oak or newer wood', () => {
    for (const name of ['oak_fence_gate', 'cherry_fence_gate', 'bamboo_fence_gate']) {
      const open = stateWhere(name, { open: 'true', facing: 'east', in_wall: 'false', powered: 'false' })
      const w = new VoxelWorld({ x0: 0, y0: -4, z0: 0, x1: 10, y1: 4, z1: 2 })
      w.fill(0, 0, 0, 3, 0, 2, STONE)
      w.fill(6, 0, 0, 10, 0, 2, STONE)
      w.fill(4, -4, 0, 5, -4, 2, STONE)
      w.set(4, 0, 1, open)
      w.set(5, 0, 1, open)
      const pair = solveBoth(w, new GoalBlock(8, 1, 1), { parkourExtended: true })
      expect(pair.js.status, name).to.equal('success')
      const onGate = pair.js.path.some(n => (n.x === 4 || n.x === 5) && n.y === 1 && n.z === 1)
      expect(onGate, `${name}: a node stands on an open gate`).to.equal(false)
      assertIdentical(pair, `${name} over a pit`)
    }
  })

  it('trapdoor-ladder shaft (lid inside the take-off strip) identical', () => {
    const shaft = solveBoth(trapShaftWorld(), new GoalBlock(-1, 21, 0), { momentum: true }, { x: 4, y: 3, z: 0 })
    expect(shaft.js.status).to.equal('success')
    assertIdentical(shaft, 'trapdoor shaft')
    assertIdentical(solveBoth(trapShaftWorld(), new GoalBlock(-1, 21, 0), { parkourExtended: true }, { x: 4, y: 3, z: 0 }), 'trapdoor shaft, no momentum')
  })

  it('advanced course identical (fence tops, head, spiral ladders, slime stone + bounce)', () => {
    // Start pillar → fence-post hop → creeper head → slime stepping stone →
    // drop onto a slime and bounce up onto a ledge → catch a ladder → climb
    // a spiral of ladders round a 1x1 pillar → exit onto its top (goal).
    const world = new VoxelWorld({ x0: -2, y0: -3, z0: -2, x1: 24, y1: 14, z1: 10 })
    world.set(1, 0, 1, STONE) // start stand (1,1,1)
    world.fill(3, -1, 1, 3, 0, 1, OAK_FENCE_DRY) // 2-stack: top 1.5 → stand (3,1,1) feet 1.5
    world.set(5, 0, 2, CREEPER_HEAD) // head top 0.5 → stand (5,1,2)
    world.set(7, 0, 2, SLIME) // slime stepping stone, stand (7,1,2)
    world.set(9, 0, 2, STONE) // stand (9,1,2)
    world.set(11, 1, 2, STONE) // up-jump (2,0) +1 → stand (11,2,2)
    world.set(13, 2, 2, STONE) // up-jump (2,0) +1 → stand (13,3,2)
    world.set(15, 2, 2, STONE) // flat hop → stand (15,3,2): the bounce takeoff
    world.set(16, -1, 2, SLIME) // cardinal drop of 3 onto the slime (stand 16,0,2) → rebound apex 2.10
    world.set(17, 1, 2, STONE_SLAB_BOTTOM) // ring-1 ledge: top 1.5 — too high to jump from the slime,
    //                                      under the 1.9 rebound: bounce lands (17,2,2)
    world.set(17, 4, 2, STONE) // head-height lid over the ledge: vetoes every direct flight onto it
    //                            (and the (4,1) flight past it), clears the rebound (head tops 3.7)
    world.set(17, 4, 3, STONE) // ...and the (3,2) flight from the takeoff straight to the west ladder
    world.set(19, 2, 3, LADDER_DRY) // (2,1) hop from the ledge catches the ladder at flight level
    world.fill(19, 0, 4, 19, 6, 4, STONE) // the pillar it hangs on (north face); top stand (19,7,4)
    world.set(18, 3, 4, LADDER_DRY) // west face, one up — diagonal transfer round the corner
    world.set(19, 4, 5, LADDER_DRY) // south face
    world.set(20, 5, 4, LADDER_DRY) // east face
    world.set(20, 6, 4, LADDER_DRY) // east face, straight up, then out onto the top
    const pair = solveBoth(world, new GoalBlock(19, 7, 4), { parkourExtended: true })
    expect(pair.js.status).to.equal('success')
    // A momentum chain folds its stepping stone into `via`, so a stand the
    // body lands on may appear as a via rather than a node — and a chain off
    // the fence post can legitimately fly straight past the head.
    const nodes = pair.js.path.flatMap(n => [`${n.x},${n.y},${n.z}`, ...(n.via ? [`${n.via.x},${n.via.y},${n.via.z}`] : [])])
    expect(nodes).to.include('3,1,1') // fence top
    expect(nodes).to.include('7,1,2') // slime stone
    const bounce = pair.js.path.find(n => n.via !== undefined && n.chain !== true)
    expect(bounce, 'bounce edge on the path').to.not.equal(undefined)
    expect([bounce!.x, bounce!.y, bounce!.z]).to.deep.equal([17, 2, 2])
    expect(bounce!.via).to.deep.equal({ x: 16, y: 0, z: 2 })
    expect(nodes).to.include('19,2,3') // ladder catch
    expect(nodes).to.include('18,3,4') // spiral transfer
    expect(nodes).to.include('19,4,5')
    expect(nodes).to.include('20,5,4')
    assertIdentical(pair, 'advanced course')
    // The bounce's slime stand, or the spiral transfer's only open corner column, forbidden: no route.
    for (const cell of [bounce!.via!, { x: 18, y: 3, z: 3 }]) {
      const blocked = solveBoth(world, new GoalBlock(19, 7, 4), { parkourExtended: true, volumes: [{ cost: 'forbidden', cells: [cell] }] })
      assertExact(blocked, 'advanced ' + JSON.stringify(cell))
      expect(blocked.js.status).to.equal('noPath')
    }
    assertIdentical(solveBoth(world, new GoalBlock(19, 7, 4), { momentum: true }), 'advanced course momentum')
    assertIdentical(solveBoth(world, new GoalBlock(19, 7, 4)), 'advanced course flag off')
  })

  const EXT_CASES = Math.max(10, CASES / 2)
  for (let i = 0; i < EXT_CASES; i++) {
    const seed = 8000 + i
    it(`walk world ${i} (seed ${seed}) — allowParkourExtended identical`, () => {
      const world = genWorld(seed)
      const rand = mulberry32(seed * 11 + 3)
      const gx = 4 + Math.floor(rand() * 18)
      const gz = 4 + Math.floor(rand() * 18)
      world.set(gx, 0, gz, STONE)
      world.fill(gx, 1, gz, gx, 2, gz, AIR)
      assertIdentical(solveBoth(world, new GoalBlock(gx, 1, gz), { parkourExtended: true }), `seed ${seed}`)
    })
  }

  // The lid model (moveGen.ts lidWalk, LID bytes): graded lids over random
  // courses - top slabs, closed top trapdoors, open trapdoor panels and stone
  // at head+1, 3-high ceilings - so the lid walk, the graded corridor list,
  // the thin take-off span and the overhang over a drop are all exercised.
  const LID_CASES = Math.max(10, CASES / 2)
  for (let i = 0; i < LID_CASES; i++) {
    const seed = 9100 + i
    it(`lid world ${i} (seed ${seed}) - the lid model identical`, () => {
      const world = lidWorld(seed)
      const rand = mulberry32(seed * 13 + 5)
      const gx = 4 + Math.floor(rand() * 18)
      const gz = 4 + Math.floor(rand() * 18)
      world.set(gx, 0, gz, STONE)
      world.fill(gx, 1, gz, gx, 2, gz, AIR)
      assertIdentical(solveBoth(world, new GoalBlock(gx, 1, gz), { momentum: true }), `seed ${seed}`)
    })
  }

  it('lid tunnels identical (top slab, top trapdoor, stone; panel behind; overhang over a drop)', () => {
    for (const lid of [TOP_SLAB, TOP_TRAPDOOR, STONE]) {
      for (const gap of [1, 2, 3]) {
        const w = lidTunnel(lid, gap)
        assertIdentical(solveBoth(w, new GoalBlock(gap + 3, 1, 0), { momentum: true }, { x: 0, y: 1, z: 0 }), `tunnel ${lid} gap ${gap}`)
        assertIdentical(solveBoth(w, new GoalBlock(gap + 3, 1, 0), { parkourExtended: true }, { x: 0, y: 1, z: 0 }), `tunnel ${lid} gap ${gap}, no momentum`)
      }
    }
    for (const facing of ['north', 'south', 'east', 'west']) {
      const w = new VoxelWorld({ x0: -3, y0: -6, z0: -3, x1: 9, y1: 6, z1: 3 })
      w.fill(-2, 0, -1, 0, 0, 1, STONE)
      w.fill(4, 0, -1, 6, 0, 1, STONE)
      w.set(0, 2, 0, openTrapdoor(facing))
      assertIdentical(solveBoth(w, new GoalBlock(5, 1, 0), { momentum: true }, { x: 0, y: 1, z: 0 }), `panel ${facing} over the take-off`)
    }
    for (const over of [STONE, TOP_SLAB, openTrapdoor('west')]) {
      // a drop landing two down beyond a gap, an overhang at flight level over it
      const w = new VoxelWorld({ x0: -3, y0: -8, z0: -3, x1: 9, y1: 6, z1: 3 })
      w.fill(-2, 0, -1, 0, 0, 1, STONE)
      w.fill(3, -2, -1, 5, -2, 1, STONE)
      w.set(3, 1, 0, over)
      assertIdentical(solveBoth(w, new GoalBlock(4, -1, 0), { momentum: true }, { x: 0, y: 1, z: 0 }), `overhang ${over}`)
    }
  })

  it('momentum: three-hop chain course identical, and the same course without momentum', () => {
    // A → head (3,0) → head (5,0) one down → head (5,0) one down: the last
    // hop exists only as a re-jump carrying the (5,0) landing
    // (solver.test.ts), a state the compound chains cannot express.
    const world = new VoxelWorld({ x0: -4, y0: -7, z0: -4, x1: 17, y1: 7, z1: 6 })
    world.set(0, 0, 0, STONE)
    world.set(3, 0, 0, CREEPER_HEAD)
    world.set(8, -1, 0, CREEPER_HEAD)
    world.set(13, -2, 0, CREEPER_HEAD)
    const start = { x: 0, y: 1, z: 0 }
    const pair = solveBoth(world, new GoalBlock(13, -1, 0), { momentum: true }, start)
    expect(pair.js.status).to.equal('success')
    expect(pair.js.path.filter(n => n.chain === true).length).to.equal(2)
    assertIdentical(pair, 'momentum chain course')
    // Every node of the route priced: each hop of a chain pays once.
    const paid = solveBoth(world, new GoalBlock(13, -1, 0), { momentum: true, volumes: [{ cost: 1.25, cells: pair.js.path }] }, start)
    assertExact(paid, 'momentum chain prices')
    expect(paid.js.cost).to.equal(pair.js.cost + 3 * 1.25)
    const off = solveBoth(world, new GoalBlock(13, -1, 0), { parkourExtended: true }, start)
    expect(off.js.status).to.equal('noPath')
    assertIdentical(off, 'momentum chain course, compound only')
  })

  it('momentum: a post field grows the secondary arena identically in both engines', () => {
    const world = new VoxelWorld({ x0: -2, y0: -3, z0: -2, x1: 62, y1: 6, z1: 62 })
    for (let x = 0; x <= 58; x += 2) for (let z = 0; z <= 58; z += 2) world.set(x, 0, z, OAK_FENCE_DRY)
    world.set(0, 0, 0, STONE)
    world.set(43, 0, 41, STONE) // a stone between the posts: stand (43,1,41)
    world.fill(59, 0, 59, 61, 4, 61, STONE) // a 3x3 plateau 3.5 above the posts: unreachable
    const start = { x: 0, y: 1, z: 0 }
    const reach = solveBoth(world, new GoalBlock(43, 1, 41), { momentum: true }, start)
    expect(reach.js.status).to.equal('success')
    assertIdentical(reach, 'post field reach')
    const walled = solveBoth(world, new GoalBlock(60, 5, 60), { momentum: true }, start)
    expect(walled.js.status).to.equal('noPath')
    expect(walled.js.visitedNodes).to.be.greaterThan(4096)
    assertIdentical(walled, 'post field exhaustive')
  })

  const MOM_CASES = Math.max(10, CASES / 2)
  for (let i = 0; i < MOM_CASES; i++) {
    const seed = 9000 + i
    it(`walk world ${i} (seed ${seed}) — allowParkourMomentum identical`, () => {
      const world = genWorld(seed)
      const rand = mulberry32(seed * 17 + 9)
      const gx = 4 + Math.floor(rand() * 18)
      const gz = 4 + Math.floor(rand() * 18)
      world.set(gx, 0, gz, STONE)
      world.fill(gx, 1, gz, gx, 2, gz, AIR)
      assertIdentical(solveBoth(world, new GoalBlock(gx, 1, gz), { momentum: true }), `seed ${seed}`)
    })
  }

  it('goal-type coverage: Near / XZ / Y / GetToBlock identical', () => {
    const world = genWorld(4242)
    world.set(18, 0, 18, STONE)
    world.fill(18, 1, 18, 18, 2, 18, AIR)
    assertIdentical(solveBoth(world, new GoalNear(18, 1, 18, 2)), 'near')
    assertIdentical(solveBoth(world, new GoalXZ(18, 18)), 'xz')
    assertIdentical(solveBoth(world, new GoalY(2)), 'y')
    assertIdentical(solveBoth(world, new GoalGetToBlock(18, 1, 18)), 'getToBlock')
  })

  it('searchRadius slack pruning identical', () => {
    const world = genWorld(999)
    world.set(20, 0, 20, STONE)
    world.fill(20, 1, 20, 20, 2, 20, AIR)
    assertIdentical(solveBoth(world, new GoalBlock(20, 1, 20), { searchRadius: 10 }), 'slack10')
    assertIdentical(solveBoth(world, new GoalBlock(20, 1, 20), { searchRadius: 64 }), 'slack64')
  })

  it('radiusLimited: a searchRadius too tight for the detour says so, in both cores', () => {
    // A wall across the straight line with one gap far to the side.
    const world = new VoxelWorld({ x0: 0, y0: 0, z0: 0, x1: 24, y1: 8, z1: 24 })
    world.fill(0, 0, 0, 24, 0, 24, STONE)
    world.fill(10, 1, 0, 10, 4, 24, STONE)
    world.fill(10, 1, 22, 10, 2, 22, AIR)
    const goal = new GoalBlock(18, 1, 2)
    const open = solveBoth(world, goal, { searchRadius: -1 }, { x: 2, y: 1, z: 2 })
    expect(open.js.status).to.equal('success')
    expect(open.js.radiusLimited).to.equal(false)
    assertIdentical(open, 'unbounded')
    const tight = solveBoth(world, goal, { searchRadius: 2 }, { x: 2, y: 1, z: 2 })
    expect(tight.js.status).to.equal('noPath')
    expect(tight.js.radiusLimited).to.equal(true)
    assertIdentical(tight, 'radius 2')
    const roomy = solveBoth(world, goal, { searchRadius: 200 }, { x: 2, y: 1, z: 2 })
    expect(roomy.js.status).to.equal('success')
    expect(roomy.js.radiusLimited).to.equal(false)
    assertIdentical(roomy, 'radius 200')
    // Sealed room, no radius: exhausted, no flag set.
    const sealed = new VoxelWorld({ x0: 0, y0: 0, z0: 0, x1: 24, y1: 8, z1: 24 })
    sealed.fill(0, 0, 0, 24, 0, 24, STONE)
    sealed.fill(0, 1, 6, 24, 6, 6, STONE)
    const none = solveBoth(sealed, new GoalBlock(4, 1, 12), {}, { x: 2, y: 1, z: 2 })
    expect(none.js.status).to.equal('noPath')
    expect(none.js.radiusLimited).to.equal(false)
    assertIdentical(none, 'sealed')
  })

  it('GoalCompositeAny of coordinate goals identical (incl. nested)', () => {
    const world = genWorld(7777)
    world.set(20, 0, 20, STONE)
    world.fill(20, 1, 20, 20, 2, 20, AIR)
    world.set(4, 0, 20, STONE)
    world.fill(4, 1, 20, 4, 2, 20, AIR)
    const flat = new GoalCompositeAny([new GoalBlock(20, 1, 20), new GoalNear(4, 1, 20, 2)])
    assertIdentical(solveBoth(world, flat), 'compositeAny flat')
    const nested = new GoalCompositeAny([
      new GoalCompositeAny([new GoalBlock(20, 1, 20), new GoalXZ(4, 20)]),
      new GoalGetToBlock(4, 1, 20)
    ])
    assertIdentical(solveBoth(world, nested), 'compositeAny nested')
  })

  it('snapshot residency: repeat solve reuses upload; patches invalidate it', () => {
    const world = genWorld(1234)
    world.set(20, 0, 20, STONE)
    world.fill(20, 1, 20, 20, 2, 20, AIR)
    const bot = makeFakeBot(world)
    const movements = makeOurMovements(bot)
    const lut = lutFor(bot, movements)
    const snap = snapshotFromWorld(world, lut)
    const descriptor = serializeGoal(new GoalBlock(20, 1, 20))!
    const opts = { timeout: 30000, searchRadius: -1, sliceMs: 1e9, cancelFlag: null, onPartial: () => {} }
    const solveWasm = (): RawSolveResult => wasm!.solve(
      { meta: snap.meta, flags: snap.flags, heights: snap.heights, states: null, entityIdx: snap.entityIdx, entityWeight: snap.entityWeight },
      movements.toConfig(), descriptor, { x: 1, y: 1, z: 1 }, null, opts
    )
    const solveJs = (): RawSolveResult => {
      const solver = new Solver(snap, movements.toConfig(), fastEvaluator(descriptor)!, { x: 1, y: 1, z: 1 }, { timeout: 30000, searchRadius: -1 }, null, null)
      let r = solver.compute(1e9)
      while (r.status === 'partial') r = solver.compute(1e9)
      return r
    }

    const r1 = solveWasm()
    assertIdentical({ js: solveJs(), wasm: r1 }, 'residency solve 1')
    const r2 = solveWasm() // same (generation, patchCount) → resident grids reused
    expect(pathKey(r2)).to.equal(pathKey(r1))
    expect(r2.visitedNodes).to.equal(r1.visitedNodes)
    expect(r2.cost).to.equal(r1.cost)

    // Patch a wall in-place across z=10 (one gap at x=2): patchCount bumps,
    // so the resident copy must be refreshed — a stale reuse would keep
    // walking straight through where the wall now stands.
    for (let x = 0; x <= 22; x++) {
      if (x === 2) continue
      for (let y = 1; y <= 4; y++) applySnapshotBlockUpdate(snap, lut, x, y, 10, STONE)
    }
    // Keep the gap and its approach walkable whatever the seed grew there.
    for (let z = 9; z <= 11; z++) {
      applySnapshotBlockUpdate(snap, lut, 2, 0, z, STONE)
      for (let y = 1; y <= 4; y++) applySnapshotBlockUpdate(snap, lut, 2, y, z, AIR)
    }
    const r3 = solveWasm()
    assertIdentical({ js: solveJs(), wasm: r3 }, 'residency after patches')
    expect(pathKey(r3)).to.not.equal(pathKey(r1))
    expect(r3.path.some(n => n.x === 2 && n.z === 10)).to.equal(true, 'patched path must use the x=2 gap')
  })

  it('snapshot residency: alternating snapshots re-upload correctly', () => {
    const seeds = [3100, 3200]
    const scenes = seeds.map(seed => {
      const world = genWorld(seed)
      world.set(18, 0, 18, STONE)
      world.fill(18, 1, 18, 18, 2, 18, AIR)
      const bot = makeFakeBot(world)
      const movements = makeOurMovements(bot)
      const lut = lutFor(bot, movements)
      const snap = snapshotFromWorld(world, lut)
      return { movements, snap }
    })
    const descriptor = serializeGoal(new GoalBlock(18, 1, 18))!
    const opts = { timeout: 30000, searchRadius: -1, sliceMs: 1e9, cancelFlag: null, onPartial: () => {} }
    for (const pick of [0, 1, 0, 1]) {
      const { movements, snap } = scenes[pick]
      const wasmResult = wasm!.solve(
        { meta: snap.meta, flags: snap.flags, heights: snap.heights, states: null, entityIdx: snap.entityIdx, entityWeight: snap.entityWeight },
        movements.toConfig(), descriptor, { x: 1, y: 1, z: 1 }, null, opts
      )
      const solver = new Solver(snap, movements.toConfig(), fastEvaluator(descriptor)!, { x: 1, y: 1, z: 1 }, { timeout: 30000, searchRadius: -1 }, null, null)
      let js = solver.compute(1e9)
      while (js.status === 'partial') js = solver.compute(1e9)
      assertIdentical({ js, wasm: wasmResult }, `alternate scene ${pick}`)
    }
  })

  it('dig residency: fingerprint switch swaps tables, revert restores them', () => {
    // Flat floor with a full-height wall: the only way through is digging.
    const world = new VoxelWorld({ x0: 0, y0: 0, z0: 0, x1: 16, y1: 8, z1: 16 })
    world.fill(0, 0, 0, 16, 0, 16, STONE)
    world.fill(8, 1, 0, 8, 6, 16, STONE)
    const bot = makeFakeBot(world)
    const movements = makeOurMovements(bot, { canDig: true })
    const lut = lutFor(bot, movements)
    const snap = snapshotFromWorld(world, lut, true)
    const digData = computeDigData(bot as never, movements, lut)
    const descriptor = serializeGoal(new GoalBlock(14, 1, 8))!
    const opts = { timeout: 30000, searchRadius: -1, sliceMs: 1e9, cancelFlag: null, onPartial: () => {} }

    const solveWasm = (dig: DigData): RawSolveResult => wasm!.solve(
      { meta: snap.meta, flags: snap.flags, heights: snap.heights, states: snap.states, entityIdx: snap.entityIdx, entityWeight: snap.entityWeight },
      movements.toConfig(), descriptor, { x: 1, y: 1, z: 1 }, dig, opts
    )
    const solveJs = (dig: DigData): RawSolveResult => {
      const digCtx = { data: dig, states: snap.states!, breakExclusion: null }
      const solver = new Solver(snap, movements.toConfig(), fastEvaluator(descriptor)!, { x: 1, y: 1, z: 1 }, { timeout: 30000, searchRadius: -1 }, null, digCtx)
      let r = solver.compute(1e9)
      while (r.status === 'partial') r = solver.compute(1e9)
      return r
    }

    const r1 = solveWasm(digData)
    assertIdentical({ js: solveJs(digData), wasm: r1 }, 'dig normal')
    expect(r1.status).to.equal('success')
    expect(r1.path.some(n => (n.toBreak ?? []).length > 0)).to.equal(true, 'must dig through the wall')

    // Same shape, 2× labor, DIFFERENT fingerprint: the wasm side must swap
    // tables, not reuse the resident cheap ones. (2×, not more: an edge
    // whose dig cost pushes it past upstream's 100-cost move cap becomes
    // ILLEGAL, not expensive — both engines would agree on noPath.)
    const expensive: DigData = {
      fingerprint: digData.fingerprint + ':expensive',
      labor: digData.labor.map(v => v * 2),
      flags: digData.flags
    }
    const r2 = solveWasm(expensive)
    assertIdentical({ js: solveJs(expensive), wasm: r2 }, 'dig expensive')
    expect(r2.status).to.equal('success')
    expect(r2.cost).to.be.greaterThan(r1.cost)

    // Revert to the original fingerprint: results must return to r1 exactly.
    const r3 = solveWasm(digData)
    expect(pathKey(r3)).to.equal(pathKey(r1))
    expect(r3.cost).to.equal(r1.cost)
    expect(r3.visitedNodes).to.equal(r1.visitedNodes)
  })

  for (let i = 0; i < CASES; i++) {
    const seed = 5000 + i
    it(`walk world ${i} (seed ${seed}) with cost volumes - identical, exact costs`, () => {
      const world = genWorld(seed)
      const rand = mulberry32(seed * 7 + 1)
      const gx = 4 + Math.floor(rand() * 18)
      const gz = 4 + Math.floor(rand() * 18)
      world.set(gx, 0, gz, STONE)
      world.fill(gx, 1, gz, gx, 2, gz, AIR)
      assertExact(solveBoth(world, new GoalBlock(gx, 1, gz), { volumes: randomVolumes(seed * 3 + 11) }), `seed ${seed}`)
    })
  }

  for (let i = 0; i < Math.max(10, CASES / 2); i++) {
    const seed = 8000 + i
    it(`ext world ${i} (seed ${seed}) with cost volumes - identical, exact costs`, () => {
      const world = genWorld(seed)
      const rand = mulberry32(seed * 11 + 3)
      const gx = 4 + Math.floor(rand() * 18)
      const gz = 4 + Math.floor(rand() * 18)
      world.set(gx, 0, gz, STONE)
      world.fill(gx, 1, gz, gx, 2, gz, AIR)
      assertExact(solveBoth(world, new GoalBlock(gx, 1, gz), { parkourExtended: true, volumes: randomVolumes(seed * 5 + 7) }), `seed ${seed}`)
    })
  }

  for (let i = 0; i < Math.max(10, CASES / 2); i++) {
    const seed = 9100 + i
    it(`momentum lid world ${i} (seed ${seed}) with cost volumes - identical, exact costs`, () => {
      const world = lidWorld(seed)
      const rand = mulberry32(seed * 13 + 5)
      const gx = 4 + Math.floor(rand() * 18)
      const gz = 4 + Math.floor(rand() * 18)
      world.set(gx, 0, gz, STONE)
      world.fill(gx, 1, gz, gx, 2, gz, AIR)
      assertExact(solveBoth(world, new GoalBlock(gx, 1, gz), { momentum: true, volumes: randomVolumes(seed * 7 + 3) }), `seed ${seed}`)
    })
  }

  // Digging (safeOrBreak never digs a forbidden cell) and momentum search state, with volumes.
  for (let i = 0; i < Math.max(10, CASES / 4); i++) {
    const seed = 6000 + i
    it(`dig world ${i} (seed ${seed}) with cost volumes - identical, exact costs`, () => {
      const world = genWorld(seed)
      const rand = mulberry32(seed * 7 + 1)
      const gx = 4 + Math.floor(rand() * 18)
      const gz = 4 + Math.floor(rand() * 18)
      world.set(gx, 0, gz, STONE)
      world.fill(gx, 1, gz, gx, 2, gz, AIR)
      assertExact(solveBoth(world, new GoalBlock(gx, 1, gz), { canDig: true, volumes: randomVolumes(seed * 3 + 5) }), `seed ${seed}`)
    })
  }

  for (let i = 0; i < Math.max(10, CASES / 4); i++) {
    const seed = 9000 + i
    it(`momentum world ${i} (seed ${seed}) with cost volumes - identical, exact costs`, () => {
      const world = genWorld(seed)
      const rand = mulberry32(seed * 17 + 9)
      const gx = 4 + Math.floor(rand() * 18)
      const gz = 4 + Math.floor(rand() * 18)
      world.set(gx, 0, gz, STONE)
      world.fill(gx, 1, gz, gx, 2, gz, AIR)
      assertExact(solveBoth(world, new GoalBlock(gx, 1, gz), { momentum: true, volumes: randomVolumes(seed * 9 + 1) }), `seed ${seed}`)
    })
  }

  it('the dig and momentum lid volume cases exercise the grid: routes change, momentum flights too, no forbidden cell is dug', () => {
    const digsForbidden = (r: RawSolveResult, g: { data: Uint16Array, meta: BoxMeta }): boolean =>
      r.path.some(n => (n.toBreak ?? []).some(b => volumeAt(g.data, g.meta, b.x, b.y, b.z) === VOL_FORBIDDEN))
    let digChanged = 0
    let digSpared = 0
    for (let i = 0; i < Math.max(10, CASES / 4); i++) {
      const seed = 6000 + i
      const world = genWorld(seed)
      const rand = mulberry32(seed * 7 + 1)
      const gx = 4 + Math.floor(rand() * 18)
      const gz = 4 + Math.floor(rand() * 18)
      world.set(gx, 0, gz, STONE)
      world.fill(gx, 1, gz, gx, 2, gz, AIR)
      const goal = new GoalBlock(gx, 1, gz)
      const plain = solveBoth(world, goal, { canDig: true })
      const vol = solveBoth(world, goal, { canDig: true, volumes: randomVolumes(seed * 3 + 5) })
      const g = vol.grid as { data: Uint16Array, meta: BoxMeta }
      expect(digsForbidden(vol.js, g) || digsForbidden(vol.wasm, g), `seed ${seed} digs a forbidden cell`).to.equal(false)
      if (pathKey(plain.js) !== pathKey(vol.js) || plain.js.cost !== vol.js.cost) digChanged++
      // The plain route's first dug cell forbidden: both cores agree on a route that leaves it standing.
      const dug = plain.js.path.flatMap(n => n.toBreak ?? [])[0]
      if (dug === undefined) continue
      const spared = solveBoth(world, goal, { canDig: true, volumes: [...randomVolumes(seed * 3 + 5), { cost: 'forbidden', cells: [dug] }] })
      assertExact(spared, `seed ${seed} spared`)
      const sg = spared.grid as { data: Uint16Array, meta: BoxMeta }
      expect(digsForbidden(plain.js, sg)).to.equal(true)
      expect(digsForbidden(spared.js, sg) || digsForbidden(spared.wasm, sg), `seed ${seed} digs the spared cell`).to.equal(false)
      digSpared++
    }
    expect(digChanged, 'dig routes the volumes change').to.be.greaterThan(0)
    expect(digSpared, 'plain dig routes whose dug cell is then forbidden').to.be.greaterThan(0)
    let lidChanged = 0
    for (let i = 0; i < Math.max(10, CASES / 2); i++) {
      const seed = 9100 + i
      const world = lidWorld(seed)
      const rand = mulberry32(seed * 13 + 5)
      const gx = 4 + Math.floor(rand() * 18)
      const gz = 4 + Math.floor(rand() * 18)
      world.set(gx, 0, gz, STONE)
      world.fill(gx, 1, gz, gx, 2, gz, AIR)
      const goal = new GoalBlock(gx, 1, gz)
      const plain = solveBoth(world, goal, { momentum: true })
      const vol = solveBoth(world, goal, { momentum: true, volumes: randomVolumes(seed * 7 + 3) })
      if (pathKey(plain.js) !== pathKey(vol.js) || plain.js.cost !== vol.js.cost) lidChanged++
    }
    expect(lidChanged, 'lid routes the volumes change').to.be.greaterThan(0)
    // The random lid worlds have no gaps to fly: a lid tunnel's only route is a flight, so a forbidden gap cell or a
    // forbidden head cell under the lid ends it in both cores.
    let flights = 0
    for (const lid of [TOP_SLAB, TOP_TRAPDOOR, STONE]) {
      for (const gap of [2, 3]) {
        const w = lidTunnel(lid, gap)
        const goal = new GoalBlock(gap + 3, 1, 0)
        const start = { x: 0, y: 1, z: 0 }
        const plain = solveBoth(w, goal, { momentum: true }, start)
        if (plain.js.status !== 'success' || !plain.js.path.some(n => n.parkour === true)) continue
        flights++
        for (const y of [1, 2]) {
          const cut = solveBoth(w, goal, { momentum: true, volumes: [{ cost: 'forbidden', cells: [{ x: 2, y, z: 0 }] }] }, start)
          assertIdentical(cut, `tunnel ${lid} gap ${gap} cell y ${y}`)
          expect(cut.js.status, `tunnel ${lid} gap ${gap} cell y ${y}`).to.equal('noPath')
        }
      }
    }
    expect(flights, 'lid tunnels flown without volumes').to.be.greaterThan(0)
  })

  it('a node pays the larger of its feet and head prices; a forbidden goal is noPath', () => {
    const w = new VoxelWorld({ x0: -3, y0: -3, z0: -3, x1: 8, y1: 7, z1: 7 })
    w.fill(1, 0, 1, 5, 0, 1, STONE)
    const goal = new GoalBlock(5, 1, 1)
    const paid = solveBoth(w, goal, { volumes: [{ cost: 3, cells: [{ x: 5, y: 1, z: 1 }] }, { cost: 101.125, cells: [{ x: 5, y: 2, z: 1 }] }] })
    assertExact(paid, 'price')
    expect(paid.js.cost).to.equal(4 + 101.125)
    const blocked = solveBoth(w, goal, { volumes: [{ cost: 'forbidden', cells: [{ x: 5, y: 1, z: 1 }] }] })
    assertExact(blocked, 'blocked')
    expect(blocked.js.status).to.equal('noPath')
  })

  it('review repairs: y + 2 flight cells, fence-top head, run-up, aimed lines, bounce head - identical', () => {
    const fv = (...cs: Array<[number, number, number]>): CostVolume[] => [{ cost: 'forbidden', cells: cs.map(([x, y, z]) => ({ x, y, z })) }]
    const gap = new VoxelWorld({ x0: -4, y0: -2, z0: -4, x1: 8, y1: 8, z1: 4 })
    gap.set(0, 0, 0, STONE); gap.set(3, 0, 0, STONE)
    const o = { x: 0, y: 1, z: 0 }
    const g1 = solveBoth(gap, new GoalBlock(3, 1, 0), { volumes: fv([1, 3, 0]) }, o)
    assertExact(g1, 'gap y+2'); expect(g1.js.status).to.equal('noPath')
    assertExact(solveBoth(gap, new GoalBlock(3, 1, 0), { parkourExtended: true, volumes: fv([1, 3, 0]) }, o), 'gap y+2 ext')
    assertExact(solveBoth(gap, new GoalBlock(3, 1, 0), { parkourExtended: true, volumes: fv([0, 3, 0]) }, o), 'take-off y+2 ext')
    const fence = new VoxelWorld({ x0: -3, y0: -1, z0: -3, x1: 3, y1: 6, z1: 3 })
    fence.set(0, 0, 0, STONE); fence.set(1, 0, 0, OAK_FENCE_DRY)
    const f1 = solveBoth(fence, new GoalBlock(1, 1, 0), { parkourExtended: true, volumes: fv([1, 3, 0]) }, o)
    assertExact(f1, 'fence head'); expect(f1.js.status).to.equal('noPath')
    const run = new VoxelWorld({ x0: -3, y0: -1, z0: -3, x1: 7, y1: 6, z1: 5 })
    run.set(0, 0, 0, STONE); run.set(-1, 0, 0, STONE); run.set(4, 1, 2, STONE)
    const r0 = solveBoth(run, new GoalBlock(4, 2, 2), { momentum: true }, o)
    expect(r0.js.status).to.equal('success')
    const r1 = solveBoth(run, new GoalBlock(4, 2, 2), { momentum: true, volumes: fv([-1, 1, 0]) }, o)
    assertExact(r1, 'run-up')
    // Without the run-up only a dearer (tight) jump or none is left.
    expect(r1.js.status === 'noPath' || r1.js.cost > r0.js.cost).to.equal(true)
    const aim = new VoxelWorld({ x0: -4, y0: -1, z0: -2, x1: 3, y1: 6, z1: 6 })
    aim.set(0, 0, 0, STONE); aim.set(-1, 0, 3, STONE)
    const a1 = solveBoth(aim, new GoalBlock(-1, 1, 3), { parkourExtended: true, volumes: fv([-1, 1, 1], [-1, 2, 1]) }, o)
    assertExact(a1, 'aimed'); expect(a1.js.status).to.equal('success')
    const bounce = new VoxelWorld({ x0: -4, y0: -3, z0: -4, x1: 8, y1: 12, z1: 8 })
    bounce.fill(0, 0, 0, 0, 5, 0, STONE); bounce.set(1, -1, 0, SLIME); bounce.set(2, 1, 0, STONE_SLAB_BOTTOM)
    for (const y of [5, 6]) {
      assertExact(solveBoth(bounce, new GoalBlock(2, 2, 0), { parkourExtended: true, volumes: fv([2, y, 0]) }, { x: 0, y: 6, z: 0 }), `bounce ${y}`)
    }
  })

  it('cost volumes on the fixed courses: identical, exact costs, and they change the route', () => {
    const world = genWorld(4242)
    world.set(18, 0, 18, STONE)
    world.fill(18, 1, 18, 18, 2, 18, AIR)
    const plain = solveBoth(world, new GoalBlock(18, 1, 18))
    expect(plain.js.status).to.equal('success')
    // Price the plain route's middle node: the priced run pays for it or goes round.
    const mid = plain.js.path[plain.js.path.length >> 1]
    const priced = solveBoth(world, new GoalBlock(18, 1, 18), { volumes: [{ cost: 40, sphere: { center: { x: mid.x + 0.5, y: mid.y + 0.5, z: mid.z + 0.5 }, radius: 1.6 } }] })
    assertExact(priced, 'priced middle')
    expect(priced.js.cost).to.be.greaterThan(plain.js.cost)
    expect(pathKey(priced.js)).to.not.equal(pathKey(plain.js))
    const banned = solveBoth(world, new GoalBlock(18, 1, 18), { volumes: [{ cost: 'forbidden', sphere: { center: { x: mid.x + 0.5, y: mid.y + 0.5, z: mid.z + 0.5 }, radius: 1.6 } }] })
    assertExact(banned, 'forbidden middle')
    for (const n of banned.js.path) expect(Math.hypot(n.x - mid.x, n.y - mid.y, n.z - mid.z) > 1.6 || Math.hypot(n.x - mid.x, n.y + 1 - mid.y, n.z - mid.z) > 1.6).to.equal(true)
    // Deterministic courses with volumes (extended, momentum, bounce).
    const ext = new VoxelWorld({ x0: 0, y0: -2, z0: 0, x1: 12, y1: 8, z1: 12 })
    ext.set(1, 0, 1, STONE); ext.set(3, 0, 2, STONE); ext.set(5, 0, 4, STONE); ext.set(7, 1, 5, STONE); ext.set(9, 0, 6, STONE)
    ext.set(9, 1, 8, LADDER); ext.set(9, 2, 8, LADDER); ext.fill(9, 1, 9, 9, 2, 9, STONE)
    for (const v of [[{ cost: 2.5, box: { min: { x: 3, y: 1, z: 2 }, max: { x: 5, y: 2, z: 4 } } }], [{ cost: 'forbidden', cells: [{ x: 4, y: 1, z: 3 }] }]] as CostVolume[][]) {
      assertExact(solveBoth(ext, new GoalBlock(9, 2, 8), { parkourExtended: true, volumes: v }), `ext course ${JSON.stringify(v)}`)
      assertExact(solveBoth(ext, new GoalBlock(9, 2, 8), { momentum: true, volumes: v }), `ext course momentum ${JSON.stringify(v)}`)
    }
  })

  it('a start inside a forbidden volume walks out; every route forbidden is noPath with the same visited count', () => {
    const world = new VoxelWorld({ x0: 0, y0: 0, z0: 0, x1: 24, y1: 10, z1: 24 })
    world.fill(0, 0, 0, 24, 0, 24, STONE)
    const inside = solveBoth(world, new GoalBlock(12, 1, 12), { volumes: [{ cost: 'forbidden', sphere: { center: { x: 1.5, y: 1.5, z: 1.5 }, radius: 3 } }] })
    expect(inside.js.status).to.equal('success')
    assertExact(inside, 'start inside')
    const sealed = solveBoth(world, new GoalBlock(12, 1, 12), { volumes: [{ cost: 'forbidden', box: { min: { x: 6, y: 0, z: 0 }, max: { x: 6, y: 9, z: 24 } } }] })
    expect(sealed.js.status).to.equal('noPath')
    expect(sealed.js.visitedNodes).to.be.greaterThan(50)
    assertIdentical(sealed, 'sealed')
  })

  it('a forbidden bottom slab keeps out the node standing on it: the feet sink into its cell (both cores)', () => {
    const world = new VoxelWorld({ x0: 0, y0: 0, z0: 0, x1: 24, y1: 10, z1: 24 })
    world.fill(0, 0, 0, 24, 0, 24, STONE)
    world.fill(6, 1, 0, 6, 1, 24, STONE_SLAB_BOTTOM)
    const slab: CostVolume = { cost: 'forbidden', cells: [{ x: 6, y: 1, z: 1 }] }
    const free = solveBoth(world, new GoalBlock(6, 2, 1))
    expect(free.js.status).to.equal('success')
    const onIt = solveBoth(world, new GoalBlock(6, 2, 1), { volumes: [slab] })
    expect(onIt.js.status).to.equal('noPath')
    assertIdentical(onIt, 'on it')
    const across = solveBoth(world, new GoalBlock(10, 1, 1), { volumes: [slab] })
    expect(across.js.status).to.equal('success')
    expect(across.js.path.some(n => n.x === 6 && n.z === 1)).to.equal(false)
    assertExact(across, 'across')
  })

  it('volume residency: a same key reuses the upload, a new key re-uploads, no volume clears it', () => {
    const world = genWorld(1234)
    world.set(20, 0, 20, STONE)
    world.fill(20, 1, 20, 20, 2, 20, AIR)
    const bot = makeFakeBot(world)
    const movements = makeOurMovements(bot)
    const lut = lutFor(bot, movements)
    const snap = snapshotFromWorld(world, lut)
    const descriptor = serializeGoal(new GoalBlock(20, 1, 20))!
    const start = { x: 1, y: 1, z: 1 }
    const opts = { timeout: 30000, searchRadius: -1, sliceMs: 1e9, cancelFlag: null, onPartial: () => {} }
    const solveWasm = (volume: Uint16Array | null, volumeKey: string): RawSolveResult => wasm!.solve(
      { meta: snap.meta, flags: snap.flags, heights: snap.heights, states: null, entityIdx: snap.entityIdx, entityWeight: snap.entityWeight, volume, volumeKey },
      movements.toConfig(), descriptor, start, null, opts
    )
    const solveJs = (volume: Uint16Array | null): RawSolveResult => {
      snap.volume = volume
      const solver = new Solver(snap, movements.toConfig(), fastEvaluator(descriptor)!, start, { timeout: 30000, searchRadius: -1 }, null, null)
      let r = solver.compute(1e9)
      while (r.status === 'partial') r = solver.compute(1e9)
      snap.volume = null
      return r
    }
    const plain = solveWasm(null, '')
    const mid = plain.path[plain.path.length >> 1]
    const wall = rasterizeVolumes(snap.meta, [{ cost: 'forbidden', sphere: { center: { x: mid.x + 0.5, y: mid.y + 0.5, z: mid.z + 0.5 }, radius: 2.2 } }], { start })!
    const r1 = solveWasm(wall.data, wall.key)
    assertExact({ js: solveJs(wall.data), wasm: r1 }, 'volume 1')
    expect(pathKey(r1)).to.not.equal(pathKey(plain))
    // Same key, grid changed behind it: the resident copy is used (proof of reuse).
    const edited = wall.data.slice()
    edited.fill(0)
    const r2 = solveWasm(edited, wall.key)
    expect(pathKey(r2)).to.equal(pathKey(r1))
    // A new key uploads the edited (empty) grid.
    const r3 = solveWasm(edited, wall.key + ':2')
    expect(pathKey(r3)).to.equal(pathKey(plain))
    // Back to the wall, then no volume: the plain path again.
    expect(pathKey(solveWasm(wall.data, wall.key))).to.equal(pathKey(r1))
    const r4 = solveWasm(null, '')
    expect(pathKey(r4)).to.equal(pathKey(plain))
    expect(r4.visitedNodes).to.equal(plain.visitedNodes)
    // A keyless grid uploads every time.
    expect(pathKey(solveWasm(wall.data, ''))).to.equal(pathKey(r1))
    expect(pathKey(solveWasm(edited, ''))).to.equal(pathKey(plain))
    expect(() => solveWasm(new Uint16Array(5), 'short')).to.throw(/volume grid has 5 cells/)
    expect(pathKey(solveWasm(null, ''))).to.equal(pathKey(plain))
  })

  it('entities: a cell listed twice uses its last weight in both cores (a ban after an entity bans)', () => {
    // A one-wide bridge: the cell (6,1,4) is the only way.
    const world = new VoxelWorld({ x0: 0, y0: 0, z0: 0, x1: 16, y1: 6, z1: 8 })
    world.fill(0, 0, 4, 16, 0, 4, STONE)
    const goal = new GoalBlock(12, 1, 4)
    const start = { x: 2, y: 1, z: 4 }
    const cell = { x: 6, y: 1, z: 4 }
    // Weight 1, then BAN_WEIGHT on the same cell: banned (last wins).
    const pair = solveBoth(world, goal, { entities: [[cell, 1], [cell, 200]] }, start)
    expect(pair.js.status).to.equal('noPath')
    assertExact(pair, 'entity then ban')
    // The other order: the ban is lifted to weight 1, both cores walk through and pay 1.
    const plain = solveBoth(world, goal, {}, start)
    const lifted = solveBoth(world, goal, { entities: [[cell, 200], [cell, 1]] }, start)
    expect(lifted.js.status).to.equal('success')
    expect(lifted.js.cost).to.equal(plain.js.cost + 1)
    assertExact(lifted, 'ban then entity')
  })

  it('entities: boxes of changing size, with and without entities, keep the lookup exact', () => {
    // The bitset grows only; a smaller box must not see a larger box's stale bits.
    const goal = new GoalBlock(12, 1, 4)
    const start = { x: 2, y: 1, z: 4 }
    const cell = { x: 6, y: 1, z: 4 }
    for (const [x1, ents] of [[40, true], [16, false], [80, true], [16, true], [24, false], [16, false]] as Array<[number, boolean]>) {
      const world = new VoxelWorld({ x0: 0, y0: 0, z0: 0, x1, y1: 6, z1: 8 })
      world.fill(0, 0, 4, x1, 0, 4, STONE)
      const far = { x: x1 - 1, y: 1, z: 4 }
      const pair = solveBoth(world, goal, ents ? { entities: [[far, 200], [cell, 3]] } : {}, start)
      assertExact(pair, `x1 ${x1} entities ${String(ents)}`)
      expect(pair.js.status).to.equal('success')
    }
  })

  for (let i = 0; i < Math.max(10, CASES / 2); i++) {
    const seed = 7100 + i
    it(`entity world ${i} (seed ${seed}): random entity lists with repeats and bans identical`, () => {
      const world = genWorld(seed)
      const rand = mulberry32(seed * 19 + 7)
      const gx = 4 + Math.floor(rand() * 18)
      const gz = 4 + Math.floor(rand() * 18)
      world.set(gx, 0, gz, STONE)
      world.fill(gx, 1, gz, gx, 2, gz, AIR)
      const entities: Array<[Cell, number]> = []
      const n = 20 + Math.floor(rand() * 300)
      for (let k = 0; k < n; k++) {
        const c = entities.length > 0 && rand() < 0.3
          ? entities[Math.floor(rand() * entities.length)][0]
          : { x: Math.floor(rand() * 23), y: 1 + Math.floor(rand() * 3), z: Math.floor(rand() * 23) }
        entities.push([c, rand() < 0.25 ? 200 : 1 + Math.floor(rand() * 3)])
      }
      assertExact(solveBoth(world, new GoalBlock(gx, 1, gz), { entities, parkourExtended: (seed & 1) === 1 }), `seed ${seed}`)
    })
  }

  it('walled goal noPath identical (boundary + visited parity)', () => {
    const world = new VoxelWorld({ x0: 0, y0: 0, z0: 0, x1: 24, y1: 10, z1: 24 })
    world.fill(0, 0, 0, 24, 0, 24, STONE)
    world.fill(14, 1, 14, 22, 4, 22, STONE)
    world.fill(17, 1, 17, 19, 3, 19, AIR)
    world.fill(0, 1, 0, 2, 3, 2, AIR)
    assertIdentical(solveBoth(world, new GoalBlock(18, 1, 18)), 'walled')
  })
})
