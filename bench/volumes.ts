// Feature bench: keeping out of a box with an exclusionAreasStep callback (main thread) against costVolumes (worker,
// wasm core), side by side in one process on the same world. Build first (npm run build), then:
//   npx tsx bench/volumes.ts            PF_BENCH_N=30 for more rounds
import { performance } from 'node:perf_hooks'
import { existsSync } from 'node:fs'
import { join, dirname } from 'node:path'
import { fileURLToPath } from 'node:url'
import { Vec3 } from 'vec3'
import { createPathfinder } from '../src/plugin.js'
import { Movements } from '../src/movements.js'
import { GoalBlock } from '../src/goals.js'
import { rasterizeVolumes } from '../src/volumes.js'
import type { CostVolume } from '../src/volumes.js'
import type { Pathfinder } from '../src/api.js'
import type { PathfinderOptions } from '../src/types.js'
import { VoxelWorld, STONE, DIRT, applyProfile } from '../test/helpers/voxelWorld.js'
import { makeDriveableBot, makeFakePhysics } from '../test/helpers/fakeBot.js'

const N = Number(process.env.PF_BENCH_N ?? 15)
const workerEntry = join(dirname(fileURLToPath(import.meta.url)), '..', 'dist', 'esm', 'worker', 'entry.js')
if (!existsSync(workerEntry)) throw new Error('build first: npm run build')

function mulberry32 (seed: number): () => number {
  let a = seed >>> 0
  return () => {
    a = (a + 0x6D2B79F5) | 0
    let t = Math.imul(a ^ (a >>> 15), 1 | a)
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296
  }
}

interface Scene { name: string, half: number, goal: GoalBlock, box: { min: { x: number, y: number, z: number }, max: { x: number, y: number, z: number } } }
const scenes: Scene[] = [
  { name: 'a 32-block route around a 13 x 5 x 29 box', half: 48, goal: new GoalBlock(32, 0, 0), box: { min: { x: 8, y: -1, z: -14 }, max: { x: 20, y: 3, z: 14 } } },
  { name: 'an 80-block route around a 21 x 5 x 61 box', half: 96, goal: new GoalBlock(80, 0, 0), box: { min: { x: 20, y: -1, z: -30 }, max: { x: 40, y: 3, z: 30 } } }
]

/** A floor with scattered pillars; the box to keep out of sits across the straight line. */
function world (half: number): VoxelWorld {
  const w = new VoxelWorld({ x0: -half, y0: -12, z0: -half, x1: half, y1: 12, z1: half })
  w.fill(-half, -1, -half, half, -1, half, STONE)
  const rand = mulberry32(7)
  for (let x = -half + 8; x <= half - 8; x++) {
    for (let z = -half + 8; z <= half - 8; z++) if ((Math.abs(x) > 2 || Math.abs(z) > 2) && rand() < 0.08) w.fill(x, 0, z, x, 1, z, DIRT)
  }
  return w
}

function setup (half: number, opts: PathfinderOptions): Pathfinder {
  const w = world(half)
  const bot = makeDriveableBot(w, new Vec3(0.5, 0, 0.5))
  bot.loadPlugin(createPathfinder({ physicsFactory: () => makeFakePhysics(w, bot), ...opts }) as unknown as (b: unknown) => void)
  const pf = (bot as unknown as { pathfinder: Pathfinder }).pathfinder
  pf.setMovements(applyProfile(new Movements(bot as never) as never) as unknown as Movements)
  return pf
}

interface Out { time: number, nodes: number, status: string, len: number }
const median = (a: number[]): number => { const s = [...a].sort((x, y) => x - y); return s[Math.floor(s.length / 2)] }
// The worker is unref'd: keep the process alive while it searches.
setInterval(() => {}, 1000)

for (const sc of scenes) {
  const { box } = sc
  const inBox = (p: { x: number, y: number, z: number }): boolean =>
    p.x >= box.min.x && p.x <= box.max.x && p.y >= box.min.y && p.y <= box.max.y && p.z >= box.min.z && p.z <= box.max.z
  const volumes: CostVolume[] = [{ cost: 'forbidden', box }]
  const worker = { useWorkerThreads: true, workerEntryPath: workerEntry, core: 'wasm' as const }
  const plainWasm = setup(sc.half, worker)
  const volWasm = setup(sc.half, worker)
  const callback = setup(sc.half, { useWorkerThreads: false })
  callback.movements.exclusionAreasStep = [(block) => inBox((block as unknown as { position: Vec3 }).position) ? 1000 : 0]
  const volJs = setup(sc.half, { useWorkerThreads: false })
  const query = async (pf: Pathfinder, cv?: CostVolume[]): Promise<Out> => {
    const r = await pf.computePath(sc.goal, cv !== undefined ? { costVolumes: cv } : {})
    return { time: r.time, nodes: r.visitedNodes, status: r.status, len: r.path.length }
  }
  const runs: Array<{ name: string, run: () => Promise<Out> }> = [
    { name: 'plain, worker wasm', run: async () => await query(plainWasm) },
    { name: 'exclusionAreasStep, main thread', run: async () => await query(callback) },
    { name: 'costVolumes, worker wasm', run: async () => await query(volWasm, volumes) },
    { name: 'costVolumes, main thread JS', run: async () => await query(volJs, volumes) }
  ]
  // Warm: the worker answers with js until its wasm core loads.
  for (let i = 0; i < 20; i++) {
    for (const r of runs) await r.run()
    await new Promise(resolve => setTimeout(resolve, 25))
  }
  const wall: number[][] = runs.map(() => [])
  const search: number[][] = runs.map(() => [])
  const last: Out[] = []
  for (let i = 0; i < N; i++) {
    // Rotate the order each round so no run always goes first.
    for (let k = 0; k < runs.length; k++) {
      const j = (k + i) % runs.length
      const t0 = performance.now()
      const r = await runs[j].run()
      wall[j].push(performance.now() - t0)
      search[j].push(r.time)
      last[j] = r
    }
  }
  const baseWall = median(wall[1])
  const baseSearch = median(search[1])
  console.log(`computePath, ${sc.name}, ${N} rounds, medians (ratios against the callback)`)
  for (const [j, r] of runs.entries()) {
    console.log(`  ${r.name.padEnd(32)} wall ${median(wall[j]).toFixed(1).padStart(6)} ms x${(median(wall[j]) / baseWall).toFixed(2)}  ` +
      `search ${median(search[j]).toFixed(1).padStart(6)} ms x${(median(search[j]) / baseSearch).toFixed(3)}  ${last[j].status}, ${last[j].nodes} nodes, ${last[j].len} steps`)
  }
}
const volumes: CostVolume[] = [{ cost: 'forbidden', box: scenes[1].box }]
const t0 = performance.now()
const meta = { x0: -60, y0: -20, z0: -60, w: 121, h: 41, l: 121 }
for (let i = 0; i < 20; i++) rasterizeVolumes(meta, [...volumes, { cost: 8, sphere: { center: { x: 0, y: 0, z: 0 }, radius: 8 } }])
console.log(`rasterize box + r=8 sphere over ${meta.w * meta.h * meta.l} cells: ${((performance.now() - t0) / 20).toFixed(2)} ms`)
process.exit(0)
