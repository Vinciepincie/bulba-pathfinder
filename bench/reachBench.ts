// pf.reachable's core vs one probe per target, side by side in one process on a resident snapshot.
//   npx tsx bench/reachBench.ts            (PF_REACH_ROUNDS=15)
// Cases: 16 reachable targets (reach A*, reach exact) vs 16 probes; N targets in sealed pens vs N probes (N floods).
import { performance } from 'node:perf_hooks'
import { WasmSolver } from '../src/wasm/wasmSolver.js'
import { Solver } from '../src/solver.js'
import { ReachEvaluator, targetLeaves } from '../src/reachEval.js'
import { fastEvaluator } from '../src/fastEvaluator.js'
import { serializeGoal } from '../src/goalSerde.js'
import { GoalBlock } from '../src/goals.js'
import type { GoalDescriptor } from '../src/types.js'
import { VoxelWorld, STONE, DIRT, OAK_LEAVES, AIR, makeFakeBot, makeOurMovements, lutFor, snapshotFromWorld } from '../test/helpers/voxelWorld.js'

function mulberry32 (a: number): () => number {
  return () => {
    a |= 0; a = a + 0x6D2B79F5 | 0
    let t = Math.imul(a ^ a >>> 15, 1 | a)
    t = t + Math.imul(t ^ t >>> 7, 61 | t) ^ t
    return ((t ^ t >>> 14) >>> 0) / 4294967296
  }
}

const N = 119
const world = new VoxelWorld({ x0: 0, y0: 0, z0: 0, x1: N, y1: 15, z1: N })
world.fill(0, 0, 0, N, 0, N, STONE)
const rand = mulberry32(42)
for (let x = 0; x <= N; x++) {
  for (let z = 0; z <= N; z++) {
    const r = rand()
    if (r < 0.16) world.fill(x, 1, z, x, 1 + Math.floor(rand() * 3), z, rand() < 0.6 ? STONE : DIRT)
    else if (r < 0.2) world.set(x, 1, z, OAK_LEAVES)
  }
}
world.fill(0, 1, 0, 2, 3, 2, AIR)
// Sealed pens (walls 4 high, roofed) for unreachable targets.
const pens: Array<[number, number]> = []
for (let i = 0; i < 16; i++) {
  const px = 10 + (i % 4) * 27
  const pz = 20 + Math.floor(i / 4) * 27
  world.fill(px - 2, 1, pz - 2, px + 2, 5, pz + 2, STONE)
  world.fill(px - 1, 1, pz - 1, px + 1, 4, pz + 1, AIR)
  pens.push([px, pz])
}
const bot = makeFakeBot(world)
const movements = makeOurMovements(bot)
const snap = snapshotFromWorld(world, lutFor(bot, movements))
const cfg = movements.toConfig()
const start = { x: 1, y: 1, z: 1 }
const input = {
  meta: snap.meta, flags: snap.flags, heights: snap.heights, states: null, special: snap.special, thin: snap.thin,
  entityIdx: new Int32Array(0), entityWeight: new Int32Array(0)
}
const wasm = await WasmSolver.create()
if (wasm === null) throw new Error('no wasm')

/** 16 open floor cells, spread over the world. */
const open: GoalBlock[] = []
const tr = mulberry32(5)
while (open.length < 16) {
  const x = 4 + Math.floor(tr() * 112)
  const z = 4 + Math.floor(tr() * 112)
  if (world.stateAt(x, 1, z) !== AIR || world.stateAt(x, 2, z) !== AIR || world.stateAt(x, 0, z) !== STONE) continue
  if (pens.some(([px, pz]) => Math.abs(px - x) <= 3 && Math.abs(pz - z) <= 3)) continue
  open.push(new GoalBlock(x, 1, z))
}
const walled = (n: number): GoalBlock[] => pens.slice(0, n).map(([px, pz]) => new GoalBlock(px, 1, pz))
const desc = (gs: GoalBlock[]): GoalDescriptor[] => gs.map(g => serializeGoal(g)!)

function probesWasm (gs: GoalBlock[]): number {
  let visited = 0
  for (const d of desc(gs)) visited += wasm!.solve(input, cfg, d, start, null, { timeout: 60000, searchRadius: -1, sliceMs: 1e9, cancelFlag: null, onPartial: () => {} }).visitedNodes
  return visited
}
function reachWasm (gs: GoalBlock[], exact: boolean): number {
  return wasm!.solveReach(input, cfg, desc(gs), start, null, { timeout: 60000, exact, maxCost: -1, cancelFlag: null }).visitedNodes
}
function probesJs (gs: GoalBlock[]): number {
  let visited = 0
  for (const d of desc(gs)) {
    const s = new Solver(snap, cfg, fastEvaluator(d)!, start, { timeout: 60000, searchRadius: -1 })
    let r = s.compute(1e9)
    while (r.status === 'partial') r = s.compute(1e9)
    visited += r.visitedNodes
  }
  return visited
}
function reachJs (gs: GoalBlock[], exact: boolean): number {
  const ev = new ReachEvaluator(desc(gs).map(d => targetLeaves(null, d, null)), { exact })
  const s = new Solver(snap, cfg, ev, start, { timeout: 60000, searchRadius: -1 })
  let r = s.computeReach(1e9)
  while (r.status === 'partial') r = s.computeReach(1e9)
  return r.visitedNodes
}

const ROUNDS = Number(process.env.PF_REACH_ROUNDS ?? 15)
function median (a: number[]): number {
  const s = a.slice().sort((x, y) => x - y)
  return s[Math.floor(s.length / 2)]
}
function compare (label: string, fns: Record<string, () => number>, rounds = ROUNDS): void {
  const names = Object.keys(fns)
  const ms: Record<string, number[]> = Object.fromEntries(names.map(n => [n, []]))
  const visited: Record<string, number> = {}
  for (const n of names) visited[n] = fns[n]() // warm-up
  for (let r = 0; r < rounds; r++) {
    const order = r % 2 === 0 ? names : names.slice().reverse()
    for (const n of order) {
      const t0 = performance.now()
      fns[n]()
      ms[n].push(performance.now() - t0)
    }
  }
  const base = median(ms[names[0]])
  console.log(`\n${label}`)
  for (const n of names) {
    const m = median(ms[n])
    console.log(`  ${n.padEnd(22)} ${m.toFixed(2).padStart(9)} ms  ratio ${(m / base).toFixed(3)}  visited ${visited[n]}`)
  }
}

compare('wasm: 16 reachable targets', {
  '16 probes': () => probesWasm(open),
  'reach A*': () => reachWasm(open, false),
  'reach exact': () => reachWasm(open, true)
})
for (const n of [1, 4, 16]) {
  compare(`wasm: ${n} walled targets`, {
    [`${n} probes`]: () => probesWasm(walled(n)),
    'reach A*': () => reachWasm(walled(n), false),
    'reach exact': () => reachWasm(walled(n), true)
  })
}
compare('JS: 16 reachable targets', {
  '16 probes': () => probesJs(open),
  'reach A*': () => reachJs(open, false),
  'reach exact': () => reachJs(open, true)
}, Math.max(3, Math.floor(ROUNDS / 3)))
compare('JS: 16 walled targets', {
  '16 probes': () => probesJs(walled(16)),
  'reach A*': () => reachJs(walled(16), false)
}, Math.max(3, Math.floor(ROUNDS / 3)))
