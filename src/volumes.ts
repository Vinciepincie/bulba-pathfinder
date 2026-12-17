// Cost volumes: shapes the planner prices or keeps out of, rasterized into one u16 per snapshot cell.
// Both cores read the grid (volumeGrid.ts encoding); painting is in list order.
import { createHash } from 'node:crypto'
import type { SnapshotMeta } from './types.js'
import { VOL_FORBIDDEN, VOL_SCALE, VOL_MAX } from './volumeGrid.js'

export interface XYZ { x: number, y: number, z: number }

export type CostVolumeShape =
  /** Cells from min to max, both included (coordinates floored). */
  | { box: { min: XYZ, max: XYZ } }
  /** Cells whose centre (x + .5, y + .5, z + .5) lies inside. */
  | { sphere: { center: XYZ, radius: number } }
  /** Vertical: cell centre within radius horizontally, cell overlapping [base.y, base.y + height). */
  | { cylinder: { base: XYZ, radius: number, height: number } }
  /** Swept sphere from `from` to `to`, e.g. a mob's predicted track (cell-centre rule). */
  | { capsule: { from: XYZ, to: XYZ, radius: number } }
  | { cells: ReadonlyArray<XYZ> }

export type CostVolume = {
  /** Added once per path node whose feet or head cell is inside (the larger of the two), 0..255.99.
   *  'forbidden': no node and no move enters it. 'clear': cells are free again (painted in list order). */
  cost: number | 'forbidden' | 'clear'
  /** For a forbidden volume containing the search start (feet or head cell): its cost for that search
   *  instead. Default 100, so the bot can always walk out. */
  whenInside?: number
  id?: string
} & CostVolumeShape

export type CostVolumes = ReadonlyArray<CostVolume>

/** A rasterized volume list over one snapshot box. */
export interface VolumeGrid {
  /** One value per snapshot cell (flags index), on a SharedArrayBuffer. */
  data: Uint16Array
  /** Content key: same box, list and softened start give the same key. */
  key: string
  hasForbidden: boolean
}

export class InvalidCostVolumeError extends RangeError {
  readonly code = 'invalid_cost_volume'
  readonly index: number
  readonly id: string | undefined
  constructor (message: string, index: number, id: string | undefined) {
    super(message)
    this.name = 'InvalidCostVolume'
    this.index = index
    this.id = id
  }
}

const DEFAULT_WHEN_INSIDE = 100

const Kind = { Box: 0, Sphere: 1, Cylinder: 2, Capsule: 3, Cells: 4 } as const
const Mode = { Add: 0, Forbid: 1, Clear: 2 } as const
type KindT = typeof Kind[keyof typeof Kind]
type ModeT = typeof Mode[keyof typeof Mode]

/** A validated volume: integer cell bounds plus shape parameters. */
interface Compiled {
  kind: KindT
  mode: ModeT
  /** Quantized cost (Add) or quantized whenInside (Forbid). */
  v: number
  soft: number
  /** Inclusive cell bounds. */
  x0: number, y0: number, z0: number, x1: number, y1: number, z1: number
  /** Shape numbers: sphere cx cy cz r2; cylinder bx by bz r2 top; capsule ax ay az dx dy dz len2 r2. */
  p: number[]
  /** Floored cells (x, y, z triples) of a cells volume. */
  cells: Int32Array | null
}

function quantize (cost: number): number {
  const v = Math.round(cost * VOL_SCALE)
  return v > VOL_MAX ? VOL_MAX : v
}

function compile (vol: CostVolume, index: number): Compiled {
  const id = vol !== null && typeof vol === 'object' && typeof vol.id === 'string' ? vol.id : undefined
  const fail = (why: string): never => {
    throw new InvalidCostVolumeError(`cost volume ${id !== undefined ? `'${id}'` : `#${index}`}: ${why}`, index, id)
  }
  if (vol === null || typeof vol !== 'object') fail('not an object')
  const num = (v: unknown, what: string): number => {
    if (typeof v !== 'number' || !Number.isFinite(v)) fail(`${what} must be a finite number`)
    return v as number
  }
  const pt = (v: unknown, what: string): XYZ => {
    if (v === null || typeof v !== 'object') fail(`${what} must be {x, y, z}`)
    const o = v as XYZ
    return { x: num(o.x, `${what}.x`), y: num(o.y, `${what}.y`), z: num(o.z, `${what}.z`) }
  }
  const radius = (v: unknown, what: string): number => {
    const r = num(v, what)
    if (r <= 0) fail(`${what} must be > 0`)
    return r
  }
  let mode: ModeT
  let v = 0
  if (vol.cost === 'forbidden') {
    mode = Mode.Forbid
    let w = DEFAULT_WHEN_INSIDE
    if (vol.whenInside !== undefined) {
      w = num(vol.whenInside, 'whenInside')
      if (w < 0) fail('whenInside must be >= 0')
    }
    v = quantize(w)
  } else if (vol.cost === 'clear') {
    mode = Mode.Clear
  } else {
    const c = num(vol.cost, 'cost')
    if (c < 0) fail('cost must be >= 0')
    mode = Mode.Add
    v = quantize(c)
  }
  if (vol.whenInside !== undefined && mode !== Mode.Forbid) num(vol.whenInside, 'whenInside')
  const shapes = ['box', 'sphere', 'cylinder', 'capsule', 'cells'].filter(k => (vol as Record<string, unknown>)[k] !== undefined)
  if (shapes.length !== 1) fail(shapes.length === 0 ? 'no shape (box, sphere, cylinder, capsule or cells)' : `several shapes (${shapes.join(', ')})`)
  const out: Compiled = { kind: Kind.Box, mode, v, soft: 0, x0: 0, y0: 0, z0: 0, x1: -1, y1: -1, z1: -1, p: [], cells: null }
  // Cells whose centre c + .5 lies in [lo, hi].
  const centreLo = (lo: number): number => Math.ceil(lo - 0.5)
  const centreHi = (hi: number): number => Math.floor(hi - 0.5)
  if ('box' in vol && vol.box !== undefined) {
    const b = vol.box as { min: XYZ, max: XYZ }
    if (b === null || typeof b !== 'object') fail('box must be {min, max}')
    const lo = pt(b.min, 'box.min')
    const hi = pt(b.max, 'box.max')
    out.x0 = Math.floor(lo.x); out.y0 = Math.floor(lo.y); out.z0 = Math.floor(lo.z)
    out.x1 = Math.floor(hi.x); out.y1 = Math.floor(hi.y); out.z1 = Math.floor(hi.z)
    if (out.x1 < out.x0 || out.y1 < out.y0 || out.z1 < out.z0) fail('box.max is below box.min')
  } else if ('sphere' in vol && vol.sphere !== undefined) {
    const s = vol.sphere as { center: XYZ, radius: number }
    if (s === null || typeof s !== 'object') fail('sphere must be {center, radius}')
    const c = pt(s.center, 'sphere.center')
    const r = radius(s.radius, 'sphere.radius')
    out.kind = Kind.Sphere
    out.p = [c.x, c.y, c.z, r * r]
    out.x0 = centreLo(c.x - r); out.y0 = centreLo(c.y - r); out.z0 = centreLo(c.z - r)
    out.x1 = centreHi(c.x + r); out.y1 = centreHi(c.y + r); out.z1 = centreHi(c.z + r)
  } else if ('cylinder' in vol && vol.cylinder !== undefined) {
    const s = vol.cylinder as { base: XYZ, radius: number, height: number }
    if (s === null || typeof s !== 'object') fail('cylinder must be {base, radius, height}')
    const b = pt(s.base, 'cylinder.base')
    const r = radius(s.radius, 'cylinder.radius')
    const h = radius(s.height, 'cylinder.height')
    out.kind = Kind.Cylinder
    out.p = [b.x, b.y, b.z, r * r, b.y + h]
    out.x0 = centreLo(b.x - r); out.z0 = centreLo(b.z - r)
    out.x1 = centreHi(b.x + r); out.z1 = centreHi(b.z + r)
    out.y0 = Math.floor(b.y); out.y1 = Math.ceil(b.y + h) - 1
  } else if ('capsule' in vol && vol.capsule !== undefined) {
    const s = vol.capsule as { from: XYZ, to: XYZ, radius: number }
    if (s === null || typeof s !== 'object') fail('capsule must be {from, to, radius}')
    const a = pt(s.from, 'capsule.from')
    const b = pt(s.to, 'capsule.to')
    const r = radius(s.radius, 'capsule.radius')
    const dx = b.x - a.x
    const dy = b.y - a.y
    const dz = b.z - a.z
    out.kind = Kind.Capsule
    out.p = [a.x, a.y, a.z, dx, dy, dz, dx * dx + dy * dy + dz * dz, r * r]
    out.x0 = centreLo(Math.min(a.x, b.x) - r); out.y0 = centreLo(Math.min(a.y, b.y) - r); out.z0 = centreLo(Math.min(a.z, b.z) - r)
    out.x1 = centreHi(Math.max(a.x, b.x) + r); out.y1 = centreHi(Math.max(a.y, b.y) + r); out.z1 = centreHi(Math.max(a.z, b.z) + r)
  } else {
    const list = (vol as { cells: ReadonlyArray<XYZ> }).cells
    if (!Array.isArray(list)) fail('cells must be an array of {x, y, z}')
    const cells = new Int32Array(list.length * 3)
    for (let i = 0; i < list.length; i++) {
      const c = pt(list[i], `cells[${i}]`)
      cells[i * 3] = Math.floor(c.x)
      cells[i * 3 + 1] = Math.floor(c.y)
      cells[i * 3 + 2] = Math.floor(c.z)
    }
    out.kind = Kind.Cells
    out.cells = cells
  }
  return out
}

/** Whether integer cell (x, y, z) is in the shape. */
function inside (c: Compiled, x: number, y: number, z: number): boolean {
  const p = c.p
  switch (c.kind) {
    case Kind.Box:
      return x >= c.x0 && x <= c.x1 && y >= c.y0 && y <= c.y1 && z >= c.z0 && z <= c.z1
    case Kind.Sphere: {
      const dx = x + 0.5 - p[0]
      const dy = y + 0.5 - p[1]
      const dz = z + 0.5 - p[2]
      return dx * dx + dy * dy + dz * dz <= p[3]
    }
    case Kind.Cylinder: {
      if (y + 1 <= p[1] || y >= p[4]) return false
      const dx = x + 0.5 - p[0]
      const dz = z + 0.5 - p[2]
      return dx * dx + dz * dz <= p[3]
    }
    case Kind.Capsule: {
      const qx = x + 0.5 - p[0]
      const qy = y + 0.5 - p[1]
      const qz = z + 0.5 - p[2]
      let t = p[6] > 0 ? (qx * p[3] + qy * p[4] + qz * p[5]) / p[6] : 0
      t = t < 0 ? 0 : t > 1 ? 1 : t
      const ex = qx - t * p[3]
      const ey = qy - t * p[4]
      const ez = qz - t * p[5]
      return ex * ex + ey * ey + ez * ez <= p[7]
    }
    default: {
      const cs = c.cells as Int32Array
      for (let i = 0; i < cs.length; i += 3) if (cs[i] === x && cs[i + 1] === y && cs[i + 2] === z) return true
      return false
    }
  }
}

/** Validate a volume list and return a deep copy of plain data. Throws InvalidCostVolumeError. */
export function normalizeVolumes (list: CostVolumes | null | undefined, indexBase = 0): CostVolume[] {
  if (list == null) return []
  if (!Array.isArray(list)) throw new InvalidCostVolumeError('cost volumes must be an array', indexBase, undefined)
  const out: CostVolume[] = []
  for (let i = 0; i < list.length; i++) {
    const v = list[i]
    compile(v, indexBase + i)
    const copy: Record<string, unknown> = { cost: v.cost }
    if (v.whenInside !== undefined) copy.whenInside = v.whenInside
    if (v.id !== undefined) copy.id = v.id
    const p = (o: XYZ): XYZ => ({ x: o.x, y: o.y, z: o.z })
    if ('box' in v && v.box !== undefined) copy.box = { min: p(v.box.min), max: p(v.box.max) }
    else if ('sphere' in v && v.sphere !== undefined) copy.sphere = { center: p(v.sphere.center), radius: v.sphere.radius }
    else if ('cylinder' in v && v.cylinder !== undefined) copy.cylinder = { base: p(v.cylinder.base), radius: v.cylinder.radius, height: v.cylinder.height }
    else if ('capsule' in v && v.capsule !== undefined) copy.capsule = { from: p(v.capsule.from), to: p(v.capsule.to), radius: v.capsule.radius }
    else copy.cells = (v as { cells: ReadonlyArray<XYZ> }).cells.map(p)
    out.push(copy as CostVolume)
  }
  return out
}

type BoxMeta = Pick<SnapshotMeta, 'x0' | 'y0' | 'z0' | 'w' | 'h' | 'l'>

export interface RasterizeOptions {
  /** The search start (feet cell): a forbidden volume containing its feet or head cell costs whenInside instead. */
  start?: XYZ | null
}

/**
 * Paint `list` over the snapshot box in list order. Costs add (saturating at 255.99), 'forbidden'
 * is sticky against later costs, 'clear' zeroes. Null when nothing inside the box is non-zero.
 */
export function rasterizeVolumes (meta: BoxMeta, list: CostVolumes | null | undefined, opts: RasterizeOptions = {}): VolumeGrid | null {
  if (list == null || list.length === 0) return null
  const comp = list.map((v, i) => compile(v, i))
  const start = opts.start ?? null
  const sx = start !== null ? Math.floor(start.x) : 0
  const sy = start !== null ? Math.floor(start.y) : 0
  const sz = start !== null ? Math.floor(start.z) : 0
  for (const c of comp) {
    if (c.mode === Mode.Forbid && start !== null && (inside(c, sx, sy, sz) || inside(c, sx, sy + 1, sz))) c.soft = 1
  }
  const { x0, y0, z0, w, h, l } = meta
  const n = w * h * l
  let data: Uint16Array | null = null
  let nonZero = 0
  let forbidden = 0
  const paint = (c: Compiled, i: number): void => {
    if (data === null) data = new Uint16Array(new SharedArrayBuffer(n * 2))
    const cur = data[i]
    let next: number
    if (c.mode === Mode.Clear) next = 0
    else if (c.mode === Mode.Forbid && c.soft === 0) next = VOL_FORBIDDEN
    else {
      if (cur === VOL_FORBIDDEN || c.v === 0) return
      next = cur + c.v > VOL_MAX ? VOL_MAX : cur + c.v
    }
    if (cur === next) return
    if (cur === 0) nonZero++
    else if (next === 0) nonZero--
    if (cur === VOL_FORBIDDEN) forbidden--
    else if (next === VOL_FORBIDDEN) forbidden++
    data[i] = next
  }
  for (const c of comp) {
    if (c.mode === Mode.Clear && data === null) continue
    if (c.kind === Kind.Cells) {
      const cs = c.cells as Int32Array
      // Additive painting (a cost, or a softened forbidden) counts a repeated cell once.
      const seen = c.mode === Mode.Add || (c.mode === Mode.Forbid && c.soft === 1) ? new Set<number>() : null
      for (let k = 0; k < cs.length; k += 3) {
        const lx = cs[k] - x0
        const ly = cs[k + 1] - y0
        const lz = cs[k + 2] - z0
        if (lx < 0 || lx >= w || ly < 0 || ly >= h || lz < 0 || lz >= l) continue
        const i = (ly * l + lz) * w + lx
        if (seen !== null) {
          if (seen.has(i)) continue
          seen.add(i)
        }
        paint(c, i)
      }
      continue
    }
    const ax = Math.max(c.x0, x0)
    const bx = Math.min(c.x1, x0 + w - 1)
    const ay = Math.max(c.y0, y0)
    const by = Math.min(c.y1, y0 + h - 1)
    const az = Math.max(c.z0, z0)
    const bz = Math.min(c.z1, z0 + l - 1)
    const box = c.kind === Kind.Box
    for (let y = ay; y <= by; y++) {
      for (let z = az; z <= bz; z++) {
        const row = ((y - y0) * l + (z - z0)) * w - x0
        for (let x = ax; x <= bx; x++) {
          if (box || inside(c, x, y, z)) paint(c, row + x)
        }
      }
    }
  }
  if (data === null || nonZero === 0) return null
  return { data: data as Uint16Array, key: volumeKey(meta, comp), hasForbidden: forbidden > 0 }
}

/** Content hash of the painted result's inputs: box, compiled list, softened start set. */
function volumeKey (meta: BoxMeta, comp: Compiled[]): string {
  const hash = createHash('sha1')
  hash.update(`v1|${meta.x0},${meta.y0},${meta.z0},${meta.w},${meta.h},${meta.l}`)
  for (const c of comp) {
    hash.update(`|${c.kind},${c.mode},${c.v},${c.soft},${c.x0},${c.y0},${c.z0},${c.x1},${c.y1},${c.z1},${c.p.join(',')}`)
    if (c.cells !== null) hash.update(new Uint8Array(c.cells.buffer, c.cells.byteOffset, c.cells.byteLength))
  }
  return hash.digest('base64')
}

/** Raw grid value at a world cell: 0 outside the box or without a grid. */
export function volumeAt (grid: Uint16Array | null, meta: BoxMeta, x: number, y: number, z: number): number {
  if (grid === null) return 0
  const lx = x - meta.x0
  const ly = y - meta.y0
  const lz = z - meta.z0
  if (lx < 0 || lx >= meta.w || ly < 0 || ly >= meta.h || lz < 0 || lz >= meta.l) return 0
  return grid[(ly * meta.l + lz) * meta.w + lx]
}

/** Per-node cost of a grid value: Infinity for forbidden. */
export function volumeCost (v: number): number {
  return v === VOL_FORBIDDEN ? Infinity : v / VOL_SCALE
}

/** Whether any cell from `min` to `max` (both included, floored) is non-zero. For executor skip gates. */
export function boxTouches (grid: Uint16Array | null, meta: BoxMeta, min: XYZ, max: XYZ): boolean {
  if (grid === null) return false
  const ax = Math.max(Math.floor(Math.min(min.x, max.x)), meta.x0)
  const bx = Math.min(Math.floor(Math.max(min.x, max.x)), meta.x0 + meta.w - 1)
  const ay = Math.max(Math.floor(Math.min(min.y, max.y)), meta.y0)
  const by = Math.min(Math.floor(Math.max(min.y, max.y)), meta.y0 + meta.h - 1)
  const az = Math.max(Math.floor(Math.min(min.z, max.z)), meta.z0)
  const bz = Math.min(Math.floor(Math.max(min.z, max.z)), meta.z0 + meta.l - 1)
  for (let y = ay; y <= by; y++) {
    for (let z = az; z <= bz; z++) {
      const row = ((y - meta.y0) * meta.l + (z - meta.z0)) * meta.w - meta.x0
      for (let x = ax; x <= bx; x++) {
        if (grid[row + x] !== 0) return true
      }
    }
  }
  return false
}

/**
 * Whether a non-zero cell lies near a skip past `nodes[0 .. last]`: the box of their cells and the body's (feet to
 * head) grown by 1. For executor skips, which fly tracks the grid never priced.
 */
export function skipTouches (grid: Uint16Array | null, meta: BoxMeta, body: XYZ,
  nodes: ReadonlyArray<{ readonly cell: ReadonlyArray<number> }>, last: number): boolean {
  if (grid === null) return false
  let x0 = Math.floor(body.x)
  let y0 = Math.floor(body.y)
  let z0 = Math.floor(body.z)
  let x1 = x0
  let y1 = y0
  let z1 = z0
  for (let k = 0; k <= last && k < nodes.length; k++) {
    const c = nodes[k].cell
    x0 = Math.min(x0, c[0])
    x1 = Math.max(x1, c[0])
    y0 = Math.min(y0, c[1])
    y1 = Math.max(y1, c[1])
    z0 = Math.min(z0, c[2])
    z1 = Math.max(z1, c[2])
  }
  return boxTouches(grid, meta, { x: x0 - 1, y: y0 - 1, z: z0 - 1 }, { x: x1 + 1, y: y1 + 2, z: z1 + 1 })
}

/** Nodes this far from the body, horizontally, count for hopTouches. */
export const HOP_REACH = 5

/**
 * Whether a non-zero cell lies near a hop along `nodes` from `body`: the box of the body's cell and the path within
 * HOP_REACH, feet to two above (a hop's head reaches y + 3.05), grown by 1 aside. For the executor's hop gates.
 */
export function hopTouches (grid: Uint16Array | null, meta: BoxMeta, body: XYZ, nodes: ReadonlyArray<XYZ>): boolean {
  if (grid === null) return false
  let x0 = Math.floor(body.x)
  let y0 = Math.floor(body.y)
  let z0 = Math.floor(body.z)
  let x1 = x0
  let y1 = y0
  let z1 = z0
  let prev: XYZ = body
  for (const n of nodes) {
    // A node past the reach counts up to the reach along its segment (a long shortcut's first leg).
    let q: XYZ = n
    const far = Math.hypot(n.x - body.x, n.z - body.z) > HOP_REACH
    if (far) {
      const sx = n.x - prev.x
      const sz = n.z - prev.z
      const len = Math.hypot(sx, sz)
      const t = len > 1e-9 ? Math.max(0, Math.min(1, (HOP_REACH - Math.hypot(prev.x - body.x, prev.z - body.z)) / len)) : 0
      q = { x: prev.x + sx * t, y: prev.y + (n.y - prev.y) * t, z: prev.z + sz * t }
    }
    x0 = Math.min(x0, Math.floor(q.x))
    x1 = Math.max(x1, Math.floor(q.x))
    y0 = Math.min(y0, Math.floor(q.y))
    y1 = Math.max(y1, Math.floor(q.y))
    z0 = Math.min(z0, Math.floor(q.z))
    z1 = Math.max(z1, Math.floor(q.z))
    if (far) break
    prev = n
  }
  return boxTouches(grid, meta, { x: x0 - 1, y: y0, z: z0 - 1 }, { x: x1 + 1, y: y1 + 2, z: z1 + 1 })
}

/**
 * Whether a body (half-width, height) moving in a straight line from feet position `a` to `b`
 * touches any non-zero cell (only forbidden ones with `forbiddenOnly`). For executor shortcuts and corner cuts.
 */
export function chordTouches (grid: Uint16Array | null, meta: BoxMeta, a: XYZ, b: XYZ, halfWidth = 0.3, height = 1.8,
  forbiddenOnly = false): boolean {
  if (grid === null) return false
  const yLo = Math.floor(Math.min(a.y, b.y))
  const yHi = Math.floor(Math.max(a.y, b.y) + height - 1e-9)
  const xLo = Math.floor(Math.min(a.x, b.x) - halfWidth)
  const xHi = Math.floor(Math.max(a.x, b.x) + halfWidth)
  const zLo = Math.floor(Math.min(a.z, b.z) - halfWidth)
  const zHi = Math.floor(Math.max(a.z, b.z) + halfWidth)
  const dx = b.x - a.x
  const dz = b.z - a.z
  for (let x = xLo; x <= xHi; x++) {
    for (let z = zLo; z <= zHi; z++) {
      // The body's square footprint sweeps the cell grown by its half-width.
      if (!segmentHitsRect(a.x, a.z, dx, dz, x - halfWidth, x + 1 + halfWidth, z - halfWidth, z + 1 + halfWidth)) continue
      for (let y = yLo; y <= yHi; y++) {
        const v = volumeAt(grid, meta, x, y, z)
        if (forbiddenOnly ? v === VOL_FORBIDDEN : v !== 0) return true
      }
    }
  }
  return false
}

/** Whether a body at feet `b` overlaps a non-zero cell that its box at feet `a` does not. For the executor back-offs. */
export function stepEnters (grid: Uint16Array | null, meta: BoxMeta, a: XYZ, b: XYZ, halfWidth = 0.3, height = 1.8): boolean {
  if (grid === null) return false
  const span = (p: XYZ): number[] => [Math.floor(p.x - halfWidth), Math.floor(p.x + halfWidth), Math.floor(p.y),
    Math.floor(p.y + height - 1e-9), Math.floor(p.z - halfWidth), Math.floor(p.z + halfWidth)]
  const [ax0, ax1, ay0, ay1, az0, az1] = span(a)
  const [bx0, bx1, by0, by1, bz0, bz1] = span(b)
  for (let x = bx0; x <= bx1; x++) {
    for (let y = by0; y <= by1; y++) {
      for (let z = bz0; z <= bz1; z++) {
        if (x >= ax0 && x <= ax1 && y >= ay0 && y <= ay1 && z >= az0 && z <= az1) continue
        if (volumeAt(grid, meta, x, y, z) !== 0) return true
      }
    }
  }
  return false
}

/** Whether segment P -> P + D enters the open rectangle (x0, x1) x (z0, z1). */
function segmentHitsRect (px: number, pz: number, dx: number, dz: number, x0: number, x1: number, z0: number, z1: number): boolean {
  let t0 = 0
  let t1 = 1
  if (dx === 0) {
    if (px <= x0 || px >= x1) return false
  } else {
    let e = (x0 - px) / dx
    let f = (x1 - px) / dx
    if (e > f) { const s = e; e = f; f = s }
    if (e > t0) t0 = e
    if (f < t1) t1 = f
  }
  if (dz === 0) {
    if (pz <= z0 || pz >= z1) return false
  } else {
    let e = (z0 - pz) / dz
    let f = (z1 - pz) / dz
    if (e > f) { const s = e; e = f; f = s }
    if (e > t0) t0 = e
    if (f < t1) t1 = f
  }
  return t1 - t0 > 1e-9
}

/** `over` painted on a copy of `under` (same box): forbidden wins, costs add up to the cap. */
export function overlayGrid (under: Uint16Array, over: Uint16Array): Uint16Array {
  const out = new Uint16Array(under)
  for (let i = 0; i < out.length; i++) {
    const b = over[i]
    if (b === 0) continue
    const a = out[i]
    out[i] = a === VOL_FORBIDDEN || b === VOL_FORBIDDEN ? VOL_FORBIDDEN : (a + b > VOL_MAX ? VOL_MAX : a + b)
  }
  return out
}
