// Cost-volume rasterizer: shape cell sets, paint order, start softening, validation and keys.
import { expect } from 'chai'
import { rasterizeVolumes, normalizeVolumes, volumeAt, volumeCost, chordTouches, boxTouches, InvalidCostVolumeError } from '../src/volumes.js'
import type { CostVolume, VolumeGrid } from '../src/volumes.js'
import { VOL_FORBIDDEN, VOL_SCALE, VOL_MAX } from '../src/volumeGrid.js'

const META = { x0: -8, y0: -4, z0: -8, w: 17, h: 9, l: 17 }

function cellsOf (g: VolumeGrid | null, meta = META): Map<string, number> {
  const out = new Map<string, number>()
  if (g === null) return out
  for (let y = 0; y < meta.h; y++) {
    for (let z = 0; z < meta.l; z++) {
      for (let x = 0; x < meta.w; x++) {
        const v = g.data[(y * meta.l + z) * meta.w + x]
        if (v !== 0) out.set(`${x + meta.x0},${y + meta.y0},${z + meta.z0}`, v)
      }
    }
  }
  return out
}

function keys (g: VolumeGrid | null): string[] {
  return [...cellsOf(g).keys()].sort()
}

describe('cost volumes: rasterizer', () => {
  it('a box covers both corners, floors fractional and negative coordinates', () => {
    const g = rasterizeVolumes(META, [{ cost: 2, box: { min: { x: -1.5, y: 0, z: -1 }, max: { x: 0.9, y: 1.2, z: -1 } } }])
    expect(keys(g)).to.deep.equal(['-1,0,-1', '-1,1,-1', '-2,0,-1', '-2,1,-1', '0,0,-1', '0,1,-1'])
    expect(volumeAt(g!.data, META, -2, 0, -1)).to.equal(2 * VOL_SCALE)
    expect(g!.data).to.be.instanceOf(Uint16Array)
    expect(g!.data.buffer).to.be.instanceOf(SharedArrayBuffer)
    expect(g!.hasForbidden).to.equal(false)
  })

  it('a sphere takes the cells whose centre is inside (boundary included)', () => {
    const g = rasterizeVolumes(META, [{ cost: 1, sphere: { center: { x: 0.5, y: 0.5, z: 0.5 }, radius: 1 } }])
    expect(keys(g)).to.deep.equal(['-1,0,0', '0,-1,0', '0,0,-1', '0,0,0', '0,0,1', '0,1,0', '1,0,0'])
    const big = rasterizeVolumes(META, [{ cost: 1, sphere: { center: { x: 0, y: 0, z: 0 }, radius: 2.5 } }])
    for (const k of keys(big)) {
      const [x, y, z] = k.split(',').map(Number)
      expect((x + 0.5) ** 2 + (y + 0.5) ** 2 + (z + 0.5) ** 2).to.be.at.most(6.25)
    }
    // Every cell with its centre inside is painted.
    let count = 0
    for (let x = -4; x <= 4; x++) for (let y = -4; y <= 4; y++) for (let z = -4; z <= 4; z++) if ((x + 0.5) ** 2 + (y + 0.5) ** 2 + (z + 0.5) ** 2 <= 6.25) count++
    expect(keys(big).length).to.equal(count)
  })

  it('a cylinder takes centre-in-radius columns over the cells its height overlaps', () => {
    const g = rasterizeVolumes(META, [{ cost: 1, cylinder: { base: { x: 0.5, y: 2.5, z: 0.5 }, radius: 0.6, height: 1 } }])
    expect(keys(g)).to.deep.equal(['0,2,0', '0,3,0'])
    const wide = rasterizeVolumes(META, [{ cost: 1, cylinder: { base: { x: 0.5, y: 0, z: 0.5 }, radius: 1, height: 2 } }])
    expect(keys(wide).length).to.equal(10) // a plus of 5 columns, 2 high
  })

  it('a capsule takes the cells within radius of its segment', () => {
    const g = rasterizeVolumes(META, [{ cost: 1, capsule: { from: { x: 0.5, y: 0.5, z: 0.5 }, to: { x: 4.5, y: 0.5, z: 0.5 }, radius: 0.5 } }])
    expect(keys(g)).to.deep.equal(['0,0,0', '1,0,0', '2,0,0', '3,0,0', '4,0,0'])
    const point = rasterizeVolumes(META, [{ cost: 1, capsule: { from: { x: 0.5, y: 0.5, z: 0.5 }, to: { x: 0.5, y: 0.5, z: 0.5 }, radius: 1 } }])
    expect(keys(point).length).to.equal(7)
  })

  it('a cell list is floored and counts a repeated cell once', () => {
    const g = rasterizeVolumes(META, [{ cost: 1.5, cells: [{ x: 1.2, y: 0, z: -0.5 }, { x: 1, y: 0.9, z: -1 }, { x: 3, y: 2, z: 3 }] }])
    expect([...cellsOf(g).entries()].sort()).to.deep.equal([['1,0,-1', 384], ['3,2,3', 384]])
  })

  it('clips shapes to the box and returns null when nothing inside is painted', () => {
    const g = rasterizeVolumes(META, [{ cost: 1, box: { min: { x: 6, y: 3, z: 6 }, max: { x: 100, y: 100, z: 100 } } }])
    expect(keys(g).length).to.equal(3 * 2 * 3)
    expect(rasterizeVolumes(META, [{ cost: 1, sphere: { center: { x: 50, y: 0, z: 0 }, radius: 3 } }])).to.equal(null)
    expect(rasterizeVolumes(META, [{ cost: 0, box: { min: { x: 0, y: 0, z: 0 }, max: { x: 1, y: 1, z: 1 } } }])).to.equal(null)
    expect(rasterizeVolumes(META, [])).to.equal(null)
    expect(rasterizeVolumes(META, undefined)).to.equal(null)
  })

  it('paints in list order: costs add and saturate, forbidden is sticky, clear frees', () => {
    const at = (list: CostVolume[], x = 0, y = 0, z = 0): number => {
      const g = rasterizeVolumes(META, list)
      return g === null ? 0 : volumeAt(g.data, META, x, y, z)
    }
    const c0 = { box: { min: { x: 0, y: 0, z: 0 }, max: { x: 0, y: 0, z: 0 } } }
    expect(at([{ cost: 1.5, ...c0 }, { cost: 2.25, ...c0 }])).to.equal(3.75 * VOL_SCALE)
    expect(at([{ cost: 200, ...c0 }, { cost: 100, ...c0 }])).to.equal(VOL_MAX)
    expect(at([{ cost: 1000, ...c0 }])).to.equal(VOL_MAX)
    expect(volumeCost(VOL_MAX)).to.equal(65534 / 256)
    expect(at([{ cost: 'forbidden', ...c0 }, { cost: 5, ...c0 }])).to.equal(VOL_FORBIDDEN)
    expect(at([{ cost: 5, ...c0 }, { cost: 'forbidden', ...c0 }])).to.equal(VOL_FORBIDDEN)
    expect(at([{ cost: 'forbidden', ...c0 }, { cost: 'clear', ...c0 }])).to.equal(0)
    expect(at([{ cost: 'forbidden', ...c0 }, { cost: 'clear', ...c0 }, { cost: 3, ...c0 }])).to.equal(3 * VOL_SCALE)
    // A passage carved through a forbidden room.
    const room: CostVolume[] = [
      { cost: 'forbidden', box: { min: { x: 0, y: 0, z: 0 }, max: { x: 4, y: 2, z: 4 } } },
      { cost: 'clear', box: { min: { x: 2, y: 0, z: 0 }, max: { x: 2, y: 1, z: 4 } } }
    ]
    const g = rasterizeVolumes(META, room)!
    expect(volumeAt(g.data, META, 2, 0, 3)).to.equal(0)
    expect(volumeAt(g.data, META, 2, 2, 3)).to.equal(VOL_FORBIDDEN)
    expect(volumeAt(g.data, META, 1, 0, 3)).to.equal(VOL_FORBIDDEN)
    expect(g.hasForbidden).to.equal(true)
    const cleared = rasterizeVolumes(META, [{ cost: 'forbidden', ...c0 }, { cost: 'clear', ...c0 }, { cost: 1, box: { min: { x: 1, y: 0, z: 0 }, max: { x: 1, y: 0, z: 0 } } }])!
    expect(cleared.hasForbidden).to.equal(false)
  })

  it('a forbidden volume holding the start feet or head costs whenInside instead (default 100)', () => {
    const sphere: CostVolume = { cost: 'forbidden', sphere: { center: { x: 0.5, y: 1.5, z: 0.5 }, radius: 1.2 } }
    const out = rasterizeVolumes(META, [sphere], { start: { x: 5, y: 0, z: 5 } })!
    expect(volumeAt(out.data, META, 0, 1, 0)).to.equal(VOL_FORBIDDEN)
    const inFeet = rasterizeVolumes(META, [sphere], { start: { x: 0, y: 1, z: 0 } })!
    expect(volumeAt(inFeet.data, META, 0, 1, 0)).to.equal(100 * VOL_SCALE)
    expect(volumeAt(inFeet.data, META, 1, 1, 0)).to.equal(100 * VOL_SCALE)
    expect(inFeet.hasForbidden).to.equal(false)
    // Head cell only: feet at y -1, head at y 0 inside... the sphere's lowest cell is y 0.
    const inHead = rasterizeVolumes(META, [sphere], { start: { x: 0.7, y: -0.2, z: 0.3 } })!
    expect(volumeAt(inHead.data, META, 0, 1, 0)).to.equal(100 * VOL_SCALE)
    const four = rasterizeVolumes(META, [{ ...sphere, whenInside: 4 }], { start: { x: 0, y: 1, z: 0 } })!
    expect(volumeAt(four.data, META, 0, 2, 0)).to.equal(4 * VOL_SCALE)
    // Only the volume holding the start softens.
    const two = rasterizeVolumes(META, [sphere, { cost: 'forbidden', box: { min: { x: 4, y: 0, z: 4 }, max: { x: 4, y: 0, z: 4 } } }], { start: { x: 0, y: 1, z: 0 } })!
    expect(volumeAt(two.data, META, 4, 0, 4)).to.equal(VOL_FORBIDDEN)
    expect(two.key).to.not.equal(rasterizeVolumes(META, [sphere, { cost: 'forbidden', box: { min: { x: 4, y: 0, z: 4 }, max: { x: 4, y: 0, z: 4 } } }])!.key)
  })

  it('a softened forbidden cell list counts a repeated cell once', () => {
    const track: CostVolume = { cost: 'forbidden', whenInside: 4, cells: [{ x: 0, y: 1, z: 0 }, { x: 1, y: 1, z: 0 }, { x: 1.5, y: 1.2, z: 0 }, { x: 1, y: 1, z: 0 }] }
    const g = rasterizeVolumes(META, [track], { start: { x: 0, y: 1, z: 0 } })!
    expect(volumeAt(g.data, META, 1, 1, 0)).to.equal(4 * VOL_SCALE)
    expect(volumeAt(g.data, META, 0, 1, 0)).to.equal(4 * VOL_SCALE)
  })

  it('keys are stable over equal input and change with any painted difference', () => {
    const a: CostVolume[] = [{ cost: 2, id: 'room', box: { min: { x: 0, y: 0, z: 0 }, max: { x: 2, y: 1, z: 2 } } }, { cost: 'forbidden', cells: [{ x: 5, y: 0, z: 5 }] }]
    const b: CostVolume[] = JSON.parse(JSON.stringify(a))
    const k = rasterizeVolumes(META, a)!.key
    expect(rasterizeVolumes(META, b)!.key).to.equal(k)
    expect(rasterizeVolumes(META, [{ ...a[0], cost: 2.5 }, a[1]])!.key).to.not.equal(k)
    expect(rasterizeVolumes(META, [a[0], { cost: 'forbidden', cells: [{ x: 5, y: 0, z: 6 }] }])!.key).to.not.equal(k)
    expect(rasterizeVolumes(META, [a[1], a[0]])!.key).to.not.equal(k)
    expect(rasterizeVolumes({ ...META, x0: -7 }, a)!.key).to.not.equal(k)
    // The id is a label, not content.
    expect(rasterizeVolumes(META, [{ ...a[0], id: 'other' }, a[1]])!.key).to.equal(k)
  })

  it('rejects malformed volumes with InvalidCostVolume naming the volume', () => {
    const bad: Array<[unknown, RegExp]> = [
      [{ cost: 1 }, /no shape/],
      [{ cost: 1, box: { min: { x: 0, y: 0, z: 0 }, max: { x: 1, y: 1, z: 1 } }, sphere: { center: { x: 0, y: 0, z: 0 }, radius: 1 } }, /several shapes/],
      [{ cost: Number.NaN, box: { min: { x: 0, y: 0, z: 0 }, max: { x: 1, y: 1, z: 1 } } }, /cost/],
      [{ cost: -1, box: { min: { x: 0, y: 0, z: 0 }, max: { x: 1, y: 1, z: 1 } } }, /cost/],
      [{ cost: 'banned', box: { min: { x: 0, y: 0, z: 0 }, max: { x: 1, y: 1, z: 1 } } }, /cost/],
      [{ cost: 1, box: { min: { x: 2, y: 0, z: 0 }, max: { x: 1, y: 1, z: 1 } } }, /below box.min/],
      [{ cost: 1, sphere: { center: { x: 0, y: 0, z: 0 }, radius: 0 } }, /radius/],
      [{ cost: 1, cylinder: { base: { x: 0, y: 0, z: 0 }, radius: 1, height: -1 } }, /height/],
      [{ cost: 1, capsule: { from: { x: 0, y: 0, z: 0 }, to: { x: 0, y: Infinity, z: 0 }, radius: 1 } }, /capsule.to.y/],
      [{ cost: 1, cells: [{ x: 0, y: 0 }] }, /cells\[0\].z/],
      [{ cost: 'forbidden', whenInside: -2, box: { min: { x: 0, y: 0, z: 0 }, max: { x: 1, y: 1, z: 1 } } }, /whenInside/],
      [null, /not an object/]
    ]
    for (const [v, re] of bad) {
      let err: unknown = null
      try { normalizeVolumes([{ cost: 1, cells: [] }, v as CostVolume]) } catch (e) { err = e }
      expect(err, JSON.stringify(v)).to.be.instanceOf(InvalidCostVolumeError)
      expect(err).to.be.instanceOf(RangeError)
      const e = err as InvalidCostVolumeError
      expect(e.name).to.equal('InvalidCostVolume')
      expect(e.code).to.equal('invalid_cost_volume')
      expect(e.index).to.equal(1)
      expect(e.message).to.match(re)
    }
    let named: InvalidCostVolumeError | null = null
    try { rasterizeVolumes(META, [{ cost: 1, id: 'door', sphere: { center: { x: 0, y: 0, z: 0 }, radius: -1 } }]) } catch (e) { named = e as InvalidCostVolumeError }
    expect(named?.id).to.equal('door')
    expect(named?.message).to.match(/'door'/)
  })

  it('normalizeVolumes deep-copies plain data', () => {
    const cells = [{ x: 1, y: 2, z: 3 }]
    const src: CostVolume[] = [{ cost: 'forbidden', whenInside: 4, id: 'a', cells }, { cost: 1, sphere: { center: { x: 0, y: 0, z: 0 }, radius: 2 } }]
    const out = normalizeVolumes(src)
    expect(out).to.deep.equal(src)
    cells[0].x = 9
    expect((out[0] as { cells: Array<{ x: number }> }).cells[0].x).to.equal(1)
    expect(normalizeVolumes(undefined)).to.deep.equal([])
  })

  it('chordTouches sees a non-zero cell under a body moving in a straight line', () => {
    const g = rasterizeVolumes(META, [{ cost: 1, box: { min: { x: 2, y: 0, z: 2 }, max: { x: 2, y: 0, z: 2 } } }])!.data
    // A straight walk two cells past its side: clear; one diagonal across it: touched.
    expect(chordTouches(g, META, { x: 0.5, y: 0, z: 0.5 }, { x: 4.5, y: 0, z: 0.5 })).to.equal(false)
    expect(chordTouches(g, META, { x: 0.5, y: 0, z: 0.5 }, { x: 4.5, y: 0, z: 4.5 })).to.equal(true)
    // The body's half-width reaches 0.3 into the next cell row.
    expect(chordTouches(g, META, { x: 0.5, y: 0, z: 1.75 }, { x: 4.5, y: 0, z: 1.75 })).to.equal(true)
    expect(chordTouches(g, META, { x: 0.5, y: 0, z: 1.65 }, { x: 4.5, y: 0, z: 1.65 })).to.equal(false)
    // Head height: a body one below still touches it with its head.
    expect(chordTouches(g, META, { x: 0.5, y: -1, z: 2.5 }, { x: 4.5, y: -1, z: 2.5 })).to.equal(true)
    expect(chordTouches(g, META, { x: 0.5, y: 1, z: 2.5 }, { x: 4.5, y: 1, z: 2.5 })).to.equal(false)
    expect(chordTouches(null, META, { x: 0.5, y: 0, z: 0.5 }, { x: 4.5, y: 0, z: 4.5 })).to.equal(false)
  })

  it('boxTouches sees a non-zero cell inside inclusive, floored, clipped bounds', () => {
    const g = rasterizeVolumes(META, [{ cost: 'forbidden', box: { min: { x: -3, y: 1, z: 2 }, max: { x: -3, y: 1, z: 2 } } }])!.data
    expect(boxTouches(g, META, { x: -3, y: 1, z: 2 }, { x: -3, y: 1, z: 2 })).to.equal(true)
    // Corners in either order, fractional coordinates floored.
    expect(boxTouches(g, META, { x: -2.1, y: 1.9, z: 4 }, { x: -6, y: 0, z: 2.99 })).to.equal(true)
    expect(boxTouches(g, META, { x: -2, y: 0, z: 0 }, { x: 4, y: 4, z: 4 })).to.equal(false)
    expect(boxTouches(g, META, { x: -8, y: 2, z: -8 }, { x: 8, y: 4, z: 8 })).to.equal(false)
    // Bounds past the snapshot box are clipped, not wrapped into other rows.
    expect(boxTouches(g, META, { x: -100, y: -100, z: -100 }, { x: 100, y: 100, z: 100 })).to.equal(true)
    expect(boxTouches(g, META, { x: 9, y: 1, z: 2 }, { x: 30, y: 1, z: 2 })).to.equal(false)
    expect(boxTouches(null, META, { x: -8, y: -4, z: -8 }, { x: 8, y: 4, z: 8 })).to.equal(false)
  })
})
