// The live climb hold on a ladder or vine: press into the wall behind the climbable and counter drift
// along it. Shared by the gait search and the hop oracle so both verify the hold the executor flies.
import { SIM_CLIMBABLE } from './playerSim.js'
import type { PlayerSim, SimBody, SimControl } from './playerSim.js'

/** Drift damping and the dead band for re-centring on the column (plugin.ts CLIMB_DRIFT / CLIMB_HOLD). */
export const CATCH_DRIFT = 0.91 / 0.09
export const CATCH_HOLD = 0.15
const WALL_SIDES: ReadonlyArray<readonly [number, number]> = [[1, 0], [-1, 0], [0, 1], [0, -1]]

/** Write into `out` the unit direction of the wall behind the climbable at the body's feet: the climbable's
 * thin box, or a neighbouring full block for vines. Returns false when there is no wall. */
export function climbWall (k: PlayerSim, b: SimBody, out: [number, number]): boolean {
  const w = k.world
  const fx = Math.floor(b.x)
  const fy = Math.floor(b.y + 0.001)
  const fz = Math.floor(b.z)
  const s = k.stateAt(fx, fy, fz)
  if (s >= 0 && w.shapeStart[s] >= 0) {
    for (let j = 0; j < w.shapeCount[s]; j++) {
      const o = (w.shapeStart[s] + j) * 6
      if (w.boxes[o + 3] - w.boxes[o] < 0.5) { out[0] = w.boxes[o] > 0.5 ? 1 : -1; out[1] = 0; return true }
      if (w.boxes[o + 5] - w.boxes[o + 2] < 0.5) { out[0] = 0; out[1] = w.boxes[o + 2] > 0.5 ? 1 : -1; return true }
    }
  }
  for (const [ox, oz] of WALL_SIDES) {
    const t = k.stateAt(fx + ox, fy, fz + oz)
    if (t < 0 || (k.kindAt(fx + ox, fy, fz + oz) & SIM_CLIMBABLE) !== 0 || w.shapeStart[t] < 0 || w.shapeCount[t] !== 1) continue
    const o = w.shapeStart[t] * 6
    if (w.boxes[o] === 0 && w.boxes[o + 1] === 0 && w.boxes[o + 2] === 0 && w.boxes[o + 3] === 1 && w.boxes[o + 4] === 1 && w.boxes[o + 5] === 1) {
      out[0] = ox
      out[1] = oz
      return true
    }
  }
  return false
}

/** Heading that presses into wall (wx, wz) and steers back toward the column centre against drift. */
export function climbHeading (c: SimControl, b: SimBody, wx: number, wz: number): void {
  const ax = wz !== 0 ? 1 : 0
  const az = wx !== 0 ? 1 : 0
  const along = (Math.floor(b.x) + 0.5 - b.x) * ax + (Math.floor(b.z) + 0.5 - b.z) * az - (b.vx * ax + b.vz * az) * CATCH_DRIFT
  let hx = wx
  let hz = wz
  if (Math.abs(along) > CATCH_HOLD) { hx += ax * Math.sign(along); hz += az * Math.sign(along) }
  const l = Math.hypot(hx, hz)
  c.hx = hx / l
  c.hz = hz / l
}
