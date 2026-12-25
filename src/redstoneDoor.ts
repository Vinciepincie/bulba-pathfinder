// Iron doors: no hand opens them, but a pressure plate in front of one does, and so does a button beside it.
import { Vec3 } from 'vec3'
import { isOpen } from './doorway.js'
import type { DoorBlock, Side } from './doorway.js'
import { LutFlags } from './types.js'
import type { BlockLut } from './lut.js'
import type { Snapshot } from './snapshot.js'

export interface RedstoneBlock extends DoorBlock {
  name: string
  stateId?: number
  position: Vec3
  transparent?: boolean
}
export type BlockAt = (pos: Vec3) => RedstoneBlock | null

const SIDES: readonly Side[] = [[1, 0], [-1, 0], [0, 1], [0, -1]]
const NAMES: Readonly<Record<string, string>> = { '1,0': 'east', '-1,0': 'west', '0,1': 'south', '0,-1': 'north' }

export const isIronDoor = (b: { name?: string } | null): boolean => b !== null && b.name === 'iron_door'
export const isPlate = (b: { name?: string } | null): boolean => b?.name?.endsWith('_pressure_plate') === true
const isButton = (b: { name?: string } | null): boolean => b?.name?.endsWith('_button') === true

/** Whether the plate reads as stepped on; the weighted ones count what stands on them. */
export function isPressed (plate: DoorBlock): boolean {
  const p = plate.getProperties?.() ?? {}
  return p.powered === true || p.powered === 'true' || Number(p.power ?? 0) > 0
}

export const isUpperHalf = (door: DoorBlock): boolean => door.getProperties?.().half === 'upper'

/** A full opaque cube: it passes a button's power on to the door beside it. */
function conducts (b: RedstoneBlock | null): boolean {
  const s = b?.shapes
  return s !== undefined && s.length === 1 && b?.transparent !== true && s[0].every((v, i) => v === (i < 3 ? 0 : 1))
}

/**
 * The plate or button that opens the iron door with its lower half at `door`, for a body that comes in by the side
 * `enter`: a plate on the cell in front of it, or a button there or on the wall around the door. Null without one.
 */
export function openerOf (blockAt: BlockAt, door: Vec3, enter: Side): { block: RedstoneBlock, plate: boolean } | null {
  const front = door.offset(enter[0], 0, enter[1])
  const plate = blockAt(front)
  if (plate !== null && isPlate(plate)) return { block: plate, plate: true }
  for (const [side, up] of [[0, 0], [0, 1], [1, 1], [-1, 1], [1, 0], [-1, 0], [0, 2]]) {
    const at = front.offset(side * enter[1], up, side * enter[0])
    const b = blockAt(at)
    if (b === null || !isButton(b)) continue
    // In front of the door itself any button powers it; on the wall it must hang on a block that touches the door.
    if (side === 0 && up < 2) return { block: b, plate: false }
    const p = b.getProperties?.() ?? {}
    if ((p.face ?? 'wall') === 'wall' && p.facing === NAMES[`${enter[0]},${enter[1]}`] &&
        conducts(blockAt(at.offset(-enter[0], 0, -enter[1])))) return { block: b, plate: false }
  }
  return null
}

/**
 * Marks the snapshot's iron doors as doors where a walk gets through: those that stand open, and those something opens.
 * `bothWays`: only when it opens from two opposite sides, for searches whose path nobody checks. All others are walls.
 */
export function markIronDoors (snap: Snapshot, lut: BlockLut, blockAt: BlockAt, use: boolean, isShut: (door: Vec3) => boolean, bothWays: boolean): void {
  for (const [x, y, z] of snap.ironDoors) {
    const b = blockAt(new Vec3(x, y, z))
    if (b === null || !isIronDoor(b) || b.stateId === undefined || !snap.contains(x, y, z)) continue
    const lower = isUpperHalf(b) ? blockAt(new Vec3(x, y - 1, z)) : b
    let flags = lut.flags[b.stateId]
    if (use && lower !== null && isIronDoor(lower) && !isShut(lower.position)) {
      const from = (s: Side): boolean => openerOf(blockAt, lower.position, s) !== null
      if (isOpen(lower)) flags |= LutFlags.DOOR_OPEN
      else if (SIDES.some(s => from(s) && (!bothWays || from([-s[0], -s[1]])))) flags |= LutFlags.DOOR_CLOSED
    }
    const idx = snap.index(x, y, z)
    if (snap.flags[idx] === flags) continue
    snap.flags[idx] = flags
    // The wasm core keeps a snapshot until its patch count moves.
    snap.meta.patchCount++
  }
}
