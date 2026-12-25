// Iron doors: no hand opens them, but a pressure plate in front of one does, and so does a button beside it.
import { Vec3 } from 'vec3'
import { isOpen, panelSide, PANEL } from './doorway.js'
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
/** Full cubes that pass no power on. Block data has no such field; one missing here costs a wasted press. */
const NO_POWER = /^(glowstone|sea_lantern|redstone_block|observer|tnt|beacon|spawner|trial_spawner|vault|mangrove_roots|ice|frosted_ice)$|(_leaves|glass|_grate|copper_bulb)$/
const BODY_HALF = 0.3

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
  return s !== undefined && s.length === 1 && b?.transparent !== true && !NO_POWER.test(b?.name ?? '') &&
    s[0].every((v, i) => v === (i < 3 ? 0 : 1))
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

/** The shut iron door the body at `p` stands in with the panel still ahead of it, and the cell in front of that door. */
export function shutIn (blockAt: BlockAt, p: Vec3): { door: Vec3, front: Vec3 } | null {
  const door = p.floored()
  const b = blockAt(door)
  if (b === null || !isIronDoor(b) || isUpperHalf(b) || isOpen(b)) return null
  const panel = panelSide(b, false)
  if (panel === null) return null
  const [at, side] = panel[0] !== 0 ? [p.x - door.x, panel[0]] : [p.z - door.z, panel[1]]
  // The game lets a body that is in the panel already walk out on either side.
  if ((side > 0 ? 1 - at : at) < PANEL + BODY_HALF - 1e-4) return null
  return { door, front: door.offset(-panel[0], 0, -panel[1]) }
}

export interface DoorRules {
  /** Whether the profile opens doors at all; without it an iron door is a wall. */
  use: boolean
  /** Doors that did not open when tried. One that stands open is a way through all the same. */
  failed?: (door: Vec3) => boolean
  /** The door the body is shut in (shutIn), when the search starts inside it. */
  inside?: Vec3
}

/**
 * Tells the search about the snapshot's iron doors: which are a way through (cell flags), and by which sides (banned
 * edges). A shut door is entered where a plate or button opens it, and none is crossed on the side of its open panel.
 */
export function markIronDoors (snap: Snapshot, lut: BlockLut, blockAt: BlockAt, rules: DoorRules): void {
  const banned: number[] = []
  const ban = (x: number, y: number, z: number, s: Side, into: boolean, out: boolean): void => {
    for (const dy of [-1, 0, 1]) {
      if (!snap.contains(x + s[0], y + dy, z + s[1])) continue
      const here = snap.index(x, y, z)
      const there = snap.index(x + s[0], y + dy, z + s[1])
      if (into) banned.push(there, here)
      if (out) banned.push(here, there)
    }
  }
  for (const [x, y, z] of snap.ironDoors) {
    if (!snap.contains(x, y, z)) continue
    const idx = snap.index(x, y, z)
    const b = blockAt(new Vec3(x, y, z))
    if (b !== null && (!isIronDoor(b) || b.stateId === undefined)) continue
    // Its chunk is gone: what the cell said before holds no longer.
    let flags = b === null ? snap.flags[idx] & ~(LutFlags.DOOR_OPEN | LutFlags.DOOR_CLOSED) : lut.flags[b.stateId as number]
    const upper = b !== null && isUpperHalf(b)
    const lower = upper ? blockAt(new Vec3(x, y - 1, z)) : b
    // A state without these properties (another edition's) cannot be read: a wall, as before.
    if (rules.use && lower !== null && isIronDoor(lower) && lower.getProperties?.().open !== undefined) {
      const open = isOpen(lower)
      const sides = open ? SIDES : rules.failed?.(lower.position) === true ? [] : SIDES.filter(s => openerOf(blockAt, lower.position, s) !== null)
      if (sides.length > 0) {
        flags |= open ? LutFlags.DOOR_OPEN : LutFlags.DOOR_CLOSED
        const panel = panelSide(lower, true)
        for (const s of SIDES) {
          const behind = panel !== null && s[0] === panel[0] && s[1] === panel[1]
          // Nobody walks in at head height.
          if (upper) ban(x, y, z, s, true, false)
          else if (behind || !sides.includes(s)) ban(x, y, z, s, true, behind)
        }
      }
    }
    if (snap.flags[idx] === flags) continue
    snap.flags[idx] = flags
    // The wasm core keeps a snapshot until its patch count moves.
    snap.meta.patchCount++
  }
  if (rules.inside !== undefined && snap.contains(rules.inside.x, rules.inside.y, rules.inside.z)) {
    const { x, y, z } = rules.inside
    const b = blockAt(rules.inside)
    const panel = b === null ? null : panelSide(b, false)
    if (panel !== null) ban(x, y, z, panel, false, true)
  }
  snap.bannedEdges = banned.length > 0 ? Int32Array.from(banned) : null
}
