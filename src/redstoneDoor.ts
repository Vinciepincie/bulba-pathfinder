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

/** The iron door the body at `p` stands in, and the side of its panel, when that side is still ahead of the body. */
export function panelAhead (blockAt: BlockAt, p: Vec3): { door: Vec3, panel: Side, open: boolean } | null {
  const door = p.floored()
  const b = blockAt(door)
  if (b === null || !isIronDoor(b) || isUpperHalf(b)) return null
  const panel = panelSide(b, isOpen(b))
  if (panel === null) return null
  const [at, side] = panel[0] !== 0 ? [p.x - door.x, panel[0]] : [p.z - door.z, panel[1]]
  // The game lets a body that is in the panel already walk out on either side.
  return (side > 0 ? 1 - at : at) < PANEL + BODY_HALF - 1e-4 ? null : { door, panel, open: isOpen(b) }
}

/** The shut iron door that holds the body at `p`, and the cell in front of that door. */
export function shutIn (blockAt: BlockAt, p: Vec3): { door: Vec3, front: Vec3 } | null {
  const a = panelAhead(blockAt, p)
  return a === null || a.open ? null : { door: a.door, front: a.door.offset(-a.panel[0], 0, -a.panel[1]) }
}

export interface DoorRules {
  /** Whether the profile opens doors at all; without it an iron door is a wall. */
  use: boolean
  /** The profile digs: a door that opens from one side only stays a wall, which it can dig through from both. */
  canDig?: boolean
  /** Whether the profile may use this door (`canOpenIronDoors`). */
  allowed?: (door: Vec3) => boolean
  /** Doors that did not open when tried from that side. */
  failed?: (door: Vec3, enter: Side) => boolean
  /** The door the search starts in, with the panel ahead of the body (panelAhead). */
  inside?: Vec3
}

const PASSABLE = LutFlags.SAFE | LutFlags.LIQUID | LutFlags.CLIMBABLE | LutFlags.OPENABLE_GATE | LutFlags.GATE_OPEN | LutFlags.DOOR_OPEN | LutFlags.DOOR_CLOSED
/** Cells a jump can cover, for the moves out of a door the body stands in. */
const JUMP = 6

/**
 * Tells the search which iron doors are a way through (cell flags) and by which sides (banned edges). They get the flag
 * of a shut wooden door, open or not: that one is entered by a plain step only, not in a jump, a drop or a diagonal.
 */
export function markIronDoors (snap: Snapshot, lut: BlockLut, blockAt: BlockAt, rules: DoorRules): void {
  const banned: number[] = []
  const ban = (from: [number, number, number], to: [number, number, number]): void => {
    if (snap.contains(...from) && snap.contains(...to)) banned.push(snap.index(...from), snap.index(...to))
  }
  /** No move goes through that cell: the open panel folds away against it. */
  const solid = (x: number, y: number, z: number): boolean => {
    const b = blockAt(new Vec3(x, y, z))
    return b !== null && !isIronDoor(b) && b.shapes.length > 0 && snap.contains(x, y, z) && (snap.flags[snap.index(x, y, z)] & PASSABLE) === 0
  }
  /** The sides that door is entered by; none: a wall. */
  const sidesOf = (lower: RedstoneBlock): readonly Side[] => {
    const { x, y, z } = lower.position
    const panel = panelSide(lower, true)
    // A state without these properties (another edition's) cannot be read.
    if (!rules.use || panel === null || lower.getProperties?.().open === undefined) return []
    if (!solid(x + panel[0], y, z + panel[1]) || !solid(x + panel[0], y + 1, z + panel[1])) return []
    if (rules.allowed?.(lower.position) === false) return []
    const free = SIDES.filter(s => s[0] !== panel[0] || s[1] !== panel[1])
    if (isOpen(lower)) return free
    const sides = free.filter(s => rules.failed?.(lower.position, s) !== true && openerOf(blockAt, lower.position, s) !== null)
    const shut = panelSide(lower, false) as Side
    const has = (dx: number, dz: number): boolean => sides.some(s => s[0] === dx && s[1] === dz)
    return rules.canDig === true && !(has(shut[0], shut[1]) && has(0 - shut[0], 0 - shut[1])) ? [] : sides
  }
  for (const [x, y, z] of snap.ironDoors ?? []) {
    if (!snap.contains(x, y, z)) continue
    const b = blockAt(new Vec3(x, y, z))
    if (b !== null && (!isIronDoor(b) || b.stateId === undefined)) continue
    const idx = snap.index(x, y, z)
    // Without a block its chunk is gone: what the cell said before holds no longer.
    let flags = b === null ? snap.flags[idx] & ~LutFlags.DOOR_CLOSED : lut.flags[b.stateId as number]
    const upper = b !== null && isUpperHalf(b)
    const lower = upper ? blockAt(new Vec3(x, y - 1, z)) : b
    const sides = lower !== null && isIronDoor(lower) ? sidesOf(lower) : []
    if (sides.length > 0) {
      flags |= LutFlags.DOOR_CLOSED
      // Nobody walks in at head height.
      for (const s of SIDES) if (upper || !sides.includes(s)) ban([x + s[0], y, z + s[1]], [x, y, z])
      // Nor does anyone dig a way out behind the open panel.
      const [ox, oz] = panelSide(b as RedstoneBlock, true) as Side
      if (rules.canDig === true) for (const dy of [-1, 0, 1]) ban([x, y, z], [x + ox, y + dy, z + oz])
    }
    const inside = lower !== null && rules.inside?.equals(lower.position) === true
    // No diagonal leaves a doorway.
    if (inside) flags |= LutFlags.DOOR_CLOSED
    const panel = inside && !upper ? panelSide(lower as RedstoneBlock, isOpen(lower as RedstoneBlock)) : null
    const walled = panel !== null && solid(x + panel[0], y, z + panel[1]) && solid(x + panel[0], y + 1, z + panel[1])
    if (panel !== null && (!walled || rules.canDig === true)) {
      // The panel stands ahead: no step, jump or drop goes out that way, nor through a wall dug open behind it.
      const far = walled ? 0 : JUMP
      for (let k = 1; k <= Math.max(1, far); k++) {
        for (let j = -far; j <= far; j++) {
          for (let ty = k === 1 && j === 0 ? snap.meta.y0 : y - JUMP; ty <= y + 1; ty++) {
            ban([x, y, z], [x + panel[0] * k + panel[1] * j, ty, z + panel[1] * k + panel[0] * j])
          }
        }
      }
    }
    if (snap.flags[idx] === flags) continue
    snap.flags[idx] = flags
    // The wasm core keeps a snapshot until its patch count moves.
    snap.meta.patchCount++
  }
  snap.bannedEdges = banned.length > 0 ? Int32Array.from(banned) : null
}
