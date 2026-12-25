// How a body walks through a door. The panel takes 3/16 of the doorway, on one side of the cell: closed on the side
// opposite its facing, open a quarter turn from there. Beside it a 0.6 wide body on the cell's centre line clears it
// by 0.0125 blocks, so it walks the middle of what the panel leaves.

/** What this reads of a door block. */
export interface DoorBlock {
  shapes: number[][]
  getProperties?: () => Record<string, unknown>
}

/** A side of a cell as [x, z], one of them 0. */
export type Side = readonly [number, number]

const FACING: Readonly<Record<string, Side>> = { north: [0, -1], south: [0, 1], west: [-1, 0], east: [1, 0] }
/** Panel thickness of every door. */
export const PANEL = 3 / 16

// `|| 0` turns -0 into 0.
const opposite = (s: Side): Side => [-s[0] || 0, -s[1] || 0]
const same = (a: Side | null, b: Side | null): boolean => a !== null && b !== null && a[0] === b[0] && a[1] === b[1]

export const isOpen = (door: DoorBlock): boolean => {
  const open = door.getProperties?.().open
  return open === true || open === 'true'
}

/** Redstone holds it open: it shuts by itself when the power goes. */
export const isPowered = (door: DoorBlock): boolean => {
  const powered = door.getProperties?.().powered
  return powered === true || powered === 'true'
}

/** The side of cell `of` that the cell `at` lies on, or null when it is not right beside it. */
export const sideOf = (at: readonly [number, number] | undefined, of: readonly [number, number]): Side | null =>
  at !== undefined && Math.abs(at[0] - of[0]) + Math.abs(at[1] - of[1]) === 1 ? [at[0] - of[0], at[1] - of[1]] : null

/** The side of cell `of` that a move to the cell `to` leaves by: a jump straight ahead as well. Null when neither. */
export const exitOf = (to: readonly [number, number] | undefined, of: readonly [number, number]): Side | null =>
  to !== undefined && (to[0] === of[0]) !== (to[1] === of[1]) ? [Math.sign(to[0] - of[0]), Math.sign(to[1] - of[1])] : null

/** The side the panel stands on in that state, or null when the block cannot tell. */
export function panelSide (door: DoorBlock, open: boolean): Side | null {
  const props = door.getProperties?.() ?? {}
  const facing = FACING[String(props.facing)]
  if (facing === undefined) return null
  if (!open) return opposite(facing)
  // Hinge left: the panel swings to the left of the facing.
  const left: Side = [facing[1] || 0, -facing[0] || 0]
  return props.hinge === 'left' ? left : props.hinge === 'right' ? opposite(left) : null
}

/**
 * Whether the door must be clicked to walk through, and the point in its cell (0..1) to walk at: the middle of the
 * free part. `enter` and `leave` are the sides the body comes in and goes out by, null when unknown. The panel is in
 * the way on either of them only, so a door that stands sideways is passed closed, and closed first when it is open.
 */
export function doorway (door: DoorBlock, enter: Side | null, leave: Side | null): { click: boolean, x: number, z: number } {
  const open = isOpen(door)
  const blocks = (state: boolean): boolean => {
    const side = panelSide(door, state)
    return same(side, enter) || same(side, leave)
  }
  const known = panelSide(door, open) !== null && (enter !== null || leave !== null)
  // Turning a corner inside the doorway either state may be in the way: then open is as good as it gets.
  const click = !known || (blocks(open) && blocks(!open)) ? !open : blocks(open)
  const side = panelSide(door, click ? !open : open)
  if (side === null) return { click, x: 0.5, z: 0.5 }
  return { click, x: 0.5 - side[0] * PANEL / 2, z: 0.5 - side[1] * PANEL / 2 }
}
