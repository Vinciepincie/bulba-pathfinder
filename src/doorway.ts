// Where a body walks through an open door. The open panel takes 3/16 of the doorway: a 0.6 wide body on the cell's
// centre line clears it by 0.0125 blocks, so it walks the middle of what the panel leaves.

/** What this reads of a door block. */
export interface DoorBlock {
  shapes: number[][]
  getProperties?: () => Record<string, unknown>
}

/** The side of the cell an opened panel stands on, hinge left; hinge right is the opposite side. */
const OPEN_LEFT: Readonly<Record<string, readonly [number, number]>> = {
  north: [-1, 0], south: [1, 0], west: [0, 1], east: [0, -1]
}
/** Panel thickness of every door. */
const PANEL = 3 / 16

/** The side ([x, z], one of them 0) the panel stands on once the door is open, or null when the block cannot tell. */
export function openPanelSide (door: DoorBlock): readonly [number, number] | null {
  const props = door.getProperties?.() ?? {}
  if (props.open === true || props.open === 'true') {
    const s = door.shapes[0]
    if (s === undefined) return null
    if (s[3] - s[0] < 0.5) return [s[0] > 0.5 ? 1 : -1, 0]
    if (s[5] - s[2] < 0.5) return [0, s[2] > 0.5 ? 1 : -1]
    return null
  }
  const left = OPEN_LEFT[String(props.facing)]
  if (left === undefined || (props.hinge !== 'left' && props.hinge !== 'right')) return null
  // `|| 0` turns -0 into 0.
  return props.hinge === 'left' ? left : [-left[0] || 0, -left[1] || 0]
}

/** The point in the cell (0..1) to walk through once the door is open: the middle of the free part. */
export function doorwayAim (door: DoorBlock): { x: number, z: number } {
  const side = openPanelSide(door)
  if (side === null) return { x: 0.5, z: 0.5 }
  return { x: 0.5 - side[0] * PANEL / 2, z: 0.5 - side[1] * PANEL / 2 }
}
