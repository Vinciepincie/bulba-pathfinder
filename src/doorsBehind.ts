// The doors and gates a walk opened and has still to close (`Movements.closeDoorsBehind`). A door that was open already
// is not in here: it is left as it was found.
import { Vec3 } from 'vec3'
import { isOpen, isPowered } from './doorway.js'
import type { DoorBlock } from './doorway.js'

type XYZ = { x: number, y: number, z: number }
type Cell = readonly [number, number, number]

/** Half the body and half a cell: from here on the hitbox is out of the doorway. */
const CLEAR = 0.8
/** Farther from the body than this, a door is given up on. */
const LOST = 8
/** A click the server has not answered with an open door by now (ms) opened nothing. */
const UNANSWERED = 3000

interface Host {
  entity: { position: Vec3 }
  entities?: Record<string, { position?: XYZ, width?: number } | undefined>
  blockAt: (pos: Vec3) => unknown
}

const across = (p: XYZ, d: Vec3): number => Math.max(Math.abs(p.x - d.x - 0.5), Math.abs(p.z - d.z - 0.5))

export class DoorsBehind {
  /** `seen`: the door has read open since the click. `held`: redstone keeps it open and shuts it itself. */
  private doors: Array<{ at: Vec3, clicked: number, seen: boolean, held: boolean }> = []

  constructor (private readonly host: object) {}

  get none (): boolean { return this.doors.length === 0 }

  /** A click on `door` that opens it, called before the click; undefined when it closes it. */
  opening (door: DoorBlock & { position: Vec3 }): Vec3 | undefined {
    return isOpen(door) ? undefined : door.position.floored()
  }

  add (door: Vec3): void {
    this.drop(door)
    this.doors.push({ at: door, clicked: performance.now(), seen: false, held: false })
  }

  drop (door: Vec3): void {
    this.doors = this.doors.filter(d => !d.at.equals(door))
  }

  clear (): void {
    this.doors = []
  }

  /** The doors still open that the walk along `ahead` does not come back through. */
  private left (ahead: readonly Cell[]): Vec3[] {
    if (this.none) return []
    const bot = this.host as Host
    this.doors = this.doors.filter(d => {
      const b = bot.blockAt(d.at) as DoorBlock | null
      if (b === null || d.at.offset(0.5, 0.5, 0.5).distanceTo(bot.entity.position) > LOST) return false
      d.held = isPowered(b)
      if (isOpen(b)) d.seen = true
      else if (d.seen || performance.now() - d.clicked > UNANSWERED) return false
      return true
    })
    return this.doors.filter(d => d.seen && !d.held).map(d => d.at).filter(d => !ahead.some(([x, y, z]) => x === d.x && z === d.z && Math.abs(y - d.y) <= 1))
  }

  /** The door to close now: the body is out of it, in reach, and nobody else stands in it. */
  due (ahead: readonly Cell[], inReach: (door: Vec3) => boolean): Vec3 | undefined {
    const bot = this.host as Host
    return this.left(ahead).find(d => across(bot.entity.position, d) >= CLEAR && inReach(d) &&
      !Object.values(bot.entities ?? {}).some(e => e !== undefined && e !== bot.entity && e.position !== undefined &&
        Math.abs(e.position.y - d.y) < 2 && across(e.position, d) < 0.5 + (e.width ?? 0.6) / 2))
  }

  /** The body still stands in a doorway it walks out of. */
  leaving (ahead: readonly Cell[]): boolean {
    const p = (this.host as Host).entity.position
    return this.left(ahead).some(d => Math.abs(p.y - d.y) < 2 && across(p, d) < CLEAR)
  }
}
