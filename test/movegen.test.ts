// Unit-level MoveGen checks on tiny snapshots: each move family (forward,
// jumpUp, dropDown, diagonal, parkour, ladder-up) probed in isolation against
// hand-built 3x3x3-ish scenes, plus entity-weight costs and the
// boundaryTouched flag. Complements the differential scene tests — here we
// assert exact target cells, exact costs and exact meta bits.
import { expect } from 'chai'
import {
  VoxelWorld,
  makeFakeBot,
  makeOurMovements,
  lutFor,
  snapshotFromWorld,
  mcData,
  Block,
  AIR,
  STONE,
  WATER,
  LADDER,
  OAK_FENCE,
  OAK_FENCE_DRY,
  LADDER_DRY,
  MANGROVE_STAIRS,
  CREEPER_HEAD,
  LAVA,
  VINE,
  STONE_SLAB_BOTTOM
} from './helpers/voxelWorld.js'
import { MoveGen, META_PARKOUR, META_BOUNCE, META_CHAIN, META_RUN, META_AIM, MOM_NONE, momentumOf, momentumDx, momentumDz } from '../src/moveGen.js'
import { Snapshot } from '../src/snapshot.js'
import { rasterizeVolumes } from '../src/volumes.js'
import type { CostVolume } from '../src/volumes.js'
import { Solver } from '../src/solver.js'
import { fastEvaluator } from '../src/fastEvaluator.js'
import { serializeGoal } from '../src/goalSerde.js'
import { GoalBlock } from '../src/goals.js'
import { computeDigData } from '../src/digData.js'

interface GenMove {
  x: number
  y: number
  z: number
  cost: number
  meta: number
  /** Slime stand cell index of a bounce move, -1 otherwise. */
  via: number
  /** AIM byte of an aimed parkour move (META_AIM), 0 otherwise. */
  aim: number
}

interface GenCtx {
  gen: MoveGen
  snap: Snapshot
}

/** Build bot → movements → lut → snapshot → MoveGen over one voxel world. */
// The move-generator tests pin the COMFORTABLE envelope (the profile's safety
// margin): the zero-margin fallback (allowParkourTight) is off unless a test
// turns it on, or every "this jump is out of reach" assertion would meet the
// dearer tight edge that is offered in its place.
function makeGen (world: VoxelWorld, overrides: Record<string, unknown> = {}, volumes: CostVolume[] = []): GenCtx {
  const bot = makeFakeBot(world)
  const movements = makeOurMovements(bot, { allowParkourTight: false, ...overrides })
  const lut = lutFor(bot, movements)
  const snap = snapshotFromWorld(world, lut)
  snap.volume = rasterizeVolumes(snap.meta, volumes)?.data ?? null
  const gen = new MoveGen(snap, movements.toConfig(), null)
  return { gen, snap }
}

/** One forbidden cell, as a volume list. */
function forbid (x: number, y: number, z: number): CostVolume[] {
  return [{ cost: 'forbidden', cells: [{ x, y, z }] }]
}

/** Same but with sparse entity weights injected before MoveGen construction. */
function makeGenWithEntities (
  world: VoxelWorld,
  entities: Array<{ x: number, y: number, z: number, weight: number }>,
  overrides: Record<string, unknown> = {}
): GenCtx {
  const bot = makeFakeBot(world)
  const movements = makeOurMovements(bot, overrides)
  const lut = lutFor(bot, movements)
  const snap = snapshotFromWorld(world, lut)
  snap.entityIdx = Int32Array.from(entities.map(e => idxOf(snap, e.x, e.y, e.z)))
  snap.entityWeight = Int32Array.from(entities.map(e => e.weight))
  const gen = new MoveGen(snap, movements.toConfig(), null)
  return { gen, snap }
}

function idxOf (snap: Snapshot, x: number, y: number, z: number): number {
  return snap.index(x, y, z)
}

/** Run generate() and decode outIdx back into world coordinates. */
function movesOf (ctx: GenCtx, x: number, y: number, z: number): GenMove[] {
  const { gen, snap } = ctx
  gen.generate(x, y, z)
  const m = snap.meta
  const out: GenMove[] = []
  for (let i = 0; i < gen.outCount; i++) {
    const idx = gen.outIdx[i]
    const lx = idx % m.w
    const rest = (idx - lx) / m.w
    const lz = rest % m.l
    const ly = (rest - lz) / m.l
    const mv: GenMove = {
      x: lx + m.x0,
      y: ly + m.y0,
      z: lz + m.z0,
      cost: gen.outCost[i],
      meta: gen.outMeta[i],
      via: gen.outVia[i],
      aim: gen.outAim[i]
    }
    // Decode round-trip: our arithmetic must agree with Snapshot.index().
    expect(idxOf(snap, mv.x, mv.y, mv.z)).to.equal(idx)
    out.push(mv)
  }
  return out
}

function at (moves: GenMove[], x: number, y: number, z: number): GenMove[] {
  return moves.filter(mv => mv.x === x && mv.y === y && mv.z === z)
}

/** A bottom stone slab state (collision top 0.5) for fractional-height steps. */
function bottomSlabState (): number {
  const t = mcData.blocksByName.stone_slab as unknown as { minStateId: number, maxStateId: number }
  for (let s = t.minStateId; s <= t.maxStateId; s++) {
    const b = Block.fromStateId(s, 0) as unknown as { getProperties: () => Record<string, unknown>, shapes: number[][] }
    if (b.getProperties().type === 'bottom') {
      expect(b.shapes[0][4]).to.equal(0.5)
      return s
    }
  }
  throw new Error('no bottom stone_slab state in 1.21.1 registry')
}

describe('MoveGen', () => {
  describe('forward', () => {
    it('flat floor: exactly one forward move per cardinal, cost 1, plus 4 diagonals', () => {
      const world = new VoxelWorld({ x0: -2, y0: 0, z0: -2, x1: 2, y1: 5, z1: 2 })
      world.fill(-2, 0, -2, 2, 0, 2, STONE)
      const ctx = makeGen(world)
      const moves = movesOf(ctx, 0, 1, 0)

      // 4 forward + 4 diagonal; no jump/drop/parkour/up applies on open floor.
      expect(ctx.gen.outCount).to.equal(8)
      for (const [dx, dz] of [[-1, 0], [1, 0], [0, -1], [0, 1]]) {
        const hits = at(moves, dx, 1, dz)
        expect(hits, `forward to (${dx},1,${dz})`).to.have.length(1)
        expect(hits[0].cost).to.equal(1)
        expect(hits[0].meta).to.equal(0)
      }
    })

    it('hole ahead: forward rejected, dropDown fires to the landing cell (cost 1)', () => {
      const world = new VoxelWorld({ x0: -2, y0: 0, z0: -2, x1: 4, y1: 8, z1: 2 })
      world.fill(-2, 3, -2, 0, 3, 2, STONE) // start platform, stand at y=4
      world.fill(1, 1, -2, 4, 1, 2, STONE) // landing floor, stand at y=2
      const moves = movesOf(makeGen(world), 0, 4, 0)

      expect(at(moves, 1, 4, 0), 'no forward over the hole').to.have.length(0)
      const drop = at(moves, 1, 2, 0)
      expect(drop, 'dropDown to (1,2,0)').to.have.length(1)
      expect(drop[0].cost).to.equal(1)
      expect(drop[0].meta).to.equal(0)
    })

    it('2-high wall ahead: no move into that column at all', () => {
      const world = new VoxelWorld({ x0: -2, y0: 0, z0: -2, x1: 2, y1: 6, z1: 2 })
      world.fill(-2, 0, -2, 2, 0, 2, STONE)
      world.set(1, 1, 0, STONE)
      world.set(1, 2, 0, STONE)
      const moves = movesOf(makeGen(world), 0, 1, 0)
      expect(moves.filter(mv => mv.x === 1 && mv.z === 0)).to.have.length(0)
    })
  })

  describe('jumpUp', () => {
    it('1-high step with headroom: cost 2 to (dx, y+1, dz)', () => {
      const world = new VoxelWorld({ x0: -2, y0: 0, z0: -2, x1: 2, y1: 6, z1: 2 })
      world.fill(-2, 0, -2, 2, 0, 2, STONE)
      world.set(1, 1, 0, STONE) // the step
      const moves = movesOf(makeGen(world), 0, 1, 0)

      const up = at(moves, 1, 2, 0)
      expect(up).to.have.length(1)
      expect(up[0].cost).to.equal(2)
      expect(up[0].meta).to.equal(0)
      // and the plain forward into the step's feet cell is rejected
      expect(at(moves, 1, 1, 0)).to.have.length(0)
    })

    it('no headroom (block at y+2 over current cell): jumpUp rejected', () => {
      const world = new VoxelWorld({ x0: -2, y0: 0, z0: -2, x1: 2, y1: 6, z1: 2 })
      world.fill(-2, 0, -2, 2, 0, 2, STONE)
      world.set(1, 1, 0, STONE) // the step
      world.set(0, 3, 0, STONE) // ceiling above the start (blockA)
      const moves = movesOf(makeGen(world), 0, 1, 0)
      expect(at(moves, 1, 2, 0)).to.have.length(0)
    })

    it('step of effective height 1.5 (slab floor → full block): rejected (>1.2)', () => {
      const world = new VoxelWorld({ x0: -2, y0: 0, z0: -2, x1: 3, y1: 6, z1: 2 })
      world.fill(-2, 0, -2, 3, 0, 2, STONE)
      world.set(0, 0, 0, bottomSlabState()) // stand on collision top 0.5
      world.set(1, 1, 0, STONE) // target top at 2.0 → rise 1.5
      const moves = movesOf(makeGen(world), 0, 1, 0)
      expect(at(moves, 1, 2, 0)).to.have.length(0)
    })
  })

  describe('dropDown', () => {
    // Upstream (and our findLanding) measures maxDropDown to the landing
    // BLOCK: node.y - blockY <= maxDropDown. A stand-cell drop of d puts the
    // block at node.y - d - 1, so with maxDropDown=4 drops d=1..3 pass and
    // d=4 (ledge face of 5 counting to the block) is rejected.
    function dropWorld (d: number): VoxelWorld {
      const world = new VoxelWorld({ x0: -2, y0: 0, z0: -2, x1: 3, y1: d + 6, z1: 2 })
      world.fill(1, 1, -2, 3, 1, 2, STONE) // landing floor, stand at y=2
      world.fill(-2, 1 + d, -2, 0, 1 + d, 2, STONE) // start platform, stand at 2+d
      return world
    }

    for (const d of [1, 2, 3]) {
      it(`stand-cell drop of ${d}: one move to the landing cell, cost 1`, () => {
        const moves = movesOf(makeGen(dropWorld(d)), 0, 2 + d, 0)
        const drop = at(moves, 1, 2, 0)
        expect(drop).to.have.length(1)
        expect(drop[0].cost).to.equal(1)
        expect(drop[0].meta).to.equal(0)
      })
    }

    it('stand-cell drop of 4: rejected with maxDropDown=4, allowed with 5', () => {
      const rejected = movesOf(makeGen(dropWorld(4)), 0, 6, 0)
      expect(at(rejected, 1, 2, 0)).to.have.length(0)

      const allowed = movesOf(makeGen(dropWorld(4), { maxDropDown: 5 }), 0, 6, 0)
      const drop = at(allowed, 1, 2, 0)
      expect(drop).to.have.length(1)
      expect(drop[0].cost).to.equal(1)
    })

    function waterDropWorld (): VoxelWorld {
      const world = new VoxelWorld({ x0: -2, y0: 0, z0: -2, x1: 3, y1: 12, z1: 2 })
      world.fill(-2, 7, -2, 0, 7, 2, STONE) // start platform, stand at y=8
      world.fill(1, 0, -2, 3, 0, 2, STONE)
      world.fill(1, 1, -2, 3, 2, 2, WATER) // pool, surface stand cell y=2
      return world
    }

    it('6-drop into water: allowed with infiniteLiquidDropdownDistance=true', () => {
      const moves = movesOf(makeGen(waterDropWorld()), 0, 8, 0)
      const drop = at(moves, 1, 2, 0)
      expect(drop).to.have.length(1)
      expect(drop[0].cost).to.equal(1)
    })

    it('6-drop into water: rejected with infiniteLiquidDropdownDistance=false', () => {
      const moves = movesOf(makeGen(waterDropWorld(), { infiniteLiquidDropdownDistance: false }), 0, 8, 0)
      expect(at(moves, 1, 2, 0)).to.have.length(0)
    })
  })

  describe('diagonal', () => {
    function diagWorld (): VoxelWorld {
      const world = new VoxelWorld({ x0: -2, y0: 0, z0: -2, x1: 2, y1: 5, z1: 2 })
      world.fill(-2, 0, -2, 2, 0, 2, STONE)
      return world
    }

    it('free corners: diagonal move cost SQRT2', () => {
      const moves = movesOf(makeGen(diagWorld()), 0, 1, 0)
      const diag = at(moves, 1, 1, 1)
      expect(diag).to.have.length(1)
      expect(diag[0].cost).to.be.closeTo(Math.SQRT2, 1e-12)
      expect(diag[0].meta).to.equal(0)
    })

    it('one corner blocked: still allowed via the free side, cost SQRT2', () => {
      const world = diagWorld()
      world.set(0, 1, 1, STONE) // corner C1 blocked (min(cost1,cost2) → free side)
      const moves = movesOf(makeGen(world), 0, 1, 0)
      const diag = at(moves, 1, 1, 1)
      expect(diag).to.have.length(1)
      expect(diag[0].cost).to.be.closeTo(Math.SQRT2, 1e-12)
    })

    it('both corners blocked: rejected (min side cost 100 → total > 100)', () => {
      const world = diagWorld()
      world.set(0, 1, 1, STONE) // corner C1
      world.set(1, 1, 0, STONE) // corner C2
      const moves = movesOf(makeGen(world), 0, 1, 0)
      expect(at(moves, 1, 1, 1)).to.have.length(0)
    })
  })

  describe('parkour', () => {
    function gapWorld (gap: number): VoxelWorld {
      const far = gap + 1
      const world = new VoxelWorld({ x0: -2, y0: 0, z0: -2, x1: far + 2, y1: 6, z1: 2 })
      world.fill(-2, 0, -2, 0, 0, 2, STONE) // start side
      world.fill(far, 0, -2, far + 2, 0, 2, STONE) // far side
      return world
    }

    it('1-cell gap (distance-2 jump): META_PARKOUR move to (2,1,0), cost 1', () => {
      const moves = movesOf(makeGen(gapWorld(1)), 0, 1, 0)
      expect(at(moves, 1, 1, 0), 'no plain forward over the gap').to.have.length(0)
      const parkour = moves.filter(mv => (mv.meta & META_PARKOUR) !== 0)
      expect(parkour).to.have.length(1)
      expect(parkour[0]).to.deep.equal({ x: 2, y: 1, z: 0, cost: 1, meta: META_PARKOUR, via: -1, aim: 0 })
    })

    it('3-cell gap (distance-4 jump): present with sprinting, absent without', () => {
      const sprint = movesOf(makeGen(gapWorld(3)), 0, 1, 0)
      const jump = at(sprint, 4, 1, 0)
      expect(jump).to.have.length(1)
      expect(jump[0].meta).to.equal(META_PARKOUR)
      expect(jump[0].cost).to.equal(1)

      const noSprint = movesOf(makeGen(gapWorld(3), { allowSprinting: false }), 0, 1, 0)
      expect(noSprint.filter(mv => (mv.meta & META_PARKOUR) !== 0)).to.have.length(0)
    })

    it('ceiling over the start (y+2): forward parkour absent', () => {
      const world = gapWorld(1)
      world.set(0, 3, 0, STONE) // ceilingClear = false from the start
      const moves = movesOf(makeGen(world), 0, 1, 0)
      expect(at(moves, 2, 1, 0)).to.have.length(0)
      expect(moves.filter(mv => (mv.meta & META_PARKOUR) !== 0)).to.have.length(0)
    })
  })

  describe('extended parkour (allowParkourExtended)', () => {
    const FLAG = { allowParkourExtended: true }
    const KNIGHT = Math.hypot(2, 1) + 0.5
    const FULL = Math.hypot(2, 2) + 0.5

    /** Start pillar at (0,0) and one landing pillar per +x/+z diagonal target, over void.
     * y0 sits below the pillars: the landing scan (upstream findLanding
     * convention) cannot land on floors at the world-box bottom. */
    function pillarWorld (): VoxelWorld {
      const world = new VoxelWorld({ x0: -3, y0: -2, z0: -3, x1: 5, y1: 7, z1: 5 })
      world.set(0, 0, 0, STONE)
      world.set(2, 0, 1, STONE) // knight (2,1)
      world.set(1, 0, 2, STONE) // knight (1,2)
      world.set(2, 0, 2, STONE) // full (2,2) — its corner cells (2,1)/(1,2) hold
      return world //             exactly-level pillar tops, which must NOT veto
    }

    it('generates exactly the three +x/+z jumps, META_PARKOUR, exact costs', () => {
      const moves = movesOf(makeGen(pillarWorld(), FLAG), 0, 1, 0)
      expect(moves).to.have.length(3)
      expect(moves.every(mv => mv.meta === META_PARKOUR)).to.equal(true)
      expect(at(moves, 2, 1, 1)[0].cost).to.be.closeTo(KNIGHT, 1e-12)
      expect(at(moves, 1, 1, 2)[0].cost).to.be.closeTo(KNIGHT, 1e-12)
      expect(at(moves, 2, 1, 2)[0].cost).to.be.closeTo(FULL, 1e-12)
    })

    it('shifted line: a pillar at the corner of the centre line moves the jump a hitbox-width aside (Lateral Leaps)', () => {
      // Take-off block at (0,0,0), landing block at (-1,0,3): the (-1,3)
      // centre line's corner cells are (0,2) and (-1,1). A body-high pillar
      // at (-1,1) refuses the centre line; the line shifted EAST (world +x,
      // AIM_VARIANTS[3] = -0.35 parallel, the table's +0.35 mirrored) clears it
      // and is emitted instead, dearer by SHIFT_COST and flagged for the
      // executor. A second pillar on the east side (1,0), which the shifted
      // line's take-off overhang sweeps, leaves nothing.
      const world = new VoxelWorld({ x0: -4, y0: -2, z0: -3, x1: 4, y1: 7, z1: 6 })
      world.set(0, 0, 0, STONE)
      world.set(-1, 0, 3, STONE)
      const plain = at(movesOf(makeGen(world, FLAG), 0, 1, 0), -1, 1, 3)
      expect(plain).to.have.length(1)
      expect(plain[0].meta).to.equal(META_PARKOUR)
      expect(plain[0].cost).to.be.closeTo(Math.hypot(1, 3) + 0.5, 1e-12)

      world.set(-1, 1, 1, STONE)
      world.set(-1, 2, 1, STONE)
      const shifted = at(movesOf(makeGen(world, FLAG), 0, 1, 0), -1, 1, 3)
      expect(shifted.length).to.be.at.least(1)
      // cheapest of the aimed lines that clear: the 0.35 parallel one, the
      // table's +side (variant 3) mirrored in world space (sx*sz < 0)
      const best0 = shifted.reduce((p, q) => (p.cost <= q.cost ? p : q))
      expect(best0.meta).to.equal(META_PARKOUR | META_AIM)
      expect(best0.aim).to.equal(3 | 0x80)
      expect(best0.cost).to.be.closeTo(Math.hypot(1, 3) + 0.5 + 1, 1e-12)

      world.set(1, 1, 0, STONE)
      world.set(1, 2, 0, STONE)
      // nothing that takes off from the east side of the block any more
      // (variants 3, 5, 9, 12 mirrored...): every surviving line leaves from
      // the centre or the west, and none is the 0.35 parallel one
      const rest = at(movesOf(makeGen(world, FLAG), 0, 1, 0), -1, 1, 3)
      expect(rest.some(mv => mv.aim === (3 | 0x80))).to.equal(false)
    })

    it('shifted line: a corner the centre line clips by centimetres takes the SMALL shift (Tuning Forks)', () => {
      // (1,4) down one: the centre line's hitbox enters the corner cell (1,1)
      // by 0.2 on both axes, over the 0.15 nick allowance. A body-high pillar
      // there refuses it; 0.2 to the west clears the pillar with the body
      // still inside its own column at both ends, so that line is the one
      // emitted (cheaper than the big shift, which would also fly).
      const world = new VoxelWorld({ x0: -4, y0: -3, z0: -4, x1: 5, y1: 7, z1: 7 })
      world.set(0, 0, 0, STONE)
      world.set(0, 0, -1, STONE)
      world.set(0, 0, -2, STONE)
      world.set(1, -1, 4, STONE)
      const plain = at(movesOf(makeGen(world, FLAG), 0, 1, 0), 1, 0, 4)
      expect(plain).to.have.length(1)
      expect(plain[0].meta & META_AIM).to.equal(0)
      expect(plain[0].aim).to.equal(0)
      world.set(1, 1, 1, STONE)
      world.set(1, 2, 1, STONE)
      const shifted = at(movesOf(makeGen(world, FLAG), 0, 1, 0), 1, 0, 4)
      expect(shifted.length).to.be.at.least(1)
      const best = shifted.reduce((a, b) => (a.cost <= b.cost ? a : b))
      expect(best.meta & META_AIM).to.equal(META_AIM)
      expect(best.aim).to.equal(1) // +0.2 parallel, not mirrored
      expect(best.cost).to.be.closeTo(plain[0].cost + 0.5, 1e-12)
    })

    it('edge panels: the step across an inner corner is a hop, and a diagonal off the panel gets no run (mcc-2-2)', () => {
      // Two walls with open-trapdoor ledges: wall A's west face (panels in
      // column x=0, z 0..2, against the east edge of their cells) and wall
      // B's north face (panels in row z=3, x -3..-1, against the south edge).
      const trapdoor = (facing: string): number => {
        const t = mcData.blocksByName.birch_trapdoor as unknown as { minStateId: number, maxStateId: number }
        for (let s = t.minStateId; s <= t.maxStateId; s++) {
          const p = (Block.fromStateId(s, 0) as unknown as { getProperties: () => Record<string, unknown> }).getProperties()
          if (String(p.facing) === facing && String(p.half) === 'top' && String(p.open) === 'true' &&
              String(p.powered) === 'false' && String(p.waterlogged) === 'false') return s
        }
        throw new Error('no trapdoor state')
      }
      const world = new VoxelWorld({ x0: -6, y0: -3, z0: -3, x1: 4, y1: 6, z1: 7 })
      for (let z = 0; z <= 3; z++) for (let y = -1; y <= 2; y++) world.set(1, y, z, STONE) // wall A
      for (let z = 0; z <= 2; z++) world.set(0, 0, z, trapdoor('west'))
      for (let x = -3; x <= -1; x++) for (let y = -1; y <= 2; y++) world.set(x, y, 4, STONE) // wall B
      for (let x = -3; x <= -1; x++) world.set(x, 0, 3, trapdoor('north'))
      const gen = makeGen(world, { ...FLAG, allowParkourMomentum: true })
      // from the END of ledge A: the diagonal to ledge B's first cell is a hop
      const hop = at(movesOf(gen, 0, 1, 2), -1, 1, 3)
      expect(hop).to.have.length(1)
      expect(hop[0].meta).to.equal(META_PARKOUR)
      expect(hop[0].cost).to.be.closeTo(Math.SQRT2 + 0.5, 1e-12)
      // along the ledge it is still a walk
      const walk = at(movesOf(gen, 0, 1, 1), 0, 1, 2)
      expect(walk).to.have.length(1)
      expect(walk[0].meta).to.equal(0)
      // and from the middle of ledge A no (-2,+2) across the panel's width
      expect(at(movesOf(gen, 0, 1, 1), -2, 1, 3)).to.have.length(0)
    })

    it('tight jump: what only the zero-margin envelope flies is offered at TIGHT_COST, run-flagged (mcc-4-1)', () => {
      // Ladder Hops: from a 1x1 pillar, catch a ladder (4,5) away and two
      // below. Inside the 0.1 safety margin: refused comfortably, offered
      // tight at +6, and plain-priced for a zero-margin profile.
      const world = new VoxelWorld({ x0: -3, y0: -6, z0: -3, x1: 9, y1: 7, z1: 9 })
      world.set(0, 0, 0, STONE)
      world.set(4, -1, 5, LADDER)
      world.set(4, -1, 6, STONE)
      const MOMF = { ...FLAG, allowParkourMomentum: true }
      expect(at(movesOf(makeGen(world, MOMF), 0, 1, 0), 4, -1, 5)).to.have.length(0)
      const tight = at(movesOf(makeGen(world, { ...MOMF, allowParkourTight: true }), 0, 1, 0), 4, -1, 5)
      expect(tight).to.have.length(1)
      expect(tight[0].meta).to.equal(META_PARKOUR | META_RUN)
      const risky = at(movesOf(makeGen(world, { ...MOMF, parkourSafetyMargin: 0, allowParkourTight: true }), 0, 1, 0), 4, -1, 5)
      expect(risky).to.have.length(1)
      expect(tight[0].cost).to.be.closeTo(risky[0].cost + 6, 1e-12)
    })

    it('shifted line: never from or onto a narrow support', () => {
      const world = new VoxelWorld({ x0: -4, y0: -2, z0: -3, x1: 4, y1: 7, z1: 6 })
      world.set(0, 0, 0, STONE)
      world.set(-1, 0, 3, STONE)
      world.set(-1, 1, 1, STONE)
      world.set(-1, 2, 1, STONE)
      expect(at(movesOf(makeGen(world, FLAG), 0, 1, 0), -1, 1, 3).length).to.be.at.least(1)
      world.set(-1, 0, 3, OAK_FENCE)
      expect(at(movesOf(makeGen(world, FLAG), 0, 1, 0), -1, 1, 3)).to.have.length(0)
      expect(at(movesOf(makeGen(world, FLAG), 0, 1, 0), -1, 2, 3)).to.have.length(0)
    })

    it('flag off (default), sprint off or parkour off: nothing', () => {
      expect(movesOf(makeGen(pillarWorld()), 0, 1, 0)).to.have.length(0)
      expect(movesOf(makeGen(pillarWorld(), { ...FLAG, allowSprinting: false }), 0, 1, 0)).to.have.length(0)
      expect(movesOf(makeGen(pillarWorld(), { ...FLAG, allowParkour: false }), 0, 1, 0)).to.have.length(0)
    })

    it('ceiling over the start (y+2): head-hitter class — flat hops survive', () => {
      // A lid 2 above the feet no longer kills the jumps: the arc bonks at
      // +0.2 and flies flattened (J_LOW rows). The knight hops fit the
      // bonked reach; the (2,2) full diagonal does NOT survive here — its
      // bonked arc dips below takeoff level over the corner cells, which
      // hold the same-level neighbor pillars (real clip, correctly vetoed).
      const world = pillarWorld()
      world.set(0, 3, 0, STONE)
      const moves = movesOf(makeGen(world, FLAG), 0, 1, 0)
      expect(at(moves, 2, 1, 1)).to.have.length(1)
      expect(at(moves, 1, 1, 2)).to.have.length(1)
      expect(at(moves, 2, 1, 2)).to.have.length(0)

      // With clear corners the bonked (2,2) is legal.
      const clear = new VoxelWorld({ x0: -3, y0: -2, z0: -3, x1: 5, y1: 7, z1: 5 })
      clear.set(0, 0, 0, STONE)
      clear.set(2, 0, 2, STONE)
      clear.set(0, 3, 0, STONE)
      expect(at(movesOf(makeGen(clear, FLAG), 0, 1, 0), 2, 1, 2)).to.have.length(1)
    })

    it('head-hitter up-jumps are impossible; y+1 blockage still vetoes', () => {
      // +1 landing under a lid: cannot rise a block with 0.2 of headroom.
      const up = pillarWorld()
      up.set(0, 3, 0, STONE)
      up.set(2, 1, 1, STONE) // raise the (2,1) landing to flight level
      expect(at(movesOf(makeGen(up, FLAG), 0, 1, 0), 2, 2, 1)).to.have.length(0)

      // A block at HEAD height over a line cell blocks the body — veto.
      const body = pillarWorld()
      body.set(1, 2, 1, STONE) // y+1 over shared line cell (1,1)
      // (the centre lines: an aimed line that does not sweep that cell still flies)
      expect(movesOf(makeGen(body, FLAG), 0, 1, 0).filter(mv => (mv.meta & META_PARKOUR) !== 0 && mv.aim === 0)).to.have.length(0)
    })

    it('corner nick is cleared (vanilla slides); real cuts and line cells veto', () => {
      // (0,1) is only NICKED by the (2,1) flight — under 0.15 penetration on
      // the shallow axis, which vanilla resolves as a per-axis slide — so
      // that jump survives. The same cell is a LINE cell of (1,2) and a real
      // corner cut of (2,2): a fence poking 1.5 up vetoes both.
      const world = pillarWorld()
      world.set(0, 0, 1, OAK_FENCE)
      const moves = movesOf(makeGen(world, FLAG), 0, 1, 0)
      expect(at(moves, 2, 1, 1)).to.have.length(1)
      expect(at(moves, 1, 1, 2)).to.have.length(0)
      expect(at(moves, 2, 1, 2)).to.have.length(0)
    })

    it('fence under the apex is cleared; the same fence near takeoff vetoes', () => {
      // Long running (4,0): over the middle line cell the feet are at apex
      // (mf ≈ 0.87 → clears a 1.5 fence top), but right after takeoff the
      // feet are still at ground level (mf = 0 → the fence pokes in).
      const build = (fenceX: number): VoxelWorld => {
        const w = new VoxelWorld({ x0: -4, y0: -2, z0: -4, x1: 8, y1: 7, z1: 4 })
        w.set(0, 0, 0, STONE) // takeoff, stand y=1
        w.set(-1, 0, 0, STONE) // run-up cell
        w.set(4, 0, 0, STONE) // landing
        w.set(fenceX, 0, 0, OAK_FENCE)
        return w
      }
      // the CENTRE line (aim 0); past a lone post an aimed line goes beside it
      const ext = (w: VoxelWorld): unknown[] => at(movesOf(makeGen(w, FLAG), 0, 1, 0), 4, 1, 0).filter(mv => mv.aim === 0)
      expect(ext(build(2)), 'apex clears the fence').to.have.length(1)
      expect(ext(build(1)), 'fence right after takeoff vetoes').to.have.length(0)
      const beside = at(movesOf(makeGen(build(1), FLAG), 0, 1, 0), 4, 1, 0).filter(mv => mv.aim !== 0)
      expect(beside.length, 'an aimed line passes beside the post').to.be.at.least(1)
      // only the lines a whole hitbox beside it: the 0.2 / 0.35 parallels still touch the post
      expect(beside.some(mv => (mv.aim & 0x7f) <= 4)).to.equal(false)
    })

    it('supersedes upstream\'s cardinal parkour rather than coexisting with it', () => {
      // Upstream's generator charges a flat 1 for a jump covering up to four
      // blocks — less than one walking step — and applies neither the reach
      // envelope nor the swept-corridor clearance. Left switched on beside the
      // table it wins every tie, so it re-offers, at a cheaper price, exactly
      // the jumps parkourExtTarget just vetoed (the fence case above), and A*
      // buys distance with jumps: on 2b2t spawn that produced a plan costing
      // 74.1 against upstream's 76.6 that was 3.5 blocks LONGER to walk. It
      // also makes the octile heuristic inadmissible (h = 4 over a cost-1
      // edge), so the search is not optimal under its own model either.
      //
      // Keeping it is not a reachability argument: over 120 seeded worlds and
      // 108k parkour-bearing nodes it reached 22.5k targets the table does
      // not, and a prismarine-physics rollout of a sample of those — from the
      // cell centre, the take-off corner, and one and two blocks of run-up —
      // could fly 1.1% of them. The rest are jumps the bot cannot make, each
      // one a planned stall.
      // A plain cardinal gap: take-off, three empty cells, landing.
      const world = new VoxelWorld({ x0: -4, y0: -2, z0: -4, x1: 8, y1: 7, z1: 4 })
      world.set(0, 0, 0, STONE)
      world.set(-1, 0, 0, STONE) // run-up cell
      world.set(4, 0, 0, STONE)
      const withTable = movesOf(makeGen(world, FLAG), 0, 1, 0).filter(mv => (mv.meta & META_PARKOUR) !== 0)
      const upstreamOnly = movesOf(makeGen(world), 0, 1, 0).filter(mv => (mv.meta & META_PARKOUR) !== 0)

      expect(upstreamOnly.some(mv => mv.cost === 1), 'upstream prices a jump at one walking step').to.equal(true)
      expect(withTable.some(mv => mv.cost === 1), 'the table never does').to.equal(false)
      for (const mv of withTable) expect(mv.cost).to.be.greaterThan(2)
    })

    it('walkable floor on the flight line: not a gap, all vetoed', () => {
      const world = pillarWorld()
      world.set(1, 0, 1, STONE) // line cell (1,1) is shared by all three targets
      const moves = movesOf(makeGen(world, FLAG), 0, 1, 0)
      expect(moves.filter(mv => (mv.meta & META_PARKOUR) !== 0)).to.have.length(0)
      expect(at(moves, 1, 1, 1)).to.have.length(1) // plain diagonal walk instead
    })

    it('blocked apex cell over the flight line: head-hitter class, knight hops survive', () => {
      const world = pillarWorld()
      world.set(1, 3, 1, STONE) // y+2 over line cell (1,1) — a lid, not a wall
      const moves = movesOf(makeGen(world, FLAG), 0, 1, 0)
      const parkour = moves.filter(mv => (mv.meta & META_PARKOUR) !== 0)
      expect(at(parkour, 2, 1, 1)).to.have.length(1)
      expect(at(parkour, 1, 1, 2)).to.have.length(1)
      // (2,2): bonked arc clips the same-level corner pillars — vetoed.
      expect(at(parkour, 2, 1, 2)).to.have.length(0)
    })

    it('up-jump: flight-level block at the target lands on top, cost +1', () => {
      const world = pillarWorld()
      world.set(2, 1, 1, STONE) // raise the (2,1) landing to flight level
      const moves = movesOf(makeGen(world, FLAG), 0, 1, 0)
      const up = at(moves, 2, 2, 1)
      expect(up).to.have.length(1)
      expect(up[0].meta).to.equal(META_PARKOUR)
      expect(up[0].cost).to.be.closeTo(KNIGHT + 1, 1e-12)
    })

    it('drop-jumps: land below takeoff, capped by maxDropDown', () => {
      const world = new VoxelWorld({ x0: -3, y0: -2, z0: -3, x1: 5, y1: 9, z1: 5 })
      world.fill(0, 0, 0, 0, 3, 0, STONE) // start pillar, stand y=4
      world.set(2, 0, 1, STONE) // landing stands y=1 — a 3-block drop
      const moves = movesOf(makeGen(world, FLAG), 0, 4, 0)
      const drop = at(moves, 2, 1, 1)
      expect(drop).to.have.length(1)
      expect(drop[0].cost).to.be.closeTo(KNIGHT, 1e-12)
      expect(drop[0].meta).to.equal(META_PARKOUR)
      // A forbidden flight cell (feet or head) removes the centre line; only aimed lines beside it
      // remain, as beside a solid cell. A forbidden landing-column cell removes every line.
      for (const fy of [4, 5]) {
        const left = at(movesOf(makeGen(world, FLAG, forbid(1, fy, 0)), 0, 4, 0), 2, 1, 1)
        expect(left.filter(mv => (mv.meta & META_AIM) === 0)).to.have.length(0)
        const solid = new VoxelWorld({ x0: -3, y0: -2, z0: -3, x1: 5, y1: 9, z1: 5 })
        solid.fill(0, 0, 0, 0, 3, 0, STONE)
        solid.set(2, 0, 1, STONE)
        solid.set(1, fy, 0, STONE)
        expect(left.map(mv => mv.aim)).to.deep.equal(at(movesOf(makeGen(solid, FLAG), 0, 4, 0), 2, 1, 1).map(mv => mv.aim))
      }
      expect(at(movesOf(makeGen(world, FLAG, forbid(2, 3, 1)), 0, 4, 0), 2, 1, 1)).to.have.length(0)

      const capped = movesOf(makeGen(world, { ...FLAG, maxDropDown: 2 }), 0, 4, 0)
      expect(at(capped, 2, 1, 1)).to.have.length(0)
    })

    it('cardinal ladder catch: jump the gap and grab the ladder at flight level', () => {
      const world = new VoxelWorld({ x0: -3, y0: -2, z0: -3, x1: 5, y1: 7, z1: 5 })
      world.set(0, 0, 0, STONE) // stand y=1
      world.set(2, 1, 0, LADDER)
      world.set(2, 2, 0, LADDER)
      world.fill(3, 1, 0, 3, 2, 0, STONE) // backing wall
      const moves = movesOf(makeGen(world, FLAG), 0, 1, 0)
      const grab = at(moves, 2, 1, 0)
      expect(grab).to.have.length(1)
      expect(grab[0].cost).to.equal(2.5)
      expect(grab[0].meta).to.equal(META_PARKOUR)
    })

    it('water catch: diagonal jump into a shallow pool', () => {
      const world = pillarWorld()
      world.set(2, 0, 1, WATER) // the (2,1) column holds water instead of a pillar
      const moves = movesOf(makeGen(world, FLAG), 0, 1, 0)
      const splash = at(moves, 2, 0, 1)
      expect(splash).to.have.length(1)
      expect(splash[0].cost).to.be.closeTo(KNIGHT, 1e-12)
      expect(splash[0].meta).to.equal(META_PARKOUR)
    })

    it('long jumps: a 1x1 block is its own run-up — (4,2) works, (5,2) never', () => {
      // A player sprints across the block from its rear edge and jumps at
      // the lip (the run-length envelope, parkourEnvelope.ts J_RUN), so the
      // diagonals up to (4,2) go from a lone block; (5,2) is beyond the
      // physics with or without a cell behind.
      const world = new VoxelWorld({ x0: -4, y0: -2, z0: -4, x1: 6, y1: 7, z1: 6 })
      world.set(0, 0, 0, STONE)
      world.set(3, 0, 1, STONE)
      world.set(3, 0, 2, STONE)
      const lone = movesOf(makeGen(world, FLAG), 0, 1, 0)
      expect(at(lone, 3, 1, 1)[0].cost).to.be.closeTo(Math.hypot(3, 1) + 0.5, 1e-12)
      expect(at(lone, 3, 1, 2)[0].cost).to.be.closeTo(Math.hypot(3, 2) + 0.5, 1e-12)
      const four = new VoxelWorld({ x0: -4, y0: -2, z0: -4, x1: 6, y1: 7, z1: 6 })
      four.set(0, 0, 0, STONE)
      four.set(4, 0, 2, STONE) // nothing under the flight line: a real gap
      expect(at(movesOf(makeGen(four, FLAG), 0, 1, 0), 4, 1, 2)[0].cost).to.be.closeTo(Math.hypot(4, 2) + 0.5, 1e-12)

      const far = new VoxelWorld({ x0: -4, y0: -2, z0: -4, x1: 7, y1: 7, z1: 6 })
      far.set(0, 0, 0, STONE)
      far.set(5, 0, 2, STONE)
      expect(at(movesOf(makeGen(far, FLAG), 0, 1, 0), 5, 1, 2)).to.have.length(0)
      far.set(-1, 0, 0, STONE) // a run-up cell adds nothing: sprint saturates within a block
      expect(at(movesOf(makeGen(far, FLAG), 0, 1, 0), 5, 1, 2)).to.have.length(0)
    })

    it('MLG drop-boost: (5,1) is beyond running flat reach but lands 1 below', () => {
      const world = new VoxelWorld({ x0: -4, y0: -2, z0: -4, x1: 7, y1: 9, z1: 6 })
      world.fill(-1, 0, 0, 0, 1, 0, STONE) // takeoff (stand y=2) + same-level run-up
      world.fill(5, 0, 1, 5, 1, 1, STONE) // flat (5,1) landing at takeoff level…
      const flat = movesOf(makeGen(world, FLAG), 0, 2, 0)
      expect(at(flat, 5, 2, 1)).to.have.length(0) // …3.81 flight > flat running: refused

      world.set(5, 1, 1, AIR) // lower the landing by one: drop adds airtime
      const drop = movesOf(makeGen(world, FLAG), 0, 2, 0)
      const mlg = at(drop, 5, 1, 1)
      expect(mlg).to.have.length(1)
      expect(mlg[0].cost).to.be.closeTo(Math.hypot(5, 1) + 0.5, 1e-12)

      world.set(-1, 1, 0, AIR) // no run-up cell: the block's own 1.38 of run still makes it
      world.set(-1, 0, 0, AIR)
      expect(at(movesOf(makeGen(world, FLAG), 0, 2, 0), 5, 1, 1)).to.have.length(1)
    })

    it('run-up one step lower counts, a full block lower does not (arena spiral3-c)', () => {
      // (4,+1,2) off a lone block needs the block's run plus a cell behind.
      const MOM = { ...FLAG, allowParkourMomentum: true }
      const world = new VoxelWorld({ x0: -4, y0: -3, z0: -4, x1: 7, y1: 7, z1: 6 })
      world.set(0, 0, 0, STONE)
      world.set(4, 1, 2, STONE)
      expect(at(movesOf(makeGen(world, MOM), 0, 1, 0), 4, 2, 2)).to.have.length(0)
      world.set(-1, 0, 0, STONE) // level run-up cell
      expect(at(movesOf(makeGen(world, MOM), 0, 1, 0), 4, 2, 2)).to.have.length(1)
      world.set(-1, 0, 0, AIR)
      world.set(-1, -1, 0, STONE) // a full block lower: getting up it is a jump, not a run
      expect(at(movesOf(makeGen(world, MOM), 0, 1, 0), 4, 2, 2)).to.have.length(0)
    })
  })

  describe('diagonal ladder entry around a pillar corner', () => {
    const FLAG = { allowParkourExtended: true }
    // Stand on (0,0,0); a pillar at x=-1 carries a north-facing ladder on its -z side.
    function cornerWorld (ladderYs: number[]): VoxelWorld {
      const world = new VoxelWorld({ x0: -3, y0: -2, z0: -3, x1: 3, y1: 6, z1: 3 })
      world.set(0, 0, 0, STONE)
      world.fill(-1, 1, 0, -1, 3, 0, STONE)
      for (const y of ladderYs) world.set(-1, y, -1, LADDER_DRY)
      return world
    }

    it('steps diagonally into a ladder cell at the same level, cost SQRT2', () => {
      const moves = movesOf(makeGen(cornerWorld([1, 2]), FLAG), 0, 1, 0)
      const enter = at(moves, -1, 1, -1)
      expect(enter).to.have.length(1)
      expect(enter[0].cost).to.be.closeTo(Math.SQRT2, 1e-9)
      // A forbidden head cell in the only open corner column closes it.
      const blocked = makeGen(cornerWorld([1, 2]), FLAG, forbid(0, 2, -1))
      expect(at(movesOf(blocked, 0, 1, 0), -1, 1, -1)).to.have.length(0)
    })

    it('no diagonal hop up into a ladder: its along-wall speed slides off the column (the hop layer verifies those)', () => {
      const moves = movesOf(makeGen(cornerWorld([2]), FLAG), 0, 1, 0)
      expect(at(moves, -1, 2, -1)).to.have.length(0)
    })

    it('needs one open corner column, and the extended flag', () => {
      const blocked = cornerWorld([1, 2])
      blocked.fill(0, 1, -1, 0, 2, -1, STONE)
      expect(at(movesOf(makeGen(blocked, FLAG), 0, 1, 0), -1, 1, -1)).to.have.length(0)
      expect(at(movesOf(makeGen(cornerWorld([1, 2])), 0, 1, 0), -1, 1, -1)).to.have.length(0)
    })

    it('a bottom-slab take-off reaches neither rung: feet at 0.5 cannot enter y=1, nor rise 1.5 to y=2', () => {
      const world = cornerWorld([1, 2])
      world.set(0, 0, 0, STONE_SLAB_BOTTOM)
      const moves = movesOf(makeGen(world, FLAG), 0, 1, 0)
      expect(at(moves, -1, 1, -1)).to.have.length(0)
      expect(at(moves, -1, 2, -1)).to.have.length(0)
    })

    it('never enters a vine diagonally (no collision box to anchor the catch cell)', () => {
      const world = cornerWorld([])
      world.set(-1, 1, -1, VINE)
      world.set(-1, 2, -1, VINE)
      expect(at(movesOf(makeGen(world, FLAG), 0, 1, 0), -1, 1, -1)).to.have.length(0)
    })

    it('rejects the entry when the open corner column holds lava', () => {
      const world = cornerWorld([1, 2])
      world.set(0, 1, -1, LAVA)
      expect(at(movesOf(makeGen(world, FLAG), 0, 1, 0), -1, 1, -1)).to.have.length(0)
    })
  })

  describe('up (ladder)', () => {
    function ladderWorld (): VoxelWorld {
      const world = new VoxelWorld({ x0: -2, y0: 0, z0: -2, x1: 2, y1: 6, z1: 2 })
      world.fill(-2, 0, -2, 2, 0, 2, STONE)
      return world
    }

    it('ladder at the node with clear y+2: up move to (0,2,0), cost 1', () => {
      const world = ladderWorld()
      world.set(0, 1, 0, LADDER)
      const moves = movesOf(makeGen(world), 0, 1, 0)
      const up = at(moves, 0, 2, 0)
      expect(up).to.have.length(1)
      expect(up[0].cost).to.equal(1)
      expect(up[0].meta).to.equal(0)
    })

    it('ladder starting at head height: a jump into it, extended repertoire only (10 Ways slime room)', () => {
      // Floor at y=0, ladder cells at y 2..4 against a wall: the feet cell
      // (y=1) is air, the head cell is the first ladder.
      const world = ladderWorld()
      world.set(0, 2, 0, LADDER_DRY)
      world.set(0, 3, 0, LADDER_DRY)
      world.set(0, 4, 0, LADDER_DRY)
      world.set(0, 2, 1, STONE)
      world.set(0, 3, 1, STONE)
      world.set(0, 4, 1, STONE)
      expect(at(movesOf(makeGen(world), 0, 1, 0), 0, 2, 0)).to.have.length(0)
      const up = at(movesOf(makeGen(world, { allowParkourExtended: true }), 0, 1, 0), 0, 2, 0)
      expect(up).to.have.length(1)
      expect(up[0].cost).to.equal(2)
      expect(up[0].meta).to.equal(0)
      // and the climb continues as before from inside the ladder
      expect(at(movesOf(makeGen(world, { allowParkourExtended: true }), 0, 2, 0), 0, 3, 0)).to.have.length(1)
    })

    it('ladder but block at y+2: up rejected (safeOrBreak of y+2 is 100)', () => {
      const world = ladderWorld()
      world.set(0, 1, 0, LADDER)
      world.set(0, 3, 0, STONE)
      const moves = movesOf(makeGen(world), 0, 1, 0)
      expect(at(moves, 0, 2, 0)).to.have.length(0)
    })

    it('up cost includes the y+2 safeOrBreak entity weight', () => {
      const world = ladderWorld()
      world.set(0, 1, 0, LADDER)
      const ctx = makeGenWithEntities(world, [{ x: 0, y: 3, z: 0, weight: 2 }])
      const moves = movesOf(ctx, 0, 1, 0)
      const up = at(moves, 0, 2, 0)
      expect(up).to.have.length(1)
      expect(up[0].cost).to.equal(3) // 1 move + 2 entity weight at y+2, entityCost=1
    })

    it('no ladder: no up move', () => {
      const moves = movesOf(makeGen(ladderWorld()), 0, 1, 0)
      expect(at(moves, 0, 2, 0)).to.have.length(0)
    })
  })

  describe('entity weights', () => {
    it('weight 3 at the forward target cell C: forward cost 1 + 3', () => {
      const world = new VoxelWorld({ x0: -2, y0: 0, z0: -2, x1: 2, y1: 5, z1: 2 })
      world.fill(-2, 0, -2, 2, 0, 2, STONE)

      // control: no entities → cost 1
      const clean = movesOf(makeGen(world), 0, 1, 0)
      expect(at(clean, 1, 1, 0)[0].cost).to.equal(1)

      const ctx = makeGenWithEntities(world, [{ x: 1, y: 1, z: 0, weight: 3 }])
      const moves = movesOf(ctx, 0, 1, 0)
      const fwd = at(moves, 1, 1, 0)
      expect(fwd).to.have.length(1)
      expect(fwd[0].cost).to.equal(4) // 1 move + 3*entityCost via safeOrBreak(C)
    })
  })

  describe('boundaryTouched', () => {
    function bigWorld (): VoxelWorld {
      const world = new VoxelWorld({ x0: -6, y0: 0, z0: -6, x1: 6, y1: 8, z1: 6 })
      world.fill(-6, 2, -6, 6, 2, 6, STONE) // floor at y=2, stand at y=3
      return world
    }

    it('interior expansion leaves boundaryTouched false', () => {
      const ctx = makeGen(bigWorld())
      const moves = movesOf(ctx, 0, 3, 0)
      expect(moves.length).to.be.greaterThan(0)
      expect(ctx.gen.boundaryTouched).to.equal(false)
    })

    it('expansion near the box edge sets boundaryTouched', () => {
      const ctx = makeGen(bigWorld())
      movesOf(ctx, 6, 3, 0) // node on the x1 edge: forward east probes x=7, outside the box
      expect(ctx.gen.boundaryTouched).to.equal(true)
    })
  })

  describe('extended parkour: narrow supports, fence tops, ladders, slime', () => {
    const FLAG = { allowParkourExtended: true }
    function voidWorld (): VoxelWorld {
      return new VoxelWorld({ x0: -4, y0: -3, z0: -4, x1: 8, y1: 9, z1: 8 })
    }

    it('fence top is a landing: a (2,0) hop onto a post, feet 0.5 into the node cell', () => {
      const world = voidWorld()
      world.set(0, 0, 0, STONE)
      world.set(2, 0, 0, OAK_FENCE_DRY) // top 1.5 → stand (2,1,0)
      const moves = movesOf(makeGen(world, FLAG), 0, 1, 0)
      const hop = at(moves, 2, 1, 0)
      expect(hop).to.have.length(1)
      expect(hop[0].meta).to.equal(META_PARKOUR)
      expect(hop[0].cost).to.be.closeTo(2.5, 1e-12)
      // Upstream classification: not physical, not safe — no landing at all.
      expect(at(movesOf(makeGen(world), 0, 1, 0), 2, 1, 0)).to.have.length(0)
      // Head needs the cell above the usual pair: a lid at y+3 vetoes.
      world.set(2, 3, 0, STONE)
      expect(at(movesOf(makeGen(world, FLAG), 0, 1, 0), 2, 1, 0)).to.have.length(0)
    })

    it('narrow credits: a (3,1)+1 hop between posts is real (recorded on parkouradv1), a (3,2)+1 is not', () => {
      const posts = voidWorld()
      posts.set(0, 0, 0, OAK_FENCE_DRY) // stand (0,1,0), feet 1.5
      posts.fill(1, 0, 3, 1, 1, 3, OAK_FENCE_DRY) // 2-stack, top 2.5 → stand (1,2,3): rise 1.0
      posts.fill(2, 0, 3, 2, 1, 3, OAK_FENCE_DRY) // (2,3): the same rise, half a block further out
      const fromPost = movesOf(makeGen(posts, FLAG), 0, 1, 0)
      expect(at(fromPost, 1, 2, 3)).to.have.length(1) // 2.21 needed, 2.35 usable off a 0.81 run
      expect(at(fromPost, 2, 2, 3)).to.have.length(0) // 2.53 needed

      const blocks = voidWorld()
      blocks.set(0, 0, 0, STONE)
      blocks.set(1, 1, 3, STONE) // flight-level block: up landing (1,2,3), rise 1.0
      const hop = at(movesOf(makeGen(blocks, FLAG), 0, 1, 0), 1, 2, 3)
      expect(hop).to.have.length(1)
      expect(hop[0].meta).to.equal(META_PARKOUR)
    })

    it('narrow credits: landing a (2,1) hop on a head from a post fits standing reach', () => {
      const world = voidWorld()
      world.set(0, 0, 0, OAK_FENCE_DRY) // stand (0,1,0), feet 1.5
      const head = mcData.blocksByName.creeper_head.minStateId as number
      world.set(2, 1, 1, head) // top 1.5 → stand (2,2,1): flat from the post
      const hop = at(movesOf(makeGen(world, FLAG), 0, 1, 0), 2, 2, 1)
      expect(hop).to.have.length(1)
      expect(hop[0].meta).to.equal(META_PARKOUR)
    })

    it('sunk fence: walk onto a post whose top is 0.5 above the floor', () => {
      const world = voidWorld()
      world.set(0, 0, 0, STONE) // stand (0,1,0)
      world.set(1, 0, 0, OAK_FENCE_DRY) // top 1.5: step of 0.5 → node (1,1,0)
      const step = at(movesOf(makeGen(world, FLAG), 0, 1, 0), 1, 1, 0)
      expect(step).to.have.length(1)
      expect(step[0].cost).to.equal(1)
      expect(step[0].meta).to.equal(0)
      expect(at(movesOf(makeGen(world), 0, 1, 0), 1, 1, 0)).to.have.length(0)
      // A post one higher is a 1.5 step: not walkable, and not jumpable either (> 1.2).
      world.set(1, 1, 0, OAK_FENCE_DRY)
      const moves = movesOf(makeGen(world, FLAG), 0, 1, 0)
      expect(at(moves, 1, 1, 0)).to.have.length(0)
      expect(at(moves, 1, 2, 0)).to.have.length(0)
    })

    it('jump up from a post onto the next post one higher (rise 1.0), cost 2', () => {
      const world = voidWorld()
      world.set(0, 0, 0, OAK_FENCE_DRY) // stand (0,1,0), feet 1.5
      world.set(1, 1, 0, OAK_FENCE_DRY) // top 2.5 → stand (1,2,0)
      const up = at(movesOf(makeGen(world, FLAG), 0, 1, 0), 1, 2, 0)
      expect(up).to.have.length(1)
      expect(up[0].cost).to.equal(2)
      expect(up[0].meta).to.equal(0)
    })

    it('drop onto a fence top below: node one above the post, capped by maxDropDown', () => {
      const world = voidWorld()
      world.fill(0, 0, 0, 0, 2, 0, STONE) // stand (0,3,0)
      world.set(1, -1, 0, OAK_FENCE_DRY) // top 0.5 → stand (1,0,0): drop 3
      const drop = at(movesOf(makeGen(world, FLAG), 0, 3, 0), 1, 0, 0)
      expect(drop).to.have.length(1)
      expect(drop[0].cost).to.equal(1)
      expect(at(movesOf(makeGen(world), 0, 3, 0), 1, 0, 0)).to.have.length(0)
    })

    it('step into a free-hanging ladder cell from an adjacent stand', () => {
      const world = voidWorld()
      world.set(0, 0, 0, STONE) // stand (0,1,0)
      world.set(1, 1, 0, LADDER) // ladder over void, mounted on...
      world.fill(2, 0, 0, 2, 3, 0, STONE) // ...this wall
      const step = at(movesOf(makeGen(world, FLAG), 0, 1, 0), 1, 1, 0)
      expect(step).to.have.length(1)
      expect(step[0].cost).to.equal(1)
      expect(at(movesOf(makeGen(world), 0, 1, 0), 1, 1, 0)).to.have.length(0)
    })

    it('no extended jumps from a ladder cell; climb transfers round the pillar instead', () => {
      const world = voidWorld()
      world.fill(0, 0, 0, 0, 5, 0, STONE) // 1x1 pillar
      world.set(0, 1, -1, LADDER) // north face
      world.set(-1, 2, 0, LADDER) // west face, one up
      world.set(0, 3, 1, LADDER) // south face
      world.set(1, 4, 0, LADDER) // east face
      world.set(3, 0, -1, STONE) // a landing an ext jump from the ladder would otherwise take
      const moves = movesOf(makeGen(world, FLAG), 0, 1, -1)
      expect(moves.every(mv => mv.meta === 0)).to.equal(true)
      expect(at(moves, 3, 1, -1)).to.have.length(0)
      const west = at(moves, -1, 2, 0)
      expect(west).to.have.length(1)
      expect(west[0].cost).to.be.closeTo(Math.SQRT2 + 0.5 + 1, 1e-12)
      // The straight climb is still there, and nothing goes to the other ladders directly.
      expect(at(moves, 0, 2, -1)).to.have.length(1)
      expect(at(moves, 0, 3, 1)).to.have.length(0)
      // Whole spiral, one transfer per corner.
      const gen = makeGen(world, FLAG)
      expect(at(movesOf(gen, -1, 2, 0), 0, 3, 1)).to.have.length(1)
      expect(at(movesOf(gen, 0, 3, 1), 1, 4, 0)).to.have.length(1)
      // Flag off: no transfer.
      expect(at(movesOf(makeGen(world), 0, 1, -1), -1, 2, 0)).to.have.length(0)
      // A forbidden cell in the open corner column, or over the head while climbing out: no transfer.
      for (const v of [forbid(-1, 3, -1), forbid(-1, 1, -1), forbid(0, 3, -1)]) {
        expect(at(movesOf(makeGen(world, FLAG, v), 0, 1, -1), -1, 2, 0), JSON.stringify(v)).to.have.length(0)
      }
      expect(at(movesOf(makeGen(world, FLAG, forbid(1, 3, -1)), 0, 1, -1), -1, 2, 0)).to.have.length(1)
      // Both corner columns blocked: no way round.
      world.fill(-1, 1, -1, -1, 3, -1, STONE)
      expect(at(movesOf(makeGen(world, FLAG), 0, 1, -1), -1, 2, 0)).to.have.length(0)
    })

    it('momentum chain: a stepping-stone re-jump reaches what a jump from the stone cannot', () => {
      // A → B is a plain (3,0) hop onto a fence post. B → C is (5,2) a block
      // and a half down: off the post's 0.81 of run it needs 3.93 against
      // 3.90 usable; the chain row from the landing point (4.35, half the
      // creep credit) covers it at 4.15. So A → C exists, via B.
      const world = new VoxelWorld({ x0: -3, y0: -3, z0: -4, x1: 12, y1: 7, z1: 6 })
      world.set(0, 0, 0, STONE)
      world.set(3, 0, 0, OAK_FENCE_DRY) // stand (3,1,0), feet 1.5
      world.set(8, -1, 2, STONE) // stand (8,0,2)
      const ctx = makeGen(world, FLAG)
      const moves = movesOf(ctx, 0, 1, 0)
      const chain = at(moves, 8, 0, 2)
      expect(chain).to.have.length(1)
      expect(chain[0].meta).to.equal(META_PARKOUR | META_CHAIN | META_RUN)
      expect(chain[0].via).to.equal(ctx.snap.index(3, 1, 0))
      expect(chain[0].cost).to.be.closeTo(3.5 + Math.hypot(5, 2) + 0.5, 1e-12)
      // The stone is the via: forbidding it removes the chain; prices on stone and landing add once each.
      expect(at(movesOf(makeGen(world, FLAG, forbid(3, 1, 0)), 0, 1, 0), 8, 0, 2)).to.have.length(0)
      const paid = makeGen(world, FLAG, [{ cost: 2, cells: [{ x: 3, y: 1, z: 0 }] }, { cost: 4, cells: [{ x: 8, y: 1, z: 2 }] }])
      expect(at(movesOf(paid, 0, 1, 0), 8, 0, 2)[0].cost).to.equal(chain[0].cost + 6)
      // B itself is a plain parkour landing, and its own expansion cannot reach C.
      expect(at(moves, 3, 1, 0)[0].meta).to.equal(META_PARKOUR)
      expect(at(movesOf(ctx, 3, 1, 0), 8, 0, 2)).to.have.length(0)
      // Turning away kills the momentum: a (0,5) hop off B is not chained.
      world.set(3, -1, 5, STONE)
      expect(at(movesOf(makeGen(world, FLAG), 0, 1, 0), 3, 0, 5).filter(mv => (mv.meta & META_CHAIN) !== 0)).to.have.length(0)
      // A stone with a walkable neighbour is not a stepping stone: its own
      // jumps run from there, so no chain is emitted.
      world.set(2, 0, 0, STONE)
      const wide = movesOf(makeGen(world, FLAG), 0, 1, 0)
      expect(wide.filter(mv => (mv.meta & META_CHAIN) !== 0)).to.have.length(0)
      // Flag off: nothing.
      expect(movesOf(makeGen(world), 0, 1, 0).filter(mv => mv.via >= 0)).to.have.length(0)
    })

    it('slime bounce: a drop of 3 onto slime reaches a ledge 1.5 up beside it, via the slime', () => {
      const slime = mcData.blocksByName.slime_block.minStateId as number
      const world = voidWorld()
      world.fill(0, 0, 0, 0, 2, 0, STONE) // stand (0,3,0)
      world.set(1, -1, 0, slime) // stand (1,0,0): drop 3 → rebound apex 2.10
      world.set(2, 1, 0, bottomSlabState()) // top 1.5 → stand (2,2,0): under 0 + 2.10 - 0.2
      world.set(1, 1, 2, STONE) // ring-2 (0,+2): top 2 > 0 + 2.10 - 1.0 → out of reach
      world.set(-1, 1, 1, STONE) // ring-1 (-1,+1): stand (-1,2,1), top 2 > 1.9 → out of reach
      const ctx = makeGen(world, FLAG)
      const moves = movesOf(ctx, 0, 3, 0)
      const drop = at(moves, 1, 0, 0)
      expect(drop).to.have.length(1)
      expect(drop[0].meta).to.equal(0)
      // The ledge is also a plain drop-jump from the takeoff; the bounce
      // edge is the one carrying META_BOUNCE and the slime as `via`.
      const bounces = (ms: GenMove[]): GenMove[] => ms.filter(mv => (mv.meta & META_BOUNCE) !== 0)
      const bounce = bounces(at(moves, 2, 2, 0))
      expect(bounce).to.have.length(1)
      // A forbidden slime stand removes the bounce, not the plain drop-jump.
      const blocked = movesOf(makeGen(world, FLAG, forbid(1, 0, 0)), 0, 3, 0)
      expect(bounces(blocked)).to.have.length(0)
      expect(at(blocked, 2, 2, 0)).to.have.length(1)
      expect(bounce[0].meta).to.equal(META_PARKOUR | META_BOUNCE)
      expect(bounce[0].cost).to.be.closeTo(2 + 1 + 1, 1e-12) // octile(2,0) + |dy| + 1
      expect(bounce[0].via).to.equal(ctx.snap.index(1, 0, 0))
      expect(bounces(at(moves, 1, 2, 2))).to.have.length(0)
      expect(bounces(at(moves, -1, 2, 1))).to.have.length(0)
      expect(moves.filter(mv => mv.via >= 0)).to.have.length(1)
      expect(moves.filter(mv => mv.via >= 0 && (mv.meta & META_BOUNCE) === 0)).to.have.length(0)
      // Flag off: no bounce (and no slime marking at all).
      expect(bounces(movesOf(makeGen(world), 0, 3, 0))).to.have.length(0)
      // A drop of 2 rebounds 1.30: the same ledge is out of reach.
      const low = voidWorld()
      low.fill(0, 0, 0, 0, 1, 0, STONE) // stand (0,2,0)
      low.set(1, -1, 0, slime)
      low.set(2, 1, 0, bottomSlabState())
      expect(bounces(movesOf(makeGen(low, FLAG), 0, 2, 0))).to.have.length(0)
    })
  })
})

describe('momentum search state (allowParkourMomentum)', () => {
  const FLAG = { allowParkourExtended: true }
  const MOM = { allowParkourExtended: true, allowParkourMomentum: true }
  /** movesOf with the node's momentum state, plus each neighbour's outgoing momentum. */
  function movesFrom (ctx: GenCtx, x: number, y: number, z: number, mom: number): Array<GenMove & { mom: number }> {
    const { gen, snap } = ctx
    gen.generate(x, y, z, mom)
    const m = snap.meta
    const out: Array<GenMove & { mom: number }> = []
    for (let i = 0; i < gen.outCount; i++) {
      const idx = gen.outIdx[i]
      const lx = idx % m.w
      const rest = (idx - lx) / m.w
      const lz = rest % m.l
      const ly = (rest - lz) / m.l
      out.push({ x: lx + m.x0, y: ly + m.y0, z: lz + m.z0, cost: gen.outCost[i], meta: gen.outMeta[i], via: gen.outVia[i], mom: gen.outMom[i] })
    }
    return out
  }
  /** A → B (3,0) onto a head → C (5,0) one down onto a head → D (5,0) one down
   * onto a head. Head to head, a (5,0) one down needs 3.760 from the lip against
   * 3.758 of run reach and 4.185 from the landing point against J_CHAIN's 4.205: a
   * chain, never a plain jump — a full block would run from its lip as far as a
   * chain re-jumps, so only narrow supports still need the landing state; and a
   * one-block drop is a landing that does not hurt, so it keeps its momentum. */
  function chainWorld (): VoxelWorld {
    const world = new VoxelWorld({ x0: -4, y0: -7, z0: -4, x1: 17, y1: 7, z1: 6 })
    world.set(0, 0, 0, STONE) // A: stand (0,1,0)
    world.set(3, 0, 0, CREEPER_HEAD) // B: a head, stand (3,1,0), feet 0.5
    world.set(8, -1, 0, CREEPER_HEAD) // C: a head, stand (8,0,0), feet -0.5
    world.set(13, -2, 0, CREEPER_HEAD) // D: a head, stand (13,-1,0), feet -1.5
    return world
  }

  it('encodes the primitive landing direction exactly and round-trips it', () => {
    for (const [dx, dz] of [[3, 0], [5, 2], [6, 2], [-4, 1], [0, -5], [-6, -6], [2, -6]]) {
      const m = momentumOf(dx, dz)
      expect(m).to.be.greaterThan(MOM_NONE)
      expect(m).to.be.at.most(255)
      let a = Math.abs(dx); let b = Math.abs(dz)
      while (b !== 0) { const t = a % b; a = b; b = t }
      expect([momentumDx(m), momentumDz(m)]).to.deep.equal([dx / a, dz / a])
    }
    expect(momentumOf(6, 2)).to.equal(momentumOf(3, 1))
    expect(momentumOf(3, 1)).to.not.equal(momentumOf(1, 3))
  })

  it('a support landing carries its flight direction; a catch carries none', () => {
    const world = chainWorld()
    world.set(3, 1, 3, LADDER_DRY) // a ladder catch beside B
    world.fill(3, 0, 4, 3, 2, 4, STONE) // ...mounted on this wall
    const moves = movesFrom(makeGen(world, MOM), 0, 1, 0, MOM_NONE)
    const post = at(moves, 3, 1, 0)
    expect(post).to.have.length(1)
    expect(post[0].meta).to.equal(META_PARKOUR)
    expect((post[0] as { mom: number }).mom).to.equal(momentumOf(3, 0))
    const catchMove = at(moves, 3, 1, 3)
    expect(catchMove).to.have.length(1)
    expect((catchMove[0] as { mom: number }).mom).to.equal(MOM_NONE)
    // Flag off (compound chains): no momentum on anything.
    expect(movesFrom(makeGen(world, FLAG), 0, 1, 0, MOM_NONE).every(mv => (mv as { mom: number }).mom === MOM_NONE)).to.equal(true)
  })

  it('the chain is a transition from the landing state, not a compound edge', () => {
    const world = chainWorld()
    const ctx = makeGen(world, MOM)
    // From A nothing is folded: B is a plain landing, C is not an edge of A.
    const fromA = movesFrom(ctx, 0, 1, 0, MOM_NONE)
    expect(at(fromA, 8, 0, 0)).to.have.length(0)
    expect(fromA.filter(mv => (mv.meta & META_CHAIN) !== 0)).to.have.length(0)
    // From B at rest: C is out of reach (as before).
    expect(at(movesFrom(ctx, 3, 1, 0, MOM_NONE), 8, 0, 0)).to.have.length(0)
    // From B carrying the (3,0) landing: C is a chain edge priced as its own hop,
    // via the stone itself, and lands carrying (5,0).
    const fromB = movesFrom(ctx, 3, 1, 0, momentumOf(3, 0))
    const c = at(fromB, 8, 0, 0)
    expect(c).to.have.length(1)
    expect(c[0].meta).to.equal(META_PARKOUR | META_CHAIN | META_RUN)
    expect(c[0].via).to.equal(ctx.snap.index(3, 1, 0))
    expect(c[0].cost).to.be.closeTo(5.5, 1e-12)
    expect((c[0] as { mom: number }).mom).to.equal(momentumOf(5, 0))
    // The landing state is a complete node: the ordinary moves are there too.
    expect(fromB.filter(mv => (mv.meta & META_CHAIN) === 0).length).to.be.greaterThan(0)
    // Turning away kills the momentum: the same offset mirrored is not chained.
    world.set(-2, -1, 0, CREEPER_HEAD)
    expect(at(movesFrom(makeGen(world, MOM), 3, 1, 0, momentumOf(3, 0)), -2, 0, 0)).to.have.length(0)
    // The compound model still exists with the flag off, as A → C via B.
    const compound = at(movesFrom(makeGen(world, FLAG), 0, 1, 0, MOM_NONE), 8, 0, 0)
    expect(compound).to.have.length(1)
    expect(compound[0].meta).to.equal(META_PARKOUR | META_CHAIN | META_RUN)
  })

  it('chains chain: the second landing re-jumps again, and without momentum it cannot', () => {
    const ctx = makeGen(chainWorld(), MOM)
    // C at rest: D (5,0) one down needs 3.760 from the head's lip against 3.758.
    expect(at(movesFrom(ctx, 8, 0, 0, MOM_NONE), 13, -1, 0)).to.have.length(0)
    // C landed from (5,0): the chain row covers it (4.185 against 4.205).
    const d = at(movesFrom(ctx, 8, 0, 0, momentumOf(5, 0)), 13, -1, 0)
    expect(d).to.have.length(1)
    expect(d[0].meta).to.equal(META_PARKOUR | META_CHAIN | META_RUN)
    expect(d[0].via).to.equal(ctx.snap.index(8, 0, 0))
    expect((d[0] as { mom: number }).mom).to.equal(momentumOf(5, 0))
    // A momentum too far off the line does not.
    expect(at(movesFrom(ctx, 8, 0, 0, momentumOf(0, 1)), 13, -1, 0)).to.have.length(0)
  })

  it('a lid over the stone forbids the chain (no bonked chain row)', () => {
    const world = chainWorld()
    world.set(3, 3, 0, STONE) // head+1 over B
    const ctx = makeGen(world, MOM)
    expect(at(movesFrom(ctx, 3, 1, 0, momentumOf(3, 0)), 8, 0, 0)).to.have.length(0)
  })

  it('the chain re-jump pays the measured turn loss at the executor cadence', () => {
    const ctx = makeGen(chainWorld(), MOM)
    // D (5,0) needs 4.185 against J_CHAIN's 4.205: straight on (incoming
    // (1,0), cos 1) it is a chain; at 27 degrees (incoming (2,-1), cos
    // 0.89) the loss is 0.085 and it is not.
    expect(at(movesFrom(ctx, 8, 0, 0, momentumOf(1, 0)), 13, -1, 0)).to.have.length(1)
    expect(at(movesFrom(ctx, 8, 0, 0, momentumOf(2, -1)), 13, -1, 0)).to.have.length(0)
  })

  it('a landing that hurts carries no momentum (the server zeroes it), nor does a full block', () => {
    // From a stone at stand y=1: a (4,0) hop onto a head a block lower
    // (rise -1.5, 2.75 of fall) keeps its direction; the same hop onto a
    // head two lower (rise -2.5, 3.75 of fall — damage, and vanilla's
    // velocity packet) does not; and a full block a block lower carries
    // none either, because its lip take-off out-reaches any re-jump.
    const world = new VoxelWorld({ x0: -3, y0: -6, z0: -3, x1: 8, y1: 6, z1: 3 })
    world.set(0, 0, 0, STONE)
    world.set(4, -1, 0, CREEPER_HEAD) // stand (4,0,0), feet -0.5
    const one = at(movesFrom(makeGen(world, MOM), 0, 1, 0, MOM_NONE), 4, 0, 0)
    expect(one).to.have.length(1)
    expect((one[0] as { mom: number }).mom).to.equal(momentumOf(4, 0))
    world.set(4, -1, 0, AIR)
    world.set(4, -2, 0, CREEPER_HEAD) // stand (4,-1,0), feet -1.5
    const two = at(movesFrom(makeGen(world, MOM), 0, 1, 0, MOM_NONE), 4, -1, 0)
    expect(two).to.have.length(1)
    expect((two[0] as { mom: number }).mom).to.equal(MOM_NONE)
    world.set(4, -2, 0, AIR)
    world.set(4, -1, 0, STONE) // stand (4,0,0), a full block
    const full = at(movesFrom(makeGen(world, MOM), 0, 1, 0, MOM_NONE), 4, 0, 0)
    expect(full).to.have.length(1)
    expect((full[0] as { mom: number }).mom).to.equal(MOM_NONE)
  })

  it('lip take-off: the parkouradv1 stair (0,5) onto a low step, a third of a block past the creep credit', () => {
    // Take-off on a bottom stair (top 1.0, class 0), landing on the low
    // step of another five cells on: 5 − 0.6 − 0.8 = 3.6 needed against
    // 3.50 usable (run row 3 at −0.5) — refused; from the lip, 3.26 — made.
    // The executor can launch on the tick its ground flag still reflects the
    // previous support (wood → stair → stair).
    const world = new VoxelWorld({ x0: -3, y0: -3, z0: -3, x1: 4, y1: 8, z1: 10 })
    world.set(0, 1, 0, MANGROVE_STAIRS) // stand (0,2,0), h0 = 2
    world.set(0, 1, 5, MANGROVE_STAIRS) // stand (0,2,5), low step at 1.5
    expect(at(movesOf(makeGen(world, FLAG), 0, 2, 0), 0, 2, 5)).to.have.length(0)
    const lip = at(movesFrom(makeGen(world, MOM), 0, 2, 0, MOM_NONE), 0, 2, 5)
    expect(lip).to.have.length(1)
    expect(lip[0].meta).to.equal(META_PARKOUR | META_RUN) // a lip take-off is a running take-off
    expect(lip[0].cost).to.be.closeTo(5.5, 1e-12)
    // A stair is a full-width top: its own lip out-reaches a re-jump, no momentum state.
    expect((lip[0] as { mom: number }).mom).to.equal(MOM_NONE)
    // A full-top landing (no low step) still needs 3.26 against 3.22: not even from the lip.
    world.set(0, 1, 5, STONE)
    expect(at(movesFrom(makeGen(world, MOM), 0, 2, 0, MOM_NONE), 0, 2, 5)).to.have.length(0)
  })

  it('every edge of the plain model survives the flag unchanged (the lip is a fallback)', () => {
    // A (3,0) hop onto a post plus a fence one cell past the take-off that
    // the early arc clears: the plain corridor accepts it, so the flag must
    // keep that edge as is rather than re-judge it on the lip corridor.
    const world = chainWorld()
    const plain = at(movesOf(makeGen(world, FLAG), 0, 1, 0), 3, 1, 0)
    const withFlag = at(movesFrom(makeGen(world, MOM), 0, 1, 0, MOM_NONE), 3, 1, 0)
    expect(plain).to.have.length(1)
    expect(withFlag).to.have.length(1)
    expect(withFlag[0].cost).to.equal(plain[0].cost)
    expect(withFlag[0].meta).to.equal(plain[0].meta)
  })
})

describe('MoveGen: cost volumes', () => {
  const EXT = { allowParkourExtended: true }
  /** makeGen with a rasterized volume list on the snapshot. */
  function makeGenV (world: VoxelWorld, list: CostVolume[], overrides: Record<string, unknown> = {}): GenCtx {
    const bot = makeFakeBot(world)
    const movements = makeOurMovements(bot, { allowParkourTight: false, ...overrides })
    const lut = lutFor(bot, movements)
    const snap = snapshotFromWorld(world, lut, overrides.canDig === true)
    const grid = rasterizeVolumes(snap.meta, list)
    snap.volume = grid?.data ?? null
    const dig = overrides.canDig === true
      ? { data: computeDigData(bot as never, movements, lut), states: snap.allocStates(), breakExclusion: null }
      : null
    const gen = new MoveGen(snap, movements.toConfig(), null, dig)
    return { gen, snap }
  }
  const cell = (x: number, y: number, z: number, cost: CostVolume['cost'] = 'forbidden'): CostVolume => ({ cost, cells: [{ x, y, z }] })
  const key = (m: GenMove): string => `${m.x},${m.y},${m.z},${m.meta},${m.via}`
  const keys = (ms: GenMove[]): string[] => ms.map(key).sort()
  function flat (): VoxelWorld {
    const world = new VoxelWorld({ x0: -3, y0: 0, z0: -3, x1: 3, y1: 6, z1: 3 })
    world.fill(-3, 0, -3, 3, 0, 3, STONE)
    return world
  }

  it('an empty or all-zero list leaves every move as it was', () => {
    const base = movesOf(makeGen(flat()), 0, 1, 0)
    const zero = makeGenV(flat(), [{ cost: 0, box: { min: { x: -3, y: 0, z: -3 }, max: { x: 3, y: 6, z: 3 } } }])
    expect(zero.snap.volume).to.equal(null)
    expect(movesOf(zero, 0, 1, 0)).to.deep.equal(base)
  })

  it('a cost adds max(feet, head) / once per node, never their sum', () => {
    const base = movesOf(makeGen(flat()), 0, 1, 0)
    const ctx = makeGenV(flat(), [cell(1, 1, 0, 3), cell(1, 2, 0, 2), cell(0, 2, 1, 1.25), cell(-1, 1, 0, 0.5), cell(-1, 1, 0, 0.25)])
    const moves = movesOf(ctx, 0, 1, 0)
    expect(keys(moves)).to.deep.equal(keys(base))
    expect(at(moves, 1, 1, 0)[0].cost).to.equal(1 + 3)
    expect(at(moves, 0, 1, 1)[0].cost).to.equal(1 + 1.25) // head only
    expect(at(moves, -1, 1, 0)[0].cost).to.equal(1 + 0.75) // overlapping volumes add
    expect(at(moves, 1, 1, 1)[0].cost).to.equal(Math.SQRT2)
  })

  it('a forbidden feet or head cell removes exactly the walk into it', () => {
    const base = keys(movesOf(makeGen(flat()), 0, 1, 0))
    for (const y of [1, 2]) {
      const moves = movesOf(makeGenV(flat(), [cell(1, y, 0)]), 0, 1, 0)
      expect(keys(moves), `forbidden at y ${y}`).to.deep.equal(base.filter(k => !k.startsWith('1,1,0,')))
    }
    // A cell under the floor or above the head changes nothing.
    expect(keys(movesOf(makeGenV(flat(), [cell(1, 0, 0), cell(1, 3, 0)]), 0, 1, 0))).to.deep.equal(base)
  })

  it('jump-up: a forbidden cell over the take-off head removes the jump, not the walk', () => {
    const world = flat()
    world.set(1, 1, 0, STONE)
    expect(at(movesOf(makeGen(world), 0, 1, 0), 1, 2, 0)).to.have.length(1)
    const moves = movesOf(makeGenV(world, [cell(0, 3, 0)]), 0, 1, 0)
    expect(at(moves, 1, 2, 0)).to.have.length(0)
    expect(at(moves, -1, 1, 0)).to.have.length(1)
    expect(at(movesOf(makeGenV(world, [cell(1, 3, 0)]), 0, 1, 0), 1, 2, 0)).to.have.length(0)
  })

  it('diagonal: one forbidden corner is brushed past, two remove the step', () => {
    const one = movesOf(makeGenV(flat(), [cell(1, 1, 0)]), 0, 1, 0)
    expect(at(one, 1, 1, 1)).to.have.length(1)
    const two = movesOf(makeGenV(flat(), [cell(1, 1, 0), cell(0, 2, 1)]), 0, 1, 0)
    expect(at(two, 1, 1, 1)).to.have.length(0)
  })

  it('a drop never falls through a forbidden cell of its column (depth 2..4)', () => {
    for (const d of [2, 3, 4]) {
      const world = new VoxelWorld({ x0: -2, y0: 0, z0: -2, x1: 3, y1: d + 6, z1: 2 })
      world.fill(1, 1, -2, 3, 1, 2, STONE) // landing, stand y 2
      world.fill(-2, 1 + d, -2, 0, 1 + d, 2, STONE) // stand y 2 + d
      const top = 2 + d
      expect(at(movesOf(makeGen(world, { maxDropDown: 5 }), 0, top, 0), 1, 2, 0)).to.have.length(1)
      for (let y = 2; y <= top + 1; y++) {
        const moves = movesOf(makeGenV(world, [cell(1, y, 0)], { maxDropDown: 5 }), 0, top, 0)
        expect(at(moves, 1, 2, 0), `depth ${d}, forbidden at y ${y}`).to.have.length(0)
      }
      // Beside the column: still dropped.
      expect(at(movesOf(makeGenV(world, [cell(1, 3, 1)], { maxDropDown: 5 }), 0, top, 0), 1, 2, 0)).to.have.length(1)
    }
    // Straight down (moveDown) through a shaft.
    const shaft = new VoxelWorld({ x0: -2, y0: 0, z0: -2, x1: 2, y1: 9, z1: 2 })
    shaft.fill(-2, 1, -2, 2, 1, 2, STONE)
    expect(at(movesOf(makeGen(shaft), 0, 5, 0), 0, 2, 0)).to.have.length(1)
    for (const y of [2, 3, 4]) {
      expect(at(movesOf(makeGenV(shaft, [cell(0, y, 0)]), 0, 5, 0), 0, 2, 0), `shaft y ${y}`).to.have.length(0)
    }
  })

  it('cardinal parkour: a forbidden gap cell at feet or head removes the jump over it', () => {
    function gapWorld (gap: number): VoxelWorld {
      const far = gap + 1
      const world = new VoxelWorld({ x0: -2, y0: 0, z0: -2, x1: far + 2, y1: 6, z1: 2 })
      world.fill(-2, 0, -2, 0, 0, 2, STONE)
      world.fill(far, 0, -2, far + 2, 0, 2, STONE)
      return world
    }
    const jumps = (ctx: GenCtx): GenMove[] => movesOf(ctx, 0, 1, 0).filter(mv => (mv.meta & META_PARKOUR) !== 0)
    expect(jumps(makeGen(gapWorld(2)))).to.have.length(1)
    for (const c of [[1, 1], [1, 2], [2, 1], [2, 2]]) {
      expect(jumps(makeGenV(gapWorld(2), [cell(c[0], c[1], 0)])), `gap cell ${c}`).to.have.length(0)
    }
    expect(jumps(makeGenV(gapWorld(2), [cell(1, 0, 0), cell(2, 4, 0)]))).to.have.length(1)
  })

  it('extended parkour: a forbidden swept cell removes the jump; the landing column too', () => {
    const world = new VoxelWorld({ x0: -3, y0: -2, z0: -3, x1: 5, y1: 7, z1: 5 })
    world.set(0, 0, 0, STONE)
    world.set(2, 0, 2, STONE) // full (2,2)
    expect(at(movesOf(makeGen(world, EXT), 0, 1, 0), 2, 1, 2)).to.have.length(1)
    for (const y of [1, 2]) {
      expect(at(movesOf(makeGenV(world, [cell(1, y, 1)], EXT), 0, 1, 0), 2, 1, 2), `centre cell y ${y}`).to.have.length(0)
    }
    expect(at(movesOf(makeGenV(world, [cell(1, 0, 1), cell(-2, 1, -2)], EXT), 0, 1, 0), 2, 1, 2)).to.have.length(1)
    // A drop-jump falls through its landing column from flight level.
    const drop = new VoxelWorld({ x0: -3, y0: -2, z0: -3, x1: 5, y1: 9, z1: 5 })
    drop.fill(0, 0, 0, 0, 3, 0, STONE) // stand y 4
    drop.set(2, 0, 1, STONE) // stand y 1
    expect(at(movesOf(makeGen(drop, EXT), 0, 4, 0), 2, 1, 1)).to.have.length(1)
    for (const y of [3, 4, 5]) {
      expect(at(movesOf(makeGenV(drop, [cell(2, y, 1)], EXT), 0, 4, 0), 2, 1, 1), `column y ${y}`).to.have.length(0)
    }
  })

  it('slime bounce: a forbidden slime stand removes the bounce, not the drop-jump to the same ledge', () => {
    const slime = mcData.blocksByName.slime_block.minStateId as number
    const world = new VoxelWorld({ x0: -4, y0: -3, z0: -4, x1: 8, y1: 9, z1: 8 })
    world.fill(0, 0, 0, 0, 2, 0, STONE) // stand (0,3,0)
    world.set(1, -1, 0, slime) // stand (1,0,0)
    world.set(2, 1, 0, STONE_SLAB_BOTTOM) // ledge stand (2,2,0)
    const bounces = (ms: GenMove[]): GenMove[] => ms.filter(mv => (mv.meta & META_BOUNCE) !== 0)
    expect(bounces(movesOf(makeGen(world, EXT), 0, 3, 0))).to.have.length(1)
    const moves = movesOf(makeGenV(world, [cell(1, 0, 0)], EXT), 0, 3, 0)
    expect(bounces(moves)).to.have.length(0)
    expect(at(moves, 2, 2, 0).filter(mv => (mv.meta & META_BOUNCE) === 0)).to.have.length(1)
    // Its rebound column: the slime stand's head cell.
    expect(bounces(movesOf(makeGenV(world, [cell(1, 1, 0)], EXT), 0, 3, 0))).to.have.length(0)
  })

  it('momentum chain: costs the stone once and the landing once; a forbidden stone removes the chain', () => {
    const world = new VoxelWorld({ x0: -3, y0: -3, z0: -4, x1: 12, y1: 7, z1: 6 })
    world.set(0, 0, 0, STONE)
    world.set(3, 0, 0, OAK_FENCE_DRY) // stone, stand (3,1,0)
    world.set(8, -1, 2, STONE) // stand (8,0,2)
    const plain = movesOf(makeGen(world, EXT), 0, 1, 0)
    const chain0 = at(plain, 8, 0, 2).filter(mv => (mv.meta & META_CHAIN) !== 0)[0]
    const stone0 = at(plain, 3, 1, 0)[0]
    const priced = movesOf(makeGenV(world, [cell(3, 1, 0, 2), cell(8, 1, 2, 1)], EXT), 0, 1, 0)
    expect(at(priced, 3, 1, 0)[0].cost).to.equal(stone0.cost + 2)
    const chain = at(priced, 8, 0, 2).filter(mv => (mv.meta & META_CHAIN) !== 0)
    expect(chain).to.have.length(1)
    expect(chain[0].cost).to.equal(chain0.cost + 2 + 1)
    const banned = movesOf(makeGenV(world, [cell(3, 2, 0)], EXT), 0, 1, 0)
    expect(at(banned, 3, 1, 0)).to.have.length(0)
    expect(banned.filter(mv => (mv.meta & META_CHAIN) !== 0)).to.have.length(0)
  })

  it('a forbidden cell is never dug', () => {
    const world = flat()
    world.fill(1, 1, 0, 1, 2, 0, STONE)
    const dig = at(movesOf(makeGenV(world, [], { canDig: true }), 0, 1, 0), 1, 1, 0)
    expect(dig).to.have.length(1)
    const ctx = makeGenV(world, [cell(1, 2, 0)], { canDig: true })
    expect(at(movesOf(ctx, 0, 1, 0), 1, 1, 0)).to.have.length(0)
  })

  it('oracle: a forbidden box keeps every node out, a 1000-cost step callback still drops into it', () => {
    // A platform (stand y 4) over a floor (stand y 1); the strip x = 1 under its edge is the box.
    // A staircase at z -3 goes round it.
    const world = new VoxelWorld({ x0: -3, y0: -1, z0: -4, x1: 8, y1: 8, z1: 4 })
    world.fill(-3, 0, -4, 8, 0, 4, STONE)
    world.fill(-3, 1, -4, 0, 3, 4, STONE)
    world.set(1, 1, -3, STONE); world.set(1, 2, -3, STONE)

    const inBox = (x: number, y: number, z: number): boolean => x === 1 && y >= 1 && y <= 2 && z >= -2 && z <= 4
    const box: CostVolume = { cost: 'forbidden', box: { min: { x: 1, y: 1, z: -2 }, max: { x: 1, y: 2, z: 4 } } }
    const bot = makeFakeBot(world)
    const movements = makeOurMovements(bot)
    const lut = lutFor(bot, movements)
    const goal = new GoalBlock(6, 1, 0)
    const run = (volume: boolean): Array<{ x: number, y: number, z: number }> => {
      const snap = snapshotFromWorld(world, lut)
      if (volume) snap.volume = rasterizeVolumes(snap.meta, [box])!.data
      const step = volume ? null : (x: number, y: number, z: number): number => inBox(x, y, z) ? 1000 : 0
      const solver = new Solver(snap, movements.toConfig(), fastEvaluator(serializeGoal(goal)!)!, { x: 0, y: 4, z: 0 }, { timeout: 10000, searchRadius: -1 }, step)
      let r = solver.compute(1e9)
      while (r.status === 'partial') r = solver.compute(1e9)
      expect(r.status).to.equal('success')
      return r.path
    }
    const viaVolume = run(true)
    expect(viaVolume.some(n => inBox(n.x, n.y, n.z) || inBox(n.x, n.y + 1, n.z))).to.equal(false)
    const viaCallback = run(false)
    expect(viaCallback.some(n => inBox(n.x, n.y, n.z)), 'the callback lets a drop land in the box').to.equal(true)
  })

  // Review repairs (flex-u1 repair.md): each case failed before its fix.
  it('parkour: a forbidden cell the jumping head rises into (y + 2) removes the jump', () => {
    const world = new VoxelWorld({ x0: -4, y0: -2, z0: -4, x1: 8, y1: 8, z1: 4 })
    world.set(0, 0, 0, STONE)
    world.set(3, 0, 0, STONE)
    for (const prof of [{}, EXT]) {
      const name = JSON.stringify(prof)
      expect(at(movesOf(makeGen(world, prof), 0, 1, 0), 3, 1, 0), name).to.have.length.greaterThan(0)
      expect(at(movesOf(makeGenV(world, [cell(0, 3, 0)], prof), 0, 1, 0), 3, 1, 0), `${name} take-off`).to.have.length(0)
      for (const gx of [1, 2]) {
        // Only aimed lines that pass beside the column survive, as beside a solid pillar there.
        const left = at(movesOf(makeGenV(world, [cell(gx, 3, 0)], prof), 0, 1, 0), 3, 1, 0)
        expect(left.filter(mv => (mv.meta & META_AIM) === 0), `${name} gap ${gx}`).to.have.length(0)
        const pillar = new VoxelWorld({ x0: -4, y0: -2, z0: -4, x1: 8, y1: 8, z1: 4 })
        pillar.set(0, 0, 0, STONE)
        pillar.set(3, 0, 0, STONE)
        pillar.fill(gx, 1, 0, gx, 2, 0, STONE)
        expect(left.map(mv => mv.aim), `${name} gap ${gx}`).to.deep.equal(at(movesOf(makeGen(pillar, prof), 0, 1, 0), 3, 1, 0).map(mv => mv.aim))
      }
      // Two cells above the head is out of reach.
      expect(at(movesOf(makeGenV(world, [cell(1, 4, 0), cell(2, 4, 0)], prof), 0, 1, 0), 3, 1, 0), name).to.have.length.greaterThan(0)
    }
    // Extended diagonal: the swept cell's y + 2 and the take-off's y + 2.
    const diag = new VoxelWorld({ x0: -3, y0: -2, z0: -3, x1: 5, y1: 7, z1: 5 })
    diag.set(0, 0, 0, STONE)
    diag.set(2, 0, 2, STONE)
    expect(at(movesOf(makeGen(diag, EXT), 0, 1, 0), 2, 1, 2)).to.have.length(1)
    expect(at(movesOf(makeGenV(diag, [cell(1, 3, 1)], EXT), 0, 1, 0), 2, 1, 2)).to.have.length(0)
    expect(at(movesOf(makeGenV(diag, [cell(0, 3, 0)], EXT), 0, 1, 0), 2, 1, 2)).to.have.length(0)
    expect(at(movesOf(makeGenV(diag, [cell(1, 4, 1)], EXT), 0, 1, 0), 2, 1, 2)).to.have.length(1)
  })

  it('a node on a fence top keeps its raised head (y + 2) out of a forbidden cell', () => {
    const world = new VoxelWorld({ x0: -3, y0: -1, z0: -3, x1: 3, y1: 6, z1: 3 })
    world.set(0, 0, 0, STONE)
    world.set(1, 0, 0, OAK_FENCE_DRY)
    expect(at(movesOf(makeGen(world, EXT), 0, 1, 0), 1, 1, 0)).to.have.length(1)
    expect(at(movesOf(makeGenV(world, [cell(1, 3, 0)], EXT), 0, 1, 0), 1, 1, 0)).to.have.length(0)
    expect(at(movesOf(makeGenV(world, [cell(1, 4, 0)], EXT), 0, 1, 0), 1, 1, 0)).to.have.length(1)
  })

  it('extended parkour: a forbidden run-up cell gives no run-up reach', () => {
    const prof = { ...EXT, allowParkourMomentum: true }
    const world = new VoxelWorld({ x0: -3, y0: -1, z0: -3, x1: 7, y1: 6, z1: 5 })
    world.set(0, 0, 0, STONE)
    world.set(-1, 0, 0, STONE)
    world.set(4, 1, 2, STONE)
    const bare = new VoxelWorld({ x0: -3, y0: -1, z0: -3, x1: 7, y1: 6, z1: 5 })
    bare.set(0, 0, 0, STONE)
    bare.set(4, 1, 2, STONE)
    expect(at(movesOf(makeGen(bare, prof), 0, 1, 0), 4, 2, 2), 'out of standing reach').to.have.length(0)
    expect(at(movesOf(makeGen(world, prof), 0, 1, 0), 4, 2, 2), 'in running reach').to.have.length.greaterThan(0)
    for (const y of [1, 2]) {
      expect(at(movesOf(makeGenV(world, [cell(-1, y, 0)], prof), 0, 1, 0), 4, 2, 2), `run-up y ${y}`).to.have.length(0)
    }
  })

  it('extended parkour: a forbidden corridor cell lets an aimed line pass beside it, like a solid one', () => {
    const world = new VoxelWorld({ x0: -4, y0: -1, z0: -2, x1: 3, y1: 6, z1: 6 })
    world.set(0, 0, 0, STONE)
    world.set(-1, 0, 3, STONE)
    const solid = new VoxelWorld({ x0: -4, y0: -1, z0: -2, x1: 3, y1: 6, z1: 6 })
    solid.set(0, 0, 0, STONE)
    solid.set(-1, 0, 3, STONE)
    solid.set(-1, 1, 1, STONE)
    solid.set(-1, 2, 1, STONE)
    const aimed = (ms: GenMove[]): GenMove[] => at(ms, -1, 1, 3).filter(mv => (mv.meta & META_AIM) !== 0)
    expect(aimed(movesOf(makeGen(solid, EXT), 0, 1, 0)), 'beside a solid').to.have.length.greaterThan(0)
    expect(aimed(movesOf(makeGenV(world, [cell(-1, 1, 1), cell(-1, 2, 1)], EXT), 0, 1, 0)), 'beside a forbidden').to.have.length.greaterThan(0)
  })

  it('slime bounce: the rebound head (lid + 2) stays out of a forbidden target column cell', () => {
    const slime = mcData.blocksByName.slime_block.minStateId as number
    const world = new VoxelWorld({ x0: -4, y0: -3, z0: -4, x1: 8, y1: 12, z1: 8 })
    world.fill(0, 0, 0, 0, 5, 0, STONE) // stand (0,6,0)
    world.set(1, -1, 0, slime) // stand (1,0,0), drop 6: lid 3
    world.set(2, 1, 0, STONE_SLAB_BOTTOM) // ledge stand (2,2,0)
    const bounces = (ms: GenMove[]): GenMove[] => at(ms, 2, 2, 0).filter(mv => (mv.meta & META_BOUNCE) !== 0)
    const prof = { ...EXT, maxDropDown: 8 }
    expect(bounces(movesOf(makeGen(world, prof), 0, 6, 0))).to.have.length(1)
    expect(bounces(movesOf(makeGenV(world, [cell(2, 5, 0)], prof), 0, 6, 0))).to.have.length(0)
    expect(bounces(movesOf(makeGenV(world, [cell(2, 6, 0)], prof), 0, 6, 0))).to.have.length(1)
  })

  it('a solid forbidden cell seen only by safeOrBreak is never broken (jump-up take-off head)', () => {
    const world = flat()
    world.set(1, 1, 0, STONE) // step: jump-up to (1,2,0)
    world.set(0, 3, 0, STONE) // breakable take-off ceiling
    const up = (ctx: GenCtx): GenMove[] => at(movesOf(ctx, 0, 1, 0), 1, 2, 0)
    expect(up(makeGenV(world, [], { canDig: true })), 'breaks the ceiling').to.have.length(1)
    expect(up(makeGenV(world, [cell(0, 3, 0)], { canDig: true }))).to.have.length(0)
  })
})
