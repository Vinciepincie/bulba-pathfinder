//! wasm A* core for bulba-pathfinder.
//!
//! Match the JS core in src/solver.ts and src/moveGen.ts so either solver
//! produces identical statuses, costs, and paths. Coordinate goals, including
//! GoalCompositeAny of coordinate goals, run here; raycast goals, other
//! composites, and exclusion-area callbacks use the JS solver.
//!
//! Preserve JS evaluation order for all f64 arithmetic so IEEE-754 rounding,
//! tie-breaking, costs, and paths stay identical.
//!
//! Residency model (all state persists across solves in this instance):
//!   - snapshot buffers: uploaded once per (generation, patchCount) via
//!     snap_begin → write into snap_*_ptr() → snap_set_meta; the host skips
//!     the upload entirely when its key matches.
//!   - dig tables: dig_begin → dig_*_ptr(), re-uploaded per fingerprint.
//!   - cost-volume grid: vol_begin(n) → write vol_ptr(), keyed by the host apart
//!     from the snapshot (two goals share blocks, not volumes); vol_begin(0) clears.
//!   - solver arena: grow-only and epoch-stamped to avoid per-solve clearing.
//! Interface: plain `extern "C"` exports, zero dependencies, no bindgen.

#![allow(clippy::too_many_arguments)]
// Single-threaded wasm: the static-mut state is only ever touched from the
// one worker thread that owns this instance.
#![allow(static_mut_refs)]

use core::f64::consts::SQRT_2;
use std::collections::BTreeMap;
use std::rc::Rc;

mod reach;

// ── LutFlags (must match src/types.ts) ─────────────────────────────────────
const SAFE: u8 = 1;
const PHYSICAL: u8 = 2;
const LIQUID: u8 = 4;
const CLIMBABLE: u8 = 8;
const GATE: u8 = 16;
const DOOR_CLOSED: u8 = 32;
const DOOR_OPEN: u8 = 64;
const GATE_OPEN: u8 = 128;
/// Prefer paths away from hazards when their other costs are equal.
const HAZARD_NEAR_COST: f64 = 0.01;
const PASSABLE_WHEN_OPEN: u8 = DOOR_OPEN | GATE_OPEN;

// LutSpecial bytes (bubble columns, vines, slime — see types.ts).
const BUBBLE_UP: u8 = 1;
const BUBBLE_DOWN: u8 = 2;
const SPECIAL_VINE: u8 = 4;
const SPECIAL_SLIME: u8 = 8;
const SPECIAL_STAIR: u8 = 16;
// Bubble-only semantics must not fire on VINE/SLIME-marked cells.
const BUBBLE_MASK: u8 = BUBBLE_UP | BUBBLE_DOWN;
/// Where a narrow support sits in its cell, bits 5-7 of the special byte
/// (mirror of shapes.ts carryCode / CARRY_*).
const CARRY_SHIFT: u8 = 5;
const CARRY_W_NONE: u8 = 1;
const CARRY_E_NONE: u8 = 2;
const CARRY_N_NONE: u8 = 3;
const CARRY_S_NONE: u8 = 4;
const CARRY_LINE_X: u8 = 5;
const CARRY_LINE_Z: u8 = 6;

const OFF_PANEL_MARGIN: f64 = 0.3;
const LADDER_CATCH_OVERCREDIT: f64 = 0.3;
/// +1 climbable catch at head height: the landing credit is the cell's
/// half-width less a margin (mirror of moveGen.ts UP_CATCH_CREDIT).
const UP_CATCH_CREDIT: f64 = 0.45;
const LADDER_TOP_COST: f64 = 2.0;
const TIGHT_COST: f64 = 6.0;

/// Mirror of shapes.ts CARRY_RECT: nominal top-face rect [x0, x1, z0, z1] per carry code.
const CARRY_RECT: [[f64; 4]; 8] = [
    [0.0, 1.0, 0.0, 1.0],
    [0.8125, 1.0, 0.0, 1.0],
    [0.0, 0.1875, 0.0, 1.0],
    [0.0, 1.0, 0.8125, 1.0],
    [0.0, 1.0, 0.0, 0.1875],
    [0.0, 1.0, 0.4375, 0.5625],
    [0.4375, 0.5625, 0.0, 1.0],
    [0.0, 1.0, 0.0, 1.0],
];
const CARRY_REACH: f64 = 0.275;

/// Walking between narrow supports requires a shared body position.
#[inline]
fn carry_touch(a: u8, b: u8, dx: i32, dz: i32) -> bool {
    let ra = CARRY_RECT[a as usize];
    let rb = CARRY_RECT[b as usize];
    let r = 2.0 * CARRY_REACH;
    let fx = dx as f64;
    let fz = dz as f64;
    ra[0] - r < rb[1] + fx && rb[0] + fx - r < ra[1] && ra[2] - r < rb[3] + fz && rb[2] + fz - r < ra[3]
}

/// Side credit: 2 = full, 1 = none, 0 = use the support class.
#[inline]
fn carry_side(code: u8, dx: i32, dz: i32) -> u8 {
    if code == 0 || code == CARRY_WIDE {
        return 0;
    }
    if code == CARRY_LINE_X {
        return if dx != 0 { 2 } else { 0 };
    }
    if code == CARRY_LINE_Z {
        return if dz != 0 { 2 } else { 0 };
    }
    let none = if code == CARRY_W_NONE {
        dx < 0
    } else if code == CARRY_E_NONE {
        dx > 0
    } else if code == CARRY_N_NONE {
        dz < 0
    } else {
        dz > 0
    };
    if none { 1 } else { 2 }
}

// DigFlags (must match src/types.ts)
const CAN_FALL: u8 = 1;
const CANT_BREAK: u8 = 2;

const META_PARKOUR: u8 = 1;
const META_USEONE: u8 = 2;
const META_BOUNCE: u8 = 4;
const META_CHAIN: u8 = 8;
/// The jump needs a run-up (mirror of moveGen.ts META_RUN): executor
/// information only, never a search input.
const META_RUN: u8 = 16;
/// Aimed flight line (mirror of moveGen.ts META_AIM): the AIM byte follows
/// the meta byte in the serialized result.
const META_AIM: u8 = 32;
/// A drop into liquid deeper than max_drop_down (mirror of moveGen.ts
/// META_DEEP): inherited down the tree, never the best node of a partial.
const META_DEEP: u8 = 64;
/// A drop past the fall budget landed with a water bucket (moveGen.ts META_CLUTCH): not inherited.
const META_CLUTCH: u8 = 128;
/// Cost-volume grid encoding (src/volumeGrid.ts): 0 free, VOL_FORBIDDEN, else v / VOL_SCALE.
const VOL_FORBIDDEN: u16 = 0xFFFF;
const VOL_SCALE: f64 = 256.0;
/// A clutch drop only pays when the landing would hurt (moveGen.ts CLUTCH_MIN_DROP).
const CLUTCH_MIN_DROP: i32 = 4;
const CARRY_WIDE: u8 = 7;
/// Thin footprint interval classes in sixteenths (mirror of shapes.ts THIN_INTERVALS).
const THIN_LO: [f64; 16] = [0.0, 0.0, 13.0, 7.0, 6.0, 5.0, 4.0, 0.0, 0.0, 0.0, 0.0, 7.0, 6.0, 5.0, 4.0, 0.0];
const THIN_HI: [f64; 16] = [16.0, 3.0, 16.0, 9.0, 10.0, 11.0, 12.0, 9.0, 10.0, 11.0, 12.0, 16.0, 16.0, 16.0, 16.0, 16.0];
const THIN_BODY_HALF: f64 = 0.29;

/// Keep the segment/open-rectangle test's operation order identical to JS.
#[inline]
fn seg_hits(px: f64, pz: f64, dx: f64, dz: f64, x0: f64, x1: f64, z0: f64, z1: f64) -> bool {
    let mut t0 = 0.0f64;
    let mut t1 = 1.0f64;
    if dx == 0.0 {
        if px <= x0 || px >= x1 {
            return false;
        }
    } else {
        let mut e = (x0 - px) / dx;
        let mut x = (x1 - px) / dx;
        if e > x {
            let sw = e;
            e = x;
            x = sw;
        }
        if e > t0 {
            t0 = e;
        }
        if x < t1 {
            t1 = x;
        }
    }
    if dz == 0.0 {
        if pz <= z0 || pz >= z1 {
            return false;
        }
    } else {
        let mut e = (z0 - pz) / dz;
        let mut x = (z1 - pz) / dz;
        if e > x {
            let sw = e;
            e = x;
            x = sw;
        }
        if e > t0 {
            t0 = e;
        }
        if x < t1 {
            t1 = x;
        }
    }
    t1 - t0 > 1e-9
}

const CARDINAL: [(i32, i32); 4] = [(-1, 0), (1, 0), (0, -1), (0, 1)];
const DIAGONAL: [(i32, i32); 4] = [(-1, -1), (-1, 1), (1, -1), (1, 1)];

const TRANSFER: [(i32, i32); 8] = [(-1, 0), (1, 0), (0, -1), (0, 1), (-1, -1), (-1, 1), (1, -1), (1, 1)];
const TRANSFER_COST: [f64; 8] = [1.5, 1.5, 1.5, 1.5, SQRT_2 + 0.5, SQRT_2 + 0.5, SQRT_2 + 0.5, SQRT_2 + 0.5];

const BOUNCE_OFF: [(i32, i32); 12] = [(-1, 0), (1, 0), (0, -1), (0, 1), (-1, -1), (-1, 1), (1, -1), (1, 1), (-2, 0), (2, 0), (0, -2), (0, 2)];
const BOUNCE_RING1: usize = 8;

// Keep narrow-support credits and the bounce envelope identical to
// src/parkourEnvelope.ts and shapes.ts so both cores use the same physics.
const CATCH_HALF: [f64; 4] = [0.5, 0.25, 0.1875, 0.125];
/// Run lengths the J_RUN rows were measured at (parkourEnvelope.ts RUN_LENGTHS).
const RUN_LENGTHS: [f64; 7] = [0.0, 0.4, 0.8, 1.2, 1.6, 2.0, 3.0];

#[inline]
fn run_row(run_length: f64) -> usize {
    let mut row = 0;
    for i in 1..RUN_LENGTHS.len() {
        if RUN_LENGTHS[i] <= run_length {
            row = i;
        }
    }
    row
}
const LAND_HALF: f64 = 0.8;
const TAKEOFF_STAND: f64 = 0.6;
const TAKEOFF_NARROW_MARGIN: f64 = 0.28;
const LAND_NARROW_MARGIN: f64 = 0.3;
const BOUNCE_APEX: [f64; 9] = [
    0.0, 0.0, 1.299059403294517, 2.1016917686844407, 2.5491276710482,
    3.5285290916089673, 4.052437529400663, 4.592855224215983, 5.161928468689879,
];
const BOUNCE_MAX_DROP: i32 = 8;
const BOUNCE_MARGIN: f64 = 0.2;
const BOUNCE_MARGIN_FAR: f64 = 1.0;
/// Upload reach rows from JS so both cores use identical constants.
/// J_CHAIN occupies 10 buckets at this offset in ext_reach.
const CHAIN_ROW: usize = 140;
/// The lid model (moveGen.ts lidRows): J_LOW_RUN's offset in ext_reach, and
/// J_LID8_RUN / J_LID13_RUN / J_LID3_RUN after the chain row (uploaded too).
const LOW_ROW: usize = 70;
const LID8_ROW: usize = 150;
const LID13_ROW: usize = 220;
const LID3_ROW: usize = 290;
/// The free arc's apex (parkourEnvelope.ts FREE_APEX): a lid at or above it never touches.
const FREE_APEX: f64 = 1.2522033402537236;
/// The running take-off point along the flight line (parkourEnvelope.ts TAKEOFF_RUN).
const TAKEOFF_RUN: f64 = 0.4;
const LID_MAX: usize = 64;
/// ext_reach's row block for a bonk height (mirror of moveGen.ts lidRows).
fn lid_rows_base(cap: f64) -> usize {
    if cap >= FREE_APEX {
        0
    } else if cap >= 1.2 - 1e-9 {
        LID3_ROW
    } else if cap >= 1.0125 - 1e-9 {
        LID13_ROW
    } else if cap >= 0.7 - 1e-9 {
        LID8_ROW
    } else {
        LOW_ROW
    }
}
const CHAIN_MIN_COS: f64 = 0.70;
const CHAIN_TAKEOFF_FRACTION: f64 = 0.5;
const CHAIN_TURN_LOSS: f64 = 0.8;
/// Median tick phase of a lip take-off (parkourEnvelope.ts LIP_PHASE = LIP_STRIDE / 2).
const LIP_PHASE: f64 = 0.28 / 2.0;
/// Landings deeper than this lose the momentum needed for another jump.
const MOMENTUM_MAX_DROP: f64 = 1.75;
const CHAIN_MIN_COS2: f64 = CHAIN_MIN_COS * CHAIN_MIN_COS;
const CHAIN_CAP: usize = 256;

// Momentum state (mirror of moveGen.ts momentumOf / momentumDx / momentumDz):
// 0 = none, else 1 + packed primitive landing direction, components in [-6, 6].
const MOM_NONE: u8 = 0;
const MOM_RANGE: i32 = 6;
const MOM_SPAN: i32 = 2 * MOM_RANGE + 1;

#[inline]
fn momentum_of(dx: i32, dz: i32) -> u8 {
    let mut a = dx.abs();
    let mut b = dz.abs();
    while b != 0 {
        let t = a % b;
        a = b;
        b = t;
    }
    (1 + (dx / a + MOM_RANGE) * MOM_SPAN + (dz / a + MOM_RANGE)) as u8
}

#[inline]
fn momentum_dx(m: u8) -> i32 {
    (m as i32 - 1) / MOM_SPAN - MOM_RANGE
}

#[inline]
fn momentum_dz(m: u8) -> i32 {
    (m as i32 - 1) % MOM_SPAN - MOM_RANGE
}

/// Reserve headroom for momentum states beyond the cell slots.
#[inline]
fn momentum_reserve(n: usize) -> usize {
    if n >> 3 > 4096 { n >> 3 } else { 4096 }
}

/// Preserve JS operation order when comparing the squared chain-angle terms.
#[inline]
fn chain_aligned(abx: i32, abz: i32, ab2: i32, bcx: i32, bcz: i32) -> bool {
    let dot = abx * bcx + abz * bcz;
    if dot <= 0 {
        return false;
    }
    (dot * dot) as f64 >= CHAIN_MIN_COS2 * ab2 as f64 * (bcx * bcx + bcz * bcz) as f64
}

/// Credit each axis separately because narrow supports carry differently along and across.
/// Use sqrt of a sum in JS order to preserve identical rounding.
#[inline]
fn flight_from2(a: f64, b: f64, dist: f64, s: f64, l_cred_x: f64, l_cred_z: f64) -> f64 {
    let dx = a - a / dist * s - l_cred_x;
    let dz = b - b / dist * s - l_cred_z;
    let px = if dx > 0.0 { dx } else { 0.0 };
    let pz = if dz > 0.0 { dz } else { 0.0 };
    (px * px + pz * pz).sqrt()
}

/// Use geometry generated by parkourTable.ts and parkourEnvelope.ts so
/// both cores evaluate the same offsets, corridors, and reach envelope.
#[derive(Clone, Copy, Default)]
struct ExtEntry {
    tx: i32,
    tz: i32,
    n_line: usize,
    n_cells: usize,
    /// Pair offset into ext_cells (index = cells_off * 2 + k * 2).
    cells_off: usize,
    run_x: i32,
    run_z: i32,
    dist: f64,
    cost: f64,
    /// Per-axis corner credits are precomputed by parkourTable.ts for comparison
    /// with the uploaded standing/running reach rows in each landing bucket.
    fn_stand: f64,
    fn_run: f64,
    /// Signed take-off/landing offsets from cell centres (0 = centred).
    /// Shifting either end requires a full support top at that end.
    p_off: f64,
    q_off: f64,
    /// Aimed variant index: 1-based, or 0 for a centred entry (parkourTable.ts AIM_VARIANTS).
    /// Main entry i's variants start at ext_main_n + i * ext_var_per.
    aim_index: u8,
    /// How much longer than the centre line the aimed line is.
    extra: f64,
    /// The flown path in table space (ParkourExtEntry.pts): n_seg segments over up to three points.
    n_seg: usize,
    pts: [f64; 6],
    /// Head spans at ext_head[head_off * 4..]: head_n tuples of (ax, az, in, out).
    /// The take-off cell is first and the landing cell last.
    head_off: usize,
    head_n: usize,
}

// ── goal ───────────────────────────────────────────────────────────────────
#[derive(Clone, Copy)]
struct GoalSpec {
    kind: u8, // 0 block, 1 near/follow, 2 xz, 3 nearxz, 4 y, 5 getToBlock
    gx: f64,
    gy: f64,
    gz: f64,
    range_sq: f64,
}

#[inline]
fn octile(dx: f64, dz: f64) -> f64 {
    let adx = dx.abs();
    let adz = dz.abs();
    (adx - adz).abs() + adx.min(adz) * SQRT_2
}

impl GoalSpec {
    #[inline]
    fn heuristic(&self, x: i32, y: i32, z: i32) -> f64 {
        let xf = x as f64;
        let yf = y as f64;
        let zf = z as f64;
        match self.kind {
            0 | 1 => octile(self.gx - xf, self.gz - zf) + (self.gy - yf).abs(),
            2 | 3 => octile(self.gx - xf, self.gz - zf),
            4 => (self.gy - yf).abs(),
            5 => {
                let dy = yf - self.gy;
                let dyk = if dy < 0.0 { dy + 1.0 } else { dy };
                octile(xf - self.gx, zf - self.gz) + dyk.abs()
            }
            _ => 0.0,
        }
    }

    #[inline]
    fn is_end(&self, x: i32, y: i32, z: i32) -> bool {
        let xf = x as f64;
        let yf = y as f64;
        let zf = z as f64;
        match self.kind {
            0 => xf == self.gx && yf == self.gy && zf == self.gz,
            1 => {
                let dx = self.gx - xf;
                let dy = self.gy - yf;
                let dz = self.gz - zf;
                dx * dx + dy * dy + dz * dz <= self.range_sq
            }
            2 => xf == self.gx && zf == self.gz,
            3 => {
                let dx = self.gx - xf;
                let dz = self.gz - zf;
                dx * dx + dz * dz <= self.range_sq
            }
            4 => yf == self.gy,
            5 => {
                let dy = yf - self.gy;
                let dyk = if dy < 0.0 { dy + 1.0 } else { dy };
                (xf - self.gx).abs() + dyk.abs() + (zf - self.gz).abs() == 1.0
            }
            _ => true,
        }
    }
}

/// Preserve the JS GoalCompositeAny iteration order and fold:
/// minimum heuristic across specs, success when any spec is satisfied.
struct MultiGoal {
    specs: Vec<GoalSpec>,
}

impl MultiGoal {
    #[inline]
    fn heuristic(&self, x: i32, y: i32, z: i32) -> f64 {
        if self.specs.len() == 1 {
            return self.specs[0].heuristic(x, y, z);
        }
        let mut min = f64::MAX;
        for s in &self.specs {
            let h = s.heuristic(x, y, z);
            if h < min {
                min = h;
            }
        }
        min
    }

    #[inline]
    fn is_end(&self, x: i32, y: i32, z: i32) -> bool {
        if self.specs.len() == 1 {
            return self.specs[0].is_end(x, y, z);
        }
        for s in &self.specs {
            if s.is_end(x, y, z) {
                return true;
            }
        }
        false
    }
}

// ── config ────────────────────────────────────────────────────────────────
#[derive(Clone, Copy, Default)]
struct Config {
    allow_sprinting: bool,
    allow_parkour: bool,
    allow_parkour_extended: bool,
    can_open_doors: bool,
    door_mode: bool,
    infinite_liquid_dropdown: bool,
    can_dig: bool,
    dont_create_flow: bool,
    dont_mine_under_falling: bool,
    use_bubble: bool,
    allow_parkour_momentum: bool,
    max_drop_down: i32,
    /// Clutch drops (moveGen.ts): deepest support distance - 1, shallowest worth it, extra cost.
    clutch_drop_down: i32,
    clutch_min: i32,
    clutch_cost: f64,
    liquid_cost: f64,
    entity_cost: f64,
    dig_cost: f64,
    bubble_cost: f64,
    /// ENVELOPE_SAFETY_MARGIN − parkourSafetyMargin (moveGen.ts marginCredit).
    margin_credit: f64,
    /// Margin credit of the tight pass (moveGen.ts tightCredit).
    tight_credit: f64,
}

// ── heap (mirror of src/heap.ts) ──────────────────────────────────────────
struct MinHeap {
    nodes: Vec<i32>,
    fs: Vec<f64>,
    n: usize,
}

impl MinHeap {
    fn new(cap: usize) -> Self {
        MinHeap { nodes: vec![0; cap], fs: vec![0.0; cap], n: 0 }
    }

    #[inline]
    fn is_empty(&self) -> bool {
        self.n == 0
    }

    fn clear(&mut self) {
        self.n = 0;
    }

    fn push(&mut self, node: i32, f: f64) {
        if self.n == self.nodes.len() {
            let cap = self.nodes.len() * 2;
            self.nodes.resize(cap, 0);
            self.fs.resize(cap, 0.0);
        }
        let mut i = self.n;
        self.n += 1;
        while i > 0 {
            let parent = (i - 1) >> 1;
            if self.fs[parent] <= f {
                break;
            }
            self.nodes[i] = self.nodes[parent];
            self.fs[i] = self.fs[parent];
            i = parent;
        }
        self.nodes[i] = node;
        self.fs[i] = f;
    }

    fn pop(&mut self) -> i32 {
        let top = self.nodes[0];
        self.n -= 1;
        let n = self.n;
        if n > 0 {
            let node = self.nodes[n];
            let f = self.fs[n];
            let mut i = 0usize;
            let half = n >> 1;
            while i < half {
                let mut child = (i << 1) + 1;
                let right = child + 1;
                if right < n && self.fs[right] < self.fs[child] {
                    child = right;
                }
                if self.fs[child] >= f {
                    break;
                }
                self.nodes[i] = self.nodes[child];
                self.fs[i] = self.fs[child];
                i = child;
            }
            self.nodes[i] = node;
            self.fs[i] = f;
        }
        top
    }
}

// ── neighbor output (mirror of MoveGen out*) ──────────────────────────────
// Reserve headroom for extended moves because output overflow traps the wasm solver.
const OUT_CAP: usize = 576;

struct NeighborOut {
    idx: [i32; OUT_CAP],
    x: [i32; OUT_CAP],
    y: [i32; OUT_CAP],
    z: [i32; OUT_CAP],
    cost: [f64; OUT_CAP],
    meta: [u8; OUT_CAP],
    breaks: [Option<Vec<i32>>; OUT_CAP],
    /// Intermediate stand cell for META_BOUNCE or META_CHAIN, -1 otherwise.
    via: [i32; OUT_CAP],
    aim: [u8; OUT_CAP],
    mom: [u8; OUT_CAP],
    count: usize,
}

// ── the persistent instance state ─────────────────────────────────────────
struct SolverState {
    // snapshot residency (uploaded via snap_begin/snap_set_meta)
    flags: Vec<u8>,
    heights: Vec<u8>,
    states: Vec<u16>,
    special: Vec<u8>,
    /// Thin footprint byte per cell (shapes.ts thinFootprint); empty without the extended repertoire.
    thin: Vec<u8>,
    x0: i32,
    y0: i32,
    z0: i32,
    w: i32,
    h: i32,
    l: i32,
    world_min_y: i32,
    /// Set by find_landing when its landing needs a clutch.
    land_clutch: bool,

    // dig residency (uploaded via dig_begin)
    dig_labor: Vec<f32>,
    dig_flags: Vec<u8>,

    // per-solve inputs
    /// Entity weights by cell: an open-addressed table (key -1 = empty), last listed weight wins
    /// like moveGen.ts's Map. ent_count 0 = no entities.
    ent_keys: Vec<i32>,
    ent_vals: Vec<i32>,
    ent_shift: u32,
    ent_count: usize,
    /// One bit per cell holding an entity, so most lookups end at one load; ent_list resets it.
    ent_bits: Vec<u64>,
    ent_list: Vec<i32>,
    cfg: Config,
    goal: MultiGoal,
    max_cost: f64,

    // Resident extended-parkour table (see ExtEntry).
    /// Rc lets an expansion borrow entries while mutating the remaining state.
    ext_entries: Rc<Vec<ExtEntry>>,
    /// Serialized table kept resident (ext_begin / ext_commit).
    ext_blob: Vec<u8>,
    ext_cells: Vec<i32>,
    /// Aimed variants that do not sweep the cell at all (ParkourExtEntry.avoid), indexed by cells_off + k.
    ext_avoid: Vec<i32>,
    /// Per cell: the siblings whose flight line misses it (ParkourExtEntry.lineAvoid).
    ext_line_avoid: Vec<i32>,
    /// Variants whose take-off is centred (moveGen.ts AIM_P0_MASK).
    ext_p0_mask: i32,
    /// The centre line's landing (node y, support y), reused by its aimed variants.
    ext_land_y: i32,
    ext_land_sup_y: i32,
    /// A landing overhang can invalidate shifted variants of the centre line.
    ext_land_lid1: bool,
    /// FLIGHT_ROW's curves (dx, dy pairs), curve r at ext_flight[ext_flight_off[r]..ext_flight_off[r + 1]].
    ext_flight: Vec<f64>,
    ext_flight_off: [usize; 8],
    /// Every entry's head cells: (ax, az, in, out) each (ExtEntry.head_off).
    ext_head: Vec<f64>,
    /// The candidate's lids (moveGen.ts lidHb/lidLo/lidHi), its graded corridor lids, and thin_span's result.
    lid_hb: [f64; LID_MAX],
    lid_lo: [f64; LID_MAX],
    lid_hi: [f64; LID_MAX],
    gr_hb: [f64; 16],
    gr_lo: [f64; 16],
    gr_hi: [f64; 16],
    span_lo: f64,
    span_hi: f64,
    /// Minimum feet heights in six ext_mf_block-sized blocks: standing, running,
    /// low-standing, low-running, lip, low-lip; index = block * ext_mf_block + cells_off + k.
    ext_mf: Vec<f64>,
    ext_mf_block: usize,
    /// Usable flight per run length / landing dy (parkourEnvelope.ts):
    /// J_RUN (7 rows * 10 buckets), J_LOW_RUN, J_CHAIN (CHAIN_ROW),
    /// then J_LID8_RUN, J_LID13_RUN, J_LID3_RUN (LID8_ROW..).
    ext_reach: [f64; 360],
    ext_diag_n: usize,
    ext_card_x_n: usize,
    ext_card_z_n: usize,
    /// Centred entries (diag + cardX + cardZ); their shifted variants follow.
    ext_main_n: usize,
    ext_var_per: usize,
    /// Set by parkour_ext_target when a corridor pass refused the line: the
    /// aimed variants worth trying (mirror of moveGen.ts extTryMask).
    ext_try_mask: i32,
    /// parkour_ext_target mode: the +1 climbable catch at head height (ext_target).
    ext_up_catch: bool,

    // Epoch stamps let the grow-only arena reuse slots without clearing each solve.
    // Slots [0, n_cells) hold cells at momentum NONE; momentum states share these
    // arrays in [n_cells, n_cells + sec_count) (solver.ts Arena / slotFor).
    epoch: u32,
    g: Vec<f64>,
    parent: Vec<i32>,
    meta: Vec<u8>,
    stamp: Vec<u32>,
    closed: Vec<u8>,
    /// Sparse dig lists avoid allocating per snapshot cell and are cleared after each solve.
    breaks: BTreeMap<i32, Vec<i32>>,
    /// Intermediate stand cell per bounce/chain node (-1 otherwise); stamped like g.
    vias: Vec<i32>,
    /// AIM byte per META_AIM node (0 otherwise); stamped like g.
    aims: Vec<u8>,
    heap: MinHeap,
    n_cells: usize,
    momentum: bool,
    sec_count: usize,
    /// Per cell: first secondary entry, trusted only when it reads back the cell.
    mom_head: Vec<i32>,
    sec_cell: Vec<i32>,
    sec_dir: Vec<u8>,
    sec_next: Vec<i32>,

    out: NeighborOut,
    move_breaks: Vec<i32>,
    /// Intermediate stand cell for a bounce or chain edge, consumed by push_out.
    pending_via: i32,
    pending_aim: u8,
    /// generate(): the node's head+1 lid lies inside its support panel's strip (lid_in_strip).
    lid_here: bool,
    /// Moves never generated, (from cell, to cell) pairs (mirror of SnapshotView.bannedEdges).
    banned_edges: Vec<i32>,
    /// Cost-volume grid, one u16 per cell (vol_begin); empty = no volumes. Resident across solves.
    vol: Vec<u16>,
    /// hazard_near's answers by cell: 0 not asked, 1 clear, 2 beside a hazard (reset each solve).
    near_hazard: Vec<u8>,
    /// Only scan banned pairs for nodes with an outgoing ban; -1 skips the scan.
    banned_from: i32,
    pending_mom: u8,
    /// Momentum of the node being expanded (mirror of MoveGen.momIn).
    mom_in: u8,
    mom_dx: i32,
    mom_dz: i32,
    mom_d2: i32,

    // per-solve search state
    best_idx: i32,
    best_h: f64,
    visited: u32,
    open_count: u32,
    boundary_touched: bool,
    /// A move was pruned by the search radius (max_cost).
    radius_pruned: bool,
    chunk_set: Vec<u64>, // open-addressed set of packed (cx,cz), 0 = empty slot
    chunk_list: Vec<(i32, i32)>,
    done: bool,
    done_status: i32,
    result: Vec<u8>,
}

impl SolverState {
    fn new() -> Self {
        SolverState {
            flags: Vec::new(),
            heights: Vec::new(),
            states: Vec::new(),
            special: Vec::new(),
            thin: Vec::new(),
            x0: 0,
            y0: 0,
            z0: 0,
            w: 0,
            h: 0,
            l: 0,
            world_min_y: 0,
            land_clutch: false,
            dig_labor: Vec::new(),
            dig_flags: Vec::new(),
            ent_keys: Vec::new(),
            ent_vals: Vec::new(),
            ent_shift: 32,
            ent_count: 0,
            ent_bits: Vec::new(),
            ent_list: Vec::new(),
            cfg: Config::default(),
            goal: MultiGoal { specs: Vec::new() },
            max_cost: -1.0,
            ext_entries: Rc::new(Vec::new()),
            ext_blob: Vec::new(),
            ext_cells: Vec::new(),
            ext_avoid: Vec::new(),
            ext_line_avoid: Vec::new(),
            ext_p0_mask: 0,
            ext_land_y: 0,
            ext_land_sup_y: i32::MIN,
            ext_land_lid1: false,
            ext_flight: Vec::new(),
            ext_flight_off: [0; 8],
            ext_head: Vec::new(),
            lid_hb: [0.0; LID_MAX],
            lid_lo: [0.0; LID_MAX],
            lid_hi: [0.0; LID_MAX],
            gr_hb: [0.0; 16],
            gr_lo: [0.0; 16],
            gr_hi: [0.0; 16],
            span_lo: 0.0,
            span_hi: 0.0,
            ext_mf: Vec::new(),
            ext_mf_block: 0,
            ext_reach: [0.0; 360],
            ext_diag_n: 0,
            ext_card_x_n: 0,
            ext_card_z_n: 0,
            ext_main_n: 0,
            ext_var_per: 0,
            ext_try_mask: 0,
            ext_up_catch: false,
            epoch: 0,
            g: Vec::new(),
            parent: Vec::new(),
            meta: Vec::new(),
            stamp: Vec::new(),
            closed: Vec::new(),
            breaks: BTreeMap::new(),
            vias: Vec::new(),
            aims: Vec::new(),
            heap: MinHeap::new(4096),
            n_cells: 0,
            momentum: false,
            sec_count: 0,
            mom_head: Vec::new(),
            sec_cell: Vec::new(),
            sec_dir: Vec::new(),
            sec_next: Vec::new(),
            out: NeighborOut {
                idx: [0; OUT_CAP],
                x: [0; OUT_CAP],
                y: [0; OUT_CAP],
                z: [0; OUT_CAP],
                cost: [0.0; OUT_CAP],
                meta: [0; OUT_CAP],
                breaks: [const { None }; OUT_CAP],
                via: [-1; OUT_CAP],
                aim: [0; OUT_CAP],
                mom: [0; OUT_CAP],
                count: 0,
            },
            move_breaks: Vec::new(),
            pending_via: -1,
            pending_aim: 0,
            lid_here: false,
            banned_edges: Vec::new(),
            vol: Vec::new(),
            near_hazard: Vec::new(),
            banned_from: -1,
            pending_mom: MOM_NONE,
            mom_in: MOM_NONE,
            mom_dx: 0,
            mom_dz: 0,
            mom_d2: 0,
            best_idx: -1,
            best_h: f64::INFINITY,
            visited: 0,
            open_count: 0,
            boundary_touched: false,
            radius_pruned: false,
            chunk_set: vec![0; 4096],
            chunk_list: Vec::new(),
            done: false,
            done_status: 2,
            result: Vec::new(),
        }
    }

    /// Reuse the arena across solves; epoch stamps make untouched slots stale.
    fn arena_prepare(&mut self, n: usize, momentum: bool) {
        let need = if momentum { n + momentum_reserve(n) } else { n };
        if self.g.len() < need {
            self.grow_slots(need);
        }
        if momentum && self.mom_head.len() < n {
            self.mom_head.resize(n, -1);
        }
        self.n_cells = n;
        self.momentum = momentum;
        self.sec_count = 0;
        self.epoch = self.epoch.wrapping_add(1);
        if self.epoch == 0 {
            // Clear stamps before an epoch value can be reused.
            self.stamp.fill(0);
            self.epoch = 1;
        }
    }

    fn grow_slots(&mut self, need: usize) {
        self.g.resize(need, 0.0);
        self.parent.resize(need, -1);
        self.meta.resize(need, 0);
        self.stamp.resize(need, 0);
        self.closed.resize(need, 0);
        self.vias.resize(need, -1);
        self.aims.resize(need, 0);
    }

    #[inline]
    fn cell_of(&self, slot: i32) -> i32 {
        let s = slot as usize;
        if s < self.n_cells { slot } else { self.sec_cell[s - self.n_cells] }
    }

    #[inline]
    fn mom_of(&self, slot: i32) -> u8 {
        let s = slot as usize;
        if s < self.n_cells { MOM_NONE } else { self.sec_dir[s - self.n_cells] }
    }

    /// Keep momentum arrivals at one cell distinct because their follow-up jumps differ.
    fn slot_for(&mut self, cell: i32, mom: u8) -> i32 {
        if mom == MOM_NONE {
            return cell;
        }
        let c = cell as usize;
        let mut k = self.mom_head[c];
        let mut first = -1;
        if k >= 0 && (k as usize) < self.sec_count && self.sec_cell[k as usize] == cell {
            first = k;
            loop {
                if self.sec_dir[k as usize] == mom {
                    return (self.n_cells + k as usize) as i32;
                }
                let nx = self.sec_next[k as usize];
                if nx < 0 {
                    break;
                }
                k = nx;
            }
        }
        let idx = self.sec_count;
        self.sec_count += 1;
        if self.n_cells + idx >= self.g.len() {
            let need = (self.n_cells + idx + 1) * 3 / 2;
            self.grow_slots(need);
        }
        if idx >= self.sec_cell.len() {
            let cap = (idx + 1) * 3 / 2;
            self.sec_cell.resize(cap, 0);
            self.sec_dir.resize(cap, 0);
            self.sec_next.resize(cap, -1);
        }
        self.sec_cell[idx] = cell;
        self.sec_dir[idx] = mom;
        self.sec_next[idx] = first;
        self.mom_head[c] = idx as i32;
        (self.n_cells + idx) as i32
    }
}

static mut STATE: Option<SolverState> = None;

unsafe fn state() -> &'static mut SolverState {
    if STATE.is_none() {
        STATE = Some(SolverState::new());
    }
    STATE.as_mut().unwrap()
}

// ── allocation exports (for per-solve param/entity blobs) ─────────────────
#[no_mangle]
pub extern "C" fn wasm_alloc(size: usize) -> *mut u8 {
    let mut v = Vec::<u8>::with_capacity(size.max(1));
    let ptr = v.as_mut_ptr();
    core::mem::forget(v);
    ptr
}

#[no_mangle]
pub unsafe extern "C" fn wasm_free(ptr: *mut u8, size: usize) {
    drop(Vec::from_raw_parts(ptr, 0, size.max(1)));
}


/// Parse a serialized extended-parkour table (parkourTable.ts serializeParkourTable)
/// into the core's tables. 0 = ok, 5 = layout mismatch.
unsafe fn parse_ext(st: &mut SolverState, ext_ptr: *const u8, ext_len: usize) -> i32 {
    let mut entries: Vec<ExtEntry> = Vec::new();
    st.ext_entries = Rc::new(Vec::new());
    st.ext_cells.clear();
    st.ext_avoid.clear();
    st.ext_line_avoid.clear();
    st.ext_p0_mask = 0;
    st.ext_mf.clear();
    st.ext_mf_block = 0;
    st.ext_diag_n = 0;
    st.ext_card_x_n = 0;
    st.ext_card_z_n = 0;
    st.ext_main_n = 0;
        let mut eo = 0usize;
        st.ext_diag_n = read_i32(ext_ptr, &mut eo) as usize;
        st.ext_card_x_n = read_i32(ext_ptr, &mut eo) as usize;
        st.ext_card_z_n = read_i32(ext_ptr, &mut eo) as usize;
        let cells_len = read_i32(ext_ptr, &mut eo) as usize;
        st.ext_var_per = read_i32(ext_ptr, &mut eo) as usize;
        st.ext_main_n = st.ext_diag_n + st.ext_card_x_n + st.ext_card_z_n;
        // Centred entries, then every entry's shifted variants (ext_var_per each).
        let n_total = st.ext_main_n * (1 + st.ext_var_per);
        if st.ext_main_n == 0 || n_total > 4096 || st.ext_var_per > 64 || cells_len > 262144 {
            return 5;
        }
        for _ in 0..n_total {
            let tx = read_i32(ext_ptr, &mut eo);
            let tz = read_i32(ext_ptr, &mut eo);
            let n_line = read_i32(ext_ptr, &mut eo) as usize;
            let n_cells = read_i32(ext_ptr, &mut eo) as usize;
            let cells_off = read_i32(ext_ptr, &mut eo) as usize;
            let run_x = read_i32(ext_ptr, &mut eo);
            let run_z = read_i32(ext_ptr, &mut eo);
            let n_seg = read_i32(ext_ptr, &mut eo) as usize;
            entries.push(ExtEntry {
                tx, tz, n_line, n_cells, cells_off, run_x, run_z,
                dist: 0.0, cost: 0.0, fn_stand: 0.0, fn_run: 0.0, p_off: 0.0, q_off: 0.0, aim_index: 0, extra: 0.0,
                n_seg, pts: [0.0; 6], head_off: 0, head_n: 0,
            });
        }
        for _ in 0..cells_len {
            st.ext_cells.push(read_i32(ext_ptr, &mut eo));
        }
        for _ in 0..cells_len / 2 {
            st.ext_avoid.push(read_i32(ext_ptr, &mut eo));
        }
        for _ in 0..cells_len / 2 {
            st.ext_line_avoid.push(read_i32(ext_ptr, &mut eo));
        }
        eo = (eo + 7) & !7; // f64 section is 8-aligned in the blob
        for i in 0..150 {
            st.ext_reach[i] = read_f64(ext_ptr, &mut eo);
        }
        for i in 0..n_total {
            entries[i].dist = read_f64(ext_ptr, &mut eo);
            entries[i].cost = read_f64(ext_ptr, &mut eo);
            entries[i].fn_stand = read_f64(ext_ptr, &mut eo);
            entries[i].fn_run = read_f64(ext_ptr, &mut eo);
            entries[i].p_off = read_f64(ext_ptr, &mut eo);
            entries[i].q_off = read_f64(ext_ptr, &mut eo);
            entries[i].extra = read_f64(ext_ptr, &mut eo);
            for k in 0..6 {
                entries[i].pts[k] = read_f64(ext_ptr, &mut eo);
            }
            if i >= st.ext_main_n && st.ext_var_per > 0 {
                entries[i].aim_index = ((i - st.ext_main_n) % st.ext_var_per) as u8 + 1;
                // The lines a narrow support can still start (moveGen.ts AIM_P0_MASK).
                if i < st.ext_main_n + st.ext_var_per && entries[i].p_off == 0.0 {
                    st.ext_p0_mask |= 1 << (i - st.ext_main_n);
                }
            }
        }
        // Per-cell min-feet arrays: standing, running, low-standing,
        // low-running, lip, low-lip blocks.
        st.ext_mf_block = cells_len / 2;
        for _ in 0..cells_len * 3 {
            st.ext_mf.push(read_f64(ext_ptr, &mut eo));
        }
        // The lid model's tail (serializeParkourTable): J_LID rows, FLIGHT_ROW, head spans.
        for i in LID8_ROW..LID3_ROW + 70 {
            st.ext_reach[i] = read_f64(ext_ptr, &mut eo);
        }
        let mut lens = [0usize; 7];
        for r in 0..7 {
            lens[r] = read_f64(ext_ptr, &mut eo) as usize;
            if lens[r] > 512 {
                st.ext_main_n = 0;
                return 5;
            }
        }
        st.ext_flight.clear();
        for r in 0..7 {
            st.ext_flight_off[r] = st.ext_flight.len();
            for _ in 0..lens[r] {
                st.ext_flight.push(read_f64(ext_ptr, &mut eo));
            }
        }
        st.ext_flight_off[7] = st.ext_flight.len();
        st.ext_head.clear();
        for i in 0..n_total {
            let n = read_f64(ext_ptr, &mut eo) as usize;
            if n > 256 {
                st.ext_main_n = 0;
                return 5;
            }
            entries[i].head_off = st.ext_head.len() / 4;
            entries[i].head_n = n;
            for _ in 0..n * 4 {
                st.ext_head.push(read_f64(ext_ptr, &mut eo));
            }
        }
        if eo != ext_len {
            st.ext_main_n = 0;
            return 5; // layout mismatch between serializer and parser
        }
    st.ext_entries = Rc::new(entries);
    0
}

/// Upload the constant table once: ext_begin(len), write at ext_ptr, then ext_commit.
/// Keeping it resident avoids repeating the upload for each solve.
#[no_mangle]
pub unsafe extern "C" fn ext_begin(len: u32) {
    state().ext_blob.resize(len as usize, 0);
}

#[no_mangle]
pub unsafe extern "C" fn ext_ptr() -> *mut u8 {
    state().ext_blob.as_mut_ptr()
}

#[no_mangle]
pub unsafe extern "C" fn ext_commit() -> i32 {
    let st = state();
    let len = st.ext_blob.len();
    let ptr = st.ext_blob.as_ptr();
    parse_ext(st, ptr, len)
}

// ── snapshot residency exports ────────────────────────────────────────────
#[no_mangle]
pub unsafe extern "C" fn snap_begin(n: u32, states_len: u32, special_len: u32) {
    let st = state();
    st.flags.resize(n as usize, 0);
    st.heights.resize(n as usize, 0);
    st.states.resize(states_len as usize, 0);
    st.special.resize(special_len as usize, 0);
}

#[no_mangle]
pub unsafe extern "C" fn snap_flags_ptr() -> *mut u8 {
    state().flags.as_mut_ptr()
}

#[no_mangle]
pub unsafe extern "C" fn snap_heights_ptr() -> *mut u8 {
    state().heights.as_mut_ptr()
}

#[no_mangle]
pub unsafe extern "C" fn snap_states_ptr() -> *mut u8 {
    state().states.as_mut_ptr() as *mut u8
}

#[no_mangle]
pub unsafe extern "C" fn snap_special_ptr() -> *mut u8 {
    state().special.as_mut_ptr()
}

#[no_mangle]
pub unsafe extern "C" fn snap_thin_begin(len: u32) {
    state().thin.resize(len as usize, 0);
}

#[no_mangle]
pub unsafe extern "C" fn snap_thin_ptr() -> *mut u8 {
    state().thin.as_mut_ptr()
}

#[no_mangle]
pub unsafe extern "C" fn snap_set_meta(x0: i32, y0: i32, z0: i32, w: i32, h: i32, l: i32, world_min_y: i32) {
    let st = state();
    st.x0 = x0;
    st.y0 = y0;
    st.z0 = z0;
    st.w = w;
    st.h = h;
    st.l = l;
    st.world_min_y = world_min_y;
}

// ── cost-volume residency exports ─────────────────────────────────────────
/// Size the volume grid to `n` cells (0 turns volumes off); the host then writes vol_ptr().
#[no_mangle]
pub unsafe extern "C" fn vol_begin(n: u32) {
    let st = state();
    if n == 0 {
        st.vol = Vec::new();
    } else {
        st.vol.resize(n as usize, 0);
    }
}

#[no_mangle]
pub unsafe extern "C" fn vol_ptr() -> *mut u8 {
    state().vol.as_mut_ptr() as *mut u8
}

// ── dig residency exports ─────────────────────────────────────────────────
#[no_mangle]
pub unsafe extern "C" fn dig_begin(len: u32) {
    let st = state();
    st.dig_labor.resize(len as usize, 0.0);
    st.dig_flags.resize(len as usize, 0);
}

#[no_mangle]
pub unsafe extern "C" fn dig_labor_ptr() -> *mut u8 {
    state().dig_labor.as_mut_ptr() as *mut u8
}

#[no_mangle]
pub unsafe extern "C" fn dig_flags_ptr() -> *mut u8 {
    state().dig_flags.as_mut_ptr()
}

// ── warm-up ───────────────────────────────────────────────────────────────
/// Preallocate on the worker so the first solve avoids allocation latency.
#[no_mangle]
pub unsafe extern "C" fn arena_reserve(n: u32, momentum: u32) {
    let st = state();
    let n = n as usize;
    let need = if momentum != 0 { n + momentum_reserve(n) } else { n };
    if st.g.len() < need {
        st.grow_slots(need);
    }
    if momentum != 0 && st.mom_head.len() < n {
        st.mom_head.resize(n, -1);
    }
}

/// Fibonacci hash of a cell index into a table of 2^(32 - shift) slots.
#[inline]
fn ent_hash(key: i32, shift: u32) -> usize {
    ((key as u32).wrapping_mul(0x9E37_79B9) >> shift) as usize
}

// ── solver impl ───────────────────────────────────────────────────────────
impl SolverState {
    #[inline]
    fn cell_index(&mut self, x: i32, y: i32, z: i32) -> i32 {
        let lx = x - self.x0;
        let ly = y - self.y0;
        let lz = z - self.z0;
        if lx < 0 || lx >= self.w || ly < 0 || ly >= self.h || lz < 0 || lz >= self.l {
            self.boundary_touched = true;
            return -1;
        }
        (ly * self.l + lz) * self.w + lx
    }

    #[inline]
    fn flags_at(&mut self, x: i32, y: i32, z: i32) -> u8 {
        let idx = self.cell_index(x, y, z);
        if idx < 0 {
            0
        } else {
            self.flags[idx as usize]
        }
    }

    /// Neighbour hazard probes must not mark the snapshot boundary as touched.
    fn cell_index_quiet(&self, x: i32, y: i32, z: i32) -> i32 {
        let lx = x - self.x0;
        let ly = y - self.y0;
        let lz = z - self.z0;
        if lx < 0 || lx >= self.w || ly < 0 || ly >= self.h || lz < 0 || lz >= self.l {
            return -1;
        }
        (ly * self.l + lz) * self.w + lx
    }

    /// Whether a cell is volume-forbidden; never marks the boundary (moveGen.ts volForbidden).
    #[inline]
    fn vol_forbidden(&self, x: i32, y: i32, z: i32) -> bool {
        let idx = self.cell_index_quiet(x, y, z);
        idx >= 0 && self.vol[idx as usize] == VOL_FORBIDDEN
    }

    /// Whether any cell of column (x, z) from y_bottom to y_top is volume-forbidden.
    fn fall_forbidden(&self, x: i32, z: i32, y_top: i32, y_bottom: i32) -> bool {
        let mut y = y_bottom;
        while y <= y_top {
            if self.vol_forbidden(x, y, z) {
                return true;
            }
            y += 1;
        }
        false
    }

    /// An open (passable) cell that is volume-forbidden; a solid one caps the jump instead.
    fn open_forbidden(&mut self, x: i32, y: i32, z: i32) -> bool {
        if !self.vol_forbidden(x, y, z) {
            return false;
        }
        let f = self.flags_at(x, y, z);
        self.is_safe(f)
    }

    /// A forbidden cell a rising head can enter: open, or a thin or raised shape (moveGen.ts headroomForbidden).
    fn headroom_forbidden(&mut self, x: i32, y: i32, z: i32) -> bool {
        if !self.vol_forbidden(x, y, z) {
            return false;
        }
        let f = self.flags_at(x, y, z);
        self.is_safe(f) || self.thin_at(x, y, z) != 0
    }

    /// A node on a fence-class top stands 0.5 up, so its head reaches y + 2: forbidden there?
    fn raised_head_forbidden(&self, idx: i32, y: i32) -> bool {
        let wl = self.w * self.l;
        let ly = y - self.y0;
        ly >= 1
            && ly + 2 < self.h
            && self.vol[(idx + 2 * wl) as usize] == VOL_FORBIDDEN
            && self.is_tall_stand(self.flags[(idx - wl) as usize], self.heights[(idx - wl) as usize])
    }

    /// A partial support (a slab) holds the feet inside its cell: a forbidden one is the body's cell too.
    fn sunk_feet_forbidden(&self, idx: i32, y: i32) -> bool {
        let below = (idx - self.w * self.l) as usize;
        if y - self.y0 < 1 || self.vol[below] != VOL_FORBIDDEN {
            return false;
        }
        let h = self.heights[below] & 63;
        (self.flags[below] & PHYSICAL) != 0 && h > 0 && h < 32
    }

    /// Whether a bounce or chain via cell (feet or head) is volume-forbidden.
    fn via_forbidden(&self, via: i32) -> bool {
        if self.vol[via as usize] == VOL_FORBIDDEN {
            return true;
        }
        let wl = self.w * self.l;
        via / wl + 1 < self.h && self.vol[(via + wl) as usize] == VOL_FORBIDDEN
    }

    /// A hazard cell: no collision box, never entered (mirror of moveGen.ts hazardAt).
    fn hazard_at(&self, x: i32, y: i32, z: i32) -> bool {
        let idx = self.cell_index_quiet(x, y, z);
        if idx < 0 {
            return false;
        }
        (self.flags[idx as usize] & (SAFE | PHYSICAL | DOOR_OPEN | GATE_OPEN)) == 0 && (self.heights[idx as usize] & 63) == 0
    }

    fn hazard_near(&mut self, x: i32, y: i32, z: i32, idx: i32) -> bool {
        let v = self.near_hazard[idx as usize];
        if v != 0 {
            return v == 2;
        }
        let mut near = false;
        'scan: for dy in 0..=1 {
            for dz in -1..=1 {
                for dx in -1..=1 {
                    if (dx != 0 || dz != 0) && self.hazard_at(x + dx, y + dy, z + dz) {
                        near = true;
                        break 'scan;
                    }
                }
            }
        }
        self.near_hazard[idx as usize] = if near { 2 } else { 1 };
        near
    }

    /// Mask off bits 6-7, which carry the top-catch class rather than height.
    #[inline]
    fn height_at(&mut self, x: i32, y: i32, z: i32) -> f64 {
        let idx = self.cell_index(x, y, z);
        if idx < 0 {
            y as f64
        } else {
            y as f64 + (self.heights[idx as usize] & 63) as f64 / 32.0
        }
    }

    #[inline]
    fn catch_at(&mut self, x: i32, y: i32, z: i32) -> usize {
        let idx = self.cell_index(x, y, z);
        if idx < 0 {
            0
        } else {
            (self.heights[idx as usize] >> 6) as usize
        }
    }

    #[inline]
    fn carry_at(&mut self, x: i32, y: i32, z: i32) -> u8 {
        self.special_at(x, y, z) >> CARRY_SHIFT
    }

    #[inline]
    fn is_safe(&self, f: u8) -> bool {
        (f & SAFE) != 0 || (self.cfg.door_mode && (f & PASSABLE_WHEN_OPEN) != 0)
    }

    /// Fence/wall/closed-gate class stand (mirror of moveGen.ts isTallStand).
    #[inline]
    fn is_tall_stand(&self, f: u8, h_byte: u8) -> bool {
        (f & (SAFE | PHYSICAL | LIQUID)) == 0 && (h_byte & 63) > 32
    }

    #[inline]
    fn tall_stand_at(&mut self, x: i32, y: i32, z: i32) -> bool {
        let idx = self.cell_index(x, y, z);
        idx >= 0 && self.is_tall_stand(self.flags[idx as usize], self.heights[idx as usize])
    }

    #[inline]
    fn ext_on(&self) -> bool {
        self.cfg.allow_parkour && self.cfg.allow_sprinting && self.cfg.allow_parkour_extended
    }

    /// Thin floors (carpet class) support feet inside the cell, not on top.
    /// SAFE + PHYSICAL distinguishes them from climbables.
    #[inline]
    fn is_thin_floor(&self, f: u8) -> bool {
        (f & (SAFE | PHYSICAL | CLIMBABLE)) == (SAFE | PHYSICAL)
    }

    /// Check feature availability before probing the cell, as in JS specialAt,
    /// so an absent grid does not mark the snapshot boundary as touched.
    #[inline]
    fn special_at(&mut self, x: i32, y: i32, z: i32) -> u8 {
        if self.special.is_empty() {
            return 0;
        }
        let idx = self.cell_index(x, y, z);
        if idx < 0 {
            0
        } else {
            self.special[idx as usize]
        }
    }

    #[inline]
    fn entities_at(&mut self, x: i32, y: i32, z: i32) -> f64 {
        if self.ent_count == 0 {
            return 0.0;
        }
        let idx = self.cell_index(x, y, z);
        if idx < 0 {
            return 0.0;
        }
        if (self.ent_bits[(idx >> 6) as usize] >> (idx & 63)) & 1 == 0 {
            return 0.0;
        }
        let mask = self.ent_keys.len() - 1;
        let mut h = ent_hash(idx, self.ent_shift);
        loop {
            let k = self.ent_keys[h];
            if k == idx {
                return self.ent_vals[h] as f64;
            }
            if k < 0 {
                return 0.0;
            }
            h = (h + 1) & mask;
        }
    }

    /// Build the entity table from (cell, weight) pairs; a repeated cell keeps its last weight.
    fn ent_build(&mut self, ents: &[i32], n_cells: usize) {
        // Grow-only bitset: clear the previous solve's words, never the whole box.
        for &k in self.ent_list.iter() {
            self.ent_bits[(k >> 6) as usize] = 0;
        }
        self.ent_list.clear();
        let count = ents.len() / 2;
        self.ent_count = count;
        if count == 0 {
            return;
        }
        let words = (n_cells + 63) >> 6;
        if self.ent_bits.len() < words {
            self.ent_bits.resize(words, 0);
        }
        let size = (count * 2).max(16).next_power_of_two();
        self.ent_keys.clear();
        self.ent_keys.resize(size, -1);
        self.ent_vals.clear();
        self.ent_vals.resize(size, 0);
        self.ent_shift = 32 - size.trailing_zeros();
        let mask = size - 1;
        for i in 0..count {
            let key = ents[i * 2];
            // A cell outside the box never matches a lookup.
            if key < 0 || key as usize >= n_cells {
                continue;
            }
            self.ent_bits[(key >> 6) as usize] |= 1u64 << (key & 63);
            self.ent_list.push(key);
            let mut h = ent_hash(key, self.ent_shift);
            while self.ent_keys[h] >= 0 && self.ent_keys[h] != key {
                h = (h + 1) & mask;
            }
            self.ent_keys[h] = key;
            self.ent_vals[h] = ents[i * 2 + 1];
        }
    }

    fn safe_to_break(&mut self, x: i32, y: i32, z: i32, idx: i32) -> bool {
        if self.cfg.dont_create_flow {
            if (self.flags_at(x, y + 1, z) & LIQUID) != 0 {
                return false;
            }
            if (self.flags_at(x - 1, y, z) & LIQUID) != 0 {
                return false;
            }
            if (self.flags_at(x + 1, y, z) & LIQUID) != 0 {
                return false;
            }
            if (self.flags_at(x, y, z - 1) & LIQUID) != 0 {
                return false;
            }
            if (self.flags_at(x, y, z + 1) & LIQUID) != 0 {
                return false;
            }
        }
        if self.cfg.dont_mine_under_falling {
            let above_idx = self.cell_index(x, y + 1, z);
            let above_state = if above_idx >= 0 { self.states[above_idx as usize] } else { 0 };
            if (self.dig_flags[above_state as usize] & CAN_FALL) != 0 || self.entities_at(x, y + 1, z) > 0.0 {
                return false;
            }
        }
        let state_id = self.states[idx as usize];
        (self.dig_flags[state_id as usize] & CANT_BREAK) == 0
    }

    fn safe_or_break(&mut self, x: i32, y: i32, z: i32) -> f64 {
        let mut cost = self.entities_at(x, y, z) * self.cfg.entity_cost;
        let idx = self.cell_index(x, y, z);
        // A forbidden cell is a wall that is never dug.
        if !self.vol.is_empty() && idx >= 0 && self.vol[idx as usize] == VOL_FORBIDDEN {
            return 100.0;
        }
        let f = if idx < 0 { 0 } else { self.flags[idx as usize] };
        if self.is_safe(f) {
            return cost;
        }
        if !self.cfg.can_dig || idx < 0 {
            return 100.0;
        }
        if !self.safe_to_break(x, y, z, idx) {
            return 100.0;
        }
        self.move_breaks.push(idx);
        if (f & PHYSICAL) != 0 {
            cost += self.entities_at(x, y + 1, z) * self.cfg.entity_cost;
        }
        cost += self.dig_labor[self.states[idx as usize] as usize] as f64 * self.cfg.dig_cost;
        cost
    }

    #[inline]
    fn begin_move(&mut self) {
        if !self.move_breaks.is_empty() {
            self.move_breaks = Vec::new();
        }
    }

    fn push_out(&mut self, x: i32, y: i32, z: i32, mut cost: f64, meta: u8) {
        let mom = self.pending_mom;
        self.pending_mom = MOM_NONE;
        let idx = self.cell_index(x, y, z);
        if idx < 0 {
            return;
        }
        if self.banned_from >= 0 && self.edge_banned(idx) {
            // Discard pending edge data so it cannot leak into the next move.
            self.pending_via = -1;
            self.pending_aim = 0;
            if !self.move_breaks.is_empty() {
                self.move_breaks = Vec::new();
            }
            return;
        }
        let mut vc: u16 = 0;
        if !self.vol.is_empty() {
            let vf = self.vol[idx as usize];
            let vh = if y - self.y0 + 1 < self.h { self.vol[(idx + self.w * self.l) as usize] } else { 0 };
            if vf == VOL_FORBIDDEN
                || vh == VOL_FORBIDDEN
                || (self.pending_via >= 0 && self.via_forbidden(self.pending_via))
                || self.raised_head_forbidden(idx, y)
                || self.sunk_feet_forbidden(idx, y)
            {
                // Discard like a banned edge.
                self.pending_via = -1;
                self.pending_aim = 0;
                if !self.move_breaks.is_empty() {
                    self.move_breaks = Vec::new();
                }
                return;
            }
            vc = if vf > vh { vf } else { vh };
        }
        if self.ext_on() && self.hazard_near(x, y, z, idx) {
            cost += HAZARD_NEAR_COST;
        }
        if vc != 0 {
            cost += vc as f64 / VOL_SCALE;
        }
        let i = self.out.count;
        self.out.count += 1;
        self.out.idx[i] = idx;
        self.out.x[i] = x;
        self.out.y[i] = y;
        self.out.z[i] = z;
        self.out.cost[i] = cost;
        self.out.meta[i] = meta;
        self.out.via[i] = self.pending_via;
        self.pending_via = -1;
        self.out.aim[i] = self.pending_aim;
        self.pending_aim = 0;
        self.out.mom[i] = mom;
        self.out.breaks[i] = if self.move_breaks.is_empty() {
            None
        } else {
            Some(core::mem::take(&mut self.move_breaks))
        };
    }

    fn move_forward(&mut self, x: i32, y: i32, z: i32, dx: i32, dz: i32) {
        self.begin_move();
        let f_c = self.flags_at(x + dx, y, z + dz);
        let f_d = self.flags_at(x + dx, y - 1, z + dz);

        let mut cost = 1.0;

        // Bubble cells support the body like water, without a solid floor.
        if (f_d & PHYSICAL) == 0 && (f_c & LIQUID) == 0 && (self.special_at(x + dx, y, z + dz) & BUBBLE_MASK) == 0 {
            if !self.ext_on() {
                return;
            }
            if self.tall_stand_at(x + dx, y - 1, z + dz) {
                // Fence and wall tops support steps despite lacking PHYSICAL.
                if self.height_at(x + dx, y - 1, z + dz) - self.height_at(x, y - 1, z) > 0.6 {
                    return;
                }
                let f_up = self.flags_at(x + dx, y + 2, z + dz);
                if !self.is_safe(f_up) {
                    return;
                }
            } else if (f_c & CLIMBABLE) == 0 || !self.is_safe(f_c) || !self.climb_usable(x + dx, y, z + dz) {
                return;
            }
            // A ladder or vine can catch the body without ground beneath it.
        } else if self.is_thin_floor(f_d) {
            // A thin floor below needs move_drop_down; a same-level node would float.
            return;
        }

        let activatable = (f_c & GATE) != 0 || (self.cfg.door_mode && (f_c & DOOR_CLOSED) != 0);
        let through_closed_door = self.cfg.can_open_doors && self.cfg.door_mode && (f_c & DOOR_CLOSED) != 0;

        let f_b = self.flags_at(x + dx, y + 1, z + dz);
        if through_closed_door && (f_b & DOOR_CLOSED) != 0 {
            cost += self.entities_at(x + dx, y + 1, z + dz) * self.cfg.entity_cost;
        } else {
            cost += self.safe_or_break(x + dx, y + 1, z + dz);
        }
        if cost > 100.0 {
            return;
        }

        let mut meta = 0u8;
        if self.cfg.can_open_doors && activatable {
            meta = META_USEONE;
        } else {
            cost += self.safe_or_break(x + dx, y, z + dz);
            if cost > 100.0 {
                return;
            }
        }

        if (self.flags_at(x, y, z) & LIQUID) != 0 {
            cost += self.cfg.liquid_cost;
        }

        self.push_out(x + dx, y, z + dz, cost, meta);
    }

    fn move_jump_up(&mut self, x: i32, y: i32, z: i32, dx: i32, dz: i32) {
        self.begin_move();
        let f_a = self.flags_at(x, y + 2, z);
        let f_h = self.flags_at(x + dx, y + 2, z + dz);
        let f_b = self.flags_at(x + dx, y + 1, z + dz);
        let f_c = self.flags_at(x + dx, y, z + dz);

        let mut cost = 2.0;

        if (f_a & PHYSICAL) != 0 && self.entities_at(x, y + 3, z) > 0.0 {
            return;
        }
        if (f_h & PHYSICAL) != 0 && self.entities_at(x + dx, y + 3, z + dz) > 0.0 {
            return;
        }
        if (f_b & PHYSICAL) != 0 && (f_h & PHYSICAL) == 0 && (f_c & PHYSICAL) == 0
            && self.entities_at(x + dx, y + 2, z + dz) > 0.0
        {
            return;
        }

        if (f_c & PHYSICAL) == 0 {
            // Fence and wall tops support jumps despite lacking PHYSICAL.
            if !self.ext_on() || !self.tall_stand_at(x + dx, y, z + dz) {
                return;
            }
            let f3 = self.flags_at(x + dx, y + 3, z + dz);
            if !self.is_safe(f3) {
                return;
            }
        } else if self.is_thin_floor(f_c) {
            // move_forward handles this floor; jumping would leave the feet in the air.
            return;
        } else if self.ext_on() && (f_c & CLIMBABLE) != 0 {
            // No jumps onto a ladder's top edge (mirror of moveGen.ts).
            return;
        }

        let h_c = self.height_at(x + dx, y, z + dz);
        let h_0 = self.height_at(x, y - 1, z);
        if h_c - h_0 > 1.2 {
            return;
        }

        // A jump latched on this tick can leave the panel's open side before
        // rising into its lid (moveGen.ts lidInStrip).
        let mut latched = false;
        if !self.is_safe(f_a) && self.ext_on() && self.lid_in_strip(x, y, z) {
            let c = self.carry_at(x, y - 1, z);
            if carry_side(c, dx, dz) == 1 {
                latched = true;
            }
        }
        if !latched {
            cost += self.safe_or_break(x, y + 2, z);
        }
        if cost > 100.0 {
            return;
        }
        cost += self.safe_or_break(x + dx, y + 2, z + dz);
        if cost > 100.0 {
            return;
        }
        cost += self.safe_or_break(x + dx, y + 1, z + dz);
        if cost > 100.0 {
            return;
        }

        self.push_out(x + dx, y + 1, z + dz, cost, if latched { META_PARKOUR } else { 0 });
    }

    /// Returns landing stand-cell y, or i32::MIN when none.
    fn find_landing(&mut self, x: i32, y: i32, z: i32, dx: i32, dz: i32) -> i32 {
        let lx = x + dx;
        let lz = z + dz;
        let mut ly = y - 2;
        self.land_clutch = false;
        while ly > self.world_min_y {
            let idx = self.cell_index(lx, ly, lz);
            if idx < 0 {
                return i32::MIN;
            }
            let f = self.flags[idx as usize];
            if (f & LIQUID) != 0 && self.is_safe(f) {
                return ly;
            }
            // Bubble columns catch falls like water.
            if !self.special.is_empty() && (self.special[idx as usize] & BUBBLE_MASK) != 0 {
                return ly;
            }
            // A usable ladder or vine can catch a drop without a floor.
            if self.ext_on() && (f & CLIMBABLE) != 0 && self.is_safe(f) && self.climb_usable(lx, ly, lz) {
                if y - ly <= self.cfg.max_drop_down {
                    return ly;
                }
                return i32::MIN;
            }
            // Thin floor (carpet class): feet land IN the cell, not on top.
            if self.is_thin_floor(f) {
                if y - ly <= self.cfg.max_drop_down {
                    return ly;
                }
                return i32::MIN;
            }
            if (f & PHYSICAL) != 0 {
                if y - ly <= self.cfg.max_drop_down {
                    return ly + 1;
                }
                // Too deep to walk off: a water bucket can still land it on a plain full top.
                if self.cfg.clutch_drop_down > 0 && y - ly > self.cfg.clutch_min && y - ly <= self.cfg.clutch_drop_down + 1
                    && self.clutch_fits(lx, ly, lz, idx) {
                    self.land_clutch = true;
                    return ly + 1;
                }
                return i32::MIN;
            }
            // Fence/wall tops leave the feet 0.5 into the cell above.
            if self.ext_on() && self.is_tall_stand(f, self.heights[idx as usize]) {
                let f3 = self.flags_at(lx, ly + 3, lz);
                if y - ly <= self.cfg.max_drop_down && self.is_safe(f3) {
                    return ly + 1;
                }
                return i32::MIN;
            }
            if !self.is_safe(f) {
                return i32::MIN;
            }
            ly -= 1;
        }
        i32::MIN
    }

    /// A clutch landing: a full, plain top (no catch), open air above, no lava beside (moveGen.ts clutchFits).
    fn clutch_fits(&mut self, lx: i32, ly: i32, lz: i32, idx: i32) -> bool {
        let ht = self.heights[idx as usize];
        if (ht & 63) != 32 || (ht >> 6) != 0 {
            return false;
        }
        let above = self.flags_at(lx, ly + 1, lz);
        if (above & (LIQUID | CLIMBABLE)) != 0 || !self.is_safe(above) {
            return false;
        }
        !self.lava_flanked(lx, ly + 1, lz)
    }

    /// A clutch drop starts from solid footing (moveGen.ts clutchSource).
    fn clutch_source(&mut self, x: i32, y: i32, z: i32) -> bool {
        if (self.flags_at(x, y - 1, z) & PHYSICAL) == 0 {
            return false;
        }
        (self.flags_at(x, y, z) & (LIQUID | CLIMBABLE)) == 0
    }

    fn move_drop_down(&mut self, x: i32, y: i32, z: i32, dx: i32, dz: i32) {
        self.begin_move();
        let mut cost = 1.0;

        let land_y = self.find_landing(x, y, z, dx, dz);
        if land_y == i32::MIN {
            return;
        }
        let clutch = self.land_clutch;
        if !clutch && !self.cfg.infinite_liquid_dropdown && (y - land_y) > self.cfg.max_drop_down {
            return;
        }
        if clutch && !self.clutch_source(x, y, z) {
            return;
        }

        cost += self.safe_or_break(x + dx, y + 1, z + dz);
        if cost > 100.0 {
            return;
        }
        cost += self.safe_or_break(x + dx, y, z + dz);
        if cost > 100.0 {
            return;
        }
        cost += self.safe_or_break(x + dx, y - 1, z + dz);
        if cost > 100.0 {
            return;
        }

        if (self.flags_at(x + dx, y, z + dz) & LIQUID) != 0 {
            return;
        }
        if !self.vol.is_empty() && self.fall_forbidden(x + dx, z + dz, y - 2, land_y + 1) {
            return;
        }

        cost += self.entities_at(x + dx, land_y, z + dz) * self.cfg.entity_cost;

        if clutch {
            // The fall itself, then the stop for the water (moveGen.ts moveDropDown order).
            cost += (y - land_y) as f64;
            cost += self.cfg.clutch_cost;
            self.push_out(x + dx, land_y, z + dz, cost, META_CLUTCH | META_DEEP);
            return;
        }
        let deep = (y - land_y) > self.cfg.max_drop_down;
        self.push_out(x + dx, land_y, z + dz, cost, if deep { META_DEEP } else { 0 });
        if self.ext_on() && !self.special.is_empty() {
            self.slime_bounce(x, y, z, x + dx, land_y, z + dz);
        }
    }

    fn move_down(&mut self, x: i32, y: i32, z: i32) {
        self.begin_move();
        // Can't descend against an up-column's push (ride edges handle columns).
        if self.special_at(x, y, z) == BUBBLE_UP {
            return;
        }
        let mut cost = 1.0;

        let land_y = self.find_landing(x, y, z, 0, 0);
        if land_y == i32::MIN {
            return;
        }
        // Straight down is also the dig-down move: no clutch here.
        if self.land_clutch {
            return;
        }

        cost += self.safe_or_break(x, y - 1, z);
        if cost > 100.0 {
            return;
        }

        if (self.flags_at(x, y, z) & LIQUID) != 0 {
            return;
        }
        if !self.vol.is_empty() && self.fall_forbidden(x, z, y - 2, land_y + 1) {
            return;
        }

        cost += self.entities_at(x, land_y, z) * self.cfg.entity_cost;

        let deep = (y - land_y) > self.cfg.max_drop_down;
        self.push_out(x, land_y, z, cost, if deep { META_DEEP } else { 0 });
        if self.ext_on() && !self.special.is_empty() {
            self.slime_bounce(x, y, z, x, land_y, z);
        }
    }

    fn move_up(&mut self, x: i32, y: i32, z: i32) {
        self.begin_move();
        let f1 = self.flags_at(x, y, z);
        if (f1 & LIQUID) != 0 {
            return;
        }
        if self.entities_at(x, y, z) > 0.0 {
            return;
        }

        let mut cost = 1.0;
        cost += self.safe_or_break(x, y + 2, z);
        if cost > 100.0 {
            return;
        }

        if (f1 & CLIMBABLE) == 0 {
            // A ladder starting at head height: jump into it (mirror of moveGen.ts).
            if !self.ext_on() {
                return;
            }
            let f_h = self.flags_at(x, y + 1, z);
            if (f_h & CLIMBABLE) == 0 || !self.is_safe(f_h) || !self.climb_usable(x, y + 1, z) {
                return;
            }
            self.push_out(x, y + 1, z, cost + 1.0, 0);
            return;
        }

        // Vines climb only with an adjacent solid block to press against.
        if self.special_at(x, y, z) == SPECIAL_VINE
            && (self.flags_at(x + 1, y, z) & PHYSICAL) == 0
            && (self.flags_at(x - 1, y, z) & PHYSICAL) == 0
            && (self.flags_at(x, y, z + 1) & PHYSICAL) == 0
            && (self.flags_at(x, y, z - 1) & PHYSICAL) == 0
        {
            return;
        }

        self.push_out(x, y + 1, z, cost, 0);
    }

    /// Step diagonally from footing into a ladder cell at the same level, around a pillar
    /// corner (mirrors moveGen.ts diagClimbEntry).
    fn diag_climb_entry(&mut self, x: i32, y: i32, z: i32, dx: i32, dz: i32) {
        let f0 = self.flags_at(x, y, z);
        if (f0 & (CLIMBABLE | LIQUID)) != 0 {
            return;
        }
        // A ladder's 3/16 top strip is no footing for a diagonal step (ladder-top rule).
        if (self.flags_at(x, y - 1, z) & CLIMBABLE) != 0 {
            return;
        }
        // The feet must be at the climbable cell's floor: footing exactly full height.
        let feet = self.height_at(x, y - 1, z);
        if feet < y as f64 - 1e-6 || feet > y as f64 + 1e-6 {
            return;
        }
        self.begin_move();
        let tx = x + dx;
        let tz = z + dz;
        let f_t = self.flags_at(tx, y, tz);
        if (f_t & CLIMBABLE) == 0 || !self.is_safe(f_t) || !self.climb_usable(tx, y, tz) {
            return;
        }
        // Only a shaped climbable (a ladder): vines of every kind have no collision box.
        if (f_t & PHYSICAL) == 0 {
            return;
        }
        let head = self.flags_at(tx, y + 1, tz);
        if !self.is_safe(head) {
            return;
        }
        // The swept hitbox clips both corner columns, so neither may hold a hazard (move_diagonal).
        for hy in y..=y + 1 {
            if self.hazard_at(x, hy, z + dz) || self.hazard_at(tx, hy, z) {
                return;
            }
        }
        // From the open corner the last leg enters along one axis; it must not cross the plate's end.
        let pc = self.carry_at(tx, y, tz);
        let via_a = self.corner_open(tx, z, y, 0) && carry_side(pc, 0, dz) != 1;
        let via_b = self.corner_open(x, tz, y, 0) && carry_side(pc, dx, 0) != 1;
        if !via_a && !via_b {
            return;
        }
        let mut cost = SQRT_2;
        cost += self.entities_at(tx, y, tz) * self.cfg.entity_cost;
        if cost > 100.0 {
            return;
        }
        self.push_out(tx, y, tz, cost, 0);
    }

    fn move_diagonal(&mut self, x: i32, y: i32, z: i32, dx: i32, dz: i32) {
        if self.ext_on() {
            self.diag_climb_entry(x, y, z, dx, dz);
        }
        self.begin_move();
        let mut cost = SQRT_2;

        let f_c = self.flags_at(x + dx, y, z + dz);
        // A doorway is entered and left straight: beside its panel and jambs a diagonal has no room.
        if self.cfg.door_mode
            && ((f_c | self.flags_at(x, y, z) | self.flags_at(x + dx, y, z) | self.flags_at(x, y, z + dz)) & (DOOR_CLOSED | DOOR_OPEN)) != 0
        {
            return;
        }
        // A ladder's top edge cannot support a diagonal landing.
        if self.ext_on() && (f_c & (PHYSICAL | CLIMBABLE)) == (PHYSICAL | CLIMBABLE) {
            return;
        }
        // A thin floor at the target feet cell is same-level ground, not a +1 hop.
        let yo: i32 = if (f_c & PHYSICAL) != 0 && !self.is_thin_floor(f_c) { 1 } else { 0 };
        // Diagonal motion must clear hazards at both corners.
        if self.ext_on() {
            let mut hy = y;
            while hy <= y + yo + 1 {
                if self.hazard_at(x, hy, z + dz) || self.hazard_at(x + dx, hy, z) {
                    return;
                }
                hy += 1;
            }
        }
        let h_0 = self.height_at(x, y - 1, z);

        let mut cost1 = 0.0;
        cost1 += self.safe_or_break(x, y + yo + 1, z + dz);
        cost1 += self.safe_or_break(x, y + yo, z + dz);
        let h_d1 = self.height_at(x, y + yo - 1, z + dz);
        if h_d1 - h_0 > 1.2 {
            cost1 += self.safe_or_break(x, y + yo - 1, z + dz);
        }
        let breaks1 = core::mem::take(&mut self.move_breaks);

        let mut cost2 = 0.0;
        cost2 += self.safe_or_break(x + dx, y + yo + 1, z);
        cost2 += self.safe_or_break(x + dx, y + yo, z);
        let h_d2 = self.height_at(x + dx, y + yo - 1, z);
        if h_d2 - h_0 > 1.2 {
            cost2 += self.safe_or_break(x + dx, y + yo - 1, z);
        }

        if cost1 < cost2 {
            cost += cost1;
            self.move_breaks = breaks1;
        } else {
            cost += cost2;
            // move_breaks already holds corner 2's digs
        }
        if cost > 100.0 {
            return;
        }

        cost += self.safe_or_break(x + dx, y + yo, z + dz);
        if cost > 100.0 {
            return;
        }
        cost += self.safe_or_break(x + dx, y + yo + 1, z + dz);
        if cost > 100.0 {
            return;
        }

        if (self.flags_at(x, y, z) & LIQUID) != 0 {
            cost += self.cfg.liquid_cost;
        }

        let f_d = self.flags_at(x + dx, y - 1, z + dz);
        if yo == 1 {
            let h_c = self.height_at(x + dx, y, z + dz);
            if h_c - h_0 > 1.2 {
                return;
            }
            cost += self.safe_or_break(x, y + 2, z);
            if cost > 100.0 {
                return;
            }
            cost += 1.0;
            self.push_out(x + dx, y + 1, z + dz, cost, 0);
        } else if ((f_d & PHYSICAL) != 0 && !self.is_thin_floor(f_d))
            || (f_c & LIQUID) != 0
            || self.is_thin_floor(f_c)
            || (self.special_at(x + dx, y, z + dz) & BUBBLE_MASK) != 0
        {
            // Disjoint support faces require a hop even at the same height.
            let mut hop = false;
            if self.ext_on() {
                let c_a = self.carry_at(x, y - 1, z);
                let c_b = if c_a == 0 { 0 } else { self.carry_at(x + dx, y - 1, z + dz) };
                hop = c_b != 0 && !carry_touch(c_a, c_b, dx, dz);
            }
            self.push_out(x + dx, y, z + dz, if hop { cost + 0.5 } else { cost }, if hop { META_PARKOUR } else { 0 });
        } else if (self.flags_at(x + dx, y - 2, z + dz) & PHYSICAL) != 0 || (f_d & LIQUID) != 0 {
            if !self.is_safe(f_d) {
                return;
            }
            cost += self.entities_at(x + dx, y - 1, z + dz) * self.cfg.entity_cost;
            self.push_out(x + dx, y - 1, z + dz, cost, 0);
        }
    }

    fn move_parkour_forward(&mut self, x: i32, y: i32, z: i32, dx: i32, dz: i32) {
        self.begin_move();
        let h_0 = self.height_at(x, y - 1, z);
        let f1 = self.flags_at(x + dx, y - 1, z + dz);
        let h_1 = self.height_at(x + dx, y - 1, z + dz);
        let fwd0 = self.flags_at(x + dx, y, z + dz);
        let fwd1 = self.flags_at(x + dx, y + 1, z + dz);
        if ((f1 & PHYSICAL) != 0 && h_1 >= h_0) || !self.is_safe(fwd0) || !self.is_safe(fwd1) {
            return;
        }
        if (self.flags_at(x, y, z) & LIQUID) != 0 {
            return;
        }
        if (self.special_at(x, y, z) & BUBBLE_MASK) != 0 {
            return; // cant jump while floating in a column
        }
        // The jumping head rises into an open y + 2 cell.
        if !self.vol.is_empty()
            && (self.vol_forbidden(x + dx, y, z + dz)
                || self.vol_forbidden(x + dx, y + 1, z + dz)
                || self.open_forbidden(x, y + 2, z)
                || self.open_forbidden(x + dx, y + 2, z + dz))
        {
            return;
        }

        let mut cost = 1.0;
        cost += self.entities_at(x + dx, y, z + dz) * self.cfg.entity_cost;

        let c0 = self.flags_at(x, y + 2, z);
        let c1 = self.flags_at(x + dx, y + 2, z + dz);
        let mut ceiling_clear = self.is_safe(c0) && self.is_safe(c1);
        let below2 = self.flags_at(x + dx, y - 2, z + dz);
        let mut floor_cleared = (below2 & PHYSICAL) == 0;
        let max_d = if self.cfg.allow_sprinting { 4 } else { 2 };

        let mut d = 2;
        while d <= max_d {
            let dxx = dx * d;
            let dzz = dz * d;
            let f_a = self.flags_at(x + dxx, y + 2, z + dzz);
            let f_b = self.flags_at(x + dxx, y + 1, z + dzz);
            let f_cd = self.flags_at(x + dxx, y, z + dzz);
            let f_dd = self.flags_at(x + dxx, y - 1, z + dzz);
            // The flight passes the open feet and head cells; no landing at or beyond a forbidden one.
            if !self.vol.is_empty()
                && ((self.is_safe(f_cd) && self.vol_forbidden(x + dxx, y, z + dzz))
                    || (self.is_safe(f_b) && self.vol_forbidden(x + dxx, y + 1, z + dzz))
                    || (self.is_safe(f_a) && self.vol_forbidden(x + dxx, y + 2, z + dzz)))
            {
                break;
            }

            if self.is_safe(f_cd) {
                cost += self.entities_at(x + dxx, y, z + dzz) * self.cfg.entity_cost;
            }

            if ceiling_clear && self.is_safe(f_b) && self.is_safe(f_cd) && (f_dd & PHYSICAL) != 0 {
                if !self.lava_flanked(x + dxx, y, z + dzz) {
                    self.push_out(x + dxx, y, z + dzz, cost, META_PARKOUR);
                }
                break;
            } else if ceiling_clear && self.is_safe(f_b) && (f_cd & PHYSICAL) != 0 {
                if self.is_safe(f_a) && d != 4 {
                    let h_c = self.height_at(x + dxx, y, z + dzz);
                    if h_c - h_0 > 1.2 {
                        break;
                    }
                    cost += self.entities_at(x + dxx, y + 1, z + dzz) * self.cfg.entity_cost;
                    if !self.lava_flanked(x + dxx, y + 1, z + dzz) {
                        self.push_out(x + dxx, y + 1, z + dzz, cost, META_PARKOUR);
                    }
                    break;
                }
            } else if (ceiling_clear || d == 2)
                && self.is_safe(f_b)
                && self.is_safe(f_cd)
                && self.is_safe(f_dd)
                && floor_cleared
            {
                let f_e = self.flags_at(x + dxx, y - 2, z + dzz);
                if (f_e & PHYSICAL) != 0 {
                    cost += self.entities_at(x + dxx, y - 1, z + dzz) * self.cfg.entity_cost;
                    if !self.lava_flanked(x + dxx, y - 1, z + dzz) {
                        self.push_out(x + dxx, y - 1, z + dzz, cost, META_PARKOUR);
                    }
                }
                floor_cleared = floor_cleared && (f_e & PHYSICAL) == 0;
            } else if !self.is_safe(f_b) || !self.is_safe(f_cd) {
                break;
            }

            ceiling_clear = ceiling_clear && self.is_safe(f_a);
            d += 1;
        }
    }

    /// Mirror of moveGen.ts momentumChains: re-jump edges through the
    /// parkour landings this expansion just produced (stepping stones only).
    fn momentum_chains(&mut self, x: i32, y: i32, z: i32) {
        let tab = Rc::clone(&self.ext_entries);
        let n_out = self.out.count;
        for i in 0..n_out {
            if self.out.meta[i] != META_PARKOUR {
                continue;
            }
            let bx = self.out.x[i];
            let by = self.out.y[i];
            let bz = self.out.z[i];
            let f_b = self.flags_at(bx, by, bz);
            if (f_b & (LIQUID | CLIMBABLE)) != 0 || self.is_thin_floor(f_b) || (self.special_at(bx, by, bz) & BUBBLE_MASK) != 0 {
                continue;
            }
            let idx_s = self.cell_index(bx, by - 1, bz);
            if idx_s < 0 {
                continue;
            }
            let f_s = self.flags[idx_s as usize];
            if (f_s & PHYSICAL) == 0 && !self.is_tall_stand(f_s, self.heights[idx_s as usize]) {
                continue;
            }
            let h_b = self.height_at(bx, by - 1, bz);
            let mut runnable = false;
            for d in 0..4 {
                let (ddx, ddz) = CARDINAL[d];
                let nx = bx + ddx;
                let nz = bz + ddz;
                let fn0 = self.flags_at(nx, by - 1, nz);
                if (fn0 & PHYSICAL) != 0 && self.catch_at(nx, by - 1, nz) == 0 {
                    let a0 = self.flags_at(nx, by, nz);
                    let a1 = self.flags_at(nx, by + 1, nz);
                    if self.is_safe(a0)
                        && self.is_safe(a1)
                        && !(!self.vol.is_empty() && (self.vol_forbidden(nx, by, nz) || self.vol_forbidden(nx, by + 1, nz)))
                    {
                        let h_n = self.height_at(nx, by - 1, nz);
                        if h_n - h_b <= 0.2 && h_b - h_n <= 0.2 {
                            runnable = true;
                            break;
                        }
                    }
                }
            }
            if runnable {
                continue;
            }
            let lid = self.flags_at(bx, by + 2, bz);
            if !self.is_safe(lid) {
                continue;
            }
            let abx = bx - x;
            let abz = bz - z;
            let ab2 = abx * abx + abz * abz;
            let via_idx = self.out.idx[i];
            let base_cost = self.out.cost[i];
            for q in 0..4 {
                let (sx, sz) = DIAGONAL[q];
                for k in 0..self.ext_diag_n {
                    let e = &tab[k];
                    if !chain_aligned(abx, abz, ab2, e.tx * sx, e.tz * sz) {
                        continue;
                    }
                    self.parkour_ext_target(bx, by, bz, sx, sz, h_b, false, e, via_idx, base_cost);
                }
            }
            for d in 0..4 {
                let (dx, dz) = CARDINAL[d];
                if dx != 0 {
                    for k in 0..self.ext_card_x_n {
                        let e = &tab[self.ext_diag_n + k];
                        if !chain_aligned(abx, abz, ab2, e.tx * dx, 0) {
                            continue;
                        }
                        self.parkour_ext_target(bx, by, bz, dx, 1, h_b, false, e, via_idx, base_cost);
                    }
                } else {
                    for k in 0..self.ext_card_z_n {
                        let e = &tab[self.ext_diag_n + self.ext_card_x_n + k];
                        if !chain_aligned(abx, abz, ab2, 0, e.tz * dz) {
                            continue;
                        }
                        self.parkour_ext_target(bx, by, bz, 1, dz, h_b, false, e, via_idx, base_cost);
                    }
                }
            }
            if self.out.count - n_out >= CHAIN_CAP {
                return;
            }
        }
    }

    /// Thin footprint byte of a cell (0 = solid, or no thin grid).
    fn thin_at(&mut self, cx: i32, ly: i32, cz: i32) -> u8 {
        if self.thin.is_empty() {
            return 0;
        }
        let idx = self.cell_index(cx, ly, cz);
        if idx < 0 { 0 } else { self.thin[idx as usize] }
    }

    /// Lid bytes (0xF0 | k) describe a full footprint raised k/16, not a thin shape.
    /// Return 0 so footprint checks treat them as full blocks.
    fn thin_shape_at(&mut self, cx: i32, ly: i32, cz: i32) -> u8 {
        let b = self.thin_at(cx, ly, cz);
        if (b & 0xF0) == 0xF0 { 0 } else { b }
    }

    /// The path span over which the hitbox overlaps a cell's thin footprint
    /// (span_lo, span_hi); false when the path keeps it off (mirror of moveGen.ts thinSpan).
    fn thin_span(&mut self, cx: i32, ly: i32, cz: i32, ax: i32, az: i32, e: &ExtEntry, sx: i32, sz: i32) -> bool {
        let b = self.thin_shape_at(cx, ly, cz);
        let mut x0 = THIN_LO[(b & 15) as usize] / 16.0;
        let mut x1 = THIN_HI[(b & 15) as usize] / 16.0;
        let mut z0 = THIN_LO[(b >> 4) as usize] / 16.0;
        let mut z1 = THIN_HI[(b >> 4) as usize] / 16.0;
        if sx < 0 {
            let lo = 1.0 - x1;
            x1 = 1.0 - x0;
            x0 = lo;
        }
        if sz < 0 {
            let lo = 1.0 - z1;
            z1 = 1.0 - z0;
            z0 = lo;
        }
        x0 += ax as f64 - THIN_BODY_HALF;
        x1 += ax as f64 + THIN_BODY_HALF;
        z0 += az as f64 - THIN_BODY_HALF;
        z1 += az as f64 + THIN_BODY_HALF;
        let p = &e.pts;
        let mut acc = 0.0;
        let mut lo = f64::INFINITY;
        let mut hi = f64::NEG_INFINITY;
        for i in 0..e.n_seg {
            let (px, pz) = (p[i * 2], p[i * 2 + 1]);
            let dx = p[i * 2 + 2] - px;
            let dz = p[i * 2 + 3] - pz;
            let len = (dx * dx + dz * dz).sqrt();
            let mut t0 = 0.0;
            let mut t1 = 1.0;
            let mut miss = false;
            if dx == 0.0 {
                if px <= x0 || px >= x1 {
                    miss = true;
                }
            } else {
                let mut a = (x0 - px) / dx;
                let mut q = (x1 - px) / dx;
                if a > q {
                    let w = a;
                    a = q;
                    q = w;
                }
                if a > t0 {
                    t0 = a;
                }
                if q < t1 {
                    t1 = q;
                }
            }
            if dz == 0.0 {
                if pz <= z0 || pz >= z1 {
                    miss = true;
                }
            } else {
                let mut a = (z0 - pz) / dz;
                let mut q = (z1 - pz) / dz;
                if a > q {
                    let w = a;
                    a = q;
                    q = w;
                }
                if a > t0 {
                    t0 = a;
                }
                if q < t1 {
                    t1 = q;
                }
            }
            if !miss && t1 - t0 > 1e-9 {
                if acc + t0 * len < lo {
                    lo = acc + t0 * len;
                }
                if acc + t1 * len > hi {
                    hi = acc + t1 * len;
                }
            }
            acc += len;
        }
        self.span_lo = lo;
        self.span_hi = hi;
        hi >= lo
    }

    /// Follow take-off row r from path position s0 to detect lid impacts.
    /// Return the bonk cap, INFINITY for no impact, or NaN for a side collision.
    fn lid_walk(&self, n: usize, r: usize, s0: f64, land_rise: f64, land_in: f64) -> f64 {
        let c0 = self.ext_flight_off[r];
        let c1 = self.ext_flight_off[r + 1];
        let mut capped = false;
        let mut cap = f64::INFINITY;
        let mut yy = 0.0;
        let mut vy = 0.0;
        let mut s_prev = s0;
        let mut i = c0;
        while i < c1 {
            let yn;
            if !capped {
                let mut y_n = self.ext_flight[i + 1];
                let mut hb_here = f64::INFINITY;
                for j in 0..n {
                    if self.lid_lo[j] <= s_prev && s_prev <= self.lid_hi[j] && self.lid_hb[j] < hb_here {
                        hb_here = self.lid_hb[j];
                    }
                }
                if y_n > hb_here {
                    capped = true;
                    cap = hb_here;
                    y_n = hb_here;
                    vy = 0.0;
                }
                yn = y_n;
            } else {
                vy = (vy - 0.08) * 0.98;
                yn = yy + vy;
            }
            yy = yn;
            let s_next = s0 + self.ext_flight[i];
            for j in 0..n {
                if self.lid_lo[j] > s_prev && self.lid_lo[j] <= s_next && yy > self.lid_hb[j] {
                    return f64::NAN;
                }
            }
            s_prev = s_next;
            if yy <= land_rise && s_next >= land_in {
                break;
            }
            i += 2;
        }
        cap
    }

    /// Keep the corridor cap uniform but restrict the take-off lid to its head span.
    fn seed_lids(&mut self, cap_c: f64, cap_t: f64, t_in: f64, t_out: f64) -> usize {
        let mut n = 0usize;
        if cap_c < FREE_APEX {
            self.lid_hb[n] = cap_c;
            self.lid_lo[n] = -1e9;
            self.lid_hi[n] = 1e9;
            n += 1;
        }
        if cap_t < FREE_APEX {
            self.lid_hb[n] = cap_t;
            self.lid_lo[n] = t_in;
            self.lid_hi[n] = t_out;
            n += 1;
        }
        n
    }

    /// Running take-off timing varies around s0; use the lowest cap across the window.
    /// NaN rejects any side collision; standing row 0 uses s0 alone.
    fn lid_walk_window(&self, n: usize, r: usize, s0: f64, land_rise: f64, land_in: f64) -> f64 {
        if r == 0 {
            return self.lid_walk(n, r, s0, land_rise, land_in);
        }
        let mut cap = f64::INFINITY;
        for k in -2i32..=2 {
            let c = self.lid_walk(n, r, s0 + (k as f64) * 0.07, land_rise, land_in);
            if c.is_nan() {
                return f64::NAN;
            }
            if c < cap {
                cap = c;
            }
        }
        cap
    }

    /// A lid confined to the support panel's strip can be left behind at take-off.
    fn lid_in_strip(&mut self, x: i32, y: i32, z: i32) -> bool {
        let hb = self.thin_shape_at(x, y + 2, z);
        let sb = self.thin_shape_at(x, y - 1, z);
        if hb == 0 || sb == 0 {
            return false;
        }
        let c = self.carry_at(x, y - 1, z);
        if c < CARRY_W_NONE || c > CARRY_S_NONE {
            return false;
        }
        if (self.flags_at(x, y + 2, z) & LIQUID) != 0 {
            return false;
        }
        let (h0, s0) = ((hb & 15) as usize, (sb & 15) as usize);
        let (h1, s1) = ((hb >> 4) as usize, (sb >> 4) as usize);
        THIN_LO[h0] >= THIN_LO[s0] && THIN_HI[h0] <= THIN_HI[s0] && THIN_LO[h1] >= THIN_LO[s1] && THIN_HI[h1] <= THIN_HI[s1]
    }

    /// Does a step (dx, dz) take the body off the strip at this cell's edge
    /// (mirror of moveGen.ts leavesLid)?
    fn leaves_lid(&mut self, x: i32, y: i32, z: i32, dx: i32, dz: i32, h_0: f64) -> bool {
        let c = self.carry_at(x, y - 1, z);
        if (dx != 0 && carry_side(c, dx, 0) == 1) || (dz != 0 && carry_side(c, 0, dz) == 1) {
            return true;
        }
        if dx != 0 && self.level_support(x + dx, y - 1, z, h_0) {
            return false;
        }
        if dz != 0 && self.level_support(x, y - 1, z + dz, h_0) {
            return false;
        }
        if dx != 0 && dz != 0 && self.level_support(x + dx, y - 1, z + dz, h_0) {
            return false;
        }
        dx != 0 || dz != 0
    }

    fn level_support(&mut self, x: i32, y: i32, z: i32, h_0: f64) -> bool {
        (self.flags_at(x, y, z) & PHYSICAL) != 0 && (self.height_at(x, y, z) - h_0).abs() < 0.07
    }

    /// A thin shape at body height prevents walking through the floor below it.
    fn thin_stands(&mut self, cx: i32, y: i32, cz: i32) -> bool {
        if self.thin_shape_at(cx, y, cz) != 0 {
            let f0 = self.flags_at(cx, y, cz);
            if !self.is_safe(f0) {
                return true;
            }
        }
        if self.thin_shape_at(cx, y + 1, cz) != 0 {
            let f1 = self.flags_at(cx, y + 1, cz);
            return !self.is_safe(f1);
        }
        false
    }

    /// A blocked cell is harmless when the entire swept hitbox misses its thin shape.
    fn thin_clear(&mut self, cx: i32, ly: i32, cz: i32, e: &ExtEntry, k: usize, sx: i32, sz: i32) -> bool {
        let b = self.thin_shape_at(cx, ly, cz);
        if b == 0 {
            return false;
        }
        let mut x0 = THIN_LO[(b & 15) as usize] / 16.0;
        let mut x1 = THIN_HI[(b & 15) as usize] / 16.0;
        let mut z0 = THIN_LO[(b >> 4) as usize] / 16.0;
        let mut z1 = THIN_HI[(b >> 4) as usize] / 16.0;
        if sx < 0 {
            let lo = 1.0 - x1;
            x1 = 1.0 - x0;
            x0 = lo;
        }
        if sz < 0 {
            let lo = 1.0 - z1;
            z1 = 1.0 - z0;
            z0 = lo;
        }
        let cbase = e.cells_off * 2;
        let ax = self.ext_cells[cbase + k * 2] as f64;
        let az = self.ext_cells[cbase + k * 2 + 1] as f64;
        x0 += ax - THIN_BODY_HALF;
        x1 += ax + THIN_BODY_HALF;
        z0 += az - THIN_BODY_HALF;
        z1 += az + THIN_BODY_HALF;
        for i in 0..e.n_seg {
            let p = &e.pts;
            if seg_hits(p[i * 2], p[i * 2 + 1], p[i * 2 + 2] - p[i * 2], p[i * 2 + 3] - p[i * 2 + 1], x0, x1, z0, z1) {
                return false;
            }
        }
        true
    }

    /// Try shifted lines only after a corridor obstruction rejects the centre line.
    fn ext_target(&mut self, x: i32, y: i32, z: i32, sx: i32, sz: i32, h_0: f64, low_takeoff: bool, tab: &[ExtEntry], k: usize) {
        self.ext_target_lines(x, y, z, sx, sz, h_0, low_takeoff, tab, k);
        // +1 climbable catch at head height: an extra candidate beside the
        // column's own landing (mirror of moveGen.ts extTarget).
        let tx = x + tab[k].tx * sx;
        let tz = z + tab[k].tz * sz;
        let f_u = self.flags_at(tx, y + 1, tz);
        if (f_u & CLIMBABLE) != 0 && self.is_safe(f_u) && self.climb_usable(tx, y + 1, tz) {
            self.ext_up_catch = true;
            self.parkour_ext_target(x, y, z, sx, sz, h_0, low_takeoff, &tab[k], -1, 0.0);
            self.ext_up_catch = false;
        }
    }

    fn ext_target_lines(&mut self, x: i32, y: i32, z: i32, sx: i32, sz: i32, h_0: f64, low_takeoff: bool, tab: &[ExtEntry], k: usize) {
        self.ext_try_mask = 0;
        self.parkour_ext_target(x, y, z, sx, sz, h_0, low_takeoff, &tab[k], -1, 0.0);
        let mut mask = self.ext_try_mask;
        if mask == 0 {
            return;
        }
        // Narrow supports cannot carry shifted take-off positions.
        if self.catch_at(x, y - 1, z) != 0 || self.carry_at(x, y - 1, z) != 0 {
            mask &= self.ext_p0_mask;
            if mask == 0 {
                return;
            }
        }
        // A solid cell that refuses a variant refuses the siblings sweeping it (its avoid mask).
        for j in 0..self.ext_var_per {
            if mask == 0 {
                break;
            }
            if (mask >> j) & 1 == 0 {
                continue;
            }
            let v = &tab[self.ext_main_n + k * self.ext_var_per + j];
            self.ext_try_mask = -1;
            self.parkour_ext_target(x, y, z, sx, sz, h_0, low_takeoff, v, -1, 0.0);
            mask &= self.ext_try_mask;
        }
    }

    /// Mirror of moveGen.ts lavaFlanked: lava (LIQUID without SAFE) in any of
    /// the 8 cells round a landing, at feet or head height.
    fn lava_flanked(&mut self, tx: i32, ny: i32, tz: i32) -> bool {
        for dx in -1..=1 {
            for dz in -1..=1 {
                if dx == 0 && dz == 0 {
                    continue;
                }
                for ly in ny..=ny + 1 {
                    let idx = self.cell_index(tx + dx, ly, tz + dz);
                    if idx < 0 {
                        continue;
                    }
                    let f = self.flags[idx as usize];
                    if (f & LIQUID) != 0 && (f & SAFE) == 0 {
                        return true;
                    }
                }
            }
        }
        false
    }

    /// Extended parkour rules: docs/ExtendedParkour.md (moveGen.ts parkourExtTarget).
    /// chain_via >= 0 selects a momentum-chain re-jump through that cell.
    fn parkour_ext_target(&mut self, x: i32, y: i32, z: i32, sx: i32, sz: i32, h_0: f64, low_takeoff: bool, e: &ExtEntry, chain_via: i32, chain_base: f64) {
        self.begin_move();
        let cbase = e.cells_off * 2;
        // Walkable open ground does not need a parkour edge.
        let flx = x + self.ext_cells[cbase] * sx;
        let flz = z + self.ext_cells[cbase + 1] * sz;
        let f_feet = self.flags_at(flx, y, flz);
        let f_head = self.flags_at(flx, y + 1, flz);
        if (self.flags_at(flx, y - 1, flz) & PHYSICAL) != 0 && self.height_at(flx, y - 1, flz) >= h_0
            && !self.thin_stands(flx, y, flz)
            && self.is_safe(f_feet) && self.is_safe(f_head)
        {
            // A walk for every aimed line over this floor too (ext_target).
            if e.aim_index != 0 {
                self.ext_try_mask &= self.ext_line_avoid[e.cells_off];
            }
            return;
        }

        let tx = x + e.tx * sx;
        let tz = z + e.tz * sz;
        let idx_t = if e.aim_index != 0 { -1 } else { self.cell_index(tx, y, tz) };
        let f_t = if idx_t < 0 { 0 } else { self.flags[idx_t as usize] };

        let mut node_y: i32;
        let mut cost = e.cost;
        // Top-catch class of the landing support; -1 = enters a cell (full credit).
        let mut land_catch: i32 = -1;
        // Cell whose top the feet land on (support landings): the reach
        // bucket is the real rise to it. i32::MIN = a catch (node delta).
        let mut sup_y: i32 = i32::MIN;
        // (tx, y+1) blocked over a drop landing: a lid the walk must pass under (F2)
        let mut land_lid1 = false;
        if self.ext_up_catch {
            // A head-height catch needs clear air below and above, an open
            // ladder face, and a landing below if the catch fails.
            if (f_t & (PHYSICAL | CLIMBABLE | LIQUID)) != 0 || !self.is_safe(f_t) || (self.special_at(tx, y, tz) & BUBBLE_MASK) != 0 {
                return;
            }
            let f_h = self.flags_at(tx, y + 2, tz);
            if !self.is_safe(f_h) {
                return;
            }
            let pc = self.carry_at(tx, y + 1, tz);
            if pc != 0 && ((e.tx != 0 && carry_side(pc, sx, 0) == 1) || (e.tz != 0 && carry_side(pc, 0, sz) == 1)) {
                return;
            }
            if self.find_ext_landing(tx, y, tz).is_none() {
                return;
            }
            node_y = y + 1;
            cost += 1.0;
        } else if e.aim_index != 0 {
            // Reuse the centre line's full-top landing for its aimed variants.
            node_y = self.ext_land_y;
            sup_y = self.ext_land_sup_y;
            // Landing overhangs are evaluated only on the centre line.
            if self.ext_land_lid1 {
                return;
            }
            land_catch = 0;
            if node_y > y {
                cost += (node_y - y) as f64;
            }
        } else if (f_t & CLIMBABLE) != 0 && self.is_safe(f_t) && self.climb_usable(tx, y, tz) {
            // Check climbables before PHYSICAL because ladders carry both flags.
            // The catch may slide down up to two contiguous ladder cells.
            let t1 = self.flags_at(tx, y + 1, tz);
            if !self.is_safe(t1) {
                return;
            }
            node_y = y;
            let mut ly = y - 1;
            while ly >= y - 2 {
                let f_l = self.flags_at(tx, ly, tz);
                if (f_l & CLIMBABLE) == 0 || !self.is_safe(f_l) || !self.climb_usable(tx, ly, tz) {
                    break;
                }
                node_y = ly;
                cost += 1.0;
                ly -= 1;
            }
        } else if self.is_thin_floor(f_t) {
            // A carpeted landing supports feet inside the flight-level cell.
            let t1 = self.flags_at(tx, y + 1, tz);
            if !self.is_safe(t1) {
                return;
            }
            node_y = y;
        } else if (f_t & PHYSICAL) != 0 {
            if self.height_at(tx, y, tz) - h_0 > 1.2 {
                return; 
            }
            let t1 = self.flags_at(tx, y + 1, tz);
            let t2 = self.flags_at(tx, y + 2, tz);
            if !self.is_safe(t1) || !self.is_safe(t2) {
                return;
            }
            node_y = y + 1;
            cost += 1.0;
            land_catch = (self.heights[idx_t as usize] >> 6) as i32;
            sup_y = y;
        } else if idx_t >= 0 && self.is_tall_stand(f_t, self.heights[idx_t as usize]) {
            // Fence/wall top at flight level: up landing onto its 1.5 top;
            // a pot on the post puts the node above the pot (mirror of moveGen.ts).
            if self.height_at(tx, y, tz) - h_0 > 1.2 {
                return;
            }
            let t1 = self.flags_at(tx, y + 1, tz);
            if self.is_safe(t1) {
                let t2 = self.flags_at(tx, y + 2, tz);
                let t3 = self.flags_at(tx, y + 3, tz);
                if !self.is_safe(t2) || !self.is_safe(t3) {
                    return;
                }
                node_y = y + 1;
                cost += 1.0;
            } else {
                let idx1 = self.cell_index(tx, y + 1, tz);
                if idx1 < 0 || (t1 & PHYSICAL) == 0 || (self.heights[idx1 as usize] & 63) > 16 {
                    return;
                }
                let t2 = self.flags_at(tx, y + 2, tz);
                let t3 = self.flags_at(tx, y + 3, tz);
                if !self.is_safe(t2) || !self.is_safe(t3) {
                    return;
                }
                node_y = y + 2;
                cost += 2.0;
            }
            land_catch = (self.heights[idx_t as usize] >> 6) as i32;
            sup_y = y;
        } else {
            if !self.is_safe(f_t) {
                return;
            }
            let t1 = self.flags_at(tx, y + 1, tz);
            land_lid1 = !self.is_safe(t1);
            match self.find_ext_landing(tx, y, tz) {
                Some(ly) => node_y = ly,
                None => return,
            }
            // A flight-level overhang leaves no standing room at this height.
            if land_lid1 && node_y >= y {
                return;
            }
            let f_n = self.flags_at(tx, node_y, tz);
            if (f_n & (LIQUID | CLIMBABLE)) == 0
                && !self.is_thin_floor(f_n)
                && (self.special_at(tx, node_y, tz) & BUBBLE_MASK) == 0
            {
                land_catch = self.catch_at(tx, node_y - 1, tz) as i32;
                sup_y = node_y - 1;
            }
        }
        if land_catch == 0 && e.aim_index == 0 {
            self.ext_land_y = node_y;
            self.ext_land_sup_y = sup_y;
            self.ext_land_lid1 = land_lid1;
        }

        // Reject body obstructions before evaluating the flight arc.
        // A jump latched on this tick can leave a lid confined to the support strip.
        let latched_off = self.lid_here && chain_via < 0 && {
            let ldx = if e.tx > 0 { sx } else { 0 };
            let ldz = if e.tz > 0 { sz } else { 0 };
            self.leaves_lid(x, y, z, ldx, ldz, h_0)
        };
        let bonk = low_takeoff;
        let mut low = false;
        for k in 0..e.n_cells {
            let c_ax = self.ext_cells[cbase + k * 2];
            let c_az = self.ext_cells[cbase + k * 2 + 1];
            let cx = x + c_ax * sx;
            let cz = z + c_az * sz;
            for ly in y..=y + 1 {
                let c = self.flags_at(cx, ly, cz);
                if self.is_safe(c) || self.thin_clear(cx, ly, cz, e, k, sx, sz) {
                    continue;
                }
                // Shifted lines can avoid blocked corners or thin shapes.
                // The mask excludes sibling variants that hit the same obstruction.
                if land_catch == 0 {
                    self.ext_try_mask = if self.thin_shape_at(cx, ly, cz) != 0 { -1 } else { self.ext_avoid[e.cells_off + k] };
                }
                return;
            }
            if k < e.n_line {
                let fd = self.flags_at(cx, y - 1, cz);
                if (fd & PHYSICAL) != 0 && self.height_at(cx, y - 1, cz) >= h_0 && !self.thin_stands(cx, y, cz) {
                    if e.aim_index != 0 {
                        self.ext_try_mask &= self.ext_line_avoid[e.cells_off + k];
                    }
                    return; // walkable — not a gap
                }
            }
        }

        // Use the actual support rise for reach, interpolating fractional heights
        // between integer rows; catches use the node's height change.
        let dy: i32;
        let mut frac = 0.0;
        let mut rise = 0.0;
        if sup_y == i32::MIN {
            dy = node_y - y;
        } else {
            // A bottom stair is landed on its 0.5 slab (walk up the step):
            // half a block lower than the top, half a block more flight.
            let land_top = if (self.special_at(tx, sup_y, tz) & SPECIAL_STAIR) != 0 {
                sup_y as f64 + 0.5
            } else {
                self.height_at(tx, sup_y, tz)
            };
            rise = land_top - h_0;
            let mut d = rise.floor() as i32;
            frac = rise - d as f64;
            if d >= 1 {
                d = 1;
                frac = 0.0;
            }
            dy = d;
        }
        let bucket_i = 1 - dy;
        if bucket_i < 0 {
            return; // a rise above one block: no jump
        }
        let bucket = if bucket_i >= 10 { 9 } else { bucket_i as usize };
        // Run-up includes the support and a walkable cell behind it,
        // level or one step lower (moveGen.ts).
        let takeoff_catch = self.catch_at(x, y - 1, z);
        // A ladder's top edge: a standing take-off from its strip, no rise
        // (mirror of moveGen.ts ladderTop).
        let ladder_top = (self.flags_at(x, y - 1, z) & CLIMBABLE) != 0;
        if ladder_top && node_y > y {
            return;
        }
        if ladder_top {
            cost += LADDER_TOP_COST;
        }
        let mut ladder_catch_fix = false; 
        let l_cred = if self.ext_up_catch { UP_CATCH_CREDIT } else if land_catch < 0 { LAND_HALF } else { LAND_NARROW_MARGIN + CATCH_HALF[land_catch as usize] };
        let half = CATCH_HALF[takeoff_catch];
        // Direction-dependent carry on narrow supports (mirror of moveGen.ts).
        let maj_f = if e.tx > e.tz { e.tx as f64 } else { e.tz as f64 };
        let maj_x = e.tx > e.tz;
        let t_carry = self.carry_at(x, y - 1, z);
        // Each shifted endpoint needs a full support top; an unshifted end
        // may still use a narrow support.
        if e.p_off != 0.0 && (takeoff_catch != 0 || t_carry != 0) {
            return;
        }
        if e.q_off != 0.0 && land_catch != 0 {
            return;
        }
        let fwd_x = if maj_x { sx } else { 0 };
        let fwd_z = if maj_x { 0 } else { sz };
        let c_front = carry_side(t_carry, fwd_x, fwd_z);
        let c_back = carry_side(t_carry, -fwd_x, -fwd_z);
        // An oblique jump across a panel's empty side has no run-up.
        let off_panel = t_carry != 0 && e.tx != 0 && e.tz != 0
            && (carry_side(t_carry, if maj_x { 0 } else { sx }, if maj_x { sz } else { 0 }) == 1
                || (e.tx == e.tz && c_front == 1));
        let front = if off_panel || c_front == 1 { 0.0 } else if c_front == 2 { TAKEOFF_STAND } else { (TAKEOFF_NARROW_MARGIN + half).min(TAKEOFF_STAND) };
        let back = if off_panel || c_back == 1 { 0.0 } else if c_back == 2 { 0.5 + TAKEOFF_NARROW_MARGIN } else { half + TAKEOFF_NARROW_MARGIN };
        let lip_half = if off_panel || c_front == 1 { -LAND_NARROW_MARGIN } else if c_front == 2 { 0.5 } else { half };
        let mut run = if ladder_top { front } else { front + back };
        let mut l_cred_x = l_cred;
        let mut l_cred_z = l_cred;
        if land_catch > 0 && sup_y != i32::MIN {
            let l_carry = self.carry_at(tx, sup_y, tz);
            if l_carry != 0 {
                if e.tx != 0 {
                    let c = carry_side(l_carry, -sx, 0);
                    l_cred_x = if c == 2 { LAND_HALF } else if c == 1 { 0.0 } else { l_cred };
                }
                if e.tz != 0 {
                    let c = carry_side(l_carry, 0, -sz);
                    l_cred_z = if c == 2 { LAND_HALF } else if c == 1 { 0.0 } else { l_cred };
                }
            }
        }
        let rx = x + e.run_x * sx;
        let rz = z + e.run_z * sz;
        let r0 = self.flags_at(rx, y, rz);
        let r1 = self.flags_at(rx, y + 1, rz);
        // The run-up body cells must be outside forbidden volumes too.
        if !off_panel
            && !ladder_top
            && self.is_safe(r0)
            && self.is_safe(r1)
            && !(!self.vol.is_empty() && (self.vol_forbidden(rx, y, rz) || self.vol_forbidden(rx, y + 1, rz)))
        {
            let f_r = self.flags_at(rx, y - 1, rz);
            if (f_r & PHYSICAL) != 0 && self.catch_at(rx, y - 1, rz) == 0 {
                let h_r = self.height_at(rx, y - 1, rz);
                if h_r - h_0 <= 0.2 && h_0 - h_r <= 0.6 {
                    run += 1.0;
                }
            } else if self.is_safe(f_r) && !(!self.vol.is_empty() && self.vol_forbidden(rx, y - 1, rz)) {
                let f_r2 = self.flags_at(rx, y - 2, rz);
                if (f_r2 & PHYSICAL) != 0 && self.catch_at(rx, y - 2, rz) == 0 {
                    let h_r = self.height_at(rx, y - 2, rz);
                    if h_0 - h_r <= 0.6 {
                        run += 1.0;
                    }
                }
            }
        }
        let mut row = run_row(run);
        let mut fn_needed = if takeoff_catch == 0 && land_catch <= 0 && !self.ext_up_catch {
            e.fn_stand
        } else {
            let a = e.tx as f64;
            let b = e.tz as f64;
            flight_from2(a, b, e.dist, front * e.dist / maj_f, l_cred_x, l_cred_z)
        };
        if off_panel {
            fn_needed += OFF_PANEL_MARGIN; 
        }
        fn_needed += e.extra; 
        if ladder_top {
            if off_panel {
                // per-axis credit off a ladder top (mirror of moveGen.ts)
                let c_x = if e.tx == 0 { 0.0 } else if carry_side(t_carry, sx, 0) == 2 { TAKEOFF_STAND } else { 0.0 };
                let c_z = if e.tz == 0 { 0.0 } else if carry_side(t_carry, 0, sz) == 2 { TAKEOFF_STAND } else { 0.0 };
                let ex = e.tx as f64 - c_x - l_cred_x;
                let ez = e.tz as f64 - c_z - l_cred_z;
                fn_needed = ((if ex > 0.0 { ex * ex } else { 0.0 }) + (if ez > 0.0 { ez * ez } else { 0.0 })).sqrt() + OFF_PANEL_MARGIN + e.extra;
            } else if land_catch < 0 && (e.tx == 0 || e.tz == 0) {
                fn_needed += LADDER_CATCH_OVERCREDIT;
                ladder_catch_fix = true;
            }
        }
        // Check each lid against the flight arc to reject side collisions.
        let mut lid_cap = f64::INFINITY;
        let s0 = front * e.dist / maj_f;
        let land_rise = if sup_y == i32::MIN { (node_y - y) as f64 } else { rise };
        let land_in = if e.head_n > 0 { self.ext_head[(e.head_off + e.head_n - 1) * 4 + 2] } else { f64::NAN };
        let mut n_lid: usize = 0;
        let mut n_gr: usize = 0;
        let mut n_gr_walk: usize = 0;
        {
            let mut cap_t = f64::INFINITY;
            // (a latched take-off leaves its lid before it jumps: lid_in_strip)
            let f2 = self.flags_at(x, y + 2, z);
            if !latched_off && !self.is_safe(f2) {
                let b = self.thin_at(x, y + 2, z);
                if b != 0 && (b & 0xF0) != 0xF0 {
                    let lim = if row > 0 { s0.min(TAKEOFF_RUN * e.dist / maj_f) } else { s0 };
                    if takeoff_catch != 0 || t_carry != 0 || (self.thin_span(x, y + 2, z, 0, 0, e, sx, sz) && self.span_hi >= lim) {
                        cap_t = (y + 2) as f64 - 1.8 - h_0;
                    }
                } else {
                    cap_t = (y + 2) as f64 + (if b != 0 { (b & 15) as f64 / 16.0 } else { 0.0 }) - 1.8 - h_0;
                }
            }
            let mut cap_c = f64::INFINITY;
            for k in 0..e.n_cells {
                let c_ax = self.ext_cells[cbase + k * 2];
                let c_az = self.ext_cells[cbase + k * 2 + 1];
                let cx = x + c_ax * sx;
                let cz = z + c_az * sz;
                let c2 = self.flags_at(cx, y + 2, cz);
                if self.is_safe(c2) || self.thin_clear(cx, y + 2, cz, e, k, sx, sz) {
                    continue;
                }
                let b = self.thin_at(cx, y + 2, cz);
                let lid = (b & 0xF0) == 0xF0;
                let hb = (y + 2) as f64 + (if lid { (b & 15) as f64 / 16.0 } else { 0.0 }) - 1.8 - h_0;
                if lid {
                    // A lid covering only part of the take-off window needs an arc
                    // check because the body may reach it side-on.
                    let mut lo = -1e9;
                    let mut hi = 1e9;
                    for h in 0..e.head_n {
                        let o = (e.head_off + h) * 4;
                        if self.ext_head[o] == c_ax as f64 && self.ext_head[o + 1] == c_az as f64 {
                            lo = self.ext_head[o + 2];
                            hi = self.ext_head[o + 3];
                            break;
                        }
                    }
                    if lo > s0 - 0.14 && n_gr < 16 {
                        self.gr_hb[n_gr] = hb;
                        self.gr_lo[n_gr] = lo;
                        self.gr_hi[n_gr] = hi;
                        n_gr += 1;
                        continue;
                    }
                }
                if hb < cap_c {
                    cap_c = hb;
                }
            }
            let mut cap = if cap_t < cap_c { cap_t } else { cap_c };
            // NaN matches the JS comparison behaviour when no head span is defined.
            let (t_in, t_out) = if e.head_n > 0 {
                (self.ext_head[e.head_off * 4 + 2], self.ext_head[e.head_off * 4 + 3])
            } else {
                (f64::NAN, f64::NAN)
            };
            let mut gr_below = false;
            for j in 0..n_gr {
                if self.gr_hb[j] < cap_c && self.gr_hb[j] < FREE_APEX {
                    gr_below = true;
                }
            }
            if gr_below {
                // A side collision with a graded lid requires the lower,
                // full-corridor cap rather than its local raised cap.
                let mut n = self.seed_lids(cap_c, cap_t, t_in, t_out);
                for j in 0..n_gr {
                    if self.gr_hb[j] < cap_c && self.gr_hb[j] < FREE_APEX {
                        self.lid_hb[n] = self.gr_hb[j];
                        self.lid_lo[n] = self.gr_lo[j];
                        self.lid_hi[n] = self.gr_hi[j];
                        n += 1;
                    }
                }
                let c = self.lid_walk_window(n, row, s0, land_rise, land_in);
                if c.is_nan() {
                    let old = (y + 2) as f64 - 1.8 - h_0;
                    if old < cap {
                        cap = old;
                    }
                } else if !land_lid1 {
                    n_lid = n;
                } else {
                    n_gr_walk = n;
                }
            }
            lid_cap = if cap >= FREE_APEX { f64::INFINITY } else { cap };
            low = lid_cap != f64::INFINITY;
            if land_lid1 {
                // A drop can pass under the landing overhang if the arc clears it.
                n_lid = n_gr_walk;
                if n_lid == 0 {
                    n_lid = self.seed_lids(cap_c, cap_t, t_in, t_out);
                }
                let b1 = self.thin_at(tx, y + 1, tz);
                let o = (e.head_off + e.head_n - 1) * 4;
                let mut lo = if e.head_n > 0 { self.ext_head[o + 2] } else { f64::NAN };
                let mut hi = if e.head_n > 0 { self.ext_head[o + 3] } else { f64::NAN };
                let mut ok = true;
                let lid1 = (b1 & 0xF0) == 0xF0;
                if b1 != 0 && !lid1 {
                    if self.thin_span(tx, y + 1, tz, e.tx, e.tz, e, sx, sz) {
                        lo = self.span_lo;
                        hi = self.span_hi;
                    } else {
                        ok = false;
                    }
                }
                if ok {
                    self.lid_hb[n_lid] = (y + 1) as f64 + (if lid1 { (b1 & 15) as f64 / 16.0 } else { 0.0 }) - 1.8 - h_0;
                    self.lid_lo[n_lid] = lo;
                    self.lid_hi[n_lid] = hi;
                    n_lid += 1;
                } else if n_gr_walk == 0 {
                    n_lid = 0;
                }
            }
        }
        // Keep reach bounded by the corridor cap even if the sampled arc bonks higher.
        let row_cap = lid_cap;
        if n_lid > 0 {
            let mut found = false;
            let mut r = row as i32;
            while r >= 0 {
                let ru = r as usize;
                let cw = self.lid_walk_window(n_lid, ru, s0, land_rise, land_in);
                if cw.is_nan() {
                    r -= 1;
                    continue;
                }
                let c = if cw < row_cap { cw } else { row_cap };
                if ru < row {
                    let rb = lid_rows_base(c) + ru * 10;
                    let mut u = self.ext_reach[rb + bucket];
                    if frac > 0.0 {
                        u = u + (self.ext_reach[rb + bucket - 1] - u) * frac;
                    }
                    if fn_needed > u + self.cfg.tight_credit {
                        r -= 1;
                        continue;
                    }
                }
                row = ru;
                lid_cap = c;
                found = true;
                break;
            }
            if !found {
                if land_catch == 0 && e.aim_index == 0 {
                    self.ext_try_mask = -1;
                }
                return;
            }
            low = lid_cap != f64::INFINITY;
        }
        let rows_base = lid_rows_base(lid_cap);
        let base = rows_base + row * 10;
        let mut usable = self.ext_reach[base + bucket];
        if frac > 0.0 {
            usable = usable + (self.ext_reach[base + bucket - 1] - usable) * frac;
        }
        // META_RUN tells the executor whether standing reach is insufficient.
        let stand_base = rows_base;
        let mut usable_stand = self.ext_reach[stand_base + bucket];
        if frac > 0.0 {
            usable_stand = usable_stand + (self.ext_reach[stand_base + bucket - 1] - usable_stand) * frac;
        }
        // Comfortable pass, then the TIGHT pass that gives the safety margin
        // back at TIGHT_COST (mirror of moveGen.ts).
        let mut mc = self.cfg.margin_credit;
        let mut tight = false;
        let mut feasible;
        let mut needs_running;
        let mut run_needed;
        let mut chained;
        let mut lip_jump;
        loop {
            let usable_m = usable + mc;
            let mut ok = true;
            feasible = fn_needed <= usable_m;
            needs_running = row >= 1;
            run_needed = fn_needed > usable_stand + mc;
            chained = false;
            lip_jump = false;
            if chain_via < 0 {
                if !feasible && self.momentum && !off_panel && !ladder_top && !self.ext_up_catch {
                    // Lip take-off (mirror of moveGen.ts): half + 0.3 past centre,
                    // tried only where the creep credit falls short.
                    let a = e.tx as f64;
                    let b = e.tz as f64;
                    let s_lip = (lip_half + LAND_NARROW_MARGIN + LIP_PHASE) * e.dist / maj_f;
                    let mut usable_lip = usable_m;
                    // (under lids, the lip's own walk: a later, lower rising arc)
                    if n_lid > 0 {
                        let cw = self.lid_walk_window(n_lid, row, s_lip, land_rise, land_in);
                        if cw.is_nan() {
                            usable_lip = f64::NEG_INFINITY;
                        } else {
                            let rb = lid_rows_base(if cw < row_cap { cw } else { row_cap }) + row * 10;
                            usable_lip = self.ext_reach[rb + bucket] + (if frac > 0.0 { (self.ext_reach[rb + bucket - 1] - self.ext_reach[rb + bucket]) * frac } else { 0.0 }) + mc;
                        }
                    }
                    if flight_from2(a, b, e.dist, s_lip, l_cred_x, l_cred_z) <= usable_lip {
                        feasible = true;
                        lip_jump = true;
                    }
                }
                if !feasible {
                    // Incoming momentum permits a re-jump within the turn cone.
                    // Apply turn loss to chain reach and require clear overhead space.
                    if self.mom_in == MOM_NONE || low || bonk || n_lid > 0 || e.aim_index != 0 || off_panel || self.ext_up_catch
                        || !chain_aligned(self.mom_dx, self.mom_dz, self.mom_d2, e.tx * sx, e.tz * sz)
                    {
                        ok = false;
                    } else {
                        let a = e.tx as f64;
                        let b = e.tz as f64;
                        let s_chain = front * CHAIN_TAKEOFF_FRACTION * e.dist / maj_f;
                        let cos_turn = (self.mom_dx * (e.tx * sx) + self.mom_dz * (e.tz * sz)) as f64
                            / ((self.mom_d2 * (e.tx * e.tx + e.tz * e.tz)) as f64).sqrt();
                        if flight_from2(a, b, e.dist, s_chain, l_cred_x, l_cred_z) > self.ext_reach[CHAIN_ROW + bucket] - CHAIN_TURN_LOSS * (1.0 - cos_turn) + mc {
                            ok = false;
                        } else {
                            needs_running = true;
                            chained = true;
                        }
                    }
                }
            } else {
                // Chain variant (mirror of moveGen.ts): only where the stone's
                // own jump falls short, from the landing point, never under a lid.
                if feasible || low || n_lid > 0 {
                    return;
                }
                let a = e.tx as f64;
                let b = e.tz as f64;
                let s_chain = front * CHAIN_TAKEOFF_FRACTION * e.dist / maj_f;
                if flight_from2(a, b, e.dist, s_chain, l_cred_x, l_cred_z) > self.ext_reach[CHAIN_ROW + bucket] + mc {
                    ok = false;
                } else {
                    needs_running = true;
                }
            }
            if ok {
                break;
            }
            if tight || mc >= self.cfg.tight_credit || self.ext_up_catch {
                return;
            }
            tight = true;
            mc = self.cfg.tight_credit;
            if ladder_catch_fix {
                fn_needed -= LADDER_CATCH_OVERCREDIT;
            }
        }
        if tight {
            cost += TIGHT_COST;
        }

        // The minimum feet height over each corridor cell bounds safe floor clearance.
        let mf_base = (if lip_jump {
            if low { 5usize } else { 4 }
        } else {
            (if low { 2usize } else { 0 }) + (if needs_running { 1 } else { 0 })
        }) * self.ext_mf_block;
        for k in 0..e.n_cells {
            let c_ax = self.ext_cells[cbase + k * 2];
            let c_az = self.ext_cells[cbase + k * 2 + 1];
            let cx = x + c_ax * sx;
            let cz = z + c_az * sz;
            let mf = self.ext_mf[mf_base + e.cells_off + k];
            let lim = h_0 + mf + 0.05;
            let lo_ly = (lim.floor() as i32) - 1;
            let mut ly = y - 1;
            while ly >= lo_ly {
                if (ly + 1) as f64 > lim {
                    let fd = self.flags_at(cx, ly, cz);
                    if !self.is_safe(fd) && !self.thin_clear(cx, ly, cz, e, k, sx, sz) {
                        if land_catch == 0 && e.aim_index == 0 {
                            self.ext_try_mask = if self.thin_shape_at(cx, ly, cz) != 0 { -1 } else { self.ext_avoid[e.cells_off + k] };
                        }
                        return; // body cell
                    }
                } else if self.height_at(cx, ly, cz) > lim && !self.thin_clear(cx, ly, cz, e, k, sx, sz) {
                    if land_catch == 0 && e.aim_index == 0 {
                        self.ext_try_mask = if self.thin_shape_at(cx, ly, cz) != 0 { -1 } else { self.ext_avoid[e.cells_off + k] };
                    }
                    return; // pokes up into the flight path
                }
                ly -= 1;
            }
        }

        if !self.vol.is_empty() {
            // Every swept cell at feet and head height, and y + 2 where the rising head can enter it,
            // then the fall into a lower landing. A forbidden swept cell is a wall: aimed lines may pass it.
            if self.headroom_forbidden(x, y + 2, z) {
                return;
            }
            for k in 0..e.n_cells {
                let cx = x + self.ext_cells[cbase + k * 2] * sx;
                let cz = z + self.ext_cells[cbase + k * 2 + 1] * sz;
                if self.vol_forbidden(cx, y, cz) || self.vol_forbidden(cx, y + 1, cz) || self.headroom_forbidden(cx, y + 2, cz) {
                    if land_catch == 0 {
                        self.ext_try_mask = self.ext_avoid[e.cells_off + k];
                    }
                    return;
                }
            }
            if node_y < y && self.fall_forbidden(tx, tz, if land_lid1 { y } else { y + 1 }, node_y + 1) {
                return;
            }
        }
        for k in 0..e.n_line {
            let c_ax = self.ext_cells[cbase + k * 2];
            let c_az = self.ext_cells[cbase + k * 2 + 1];
            cost += self.entities_at(x + c_ax * sx, y, z + c_az * sz) * self.cfg.entity_cost;
        }
        cost += self.entities_at(tx, node_y, tz) * self.cfg.entity_cost;
        if cost > 100.0 {
            return;
        }
        // Airborne landings beside lava are unsafe even when the target cell is clear.
        if self.lava_flanked(tx, node_y, tz) {
            return;
        }
        // Narrow supports retain flight direction for re-jumps; full-block lips
        // already reach farther, and damaging falls cancel momentum.
        if self.momentum && land_catch >= 1 && rise >= -MOMENTUM_MAX_DROP {
            self.pending_mom = momentum_of(e.tx * sx, e.tz * sz);
        }
        let run_bit = if run_needed || lip_jump || tight { META_RUN } else { 0 };
        if chain_via >= 0 {
            self.pending_via = chain_via;
            self.push_out(tx, node_y, tz, chain_base + cost, META_PARKOUR | META_CHAIN | META_RUN);
        } else if chained {
            self.pending_via = self.cell_index(x, y, z);
            self.push_out(tx, node_y, tz, cost, META_PARKOUR | META_CHAIN | META_RUN);
        } else {
            // Pack the aimed variant with its world-space mirror flag in bit 7.
            if e.aim_index != 0 {
                self.pending_aim = e.aim_index | if sx * sz < 0 { 0x80 } else { 0 };
            }
            let shift_bit = if e.aim_index != 0 { META_AIM } else { 0 };
            // (a catch into liquid deeper than max_drop_down: no way back, META_DEEP)
            let deep = if (y - node_y) > self.cfg.max_drop_down { META_DEEP } else { 0 };
            self.push_out(tx, node_y, tz, cost, META_PARKOUR | run_bit | shift_bit | deep);
        }
    }

    fn find_ext_landing(&mut self, tx: i32, y: i32, tz: i32) -> Option<i32> {
        let mut ly = y - 1;
        while ly > self.world_min_y {
            let idx = self.cell_index(tx, ly, tz);
            if idx < 0 {
                return None;
            }
            let f = self.flags[idx as usize];
            if (f & LIQUID) != 0 && self.is_safe(f) {
                if !self.cfg.infinite_liquid_dropdown && y - ly > self.cfg.max_drop_down {
                    return None;
                }
                return Some(ly);
            }
            if !self.special.is_empty() && (self.special[idx as usize] & BUBBLE_MASK) != 0 {
                return Some(ly);
            }
            if (f & CLIMBABLE) != 0 && self.climb_usable(tx, ly, tz) {
                if y - ly > self.cfg.max_drop_down {
                    return None;
                }
                return Some(ly);
            }
            // Thin floor (carpet class): feet land IN the cell, not on top.
            if self.is_thin_floor(f) {
                if y - ly > self.cfg.max_drop_down {
                    return None;
                }
                return Some(ly);
            }
            if (f & PHYSICAL) != 0 {
                if y - (ly + 1) > self.cfg.max_drop_down {
                    return None;
                }
                return Some(ly + 1);
            }
            // Fence/wall top: a stand with the feet 0.5 into the cell above it.
            if self.is_tall_stand(f, self.heights[idx as usize]) {
                let f3 = self.flags_at(tx, ly + 3, tz);
                if y - (ly + 1) > self.cfg.max_drop_down || !self.is_safe(f3) {
                    return None;
                }
                return Some(ly + 1);
            }
            if !self.is_safe(f) {
                return None;
            }
            ly -= 1;
        }
        None
    }

    /// Mirror of moveGen.ts climbTransfers: step between adjacent climbable
    /// cells (round a pillar corner, along a wall), one up / level / one down.
    fn climb_transfers(&mut self, x: i32, y: i32, z: i32) {
        let f0 = self.flags_at(x, y, z);
        if (f0 & CLIMBABLE) == 0 || !self.is_safe(f0) || !self.climb_usable(x, y, z) {
            return;
        }
        for i in 0..8 {
            let (dx, dz) = TRANSFER[i];
            let tx = x + dx;
            let tz = z + dz;
            let mut dy = 1;
            while dy >= -1 {
                self.begin_move();
                let ty = y + dy;
                let f_t = self.flags_at(tx, ty, tz);
                if (f_t & CLIMBABLE) == 0 || !self.is_safe(f_t) || !self.climb_usable(tx, ty, tz) {
                    dy -= 1;
                    continue;
                }
                let head = self.flags_at(tx, ty + 1, tz);
                if !self.is_safe(head) {
                    dy -= 1;
                    continue;
                }
                if dy == 1 {
                    let above = self.flags_at(x, y + 2, z);
                    if !self.is_safe(above) || (!self.vol.is_empty() && self.vol_forbidden(x, y + 2, z)) {
                        dy -= 1;
                        continue;
                    }
                }
                if dx != 0 && dz != 0 && !self.corner_open(tx, z, y, dy) && !self.corner_open(x, tz, y, dy) {
                    dy -= 1;
                    continue;
                }
                let mut cost = TRANSFER_COST[i] + (if dy < 0 { -dy } else { dy }) as f64;
                cost += self.entities_at(tx, ty, tz) * self.cfg.entity_cost;
                if cost > 100.0 {
                    dy -= 1;
                    continue;
                }
                self.push_out(tx, ty, tz, cost, 0);
                dy -= 1;
            }
        }
    }

    fn corner_open(&mut self, cx: i32, cz: i32, y: i32, dy: i32) -> bool {
        // The body sweeps the corner column: a forbidden cell there closes it (moveGen.ts cornerOpen).
        if !self.vol.is_empty()
            && self.fall_forbidden(cx, cz, (if dy > 0 { y + dy } else { y }) + 1, if dy < 0 { y + dy } else { y })
        {
            return false;
        }
        let a = self.flags_at(cx, y, cz);
        let b = self.flags_at(cx, y + 1, cz);
        if !self.is_safe(a) || !self.is_safe(b) {
            return false;
        }
        if dy == 0 {
            return true;
        }
        let c = self.flags_at(cx, y + dy, cz);
        let d = self.flags_at(cx, y + dy + 1, cz);
        self.is_safe(c) && self.is_safe(d)
    }

    /// Mirror of moveGen.ts slimeBounce: a drop onto the slime stand cell
    /// (sx, sy, sz) is also an edge to every landing its rebound reaches.
    fn slime_bounce(&mut self, x: i32, y: i32, z: i32, sx: i32, sy: i32, sz: i32) {
        let sup_idx = self.cell_index(sx, sy - 1, sz);
        if sup_idx < 0 || self.special[sup_idx as usize] != SPECIAL_SLIME {
            return;
        }
        if (self.flags_at(sx, sy, sz) & LIQUID) != 0 {
            return;
        }
        let d = y - sy;
        if d < 2 {
            return;
        }
        let apex = BOUNCE_APEX[(if d > BOUNCE_MAX_DROP { BOUNCE_MAX_DROP } else { d }) as usize];
        let via_idx = self.cell_index(sx, sy, sz);
        for i in 0..BOUNCE_OFF.len() {
            let (ox, oz) = BOUNCE_OFF[i];
            let cx = sx + ox;
            let cz = sz + oz;
            let max_top = sy as f64 + apex - (if i < BOUNCE_RING1 { BOUNCE_MARGIN } else { BOUNCE_MARGIN_FAR });
            let lid = max_top.floor() as i32;
            if lid < sy {
                continue;
            }
            if i >= BOUNCE_RING1 {
                let mx = sx + (ox >> 1);
                let mz = sz + (oz >> 1);
                let mut open = true;
                let mut ly = sy + 1;
                while ly <= lid + 1 {
                    let f = self.flags_at(mx, ly, mz);
                    if !self.is_safe(f) {
                        open = false;
                        break;
                    }
                    ly += 1;
                }
                if !open {
                    continue;
                }
            }
            let mut ly = lid;
            let mut node_y = i32::MIN;
            while ly >= sy {
                let idx = self.cell_index(cx, ly, cz);
                if idx < 0 {
                    break;
                }
                let f = self.flags[idx as usize];
                if self.is_safe(f) {
                    ly -= 1;
                    continue;
                }
                let h = self.heights[idx as usize];
                if (f & PHYSICAL) != 0 && !self.is_thin_floor(f) {
                    if ly as f64 + (h & 63) as f64 / 32.0 <= max_top {
                        node_y = ly + 1;
                    }
                } else if self.is_tall_stand(f, h) {
                    let f3 = self.flags_at(cx, ly + 3, cz);
                    if ly as f64 + (h & 63) as f64 / 32.0 <= max_top && self.is_safe(f3) {
                        node_y = ly + 1;
                    }
                }
                break;
            }
            if node_y == i32::MIN || node_y <= sy {
                continue;
            }
            let n0 = self.flags_at(cx, node_y, cz);
            let n1 = self.flags_at(cx, node_y + 1, cz);
            if !self.is_safe(n0) || !self.is_safe(n1) {
                continue;
            }
            // The rebound rises through the slime column, the ring-2 middle and the target column;
            // feet up to lid put the head into lid + 2.
            if !self.vol.is_empty()
                && (self.fall_forbidden(sx, sz, lid + 2, sy)
                    || (i >= BOUNCE_RING1 && self.fall_forbidden(sx + (ox >> 1), sz + (oz >> 1), lid + 2, sy + 1))
                    || self.fall_forbidden(cx, cz, lid + 2, node_y))
            {
                continue;
            }
            self.begin_move();
            let adx = cx - x;
            let adz = cz - z;
            let ax = if adx < 0 { -adx } else { adx };
            let az = if adz < 0 { -adz } else { adz };
            let mut cost = (if ax > az { ax - az } else { az - ax }) as f64
                + SQRT_2 * (if ax < az { ax } else { az }) as f64
                + (y - node_y) as f64
                + 1.0;
            cost += self.entities_at(cx, node_y, cz) * self.cfg.entity_cost;
            if cost > 100.0 {
                continue;
            }
            self.pending_via = via_idx;
            self.push_out(cx, node_y, cz, cost, META_PARKOUR | META_BOUNCE);
        }
    }

    /// Vines need an adjacent solid block to press against while climbing.
    fn climb_usable(&mut self, x: i32, y: i32, z: i32) -> bool {
        if self.special_at(x, y, z) != SPECIAL_VINE {
            return true;
        }
        (self.flags_at(x + 1, y, z) & PHYSICAL) != 0
            || (self.flags_at(x - 1, y, z) & PHYSICAL) != 0
            || (self.flags_at(x, y, z + 1) & PHYSICAL) != 0
            || (self.flags_at(x, y, z - 1) & PHYSICAL) != 0
    }

    /// The target feet cell is the current head cell and is already passable.
    /// Charge only for the new head cell at y+2.
    fn move_bubble_up(&mut self, x: i32, y: i32, z: i32) {
        self.begin_move();
        if self.special_at(x, y, z) != BUBBLE_UP {
            return;
        }
        let mut cost = self.cfg.bubble_cost;
        cost += self.safe_or_break(x, y + 2, z);
        if cost > 100.0 {
            return;
        }
        self.push_out(x, y + 1, z, cost, 0);
    }

    fn move_bubble_down(&mut self, x: i32, y: i32, z: i32) {
        self.begin_move();
        if self.special_at(x, y, z) != BUBBLE_DOWN {
            return;
        }
        let mut cost = self.cfg.bubble_cost;
        cost += self.safe_or_break(x, y - 1, z);
        if cost > 100.0 {
            return;
        }
        self.push_out(x, y - 1, z, cost, 0);
    }

    fn edge_banned(&self, to: i32) -> bool {
        let e = &self.banned_edges;
        let mut k = 0;
        while k + 1 < e.len() {
            if e[k] == self.banned_from && e[k + 1] == to {
                return true;
            }
            k += 2;
        }
        false
    }

    fn generate(&mut self, x: i32, y: i32, z: i32, mom: u8) {
        self.out.count = 0;
        self.banned_from = -1;
        if !self.banned_edges.is_empty() {
            // (the node's own cell, read without cell_index's boundary flag)
            let lx = x - self.x0;
            let ly = y - self.y0;
            let lz = z - self.z0;
            if lx >= 0 && lx < self.w && ly >= 0 && ly < self.h && lz >= 0 && lz < self.l {
                let from = (ly * self.l + lz) * self.w + lx;
                let mut k = 0;
                while k + 1 < self.banned_edges.len() {
                    if self.banned_edges[k] == from {
                        self.banned_from = from;
                        break;
                    }
                    k += 2;
                }
            }
        }
        self.mom_in = if self.momentum { mom } else { MOM_NONE };
        if self.mom_in != MOM_NONE {
            self.mom_dx = momentum_dx(self.mom_in);
            self.mom_dz = momentum_dz(self.mom_in);
            self.mom_d2 = self.mom_dx * self.mom_dx + self.mom_dz * self.mom_dz;
        }
        // Take-off eligibility is shared by all candidate directions.
        let mut ext = false;
        let mut jumps = false;
        let mut h_0 = 0.0;
        let mut low_takeoff = false;
        self.lid_here = false;
        let tab = Rc::clone(&self.ext_entries);
        if self.ext_on() {
            // A blocked head+1 selects a lower arc instead of forbidding take-off.
            // Climbable cells cannot launch jumps from the extended table.
            let f0 = self.flags_at(x, y, z);
            ext = (f0 & LIQUID) == 0 && (self.special_at(x, y, z) & BUBBLE_MASK) == 0;
            jumps = ext && (f0 & CLIMBABLE) == 0;
            if jumps {
                h_0 = self.height_at(x, y - 1, z);
                let head = self.flags_at(x, y + 2, z);
                low_takeoff = !self.is_safe(head);
                self.lid_here = low_takeoff && self.lid_in_strip(x, y, z);
            }
        }
        for i in 0..4 {
            let (dx, dz) = CARDINAL[i];
            self.move_forward(x, y, z, dx, dz);
            self.move_jump_up(x, y, z, dx, dz);
            self.move_drop_down(x, y, z, dx, dz);
            // Disable legacy parkour because it bypasses the extended reach and corridor checks.
            if self.cfg.allow_parkour && !ext {
                self.move_parkour_forward(x, y, z, dx, dz);
            }
            if jumps {
                if dx != 0 {
                    for k in 0..self.ext_card_x_n {
                        self.ext_target(x, y, z, dx, 1, h_0, low_takeoff, &tab, self.ext_diag_n + k);
                    }
                } else {
                    for k in 0..self.ext_card_z_n {
                        self.ext_target(x, y, z, 1, dz, h_0, low_takeoff, &tab, self.ext_diag_n + self.ext_card_x_n + k);
                    }
                }
            }
        }
        for i in 0..4 {
            let (dx, dz) = DIAGONAL[i];
            self.move_diagonal(x, y, z, dx, dz);
            if jumps {
                for k in 0..self.ext_diag_n {
                    self.ext_target(x, y, z, dx, dz, h_0, low_takeoff, &tab, k);
                }
            }
        }
        if jumps && !self.momentum {
            self.momentum_chains(x, y, z);
        }
        self.move_down(x, y, z);
        self.move_up(x, y, z);
        if !self.special.is_empty() {
            self.move_bubble_up(x, y, z);
            self.move_bubble_down(x, y, z);
        }
        if self.ext_on() {
            self.climb_transfers(x, y, z);
        }
    }

    #[inline]
    fn decode_x(&self, idx: i32) -> i32 {
        idx % self.w + self.x0
    }

    #[inline]
    fn decode_z(&self, idx: i32) -> i32 {
        (idx / self.w) % self.l + self.z0
    }

    #[inline]
    fn decode_y(&self, idx: i32) -> i32 {
        idx / (self.w * self.l) + self.y0
    }

    fn touch_chunk(&mut self, x: i32, z: i32) {
        let cx = x >> 4;
        let cz = z >> 4;
        // Keep zero reserved for empty slots, including chunk (-1,-1).
        let key = ((((cx as u32) as u64) << 32 | ((cz as u32) as u64)) ^ (1u64 << 63)) + 1;
        // Load factor < 1/2 keeps linear probing terminating and fast.
        if self.chunk_list.len() * 2 >= self.chunk_set.len() {
            let cap = self.chunk_set.len() * 2;
            let mask = cap - 1;
            let mut fresh = vec![0u64; cap];
            for &(ocx, ocz) in &self.chunk_list {
                let okey = ((((ocx as u32) as u64) << 32 | ((ocz as u32) as u64)) ^ (1u64 << 63)) + 1;
                let mut slot = ((okey.wrapping_mul(0x9E3779B97F4A7C15)) >> 48) as usize & mask;
                while fresh[slot] != 0 {
                    slot = (slot + 1) & mask;
                }
                fresh[slot] = okey;
            }
            self.chunk_set = fresh;
        }
        let mask = self.chunk_set.len() - 1;
        let mut slot = ((key.wrapping_mul(0x9E3779B97F4A7C15)) >> 48) as usize & mask;
        loop {
            let cur = self.chunk_set[slot];
            if cur == key {
                return;
            }
            if cur == 0 {
                self.chunk_set[slot] = key;
                self.chunk_list.push((cx, cz));
                return;
            }
            slot = (slot + 1) & mask;
        }
    }

    /// Runs up to max_expansions node expansions.
    /// Returns 0 = budget exhausted, 1 = success (goal node in best_idx), 2 = noPath.
    fn run(&mut self, max_expansions: u32) -> i32 {
        let mut remaining = max_expansions;
        let epoch = self.epoch;
        while !self.heap.is_empty() {
            if remaining == 0 {
                return 0;
            }
            remaining -= 1;

            let idx = self.heap.pop();
            let ui = idx as usize;
            if self.stamp[ui] != epoch || self.closed[ui] != 0 {
                continue; // stale duplicate (untouched or closed)
            }

            let cell = self.cell_of(idx);
            let x = self.decode_x(cell);
            let y = self.decode_y(cell);
            let z = self.decode_z(cell);

            if self.goal.is_end(x, y, z) {
                self.best_idx = idx;
                self.done = true;
                self.done_status = 1;
                return 1;
            }

            self.closed[ui] = 1;
            self.visited += 1;
            self.open_count -= 1;
            self.touch_chunk(x, z);

            let mom = self.mom_of(idx);
            self.generate(x, y, z, mom);
            let g = self.g[ui];

            for i in 0..self.out.count {
                let n_idx = self.slot_for(self.out.idx[i], self.out.mom[i]);
                let ni = n_idx as usize;
                let touched = self.stamp[ni] == epoch;

                let g2 = g + self.out.cost[i];
                let h = self.goal.heuristic(self.out.x[i], self.out.y[i], self.out.z[i]);
                if self.max_cost > 0.0 && g2 + h > self.max_cost {
                    self.radius_pruned = true;
                    continue;
                }

                if touched {
                    if self.closed[ni] != 0 {
                        if self.g[ni] <= g2 {
                            continue;
                        }
                        self.closed[ni] = 0; 
                        self.visited -= 1;
                        self.open_count += 1;
                    } else if self.g[ni] < g2 {
                        continue;
                    }
                } else {
                    self.stamp[ni] = epoch;
                    self.closed[ni] = 0;
                }

                self.g[ni] = g2;
                self.parent[ni] = idx;
                self.meta[ni] = self.out.meta[i] | (self.meta[ui] & META_DEEP);
                self.vias[ni] = self.out.via[i];
                self.aims[ni] = self.out.aim[i];
                match self.out.breaks[i].take() {
                    Some(b) => {
                        self.breaks.insert(n_idx, b);
                    }
                    None => {
                        if !self.breaks.is_empty() {
                            self.breaks.remove(&n_idx);
                        }
                    }
                }
                if h < self.best_h && (self.meta[ni] & META_DEEP) == 0 {
                    self.best_h = h;
                    self.best_idx = n_idx;
                }
                if !touched {
                    self.open_count += 1;
                }
                self.heap.push(n_idx, g2 + h);
            }
        }
        self.done = true;
        self.done_status = 2;
        2
    }

    fn serialize_result(&mut self, status: u8) {
        let mut out = Vec::with_capacity(4096);
        out.push(status);
        // Limit bits (wasmSolver.ts readResult): 1 boundary touched, 2 radius pruned.
        out.push(self.boundary_touched as u8 | (self.radius_pruned as u8) << 1);

        let mut nodes: Vec<i32> = Vec::new();
        if self.best_idx >= 0 {
            let mut cur = self.best_idx;
            while cur >= 0 && self.stamp[cur as usize] == self.epoch && self.parent[cur as usize] >= 0 {
                nodes.push(cur);
                cur = self.parent[cur as usize];
            }
            nodes.reverse();
        }
        // Only a whole path may spend a bucket on a one-way drop: a partial stops before it
        // (solver.ts makeResult). Status 0 is success.
        let mut end = self.best_idx;
        if status != 0 {
            if let Some(cut) = nodes.iter().position(|&n| (self.meta[n as usize] & META_CLUTCH) != 0) {
                nodes.truncate(cut);
                end = if cut > 0 { nodes[cut - 1] } else { -1 };
            }
        }
        let cost = if end >= 0 && self.stamp[end as usize] == self.epoch {
            self.g[end as usize]
        } else {
            0.0
        };
        out.extend_from_slice(&cost.to_le_bytes());
        out.extend_from_slice(&self.visited.to_le_bytes());
        out.extend_from_slice(&(self.visited + self.open_count).to_le_bytes());

        out.extend_from_slice(&(self.chunk_list.len() as u32).to_le_bytes());
        for (cx, cz) in &self.chunk_list {
            out.extend_from_slice(&cx.to_le_bytes());
            out.extend_from_slice(&cz.to_le_bytes());
        }

        out.extend_from_slice(&(nodes.len() as u32).to_le_bytes());
        for &n in &nodes {
            let ni = n as usize;
            let cell = self.cell_of(n);
            out.extend_from_slice(&self.decode_x(cell).to_le_bytes());
            out.extend_from_slice(&self.decode_y(cell).to_le_bytes());
            out.extend_from_slice(&self.decode_z(cell).to_le_bytes());
            let parent = self.parent[ni];
            let edge = self.g[ni] - if parent >= 0 { self.g[parent as usize] } else { 0.0 };
            out.extend_from_slice(&edge.to_le_bytes());
            out.push(self.meta[ni]);
            if (self.meta[ni] & META_AIM) != 0 {
                out.push(self.aims[ni]); // wasmSolver.ts readResult
            }
            if (self.meta[ni] & (META_BOUNCE | META_CHAIN)) != 0 {
                // The via cell follows the meta and optional AIM bytes (wasmSolver.ts readResult).
                let via = self.vias[ni];
                out.extend_from_slice(&self.decode_x(via).to_le_bytes());
                out.extend_from_slice(&self.decode_y(via).to_le_bytes());
                out.extend_from_slice(&self.decode_z(via).to_le_bytes());
            }
            match self.breaks.get(&n) {
                Some(b) => {
                    out.extend_from_slice(&(b.len() as u16).to_le_bytes());
                    for &cell in b {
                        out.extend_from_slice(&self.decode_x(cell).to_le_bytes());
                        out.extend_from_slice(&self.decode_y(cell).to_le_bytes());
                        out.extend_from_slice(&self.decode_z(cell).to_le_bytes());
                    }
                }
                None => out.extend_from_slice(&0u16.to_le_bytes()),
            }
        }
        self.result = out;
    }
}

// ── param parsing ─────────────────────────────────────────────────────────
unsafe fn read_i32(ptr: *const u8, off: &mut usize) -> i32 {
    let v = i32::from_le_bytes(core::slice::from_raw_parts(ptr.add(*off), 4).try_into().unwrap());
    *off += 4;
    v
}

unsafe fn read_u32(ptr: *const u8, off: &mut usize) -> u32 {
    let v = u32::from_le_bytes(core::slice::from_raw_parts(ptr.add(*off), 4).try_into().unwrap());
    *off += 4;
    v
}

unsafe fn read_f64(ptr: *const u8, off: &mut usize) -> f64 {
    let v = f64::from_le_bytes(core::slice::from_raw_parts(ptr.add(*off), 8).try_into().unwrap());
    *off += 8;
    v
}

/// Params blob layout — see wasmSolver.ts (packParams). Snapshot + dig
/// tables come from residency (snap_*/dig_* uploads). Returns 0 ok.
#[no_mangle]
pub unsafe extern "C" fn solve_init(params: *const u8) -> i32 {
    let st = state();

    let mut off = 0usize;
    let sx = read_i32(params, &mut off);
    let sy = read_i32(params, &mut off);
    let sz = read_i32(params, &mut off);

    let goal_count = read_i32(params, &mut off) as usize;
    if goal_count == 0 || goal_count > 4096 {
        return 1;
    }
    let mut specs = Vec::with_capacity(goal_count);
    for _ in 0..goal_count {
        let kind = read_i32(params, &mut off) as u8;
        let gx = read_f64(params, &mut off);
        let gy = read_f64(params, &mut off);
        let gz = read_f64(params, &mut off);
        let range_sq = read_f64(params, &mut off);
        specs.push(GoalSpec { kind, gx, gy, gz, range_sq });
    }

    let cfg_bits = read_i32(params, &mut off) as u32;
    let max_drop_down = read_i32(params, &mut off);
    let liquid_cost = read_f64(params, &mut off);
    let entity_cost = read_f64(params, &mut off);
    let dig_cost = read_f64(params, &mut off);
    let bubble_cost = read_f64(params, &mut off);
    let margin_credit = read_f64(params, &mut off);
    let tight_credit = read_f64(params, &mut off);
    let search_radius = read_f64(params, &mut off);

    let entity_ptr = read_u32(params, &mut off) as *const u8;
    let entity_count = read_u32(params, &mut off) as usize;
    let ext_ptr = read_u32(params, &mut off) as *const u8;
    let ext_len = read_u32(params, &mut off) as usize;
    let banned_ptr = read_u32(params, &mut off) as *const u8;
    let banned_count = read_u32(params, &mut off) as usize;
    // Appended after the banned edges (wasmSolver.ts packParams).
    let clutch_drop_down = read_i32(params, &mut off);
    let clutch_cost = read_f64(params, &mut off);

    st.cfg = Config {
        allow_sprinting: cfg_bits & 1 != 0,
        allow_parkour: cfg_bits & 2 != 0,
        can_open_doors: cfg_bits & 4 != 0,
        door_mode: cfg_bits & 8 != 0,
        infinite_liquid_dropdown: cfg_bits & 16 != 0,
        can_dig: cfg_bits & 32 != 0,
        dont_create_flow: cfg_bits & 64 != 0,
        dont_mine_under_falling: cfg_bits & 128 != 0,
        use_bubble: cfg_bits & 256 != 0,
        allow_parkour_extended: cfg_bits & 512 != 0,
        allow_parkour_momentum: cfg_bits & 1024 != 0,
        max_drop_down,
        clutch_drop_down,
        clutch_min: if max_drop_down > CLUTCH_MIN_DROP { max_drop_down } else { CLUTCH_MIN_DROP },
        clutch_cost,
        liquid_cost,
        entity_cost,
        dig_cost,
        bubble_cost,
        margin_credit,
        tight_credit,
    };

    let n = (st.w * st.h * st.l) as usize;
    if n == 0 || st.flags.len() != n {
        return 2; // snapshot not uploaded / meta mismatch
    }
    if st.cfg.can_dig && (st.states.len() != n || st.dig_labor.is_empty()) {
        return 3;
    }
    if st.cfg.use_bubble && st.special.len() != n {
        return 4; // special grid not uploaded with the snapshot
    }
    if !st.special.is_empty() && st.special.len() != n {
        return 4; // stale special grid from a different snapshot
    }

    st.near_hazard.clear();
    st.near_hazard.resize(n, 0);
    st.banned_edges.clear();
    if banned_count > 0 {
        let pairs = core::slice::from_raw_parts(banned_ptr as *const i32, banned_count * 2);
        st.banned_edges.extend_from_slice(pairs);
    }

    if entity_count > 0 {
        let ents = core::slice::from_raw_parts(entity_ptr as *const i32, entity_count * 2);
        let n_cells = (st.w * st.h * st.l) as usize;
        st.ent_build(ents, n_cells);
    } else {
        st.ent_count = 0;
    }

    // Reuse the resident table unless the host supplies one in the solve parameters
    // (parkourTable.ts serializeParkourTable).
    let ext_on = st.cfg.allow_parkour && st.cfg.allow_sprinting && st.cfg.allow_parkour_extended;
    if ext_on {
        if ext_len > 0 {
            let rc = parse_ext(st, ext_ptr, ext_len);
            if rc != 0 {
                return rc;
            }
        } else if st.ext_main_n == 0 {
            return 5; // flag set but no table — would silently diverge from JS
        }
    }

    st.goal = MultiGoal { specs };
    let momentum = ext_on && st.cfg.allow_parkour_momentum;
    st.arena_prepare(n, momentum);
    st.heap.clear();
    st.breaks.clear();
    st.chunk_set.fill(0);
    st.chunk_list.clear();
    st.visited = 0;
    st.open_count = 0;
    st.boundary_touched = false;
    st.radius_pruned = false;
    st.done = false;
    st.done_status = 2;
    st.result.clear();

    let s_idx = st.cell_index(sx, sy, sz);
    let h0 = st.goal.heuristic(sx, sy, sz);
    st.max_cost = if search_radius < 0.0 { -1.0 } else { h0 + search_radius };
    st.best_h = h0;
    st.best_idx = s_idx;
    if s_idx >= 0 {
        let ui = s_idx as usize;
        let epoch = st.epoch;
        st.stamp[ui] = epoch;
        st.closed[ui] = 0;
        st.g[ui] = 0.0;
        st.parent[ui] = -1;
        st.meta[ui] = 0;
        st.vias[ui] = -1;
        st.aims[ui] = 0;
        st.heap.push(s_idx, h0);
        st.open_count = 1;
    } else {
        st.done = true;
    }

    0
}

/// 0 = budget exhausted (call again), 1 = success, 2 = noPath.
#[no_mangle]
pub unsafe extern "C" fn solve_run(max_expansions: u32) -> i32 {
    let st = state();
    if st.done {
        return st.done_status;
    }
    st.run(max_expansions)
}

/// Serialize the result with the given status code
/// (0 success, 1 partial, 2 timeout, 3 noPath). Returns result length.
#[no_mangle]
pub unsafe extern "C" fn finalize(status: u8) -> u32 {
    let st = state();
    st.serialize_result(status);
    st.result.len() as u32
}

#[no_mangle]
pub unsafe extern "C" fn result_ptr() -> *const u8 {
    state().result.as_ptr()
}

/// Returns 1 if the last solve opened this cell at any momentum, else 0.
/// The physics-hop pipeline uses failed-search reach to find possible exits.
#[no_mangle]
pub unsafe extern "C" fn node_reached(x: i32, y: i32, z: i32) -> i32 {
    let st = state();
    let (lx, ly, lz) = (x - st.x0, y - st.y0, z - st.z0);
    if lx < 0 || lx >= st.w || ly < 0 || ly >= st.h || lz < 0 || lz >= st.l {
        return 0;
    }
    let cell = ((ly * st.l + lz) * st.w + lx) as usize;
    if cell < st.stamp.len() && st.stamp[cell] == st.epoch {
        return 1;
    }
    if !st.momentum || cell >= st.mom_head.len() {
        return 0;
    }
    let mut k = st.mom_head[cell];
    if k < 0 || (k as usize) >= st.sec_count || st.sec_cell[k as usize] != cell as i32 {
        return 0;
    }
    loop {
        let slot = st.n_cells + k as usize;
        if slot < st.stamp.len() && st.stamp[slot] == st.epoch {
            return 1;
        }
        let nx = st.sec_next[k as usize];
        if nx < 0 {
            return 0;
        }
        k = nx;
    }
}
