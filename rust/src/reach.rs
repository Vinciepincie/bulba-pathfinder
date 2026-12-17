//! Many targets in one search (pf.reachable); mirror of src/reachEval.ts and Solver.computeReach.
//!
//! The host runs solve_init with every target's leaf specs as the goal list (snapshot, config, entities
//! and arena set up exactly as for a solve), then reach_init with the spec-to-target map. reach_run
//! resolves targets at pop and keeps expanding; reach_finalize writes the result. `run`, `compute`
//! state and solve_init are not changed by this module.

use super::{read_f64, read_i32, state, GoalSpec, MOM_NONE};

struct ReachState {
    exact: bool,
    /// Moves whose path cost exceeds this are not searched; negative = no limit.
    max_cost: f64,
    cost_pruned: bool,
    /// Leaf specs of unresolved targets, in list order, with their target index.
    active: Vec<GoalSpec>,
    active_target: Vec<u32>,
    reached: Vec<u8>,
    cost: Vec<f64>,
    end: Vec<i32>,
    remaining: usize,
    /// Bumped whenever a target resolves (reachEval.ts version).
    version: u32,
    done: bool,
}

static mut REACH: ReachState = ReachState {
    exact: false,
    max_cost: -1.0,
    cost_pruned: false,
    active: Vec::new(),
    active_target: Vec::new(),
    reached: Vec::new(),
    cost: Vec::new(),
    end: Vec::new(),
    remaining: 0,
    version: 0,
    done: true,
};

impl ReachState {
    #[inline]
    fn heuristic(&self, x: i32, y: i32, z: i32) -> f64 {
        if self.exact {
            return 0.0;
        }
        if self.active.len() == 1 {
            return self.active[0].heuristic(x, y, z);
        }
        let mut min = f64::MAX;
        for s in &self.active {
            let h = s.heuristic(x, y, z);
            if h < min {
                min = h;
            }
        }
        min
    }

    /// Resolve every unresolved target this settled node meets; true when any did.
    fn resolve(&mut self, x: i32, y: i32, z: i32, g: f64) -> bool {
        let mut hit = false;
        for i in 0..self.active.len() {
            let t = self.active_target[i] as usize;
            if self.reached[t] != 0 || !self.active[i].is_end(x, y, z) {
                continue;
            }
            self.reached[t] = 1;
            self.cost[t] = g;
            self.end[t * 3] = x;
            self.end[t * 3 + 1] = y;
            self.end[t * 3 + 2] = z;
            self.remaining -= 1;
            hit = true;
        }
        if hit {
            let mut k = 0;
            for i in 0..self.active.len() {
                if self.reached[self.active_target[i] as usize] != 0 {
                    continue;
                }
                self.active[k] = self.active[i];
                self.active_target[k] = self.active_target[i];
                k += 1;
            }
            self.active.truncate(k);
            self.active_target.truncate(k);
            self.version = self.version.wrapping_add(1);
        }
        hit
    }
}

/// After a successful solve_init. Params: exact i32, max_cost f64, target count i32, spec count i32,
/// then one target index (i32) per goal spec. Returns 0 ok.
#[no_mangle]
pub unsafe extern "C" fn reach_init(params: *const u8) -> i32 {
    let st = state();
    let r = &mut REACH;
    let mut off = 0usize;
    let exact = read_i32(params, &mut off) != 0;
    let max_cost = read_f64(params, &mut off);
    let n_targets = read_i32(params, &mut off);
    let n_specs = read_i32(params, &mut off);
    if n_targets <= 0 || n_specs < 0 || n_specs as usize != st.goal.specs.len() {
        return 1;
    }
    let n_targets = n_targets as usize;
    r.active.clear();
    r.active_target.clear();
    for i in 0..n_specs as usize {
        let t = read_i32(params, &mut off);
        if t < 0 || t as usize >= n_targets {
            return 2;
        }
        r.active.push(st.goal.specs[i]);
        r.active_target.push(t as u32);
    }
    r.exact = exact;
    r.max_cost = if max_cost >= 0.0 { max_cost } else { -1.0 };
    r.cost_pruned = false;
    r.reached.clear();
    r.reached.resize(n_targets, 0);
    r.cost.clear();
    r.cost.resize(n_targets, 0.0);
    r.end.clear();
    r.end.resize(n_targets * 3, 0);
    r.remaining = n_targets;
    r.version = 0;
    r.done = false;
    // solve_init pushed the start at the specs' heuristic; the exact search starts at 0.
    st.heap.clear();
    if st.done || st.best_idx < 0 {
        r.done = true;
        return 0;
    }
    let s_idx = st.best_idx;
    let cell = st.cell_of(s_idx);
    let h0 = r.heuristic(st.decode_x(cell), st.decode_y(cell), st.decode_z(cell));
    st.heap.push(s_idx, h0);
    0
}

/// 0 = budget exhausted (call again), 1 = complete.
#[no_mangle]
pub unsafe extern "C" fn reach_run(max_expansions: u32) -> i32 {
    let st = state();
    let r = &mut REACH;
    if r.done {
        return 1;
    }
    let mut remaining = max_expansions;
    let epoch = st.epoch;
    while !st.heap.is_empty() {
        if remaining == 0 {
            return 0;
        }
        remaining -= 1;
        let popped_f = st.heap.fs[0];
        let idx = st.heap.pop();
        let ui = idx as usize;
        if st.stamp[ui] != epoch || st.closed[ui] != 0 {
            continue;
        }
        let cell = st.cell_of(idx);
        let x = st.decode_x(cell);
        let y = st.decode_y(cell);
        let z = st.decode_z(cell);
        let g = st.g[ui];
        // A resolved target can raise the heuristic: requeue an entry whose priority went stale.
        if !r.exact && r.version != 0 {
            let f = g + r.heuristic(x, y, z);
            if f > popped_f {
                st.heap.push(idx, f);
                continue;
            }
        }
        if r.resolve(x, y, z, g) && r.remaining == 0 {
            r.done = true;
            return 1;
        }

        st.closed[ui] = 1;
        st.visited += 1;
        st.open_count -= 1;
        st.touch_chunk(x, z);

        let mom = if st.momentum { st.mom_of(idx) } else { MOM_NONE };
        st.generate(x, y, z, mom);
        for i in 0..st.out.count {
            let n_idx = st.slot_for(st.out.idx[i], st.out.mom[i]);
            let ni = n_idx as usize;
            let touched = st.stamp[ni] == epoch;
            let g2 = g + st.out.cost[i];
            if r.max_cost >= 0.0 && g2 > r.max_cost {
                r.cost_pruned = true;
                continue;
            }
            if touched {
                if st.closed[ni] != 0 {
                    if st.g[ni] <= g2 {
                        continue;
                    }
                    st.closed[ni] = 0;
                    st.visited -= 1;
                    st.open_count += 1;
                } else if st.g[ni] < g2 {
                    continue;
                }
            } else {
                st.stamp[ni] = epoch;
                st.closed[ni] = 0;
                st.open_count += 1;
            }
            st.g[ni] = g2;
            let f = if r.exact { g2 } else { g2 + r.heuristic(st.out.x[i], st.out.y[i], st.out.z[i]) };
            st.heap.push(n_idx, f);
        }
    }
    r.done = true;
    1
}

/// Serialize (status 0 complete, 1 partial, 2 timeout) into the result buffer; returns its length.
/// Layout: status u8, limits u8 (1 boundary, 2 cost), visited u32, generated u32, chunk count u32 and
/// (cx, cz) i32 pairs, target count u32, then per target reached u8, cost f64, x y z i32.
#[no_mangle]
pub unsafe extern "C" fn reach_finalize(status: u8) -> u32 {
    let st = state();
    let r = &REACH;
    let mut out = Vec::with_capacity(64 + st.chunk_list.len() * 8 + r.reached.len() * 21);
    out.push(status);
    out.push(st.boundary_touched as u8 | (r.cost_pruned as u8) << 1);
    out.extend_from_slice(&st.visited.to_le_bytes());
    out.extend_from_slice(&(st.visited + st.open_count).to_le_bytes());
    out.extend_from_slice(&(st.chunk_list.len() as u32).to_le_bytes());
    for (cx, cz) in &st.chunk_list {
        out.extend_from_slice(&cx.to_le_bytes());
        out.extend_from_slice(&cz.to_le_bytes());
    }
    out.extend_from_slice(&(r.reached.len() as u32).to_le_bytes());
    for t in 0..r.reached.len() {
        out.push(r.reached[t]);
        out.extend_from_slice(&r.cost[t].to_le_bytes());
        out.extend_from_slice(&r.end[t * 3].to_le_bytes());
        out.extend_from_slice(&r.end[t * 3 + 1].to_le_bytes());
        out.extend_from_slice(&r.end[t * 3 + 2].to_le_bytes());
    }
    st.result = out;
    st.result.len() as u32
}
