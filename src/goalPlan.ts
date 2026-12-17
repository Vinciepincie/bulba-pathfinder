// One goal installation of `goto`: its own options, kept across replans until the goal really ends.
import type { Goal } from './goals.js'
import type { Movements } from './movements.js'
import type { Move } from './move.js'
import type { InvalidMovementsError } from './api.js'
import type { CostVolume, CostVolumes } from './volumes.js'
import type { PathCheck, PathRejectedError } from './pathCheck.js'

/** Replans a path check may ask for before the goal fails. */
export const DEFAULT_MAX_PATH_REPLANS = 3

export interface GoalPlan {
  /** Per instance, never reused: a reused Goal object or a stale cleanup cannot release a later plan. */
  readonly id: number
  readonly goal: Goal
  /** The goal's own profile; undefined drives with the installed default. */
  readonly movements?: Movements
  /** Per-goal cost volumes, painted after the profile's. */
  readonly costVolumes?: CostVolumes | (() => CostVolumes)
  /** Sees every path before the bot walks it. */
  readonly check?: PathCheck
  readonly maxPathReplans: number
  /** goto's bestEffort: its noPath legs are walked, so the check sees them too. */
  readonly bestEffort: boolean
  /** Volumes the check's replans added, in order. */
  avoid: CostVolume[]
  /** Replans with `avoid` so far. */
  rounds: number
  /** A `keep` verdict: the goal ends at this node. */
  keepUntil?: Move
  /** What the goal ends with once the kept nodes are walked. */
  keptError?: PathRejectedError
}

export interface PlanChecks {
  check?: PathCheck
  maxPathReplans?: number
  bestEffort?: boolean
}

export function makeGoalPlan (id: number, goal: Goal, movements: Movements | undefined,
  costVolumes?: CostVolumes | (() => CostVolumes), checks: PlanChecks = {}): GoalPlan {
  return {
    id,
    goal,
    movements,
    costVolumes,
    check: checks.check,
    maxPathReplans: checks.maxPathReplans ?? DEFAULT_MAX_PATH_REPLANS,
    bestEffort: checks.bestEffort === true,
    avoid: [],
    rounds: 0
  }
}

/** A profile made for another bot, or no profile at all. */
export function invalidMovementsError (message: string): InvalidMovementsError {
  const err = new TypeError(message) as InvalidMovementsError
  err.name = 'InvalidMovements'
  err.code = 'invalid_movements'
  return err
}

/** Throws InvalidMovements unless `movements` is a profile of `bot`. */
export function checkMovements (movements: unknown, bot: unknown): asserts movements is Movements {
  if (typeof movements !== 'object' || movements === null || typeof (movements as { toConfig?: unknown }).toConfig !== 'function') {
    throw invalidMovementsError('goto needs a Movements profile as its movements')
  }
  if ((movements as { bot?: unknown }).bot !== bot) throw invalidMovementsError('goto was given a Movements profile made for another bot')
}
