// The public contract of `bot.pathfinder`: what other packages may build on.
import type { Vec3 } from 'vec3'
import type { Goal } from './goals.js'
import type { Movements } from './movements.js'
import type { Move } from './move.js'
import type { ComputedPathResult } from './plugin.js'
import type { GotoOptions, ComputePathOptions, ReachableOptions, ReachableResult, XYZ } from './types.js'
import type { CostVolumes } from './volumes.js'
import type { InterruptHandle, InterruptOptions, MotionPhase } from './interrupt.js'
import type { AutoEatControl } from './integrations/autoEat.js'
import type { FallInfo, FallOutcome, FallRecoveryOptions } from './fall/guard.js'
import type {
  ActionTable, ActivateOptions, BlockTarget, DigOptions, OpenOptions, PlaceOptions, WindowLike
} from './actions/types.js'

/**
 * Why a goal ended without arriving. Carried by `path_stop` and by the
 * `PathStopped` error's `reason`.
 */
export type PathStopReason =
  /** `pathfinder.stop()`. */
  | 'stop'
  /** Health fell below `pathfinder.minHealth`. */
  | 'low_health'
  /** The bot died, with `pathfinder.stopOnDeath` on. */
  | 'death'
  /** The connection ended. */
  | 'disconnected'
  /** `pathfinder.dispose()`. */
  | 'disposed'
  /** A `goto` signal aborted. */
  | 'aborted'
  /** The movement profile cannot be solved. */
  | 'unsupported'
  /** A `goto` found no path. A plain `setGoal` keeps its goal instead. */
  | 'no_path'
  /** A `goto`'s search ran out of `thinkTimeout`. */
  | 'timeout'
  /** A `goto`'s cost-volume function threw or returned an invalid list; the error's `cause` is what it threw. */
  | 'volumes_failed'
  /** A `goto`'s `checkPath` ended the goal; `goto` rejects with `PathRejected`. */
  | 'path_rejected'

/** Why the current path was thrown away. The goal stays, and a new path follows. */
export type PathResetReason =
  | 'goal_updated' | 'movements_updated' | 'block_updated' | 'chunk_loaded' | 'goal_moved'
  /** A `goto`'s `checkPath` asked for a replan with volumes to avoid. */
  | 'path_rejected'
  /** `pathfinder.replan()`. */
  | 'replan'
  | 'dig_error' | 'place_error' | 'stuck' | 'forced_move' | 'respawn' | 'basin'
  /** A fall recovery moved the body off the path. */
  | 'fall'
  /** The water bucket a planned drop needs is gone. */
  | 'clutch_missing'
  /** The landing of a planned clutch drop no longer takes water (changed, or it would soak in). */
  | 'clutch_unfit'
  | (string & {})

/** The error `goto` rejects with when a goal is stopped. */
export interface PathStoppedError extends Error {
  name: 'PathStopped'
  reason: PathStopReason
  /** With `volumes_failed`: what the cost-volume function threw. */
  cause?: unknown
}

/**
 * The error `goto` rejects with when the search found no path. When `boundaryLimited`, `unloadedLimited` and
 * `radiusLimited` are all false, the search covered everything reachable from the start with this profile: the goal
 * is unreachable at that moment. Forbidden cost volumes (the profile's, the goal's, its check's avoids) are walls;
 * entities and recently failed take-offs are priced (`entityCost`) as they were then, so it can become reachable once
 * they move or expire.
 * Otherwise a route may exist.
 */
export interface NoPathError extends Error {
  name: 'NoPath'
  /** The final search reached the edge of its box. */
  boundaryLimited: boolean
  /** The final search touched a chunk next to an unloaded column. */
  unloadedLimited: boolean
  /** The final search pruned moves by `searchRadius`. */
  radiusLimited: boolean
  /** That search's result, with the partial path toward the closest node it reached. */
  result: ComputedPathResult
}

/** A cost volume with no or several shapes, a non-finite or negative cost, a radius of 0 or less, or an inverted box.
 * Raised before any goal state changes. */
export interface InvalidCostVolumeError extends RangeError {
  name: 'InvalidCostVolume'
  code: 'invalid_cost_volume'
  /** Position in the list it came from. */
  index: number
  id: string | undefined
}

/** `reachable` was given a target that is no goal or position, more than 4,096 goals, a bad `maxCost` or a start that
 * is not finite. */
export interface InvalidReachabilityError extends RangeError {
  name: 'InvalidReachability'
  code: 'invalid_target' | 'invalid_max_cost' | 'invalid_from'
  /** The offending target's index (invalid_target). */
  index?: number
}

/** `goto` was given a profile made for another bot, or something that is no profile. */
export interface InvalidMovementsError extends TypeError {
  name: 'InvalidMovements'
  code: 'invalid_movements'
}

/** The step a route's program is on, read by pf on each route tick. */
export interface RouteStepInfo {
  i: number
  kind: string
  phase: string
}

/** What a route's program resolves with; `followRoute` resolves with this very value. */
export interface RouteRunResult {
  ok: boolean
  reason?: string
  detail?: string
}

/**
 * A route the caller drives itself, in its own physics wrapper. pf writes nothing while it runs.
 * `run` is called once, with a signal pf aborts when the route must end (`RouteAbortedError`). Once it is aborted
 * `run` lets go of its keys and settles by itself: after a disconnect no tick comes.
 */
export interface RouteHost<T extends RouteRunResult = RouteRunResult> {
  /** `route` is this route's number, as its events and `openRoute` carry it. */
  run: (signal: AbortSignal, route: number) => Promise<T>
  /** Synchronous, read by pf after each physics tick: the step that tick ran in, the tick the program ended on too;
   * null on the ticks a catch-up runs after that. Only ticks with a step count as the route's. A throw aborts
   * `run`'s signal with that error. */
  step: () => RouteStepInfo | null
}

/** `pathfinder:route_start`: a route was admitted. */
export interface RouteStartEvent {
  /** The route's number: 1 for the instance's first admitted route, then 2, 3 and so on, never reused. */
  route: number
}

/**
 * `pathfinder:route_step`: a step of the route began or ended. A step is a new `i` or `kind` from `step()`; a phase
 * change within it is not. `start` carries its first tick's phase, `end` its last tick's phase.
 */
export interface RouteStepEvent extends RouteStepInfo {
  /** The route's number, as in `route_start`. */
  route: number
  edge: 'start' | 'end'
  /** The step's own route ticks: 0 at its start. */
  ticks: number
}

/** `pathfinder:route_end`: what `run` resolved (`reason` `thrown` and the error's message when it threw), and the
 * route's ticks, those with a step. */
export interface RouteEndEvent extends RouteRunResult {
  /** The route's number, as in `route_start`. */
  route: number
  ticks: number
}

/** Why pf ended a route: `stop()`, `dispose()` or the end of the connection. */
export type RouteAbortReason = 'aborted' | 'disposed' | 'disconnected'

/** The reason of `run`'s signal when pf ended the route itself. */
export interface RouteAbortedError extends Error {
  name: 'RouteAborted'
  reason: RouteAbortReason
}

export interface FollowRouteOptions {
  /** Aborting it aborts the signal `run` was given. */
  signal?: AbortSignal
}

/** Why `followRoute` refused to open a route. Nothing was run and nothing was written. While a route is open, pf's
 * goal, query and helper calls are refused with `route_active` too. */
export type RouteRefusedCode =
  /** The instance was not created with `routeHosting: true`. */
  | 'route_hosting_off'
  /** A route is open. */
  | 'route_active'
  /** The plugin was disposed or the connection ended. */
  | 'ended'
  /** The `signal` was already aborted. */
  | 'aborted'
  /** pf has a goal, a path or a solve of its own, one of its helpers still runs, or the call came from inside its
   * own tick or stop. */
  | 'pf_busy'
  /** An interrupt is held. */
  | 'interrupt_held'
  /** An interrupt request is waiting. */
  | 'interrupt_wanted'
  /** A fall episode is open. */
  | 'fall_active'
  /** A bucket is staged for a planned clutch drop. */
  | 'fall_staged'
  /** pf still coasts, brakes or holds a climbable after its own last stop. */
  | 'pf_leftover'

/** The error of a refused `followRoute`, or of a call refused while a route is open. */
export interface RouteRefusedError extends Error {
  name: 'RouteRefused'
  code: RouteRefusedCode
}

/** Everything the pathfinder emits on the bot. */
export interface PathfinderEvents {
  goal_reached: (goal: Goal) => void
  path_update: (results: ComputedPathResult) => void
  goal_updated: (goal: Goal | null, dynamic: boolean) => void
  path_reset: (reason: PathResetReason) => void
  path_stop: (reason: PathStopReason) => void
  /** Health fell below `minHealth` and the goal is being stopped. */
  'pathfinder:low_health': (health: number, minHealth: number) => void
  'pathfinder:interrupt_requested': (reason: string) => void
  'pathfinder:paused': (reasons: string[]) => void
  'pathfinder:resumed': (reason: string, pausedMs: number) => void
  'pathfinder:dig_start': (block: unknown) => void
  'pathfinder:dig_finish': (position: Vec3) => void
  'pathfinder:dig_aborted': (position: Vec3, why: string) => void
  /** A dig the executor started for a path failed. */
  'pathfinder:dig_error': (error: unknown) => void
  'pathfinder:place_start': (position: Vec3, item: unknown) => void
  'pathfinder:place_finish': (position: Vec3, placed: unknown) => void
  'pathfinder:open_start': (position: Vec3) => void
  'pathfinder:open_finish': (position: Vec3, window: unknown) => void
  'pathfinder:open_retry': (position: Vec3, rung: string, message: string) => void
  'pathfinder:activate': (position: Vec3, block: unknown) => void
  /** A door the executor opened for a path failed to respond. */
  'pathfinder:activate_error': (error: unknown) => void
  /**
   * The bot is falling in a way the executor did not plan (knocked, its floor removed, or not driving)
   * and the landing will hurt. Once per fall, with the predicted landing and the plan.
   */
  'pathfinder:fall_start': (info: FallInfo) => void
  /** No known plan survives this fall. Usually emitted well before the landing, so your own logic can act. */
  'pathfinder:fall_lethal': (info: FallInfo) => void
  /** The fall is over: what it cost and what recovery did. */
  'pathfinder:fall_finish': (outcome: FallOutcome) => void
  /** A route was admitted (`followRoute`). Route events are told on a microtask after the tick, never inside it. */
  'pathfinder:route_start': (start: RouteStartEvent) => void
  'pathfinder:route_step': (step: RouteStepEvent) => void
  /** Once per admitted route, after its last step's end and before `followRoute`'s caller goes on. */
  'pathfinder:route_end': (end: RouteEndEvent) => void
  /** Only with the `autoEatIntegration` plugin loaded. */
  'pathfinder:autoeat_start': () => void
  'pathfinder:autoeat_finish': () => void
  'pathfinder:autoeat_failed': (error: unknown) => void
}

/** Read-only view of what the executor is doing, for anything that times around it. */
export interface MotionView {
  readonly phase: MotionPhase
  /** Taking the controls now would break the run: in flight, or half way through a dig or an interaction. */
  readonly critical: boolean
  /** The next node is a jump not yet committed to. */
  readonly jumpPending: boolean
  readonly paused: boolean
  readonly holders: string[]
  /** The next node of the path, live: read it, do not change it. */
  readonly node: Move | null
}

/** `bot.pathfinder`. */
export interface Pathfinder {
  readonly goal: Goal | null
  /** The installed default profile (`setMovements`). A goal's own profile from `goto` leaves it alone. */
  readonly movements: Movements
  /** The profile in effect: the running goal's own (`goto(goal, { movements })`), else the default. */
  readonly activeMovements: Movements
  readonly actions: ActionTable
  readonly motion: MotionView

  /** Search budget per solve, ms (default 5000). */
  thinkTimeout: number
  /** Search per tick on the main thread and the partial-result cadence on the worker, ms (default 40). */
  tickTimeout: number
  /** Extra search cost allowed past the heuristic (default -1, unlimited). */
  searchRadius: number
  enablePathShortcut: boolean
  LOSWhenPlacingBlocks: boolean
  /** Ms without reaching the next node before the goal is stopped (default -1, off). */
  stuckTimeout: number
  /** Ms a goal may run before it is stopped (default -1, off). */
  executionTimeout: number
  /** Keep walking the still-valid path while a replan runs (default true). */
  keepPathDuringRecompute: boolean
  /**
   * Health the bot must keep (default 0, off). Below it the goal stops once the body is on
   * something. Each planned fall is also limited to what health can pay when it is planned.
   */
  minHealth: number
  /** End the goal when the bot dies, instead of walking back after the respawn (default true). */
  stopOnDeath: boolean
  /** Fall recovery: report unplanned falls, or also steer and use a breaker. Change its fields. */
  readonly fallRecovery: FallRecoveryOptions

  /** Walk to a goal. Rejects with `NoPath`, `Timeout`, `GoalChanged`, `PathStopped`, `PathRejected` or
   * `InvalidMovements`, or the signal's reason. */
  goto: (goal: Goal, options?: GotoOptions) => Promise<void>
  /** Set a goal without waiting for it. A dynamic goal is followed as it moves. */
  setGoal: (goal: Goal | null, dynamic?: boolean) => void
  /** Install the default profile. During a goal with its own profile only the default changes, for later goals. */
  setMovements: (movements: Movements) => void
  /** Stop within a tick. A goal in flight lands first. With a route open, aborts the route instead (see followRoute). */
  stop: () => void
  /** Search again for the running goal. The old path is walked meanwhile (with `keepPathDuringRecompute`); `hold`:
   * drop it and wait for the new one instead. Does nothing without a goal; refused (`RouteRefused`) while a route is open. */
  replan: (options?: { hold?: boolean }) => void
  isMoving: () => boolean
  isMining: () => boolean
  isBuilding: () => boolean
  bestHarvestTool: (block: unknown) => unknown

  /** True only on an instance created with `routeHosting: true`. */
  readonly routeHosting: boolean
  /** The open route's number, from its admission until the route closes, a microtask after its `run` settles;
   * null when no route is open. */
  readonly openRoute: number | null
  /**
   * Host a route the caller drives: resolves with what `host.run` resolved, or rejects with its error.
   * Rejects with a `RouteRefused` error, before `run` is called, when pf cannot stand aside now.
   */
  followRoute: <T extends RouteRunResult>(host: RouteHost<T>, options?: FollowRouteOptions) => Promise<T>

  /** Plan on the worker without moving the bot or touching the current goal. Plans with the default profile unless
   * `options.movements` is given, never with a running goal's own. */
  computePath: (goal: Goal, options?: ComputePathOptions) => Promise<ComputedPathResult>
  /**
   * Answer for many goals with one snapshot and one search, without moving the bot or touching the current goal.
   * A position stands for `GoalBlock` of its cell. `'unreachable'` is a proof for this profile at that moment: no box
   * edge, no unloaded chunk and no cost limit stood in the way (forbidden cost volumes are walls; entities and recently
   * failed take-offs are priced as they were then). The search covers the planner graph only: a physics hop `goto` might find is not considered. No paths:
   * call `computePath` toward the chosen target, or `GoalBlock` of its `end`.
   */
  reachable: (targets: ReadonlyArray<Goal | XYZ>, options?: ReachableOptions) => Promise<ReachableResult>
  /** Plan synchronously on this thread. Prefer `computePath`, which searches on the worker when it can. */
  getPathTo: (movements: Movements, goal: Goal, timeout?: number) => ComputedPathResult
  getPathFromTo: (movements: Movements, startPos: Vec3, goal: Goal, options?: {
    optimizePath?: boolean
    resetEntityIntersects?: boolean
    timeout?: number
    tickTimeout?: number
    searchRadius?: number
    startMove?: { x: number, y: number, z: number }
    /** Cost volumes of this search, painted after the profile's. */
    costVolumes?: CostVolumes
  }) => Generator<{ result: ComputedPathResult, astarContext: unknown }>

  /** Walk into range if needed, then break the block. */
  dig: (target: BlockTarget, options?: DigOptions) => Promise<void>
  /** Walk into range if needed, then place a block at the position. */
  place: (target: BlockTarget, options?: PlaceOptions) => Promise<void>
  /** Walk into range if needed, then open whatever window the block has. */
  open: (target: BlockTarget, options?: OpenOptions) => Promise<WindowLike>
  /** Walk into range if needed, then right-click the block. */
  activate: (target: BlockTarget, options?: ActivateOptions) => Promise<void>

  /** Borrow the bot at a safe moment. The path resumes from the same node on release. */
  interrupt: (reason: string, options?: InterruptOptions) => Promise<InterruptHandle>
  withInterrupt: <T>(reason: string, fn: () => Promise<T>, options?: InterruptOptions) => Promise<T>

  isStuck: () => boolean
  canStandAt: (pos: Vec3) => boolean
  findEscape: (radius?: number) => Vec3 | null
  findNearestOpenStandable: (radius?: number) => Vec3 | null
  unstick: () => Promise<boolean>
  centreInCell: (cell: Vec3, tolerance?: number) => Promise<boolean>
  jumpOnce: () => Promise<void>
  settle: () => Promise<boolean>

  /** Stop any goal, remove every listener and take the plugin off the bot. Never touches the shared worker. */
  dispose: () => void
}

declare module 'mineflayer' {
  interface Bot {
    pathfinder: Pathfinder
    /** Present once `autoEatIntegration()` is loaded. */
    pathfinderAutoEat?: AutoEatControl
  }
  interface BotEvents extends PathfinderEvents {}
}
