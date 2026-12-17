// The stable surface. Solver, snapshot and worker building blocks are in ./internals.
import { pathfinder, createPathfinder } from './plugin.js'
import { Movements } from './movements.js'
import * as goals from './goals.js'
import { autoEatIntegration } from './integrations/autoEat.js'

export { pathfinder, createPathfinder } from './plugin.js'
export type { ComputedPathResult } from './plugin.js'
export { Movements } from './movements.js'
export type { MovementPreset } from './movements.js'
export * as goals from './goals.js'
export { Move } from './move.js'
export type {
  ComputePathOptions, GotoOptions, MovementsConfig, PathfinderLogger, PathfinderOptions, RawPathNode, ReachableOptions,
  ReachableResult, ReachTarget, SolveStatus
} from './types.js'
export type {
  FollowRouteOptions, InvalidCostVolumeError, InvalidMovementsError, InvalidReachabilityError, MotionView, NoPathError,
  Pathfinder, PathfinderEvents, PathResetReason, PathStoppedError, PathStopReason, RouteAbortedError, RouteAbortReason,
  RouteEndEvent, RouteHost, RouteRefusedCode, RouteRefusedError, RouteRunResult, RouteStartEvent, RouteStepEvent,
  RouteStepInfo
} from './api.js'

export type { CostVolume, CostVolumes, CostVolumeShape, XYZ } from './volumes.js'
export type { PathCheck, PathCheckInfo, PathRejectedCode, PathRejectedError, PathVerdict } from './pathCheck.js'
export type { InterruptHandle, InterruptOptions, MotionPhase } from './interrupt.js'
export { ActionError, ActionErrors, DEFAULT_ACTION_CONFIG } from './actions/types.js'
export type {
  ActionConfig, ActionName, ActionTable, ActivateOptions, BlockTarget, DigOptions,
  OpenOptions, PacingProfile, PlaceOptions, WindowLike
} from './actions/types.js'
export { autoEatIntegration } from './integrations/autoEat.js'
export type { AutoEatControl, AutoEatIntegrationOptions } from './integrations/autoEat.js'
export { defaultFallItems } from './fall/items.js'
export type { FallItemKind, FallItemRule } from './fall/items.js'
export type {
  FallCause, FallChoice, FallInfo, FallOutcome, FallRecoveryMode, FallRecoveryOptions
} from './fall/guard.js'
export type { LandingMedium } from './fall/predict.js'

/** Default export includes `{ pathfinder, Movements, goals }` for compatibility. */
export default { pathfinder, createPathfinder, Movements, goals, autoEatIntegration }
