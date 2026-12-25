# API reference

- [Loading the plugin](#loading-the-plugin)
- [bot.pathfinder](#botpathfinder): [properties](#properties), [methods](#methods), [errors](#errors), [events](#events)
- [Movements](#movements)
- [Cost volumes](#cost-volumes)
- [Path check](#path-check)
- [Goals](#goals)
- [Actions](#actions)
- [Interrupts](#interrupts)
- [Auto-eat](#auto-eat)
- [Where the search runs](#where-the-search-runs)
- [The physics patch](#the-physics-patch)
- [Differences from mineflayer-pathfinder](#differences-from-mineflayer-pathfinder)
- [Limits](#limits)

Terms used below: the **planner** searches for a path on a copy of the nearby world (the **snapshot**). The
**executor** walks that path, tick by tick, steering, sprinting and jumping. A **node** is one step of the path.

## Loading the plugin

### pathfinder

The plugin, ready to load: `bot.loadPlugin(pathfinder)`. It adds `bot.pathfinder`.

### createPathfinder([options])

Returns a configured plugin. Load it instead of `pathfinder`, not as well as it.

```js
bot.loadPlugin(createPathfinder({ useWorkerThreads: true }))
```

- `useWorkerThreads` (default `true`): search on a worker thread. `false` searches on the main thread, in time slices.
- `core` (default `'wasm'`): the worker's search core, `'wasm'` (Rust) or `'js'`. Both give the same paths.
- `maxSnapshotCells` (default `8_000_000`): the largest snapshot, in cells. A cell costs 2 to 6 bytes.
- `hitboxPrecisionFix` (default `true`): nudge the player's collision box by 1e-5, so it never rests exactly on a
  block boundary. 1.21 servers reject the next move from there and teleport the bot back
  ([mineflayer#3911](https://github.com/PrismarineJS/mineflayer/issues/3911)).
- `logger` (default `console`): where warnings go. Any object with `warn(message)`.
- `onNoPath(dump)`: called with the planner's inputs when a goal has no path, for offline debugging. With cost volumes
  the dump also has the search's grid (`volume`, 2 bytes per snapshot cell) and its `volumeKey`.
- `routeHosting` (default `false`): allow [`followRoute`](#botpathfinderfollowroutehost-options). It needs
  `hitboxPrecisionFix: false` and `useWorkerThreads: false`; with either left on, loading the plugin throws before it
  changes anything. Left off, the pathfinder walks, pauses and stops exactly as without route hosting, and
  `followRoute` only refuses.

All bots in a process share one worker thread. It does not keep the process alive.

### Imports

```js
import { pathfinder, createPathfinder, Movements, goals, autoEatIntegration } from 'bulba-pathfinder'
const { pathfinder, Movements, goals } = require('bulba-pathfinder')
```

Importing the package also types `bot.pathfinder` and its events on `bot.on` in TypeScript.

The solver, snapshot and worker host are exported from `bulba-pathfinder/internals`. They carry no stability promise.
Nor does `bot.pathfinder[Symbol.for('bulba-pathfinder.routeStats')]`, a counter the tests read.
Environment variables starting with `PF_` are benchmark switches and traces, unsupported, and can change in any release.

## bot.pathfinder

### Properties

#### bot.pathfinder.goal

The current goal, or `null`. Read-only.

#### bot.pathfinder.movements

The installed `Movements`, the default for every goal. Read-only: change it with `setMovements`. A goal's own profile
from `goto(goal, { movements })` does not change it.

#### bot.pathfinder.activeMovements

The `Movements` in effect: the running goal's own profile when its `goto` gave one, else `movements`. Read-only.

#### bot.pathfinder.thinkTimeout

Search budget per path, in ms. Default `5000`. With the `parkour` preset, a search that fails can spend about as long
again looking for jumps, and longer while it keeps finding them. Pass a `signal` to `goto` for a hard deadline.

#### bot.pathfinder.tickTimeout

How long a main-thread search may run per tick, in ms. Default `40`.

#### bot.pathfinder.searchRadius

How much further than the straight-line estimate a path may wander, as extra cost. Default `-1`, no limit.

#### bot.pathfinder.stuckTimeout

Ms without reaching the next node before the goal stops. Default `-1`, off.

#### bot.pathfinder.executionTimeout

Ms a goal may run before it stops. Default `-1`, off.

#### bot.pathfinder.keepPathDuringRecompute

Keep walking the part of the path that is still valid while a new one is searched. Default `true`.

#### bot.pathfinder.minHealth

The health to keep, from 0 to 20. Default `0`, off. With it set:

- Below it, the goal stops as soon as the bot is on the ground, in water or on a ladder, never in mid-air. `goto` rejects
  with `PathStopped`, `reason: 'low_health'`, and `pathfinder:low_health` is emitted. A new goal set while still below
  it stops the same way.
- Each fall a path chooses is limited to what the health above the floor can pay for, at the moment the path is
  planned.

It limits the bot's own choices. Several falls on one path can add up before the stop, and it cannot prevent a missed
jump or damage from elsewhere.

#### bot.pathfinder.stopOnDeath

End the goal when the bot dies, so it does not walk back after respawning. Default `true`. mineflayer-pathfinder keeps
the goal.

#### bot.pathfinder.fallRecovery

What the bot does when it falls in a way the path did not plan, such as a knockback or its floor being broken. Default
`mode: 'observe'`: it reports the fall and changes nothing. See [Fall recovery](#fall-recovery).

#### bot.pathfinder.routeHosting

`true` only on an instance created with `routeHosting: true`. Read-only.

#### bot.pathfinder.openRoute

The open [route](#botpathfinderfollowroutehost-options)'s number, from its admission until the route closes, a
microtask after its `run` settles, an aborted one's too; `null` when no route is open. Numbers count per instance.
Read-only.

#### bot.pathfinder.motion

What the executor is doing now:

- `phase`: `'idle'`, `'walking'`, `'airborne'`, `'climbing'`, `'swimming'`, `'digging'`, `'interacting'`, `'paused'`
  or `'recovering'` (a fall recovery has the controls).
- `critical`: taking the controls now would break a jump, a dig or an interaction.
- `jumpPending`: the next node is a jump that has not started.
- `paused`: an interrupt holds the bot.
- `holders`: the reasons of the interrupts held.
- `node`: the next node of the path, or `null`. Read it, do not change it.

#### bot.pathfinder.actions

The action table. See [Actions](#actions).

#### bot.pathfinder.enablePathShortcut

Merge straight runs of path nodes, as in mineflayer-pathfinder. Default `false`. Has no effect with
`exclusionAreasStep` set.

#### bot.pathfinder.LOSWhenPlacingBlocks

Accepted for compatibility with mineflayer-pathfinder. It has no effect.

### Methods

#### bot.pathfinder.goto(goal, [options])

Walk to `goal`. Returns a promise that resolves on arrival and rejects with one of the [errors](#errors). A rejection
also ends the goal. If the bot is in the air at that moment, the goal ends once it lands.

- `signal`: an `AbortSignal` that cancels the goal. `goto` rejects with the signal's reason when that is an `Error`,
  else with an `AbortError`.
- `bestEffort` (default `false`): when there is no path, walk as close as possible and resolve there. Check where the
  bot ended up. It does not cover `Timeout`.
- `maxBestEffortLegs` (default `3`): how many partial walks `bestEffort` makes before resolving.
- `movements`: plan and walk this goal with this [`Movements`](#movements), through replans, execution and fall
  recovery. The installed profile is left alone and drives again once the goal ends: on arrival, on a stop of any
  kind, when another goal replaces it, and after a failed goal's landing. `setMovements` during such a goal changes
  only the default. The profile is used by reference, so do not change its fields while the goal runs. A profile made
  for another bot rejects with `InvalidMovements`.
- `costVolumes`: [cost volumes](#cost-volumes) of this goal, painted after the profile's. A list is checked and copied
  when `goto` is called, so a bad one rejects with `InvalidCostVolume` before the goal changes, and later edits to it
  change nothing. A function is called before every search of the goal (each replan too) and may return a new list
  each time. If it throws or returns anything but a valid array, the goal stops: `goto` rejects with `PathStopped`,
  reason `volumes_failed`, and `err.cause` is what it threw (or the `InvalidCostVolume`). In the air, `goto` rejects at
  once and the goal ends once the bot lands, with no further search.
- `checkPath`: a synchronous function that sees every path of this goal before the bot walks it, and accepts it,
  rejects it or asks for a replan with volumes to avoid. See [Path check](#path-check). Not a function: a `TypeError`
  before the goal changes.
- `maxPathReplans` (default `3`): how many replans `checkPath` may ask for before the goal fails with
  `PathRejected`, code `path_replan_limit`. A whole number, 0 or more (`Infinity` allowed); else a `RangeError` before
  the goal changes.

#### bot.pathfinder.setGoal(goal, [dynamic])

Set a goal without waiting for it, or `null` to clear it. With `dynamic` (default `false`) the goal stays after the bot
reaches it, so a moving goal such as `GoalFollow` keeps being followed. Either kind is planned again when it moves.
A goal set this way stays set after a failed search, and the bot walks the partial path it found. For a
long trip that is useful: the goal is planned again as new chunks arrive.

`goto` installs its goal through this property too, so code that wraps or replaces `bot.pathfinder.setGoal` sees every
`goto`'s goal. A `goto`'s own `movements`, `costVolumes` and `checkPath` go with its goal when the original
`setGoal` installs that same goal object while the `goto` is still pending, also when a wrapper calls through later
(the latest pending `goto` of that object, once). Another goal gets none of them, nor does a `setGoal` from a
`goal_updated` listener or one after the `goto` has settled: that is an ordinary goal with the installed profile.
A wrapper that never calls through installs nothing, and the `goto` settles as before on the events of whatever
goal runs: its arrival, no path, timeout or `stop()`, a goal change, or the `goto`'s signal. Three cases differ from
before: a stop still pending for the old goal, flushed by this goal's install, does not reject this `goto`; a
`goto` aborted inside the wrapper, which then calls through, stops the goal it installs; and a wrapper that throws
after calling through rejects the `goto` and stops its goal.

#### bot.pathfinder.setMovements(movements)

Use a different [`Movements`](#movements). The current path is planned again. During a goal that runs with its own
profile (`goto(goal, { movements })`) only the default changes: that goal keeps its profile and its path, and the new
default drives once it ends.

#### bot.pathfinder.replan([options])

Search again for the running goal, for example when something the goal's `costVolumes` function or `checkPath` reads
has changed. The bot walks the old path meanwhile (with `keepPathDuringRecompute`); if it had a path, it emits
`path_reset` with `'replan'`. With `{ hold: true }` it drops the old path at once, lets go of the controls and waits
for the new one instead, free motion to an entity (`allowFreeMotion`) included; a bot in the air still lands. Free
motion walks no path, so without `hold` the search runs once free motion ends, as after any other path reset. With no
goal it does nothing. While a route is open it throws `RouteRefused`.

#### bot.pathfinder.stop()

End the goal on the next tick and emit `path_stop`. A bot in the air keeps its controls until it lands. With no goal it
does nothing. With a route open it aborts the route instead (see [`followRoute`](#botpathfinderfollowroutehost-options)).

#### bot.pathfinder.computePath(goal, [options])

Plan a path without moving or touching the current goal. Returns a promise of a result with `status` (`'success'`,
`'noPath'` or `'timeout'`), `path`, `cost`, `time`, `visitedNodes` and `generatedNodes`. When the status is not
`success`, `path` leads to the closest point found.

Three flags say what the search could not see, all from its final attempt (after any larger boxes it tried):

- `boundaryLimited`: it reached the edge of its box.
- `unloadedLimited`: it touched a chunk next to an unloaded one, whose cells count as blocked.
- `radiusLimited`: `searchRadius` pruned moves.

When the status is `'noPath'` and all three are false, the search covered everything reachable from the start with this
profile, so the goal is unreachable at that moment. All three are also false on a success and can be on a timeout,
which prove nothing. Entities are a price, not a wall: with `allowEntityDetection` (the default) each entity
other than the `passableEntities` weighs 1 in every cell its box touches (100 for `entitiesToAvoid`), the landing
cell of a jump the bot failed in the last two minutes weighs 200, and a move pays `entityCost` times the weight of
each cell it passes. Most moves are refused once their cost so far passes 100, so a price can still refuse one: two
cells at `entityCost` 50 do. A few moves are refused outright at an entity: climbing up from a cell it is in,
digging a block it stands on (with `dontMineUnderFallingBlock`), and a jump up that must break a block under it. So
such a `noPath` is a proof only for the entities, their costs and the failed take-offs of that moment, and can turn
into a route once they move or expire. Forbidden [cost volumes](#cost-volumes) of the search are walls: the profile's,
the query's, and for `goto` the goal's own and its check's avoids. Otherwise a route may exist. The same flags are on
`path_update` results.

- `from`: where the path starts. Default: the bot's position.
- `movements`: the `Movements` to plan with. Default: the installed one (`movements`), never a running goal's own.
- `timeout`: search budget in ms. Default: `thinkTimeout`.
- `searchRadius`: default `searchRadius`.
- `signal`: cancels the search.
- `costVolumes`: [cost volumes](#cost-volumes) of this search, painted after the profile's.

#### bot.pathfinder.reachable(targets, [options])

Answer for many goals with one snapshot and one search, without moving or touching the current goal. `targets` is an
array of goals or positions; a position stands for `GoalBlock` of its cell. Returns a promise of:

- `targets`: one answer per target, in input order, with `state`:
  - `'reached'`: a path exists. `cost` is its cost and `end` the cell where the target was met.
  - `'unreachable'`: no path with this profile at that moment. This is a proof: the search hit no box edge, no
    unloaded chunk and no cost limit. As with `computePath`, forbidden cost volumes (the profile's and the query's)
    are walls, while entities and take-offs failed in the last two minutes are priced: the proof holds for them as
    they were at that moment.
  - `'unknown'`: the search could not tell. `why` is `'timeout'`, `'outside'` (the target lies outside the box, or
    the block an inverted raycast goal looks for does),
    `'boundary'`, `'unloaded'` or `'cost'` (`maxCost` cut paths short).
- `status`: `'complete'` or `'timeout'`; `time` (ms, snapshot build included), `visitedNodes`, `generatedNodes`,
  `boundaryLimited`, `unloadedLimited` and `engine` (`'wasm'` or `'js'`).

The search plans from one start over one box around the start and every target. The box never grows, so a far
target can come back `'unknown'` with `why: 'boundary'` where `computePath`, which grows its box, would find a path.
It covers the planner's moves only: a physics hop that `goto` might find is not considered. It returns no paths: call
`computePath` toward the chosen target, or toward `GoalBlock` of its `end`. By default the search goes to the nearest
open target first (A*) and its costs are those of the paths it found; with `exact` it runs Dijkstra and every cost
is the cheapest. A target met by the start costs 0. Coordinate goals (`GoalBlock`, `GoalNear`, `GoalXZ`, `GoalNearXZ`,
`GoalY`, `GoalGetToBlock`, `GoalFollow` and `GoalCompositeAny` of them) run on the worker's wasm core, the other
built-in goals on the worker's JavaScript core, and custom goal classes or exclusion callbacks on this thread, in
slices of `tickTimeout`.

- `from`: where the search starts. Default: the bot's position.
- `movements`: default the installed profile, never a running goal's own.
- `costVolumes`: [cost volumes](#cost-volumes) of this query, painted after the profile's, as for `computePath`.
- `timeout`: budget in ms, snapshot build included. Default: `thinkTimeout`.
- `maxCost`: paths dearer than this are not searched.
- `exact`: Dijkstra instead of nearest-first A*. With a few targets that can all be reached it settles more cells
  than the default. With walled-off targets, or hundreds of them, it is as fast or faster: the default weighs every
  open target at each step, and on a large box can run out of time where `exact` finishes.
- `signal`: cancels the query; the promise rejects with the signal's reason when that is an `Error`, otherwise with an
  `AbortError`, as `goto` does.

An empty list resolves at once without a search. It rejects with `InvalidReachability` (a `RangeError`) for a target
that is no goal or position or has a coordinate that is not a finite number (`code` `'invalid_target'`, `index`),
more than 4,096 goals counting each goal inside a `GoalCompositeAny`, `GoalCompositeAll` or `GoalInvert`
(`'invalid_target'`), a `maxCost` that is not a finite number of at least 0 (`'invalid_max_cost'`), or a `from`
with a coordinate that is not a finite number (`'invalid_from'`); with `InvalidCostVolume` for a bad volume; and with `RouteRefused` while a route is open.

#### bot.pathfinder.getPathTo(movements, goal, [timeout]), bot.pathfinder.getPathFromTo(movements, startPos, goal, [options])

The mineflayer-pathfinder ways to plan without moving. They search on the main thread and block it. Prefer
`computePath`. `getPathFromTo` takes `costVolumes` in its options, as `computePath` does.

#### bot.pathfinder.dig(target, [options])

Walk into range if needed, then break the block. See [Actions](#actions). `target` is a block, a `Vec3` or `{ x, y, z }`.
Given a block, it digs that block, and refuses with `NoTarget` if something else has taken its place.

#### bot.pathfinder.place(position, [options])

Walk into range if needed, then place `options.item` (a name, an id or an inventory item) at `position`.

#### bot.pathfinder.open(target, [options])

Walk into range if needed, then open the block's window: a chest, a furnace, a crafting table, any window. Resolves with
the window.

#### bot.pathfinder.activate(target, [options])

Walk into range if needed, then right-click the block: a lever, a button, a door.

#### bot.pathfinder.interrupt(reason, [options]), bot.pathfinder.withInterrupt(reason, fn, [options])

Take the bot for a moment. See [Interrupts](#interrupts).

#### bot.pathfinder.followRoute(host, [options])

Host a route that your own code drives, for example step programs run in your own physics wrapper. Only on an
instance created with `routeHosting: true`. `host` (a `RouteHost`) is `{ run(signal, route), step() }`: `run` is
called once, at once, with an `AbortSignal` and the route's number, and its promise is the route. Each admitted route
gets the next number, 1 for the instance's first, then 2, 3 and so on, never reused; a refused call takes none.
`followRoute` resolves with exactly what `run` resolved, and rejects with `run`'s own error. `options.signal`: aborting
it aborts the signal `run` was given, even if an earlier listener stops the event's propagation. One aborted while the route opens reaches `run` already aborted. `null` is the same
as no signal; any other value that is no `AbortSignal` is a `TypeError`, before anything opens. It is checked by its
prototype and by `AbortSignal`'s own `aborted` getter, so a signal from another realm or a polyfill is one too; an
object forged to pass both is not caught. A `route_end` for a thrown value leaves out `detail`
when that value cannot be turned into a string.

`step()` is read after every physics tick while the route is open. Return the step that tick ran in
(`{ i, kind, phase }`), also on the tick the program ended on, and `null` on the ticks a catch-up still runs after
that. Only ticks with a step count as the route's. If `step()` throws, the route's signal is aborted with that error.

`stop()`, `dispose()` and the end of the connection abort `run`'s signal with an error named `RouteAborted`, whose
`reason` is `aborted`, `disposed` or `disconnected`. The pathfinder writes nothing itself: once aborted, `run` lets go
of its keys and settles, without waiting for a tick if none comes. The route stays open until then. The first goal
after a route plans on a fresh read of the world.

The route's events (see [Events](#events)) are told on a microtask after the ticks they come from, never inside a
tick, so a listener may call `stop()`. A listener that throws is warned about through the `logger`, and the events
after it still go: `pathfinder:route_start` once the route is admitted, `pathfinder:route_step`
at each step's start and end, and `pathfinder:route_end` exactly once per admitted route, a failure, a throw and an
abort included, before `followRoute`'s caller goes on. A step is a new `i` or `kind` from `step()`, so a phase change
within a step is no new one; a step ends at the next step, at the first `null`, or with the route. Each event carries
its route's number as `route`. Being told after the fact, a listener that calls the pathfinder acts on its state at
that moment: when `run` throws at once, the next route may already be open by the time the first one's `route_start`
is told. To act only on the route it hears, a listener checks that the event's `route` equals
[`openRoute`](#botpathfinderopenroute) first. Numbers count per instance, so the check is for listeners of one instance:
after a `dispose()` and a new instance on the same bot, numbers start at 1 again.

While the route is open the pathfinder's tick writes no key, look, velocity or position and plans nothing, and a death
does not end the route. [Fall recovery](#fall-recovery) stands aside in any mode, `'recover'` included: it keeps
counting the fall but opens no episode and builds no table. A fall still going on when the route ends is the
guard's again, usually with cause `airborne` (`knockback` or `explosion` right after one), and the route's descent
does not count as a fall of the next goal's. An
interrupt asked for during a route, `force` and an expired `timeout` included, waits for the route to end and is
granted on a tick after it, or by its timer once the route has ended if its `timeout` ran out in the route. On a
route-hosting instance a pause writes nothing, not even jump in water, unless the pathfinder has something of its own
to stop: a goal, a path, a solve or one of the leftovers below. On versions that send velocity as `lpVec3` (1.21.11
among them) the pathfinder replaces mineflayer's scaling of a self velocity packet with the server's value. In a route it
does not, so the route owner applies that packet itself if it needs to.

While it is open, `setGoal` (`null` too), `goto`, `setMovements`, `replan`, `computePath`, `reachable`, `getPathTo`,
`getPathFromTo`, `settle`, `unstick`, `centreInCell` and `jumpOnce` do nothing and fail with a `RouteRefused` error, code
`route_active`. Those that return a promise reject, the others throw, `getPathFromTo` when its generator is advanced.
A `computePath`, `reachable` or `getPathFromTo` search already under way fails the same way instead of going on, also when a
whole route opened and ended between two of its slices. To end a route, call `stop()`.

`dig`, `place`, `open` and `activate` are not refused: like `interrupt()` they wait for the route to end, so one that
`run` itself awaits never ends. The raw `actions` table takes no interrupt and is not held back at all: do not call
it while a route is open.

The route is reserved in the call itself, so a second `followRoute` in the same turn is refused. A refusal rejects
before `run` is called, writes nothing and clears nothing, with an error named `RouteRefused` whose `code` is:

| `err.code` | Cause |
|---|---|
| `route_hosting_off` | The instance was not created with `routeHosting: true` |
| `route_active` | A route is open |
| `ended` | `dispose()` was called or the connection ended |
| `aborted` | `options.signal` was already aborted |
| `pf_busy` | A goal, a path or a solve of the pathfinder's own, a `settle`, `unstick`, `centreInCell` or `jumpOnce` still running, or a `dig`, `place`, `open` or `activate` (or a dig or door of its own walk) not yet settled, also the mineflayer call of one that was aborted (for a dig, until it settles, but at most 5 s after the pathfinder's dig stopped waiting for it at its own timeout (an abort that mineflayer's dig does not answer waits for that timeout too): a dig whose chunk unloads never settles. A limit: a `bot.dig` wrapper that writes more than 5 s after that is not covered. A default instance counts the dig until it settles), and an action, a fall recovery swap click or (if it hosted routes) a helper that a disposed instance on the same bot left running, though not all of a disposed instance's work (see [`dispose()`](#botpathfinderdispose)). Also a call from a listener of one of its own events, such as `path_stop`, `goal_reached` or a fall event, of an inventory or held-item change that putting a staged bucket back or a recovery's end makes, or from a read fall recovery makes of the bot in its tick (a `blockAt`, the held slot), or from a callback of a search or its setup (an exclusion area, a goal, the logger, `fallRecovery.inventory`) while it runs, or from a getter `followRoute`'s own checks read: call after an `await`. The interrupt events add no refusal of their own: a route asked for from a `pathfinder:interrupt_requested` or `pathfinder:resumed` listener goes through every other check here, so an action whose hold just ended but that has not settled yet still gives `pf_busy`. The click mineflayer's `openBlock` starts for an `open` is counted only on a route-hosting instance, and only when `bot.activateBlock` is a plain writable function and the `openBlock` in use calls it before its first `await`. Counting it swaps in a wrapper for `bot.activateBlock` while `openBlock` runs, and handles a rejection of that click, which mineflayer's `openBlock` leaves unhandled. A plugin's `openBlock` that awaits before it clicks (a rate limiter) is not counted: after an aborted `open`, make sure the click it defers has been sent and answered, or will never be sent, before asking for a route: that `openBlock` returning (or a timeout of yours winning a race against it) is not enough. A default instance calls `openBlock` as before |
| `interrupt_held` | An interrupt is held |
| `interrupt_wanted` | An interrupt request is waiting |
| `fall_active` | A fall is being observed or recovered |
| `fall_staged` | A bucket is staged for a planned clutch drop, or a click of fall recovery's that moves one (staging it or putting it back) awaits the server's answer (1.16.5 and older; mineflayer gives up on that answer after 5 s, so one the server sends later still lands, in a route too, and the same holds for an `equip` of an action). It is put back by itself once the bot stands, no window is open, no exclusive interrupt is held (auto-eat's included) and no action of the pathfinder's is in flight (that one for at most 5 s more): about 5 s after the drop did not come, or at once when `fallRecovery.mode` is `'off'`. If the server rejects a put-back click, the guard warns through the `logger` and does not click again; routes are refused until that hotbar slot holds something other than when the server said no (another item or count: a late confirmation, or you moved the item). The slot is checked on each physics tick with no window open, so a route asked for before the next such tick is still refused: wait one physics tick, with windows closed, after you move the item. Not refused if the slot already holds what the put-back brings (the staging was rejected too, or a resync) |
| `pf_leftover` | The pathfinder still coasts, brakes, holds sneak on a climbable or has a one-tick key to release after its own last goal. A coast, a brake and a one-tick key end by themselves on later ticks; a brake ends once the drift is gone and lets go of the sneak it pressed (not one someone else pressed through `bot.setControlState`, also while the brake held it down), and a brake in water also lets go of the jump it held. In flowing water the current keeps the bot drifting, so there the brake lasts until a movement key is pressed or the bot leaves the current. A climb hold lasts until sneak is released or the pathfinder's next goal. A jump the pathfinder pressed stays queued in mineflayer after the key is let go of (`setGoal(null)` on the tick of a jump), so a route asked for before the next physics tick is refused. The same holds for a jump `unstick` or `settle` pressed when mineflayer's tick waits timed out (physics stalled): routes are refused until physics runs again. A limit: mineflayer's `creative.flyTo()` moves the body without a simulation, and one that runs while such a jump is queued can hide it: a route can then be admitted with the jump still queued, and the bot jumps on its first tick. Wait one physics tick after a flight before asking for a route. |

The types are exported from the package: `RouteHost`, `RouteStepInfo`, `RouteRunResult`, `FollowRouteOptions`,
`RouteRefusedError` and `RouteRefusedCode`, `RouteAbortedError` and `RouteAbortReason`, and the event payloads
`RouteStartEvent`, `RouteStepEvent` and `RouteEndEvent`.

#### bot.pathfinder.dispose()

Stop any goal, end pending actions and interrupts, remove every listener and take `bot.pathfinder` off the bot. With a
route still open, the [auto-eat adapter](#auto-eat) takes no bite until that route has closed: no automatic one, also
from an adapter loaded after the dispose, and `eatNow()` resolves `false` without eating.

Replacing an instance on the same bot (a `dispose()`, then a new instance) is supported only once the old instance's
work has settled. After a dispose, before a new instance hosts a route: let the old instance's helpers, actions, stop
and clicks settle, let go of any key a failed wait left down that you do not mean to hold, and wait one physics tick.
Old work still running when the route opens can write into it. That is a known limit.

The new route-hosting instance checks part of this itself. It refuses routes with `pf_busy` until the old instance's
actions (also those run inside a `withInterrupt`) and fall recovery swap clicks have settled, and its helpers
(`settle`, `unstick`, `centreInCell`, `jumpOnce`) too if the old instance hosted routes. It does not see:

- helpers of an instance without route hosting, and the keys their cleanup lets go of when they end;
- the click inside `openBlock` of an `open` on an instance without route hosting, and a key such an instance's failed
  wait left down;
- a `stop()` still running when a `path_stop` listener disposes the instance and starts the new one: the old stop
  clears the keys after that listener returns, so start the new instance's route after an `await`;
- a jump the old instance pressed on its last tick, which mineflayer keeps queued until the next physics tick.

#### bot.pathfinder.isMoving(), isMining(), isBuilding()

`isMoving()` is true while a path is being followed, including while paused. `isMining()` and `isBuilding()` cover only
the path's own digs and doors.

#### bot.pathfinder.bestHarvestTool(block)

The inventory item that breaks `block` fastest, which can be any item, or `null` with an empty inventory. An empty
hand is not compared.

#### Recovery helpers

- `isStuck()`: the bot's hitbox is inside a solid block.
- `unstick()`: walk and jump to the nearest cell it can stand in. Clears the goal first.
- `settle()`: clear the goal and controls, unstick if needed, and wait until the bot stops drifting.
- `canStandAt(pos)`, `findEscape([radius])`, `findNearestOpenStandable([radius])`: find cells to stand in.
- `centreInCell(cell, [tolerance])`: centre the bot in a cell it has reached.
- `jumpOnce()`: jump once.

### Errors

`goto` rejects with an error whose `name` tells the cause:

| `err.name` | Meaning |
|---|---|
| `NoPath` | No route through the world the bot has loaded. Chunks it has not received count as blocked. `err.boundaryLimited`, `err.unloadedLimited` and `err.radiusLimited` are the final search's flags (see [`computePath`](#botpathfindercomputepathgoal-options)): all false means the goal is unreachable with this profile, the forbidden cost volumes (the profile's, the goal's and its check's avoids) as walls, and the entities and failed take-offs of that moment at their price. `err.result` is that search's result, with the partial path toward the closest point. |
| `Timeout` | No path was found within `thinkTimeout`. |
| `GoalChanged` | Another goal replaced this one, or `setGoal(null)` cleared it. A replacing goal stays. The same goal object installed again counts as another goal when either install gave `movements`, `costVolumes` or `checkPath`. |
| `PathStopped` | The goal was stopped. `err.reason` says why. |
| `AbortError` | The `signal` fired with no `Error` as its reason. With one, `goto` rejects with that error, so `AbortSignal.timeout()` gives a `TimeoutError`. |
| `InvalidMovements` | The `movements` option is not a `Movements` of this bot. A `TypeError` with `err.code` `'invalid_movements'`, raised before the goal changes. |
| `PathRejected` | The goal's `checkPath` ended it. `err.code` is `path_rejected` (a reject verdict, also after a `keep`), `path_replan_limit` (more replans than `maxPathReplans`), `path_check_failed` (the check threw; `err.cause` is what it threw) or `invalid_path_check_result` (it returned no valid verdict, or a promise). `err.reason` and `err.detail` are the verdict's, `err.path` the path it saw last and `err.rounds` the replans so far. See [Path check](#path-check). |
| `InvalidCostVolume` | `costVolumes` is not an array, or a volume in it (the option or the profile's) has no shape or several, a cost that is negative or not finite, a radius or height of 0 or less, or a box whose `max` is below its `min`. A `RangeError` with `err.code` `'invalid_cost_volume'`, `err.index` (its place in its list) and `err.id`, raised before the goal changes. `computePath` and `reachable` reject with it too, and `setMovements` and `setGoal` throw it for a profile whose list is bad. |

`PathStopped` reasons, also passed to the `path_stop` event:

| `reason` | Cause |
|---|---|
| `stop` | `stop()`, `stuckTimeout`, `executionTimeout`, or a goal that became invalid, such as a `GoalFollow` whose entity left |
| `low_health` | Health fell below `minHealth` |
| `death` | The bot died, with `stopOnDeath` on |
| `disconnected` | The connection ended |
| `disposed` | `dispose()` |
| `unsupported` | The `Movements` cannot be planned with |
| `volumes_failed` | A `costVolumes` function threw or returned a bad list, or the profile's list is bad. `err.cause` is what was thrown. |
| `path_rejected` | Only on `path_stop`: a `goto`'s `checkPath` ended the goal, and `goto` rejects with `PathRejected` instead. |

`path_stop` has three more: `aborted` (a `goto` signal), and `no_path` and `timeout` (a `goto` that failed with
`NoPath` or `Timeout`). The same outcome is spelled `NoPath` as an error name, `noPath` as a `computePath` status, and
`no_path` as a stop reason, following the conventions of each.

Actions have their own errors, listed under [Actions](#actions).

### Events

Emitted on the bot. `goal_reached`, `goal_updated`, `path_update`, `path_reset` and `path_stop` match
mineflayer-pathfinder.

Events only report what happened. To check, refuse or change an action, wrap it with
[`actions.wrap`](#actionswrapname-wrapper).

| Event | Arguments |
|---|---|
| `goal_reached` | `goal`. Emitted after the goal is cleared, so a listener can set the next one. A goal set with `setGoal(goal, true)` never emits it. |
| `goal_updated` | `goal`, `dynamic` |
| `path_update` | A result, as from `computePath`, with `status` also `'partial'` while a search is still running |
| `path_reset` | `reason`: why the path was dropped and planned again, such as `'block_updated'`, `'stuck'` or `'fall'`; `'replan'` from `replan()`, `'path_rejected'` when `checkPath` asked for a replan while a path was being walked |
| `path_stop` | `reason`, see above |
| `pathfinder:low_health` | `health`, `minHealth` |
| `pathfinder:fall_start` | `info`: an unplanned fall that will hurt. See [Fall recovery](#fall-recovery). |
| `pathfinder:fall_lethal` | `info`: this fall kills unless something changes |
| `pathfinder:fall_finish` | `outcome`: what the fall cost and what recovery did |
| `pathfinder:interrupt_requested` | `reason` |
| `pathfinder:paused` | `reasons` |
| `pathfinder:resumed` | `reason`, `pausedMs` |
| `pathfinder:dig_start` | `block` |
| `pathfinder:dig_finish` | `position` |
| `pathfinder:dig_aborted` | `position`, `why` |
| `pathfinder:dig_error` | `error`, a dig the path started that failed |
| `pathfinder:place_start`, `place_finish` | `position`, and the `item` or the placed block |
| `pathfinder:open_start`, `open_finish`, `open_retry` | `position`, and the window or the retry step and message |
| `pathfinder:activate` | `position`, `block` |
| `pathfinder:activate_error` | `error`, a door the path opened that did not respond |
| `pathfinder:route_start` | `{ route }`: a [route](#botpathfinderfollowroutehost-options) was admitted, with its number |
| `pathfinder:route_step` | `{ route, i, kind, phase, edge, ticks }`: `edge` is `start` (with the first tick's phase, `ticks` 0) or `end` (with the last tick's phase and the step's own ticks) |
| `pathfinder:route_end` | `{ route, ok, reason?, detail?, ticks }`: what `run` resolved, or `reason` `thrown` and the error's message when it threw; `ticks` counts the route's ticks with a step |
| `pathfinder:autoeat_start`, `autoeat_finish`, `autoeat_failed` | With the auto-eat adapter loaded. `autoeat_failed` passes the error. |

## Movements

What the bot may do. A new `Movements(bot)` walks, sprints and makes basic jumps like mineflayer-pathfinder, but does
not dig.

### movements.applyPreset(name)

Set the movement flags of a preset, and return the `Movements`. Other settings are left alone.

| Preset | |
|---|---|
| `'default'` | Walking, sprinting and basic straight jumps. |
| `'parkour'` | Adds every kind of jump, checked by simulating the player's physics: diagonal, long, up and down jumps, catches on ladders and in water, slime bounces, chained jumps, sprint-hopping, and run-ups for long gaps. |

### Settings

| Setting | Default | Meaning |
|---|---|---|
| `canDig` | `false` | Paths may break blocks, with the best tool. |
| `allowSprinting` | `true` | Sprint where it is safe. |
| `allowParkour` | `true` | Basic gap jumps. |
| `canOpenDoors` | `false` | Paths may go through doors and fence gates, opening them. The profile's `doors` and `openable` hold every wooden and copper door and every fence gate the bot's Minecraft version has, so newer families such as cherry, bamboo and pale oak are included. A door that has moved by itself is looked at again before each click, so one that a pressure plate or a player opened is not clicked shut, and one that shuts on the way is opened. An iron door is a way through while it stands open, or when a pressure plate in front of it or a button beside or above it opens it from the side the path comes from: the bot steps on the plate or presses the button, and waits. Its open panel has to fold away against something solid. Every search knows this, `computePath`, `getPathTo` and `reachable` too. An iron door that does not open within 1.5 s, or whose button cannot be pressed in three tries, is a wall from that side for that goal for two minutes, and `pathfinder:activate_error` tells. One that shuts around the bot sends it back to the plate or button first; the three queries, asked from in there, leave that step out. With `canDig`, a shut iron door that opens from one side only stays a wall to dig through. A profile that lists `iron_door` in `doors` clicks it like a wooden door. Levers and longer redstone wiring are not used. `canOpenIronDoors` limits which iron doors are used. Trapdoors are never opened as a path step. |
| `canOpenIronDoors` | `true` | Which iron doors `canOpenDoors` covers. `false`: none, the bot presses no button and steps on no plate to open one, and plans no step through one. A function `(door: Vec3) => boolean` decides per door from the position of its lower half, for example to use only the doors of your own base. It is asked at every search, while the bot is at the door and right before a button is pressed, so keep it quick. Anything but `true` means no, also when it throws or returns a promise, and it cannot set a goal or profile or start a search. When its answer changes during a walk, call `replan({ hold: true })`: only a button press asks again by itself. This limits what the bot opens, it does not close off a place: a path may cross a pressure plate that lies on its way, a shortcut or a parkour jump may pass a door that someone else left open, and `canDig` may dig a door like any wall. To keep the bot out, forbid the area with `costVolumes`. A profile that lists `iron_door` in `doors` does not ask it. |
| `closeDoorsBehind` | `false` | Close each door and gate the walk opened, once the bot is out of it. The bot stops for a moment, turns to the door, clicks it and walks on. A door it found open stays open, and one that redstone holds open is left to shut by itself. It leaves a door open too when its path comes back through it, when someone else stands in it, or when the goal is in the doorway itself. |
| `maxDropDown` | `4` | Longest drop a path may choose, unless it lands in water. As in mineflayer-pathfinder, a walk-off counts down to the block it lands on, so `4` means falling 3 blocks. A jump counts from feet to feet, so `4` allows landing 4 lower. Only the `parkour` preset's physics-checked jumps are bounded by fall damage instead. |
| `infiniteLiquidDropdownDistance` | `true` | Any drop into water is fine. |
| `maxClutchDropDown` | `0` | Deepest drop a path may plan with a water bucket, placed just before landing. Needs `fallRecovery.mode = 'recover'` and a usable bucket, and never in the Nether. See [Planned clutch drops](#planned-clutch-drops). |
| `clutchCost` | `3` | Cost of a clutch drop on top of its height, for the stop to take the water back. |
| `blocksToAvoid` | fire, cobweb, lava | A `Set` of block ids a path never enters. |
| `blocksCantBreak` | chest and unbreakable blocks | A `Set` of block ids a digging path leaves alone. |
| `costVolumes` | `[]` | [Cost volumes](#cost-volumes) of every search with this profile, painted before a goal's own. |
| `exclusionAreasStep`, `exclusionAreasBreak` | `[]` | Functions from a block to an extra cost for stepping on it or breaking it. A break cost of `100` or more forbids the break. `exclusionAreasStep` makes the search run on the main thread, and so does `exclusionAreasBreak` when `canDig` is on. To price or keep out of places, use `costVolumes` instead. |
| `useBubbleColumns` | `false` | Ride bubble columns up and down. |
| `parkourSafetyMargin` | `0.1` | Blocks of jump reach held back for timing and lag. |
| `digCost`, `liquidCost`, `entityCost` | `1` | Extra cost of digging, swimming and walking through entities. |
| `allowEntityDetection` | `true` | Make cells other entities stand in cost `entityCost` more per entity. |
| `allowCornerCut` | `true` | Steer straight across corners instead of along each node. |
| `allowStopSnap` | `true` | On stopping, cancel drift and centre the bot in its block, only where the centred hitbox is still carried and touches no block (a ladder's plate or a fence post beside it leaves the bot where it is). |

The flags behind the `parkour` preset, all off by default: `allowParkourExtended`, `allowParkourMomentum`,
`allowParkourPhysics`, `allowSprintHop`, `allowLowCeilingHop`, `allowRunUp`, `allowLandingRetire`, `allowHopIntoJump`,
`allowStrafe`. `allowParkourTight` (on) offers frame-perfect jumps at a higher cost. Each is described in
[src/movements.ts](../src/movements.ts).

## Cost volumes

A cost volume is a shape the planner prices or keeps out of. Give them on a profile (`movements.costVolumes`), per
goal (`goto(goal, { costVolumes })`) or per query (`computePath(goal, { costVolumes })`, `reachable`, `getPathFromTo`). They are
plain data, so the search stays on the worker and in wasm. Use them instead of `exclusionAreasStep`, whose callback
moves every search to the main thread.

```js
await bot.pathfinder.goto(new goals.GoalBlock(40, 64, 12), {
  costVolumes: [
    { cost: 'forbidden', box: { min: { x: 10, y: 60, z: 0 }, max: { x: 20, y: 70, z: 8 } }, id: 'base' },
    { cost: 'clear', box: { min: { x: 14, y: 64, z: 0 }, max: { x: 15, y: 65, z: 8 } } },
    { cost: 8, sphere: { center: zombie.position, radius: 4 } }
  ]
})
```

Each volume has a `cost`, one shape, and optionally `whenInside` and an `id` (reported by `InvalidCostVolume`):

| Shape | Cells |
|---|---|
| `box: { min, max }` | Every cell from `min` to `max`, both included. Coordinates are floored. |
| `sphere: { center, radius }` | Cells whose centre (x + 0.5, y + 0.5, z + 0.5) lies within `radius`. |
| `cylinder: { base, radius, height }` | Upright: cells whose centre lies within `radius` horizontally and that overlap `base.y` to `base.y + height`. |
| `capsule: { from, to, radius }` | A sphere swept from `from` to `to`, such as a mob's predicted track (same centre rule). |
| `cells: [{ x, y, z }, ...]` | These cells (floored). |

- A number from 0 to 255.99 is added once for every path node whose feet or head cell is inside, the larger of the two
  when both are. A plain step costs about 1, so `cost: 4` makes a cell worth a detour of about four steps. Costs and
  `whenInside` are kept in steps of 1/256, rounded to the nearest: `0.01` costs 3/256, and a cost under 1/512 is 0.
  A list that paints only zeros counts as no volumes for the search and the executor's gates; free motion stays off
  while the goal has any volume.
- `'forbidden'` keeps every node and every move out: no node stands there, and no walk, jump, drop or fall passes
  through it. A node on a block lower than a full one (a bottom slab, soul sand, farmland) stands with its feet in
  that block's cell, so a forbidden cell there keeps the node out too. A goal inside one has no path, so leave the goal's own room out or carve it free.
- `'clear'` frees the cells of volumes listed before it, forbidden ones included: a door or a passage through a
  forbidden room.
- Volumes are painted in order: the profile's (a goal's own `movements` when it gives one, else the installed
  profile), then the goal's, then the avoids its [path check](#path-check) asked for; for a query, the profile's,
  then the query's. A query never paints a running goal's volumes or avoids. Costs add up and stop at 255.99. A forbidden cell stays
  forbidden whatever cost comes later, until a `'clear'` frees it.
- A forbidden volume that holds the start of a search (the bot's feet or head cell) costs `whenInside` per node for that
  search instead (default `100`), so a bot standing in one can always walk out.

The walk keeps to the planned cells near volumes too: the path shortcut (`enablePathShortcut`) and the corner cut never
take a line that touches a priced or forbidden cell (nor does a new path's start skip to a node across one), the
executor's jump skips and sprint hops are not tried next to one (a hop's head rises about 3.05 blocks over its feet),
a back-off before a jump never backs into a volume cell the body does not touch at its last node, and free motion to
an entity (`allowFreeMotion`) is off while the goal has volumes. When a replan's volumes newly forbid cells that the
path still being walked goes through (a function returned a new list), the walk stops short of them until the new
path arrives (it checks feet to two above, a jump's headroom); a flight already under way still lands, and a goal
whose volume function failed in the air is not reached on the way down. A path cut short this way ends the goal only
where the goal itself holds. A path that arrives after the body was moved (a server correction) across a forbidden
cell from it is dropped, and the goal searches again from where the body is. A sprint hop refused next to a volume leaves
the step to the plain jump gates. The volumes take 2 bytes per snapshot cell and are painted on the main thread in
well under a millisecond for rooms and spheres.

Limits:

- Pad forbidden volumes by one cell. The planner checks the cells a body stands and moves in, not every edge of its
  hitbox: a diagonal step past a forbidden corner cell can bring the body up to about 0.37 blocks into that cell (the
  most measured, on both axes), and a vanilla jump's head rises about
  0.05 blocks into the third cell above its feet (more from a fence top).
- The worker's search for physics-checked hops (`allowParkourPhysics`, part of the `parkour` preset) is off while a
  volume paints a non-zero cell in the search's box, since those flights are not checked against the volumes. Planner
  jumps are still searched and checked.
- The fall recovery and the wedge escape (a nudge back when the body is stuck) do not look at the volumes.
- A cost is a price, not a ban: even `100` or `255` can be paid when the detour is longer. Use `'forbidden'` to ban.

## Path check

`goto(goal, { checkPath })` lets your code judge each path before the bot walks it: a route scorer for mobs, lava or
anything the planner's costs do not model. The check is called with the path (its nodes, read-only) and an `info`
object, and returns a verdict at once.

```js
await bot.pathfinder.goto(goal, {
  checkPath: (path, info) => {
    const bad = path.findIndex(n => danger(n.x, n.y, n.z))
    if (bad < 0) return { action: 'accept' }
    if (info.round < 2) {
      const n = path[bad]
      return { action: 'replan', reason: 'mob', avoid: [{ cost: 'forbidden', sphere: { center: n, radius: 3 } }] }
    }
    return { action: 'reject', reason: 'no safe path', keep: bad }
  }
})
```

It sees every path of the goal: the first, each replacement after a replan, each part a search streams while it is
still running (`info.final` false), and with `bestEffort` each walk toward the closest point (`info.status` `'noPath'`).
A search that finds no path without `bestEffort`, or runs out of time, is not checked: `goto` rejects with `NoPath` or
`Timeout` as before, and its partial path is not walked, not even to finish a fall; nor is the goal reached on the
way down. Empty paths (the bot already at the goal) are not checked. `computePath`, `reachable`, `getPathFromTo` and
`setGoal` never run it, and their searches never see its avoids.

`info`: `goal`, `movements` (the profile the path was planned with), `from` (the search's start cell), `final`,
`status` (`'success'`, `'partial'` or `'noPath'`), `round` (replans so far), and the search's `boundaryLimited`,
`unloadedLimited` and `radiusLimited`.

Verdicts:

- `{ action: 'accept' }`: walk it.
- `{ action: 'reject', reason, detail? }`: a streamed part is not walked and the search goes on; its final path is
  checked again. A final path ends the goal: `goto` rejects with `PathRejected` (`path_rejected`) and `path_stop`
  says `path_rejected`. A path the bot was already walking (a replan's old path, or an accepted part) is walked until
  the body is supported, like any failed goal; a bot in the air lands first.
- `{ action: 'reject', reason, keep: n }` on a final path: walk its first `n` nodes, then end the goal there. `goto`
  then rejects with `PathRejected` (`path_rejected`), or resolves with `bestEffort`, in the tick the last kept node is
  reached. A kept path that reaches the goal is a plain arrival. No search runs while it is walked; if the path is
  dropped or replanned on the way (a block change, a correction, `replan()`), the goal searches again and the check
  decides anew. On a streamed part `keep` is a plain reject. A flight under way is not cut: if its landing lies past
  the kept nodes, the bot lands first and goes on from there as with any new path that leaves out its landing. The
  same holds for a final path that leaves out a streamed leg already walked: that path is dropped with its `keep`, and
  the goal searches again.
- `{ action: 'replan', avoid, reason, detail? }`: search again with the [cost volumes](#cost-volumes) in `avoid`
  added to the goal's, after its own, for the rest of the goal. The bot walks the path it already has meanwhile (with
  `keepPathDuringRecompute`), stopping at once short of cells the new volumes forbid, or waits if it has none. `avoid` must be a
  non-empty valid list. After `maxPathReplans` replans the next one fails the goal with `path_replan_limit`.

The end of a checked path counts as an arrival only if the bot stands in the goal there (a path cut short by `keep` or
by a replan ends short of it).

A check that throws fails the goal with `path_check_failed`. A return that is no valid verdict (`undefined`, an
unknown action, a missing `reason`, a bad `keep` or `avoid`) fails it with `invalid_path_check_result`, and so does a
promise: the check must decide synchronously, and a promise's rejection is swallowed. A check may call `stop()`,
`goto()`, `setGoal()` or `replan()`; then its verdict is ignored and what it called wins. Once `stop()` is asked for,
no later path of the goal is checked or walked. A rejected or replanned path
changes nothing the bot is doing: a flight under way still lands on the path it was flying. A deep slime bounce
already under way keeps its path: results that arrive during it are dropped unchecked, as they are without a check.

The check runs on the main thread for every streamed part, so keep it fast. `bestEffort` walks count toward
`maxBestEffortLegs` only when accepted. Free motion to an entity (`allowFreeMotion`) is off while the goal has a check,
since it walks no planned path. While such a goal waits for a path on the ground (after a reset, or with nothing
accepted yet) the bot lets go of its movement keys at once instead of walking on as it otherwise does during a replan.
`err.path` is a copy of the nodes the check saw, so the bot walking them does not change it.

## Goals

From `goals`:

| Goal | Reached when the bot |
|---|---|
| `GoalBlock(x, y, z)` | Stands in that block. |
| `GoalNear(x, y, z, range)` | Is within `range` of it. |
| `GoalXZ(x, z)`, `GoalNearXZ(x, z, range)` | Reaches that column, or comes within `range` of it. |
| `GoalY(y)` | Is at that height. |
| `GoalGetToBlock(x, y, z)` | Stands next to it. |
| `GoalLookAtBlock(pos, bot.world, { reach })` | Can see a face of it within reach. |
| `GoalBreakBlock(x, y, z, bot, { reach })` | Can break it from there. |
| `GoalPlaceBlock(pos, bot.world, options)` | Can place a block there. |
| `GoalFollow(entity, range)` | Is within `range` of the entity. Use with `setGoal(goal, true)`. It ends when the entity is no longer valid. |
| `GoalInvert(goal)` | Has left the other goal. |
| `GoalCompositeAny(goals)`, `GoalCompositeAll(goals)` | Meets any, or all, of them. |

A subclass of `Goal` works too, but searches on the main thread: see [Where the search runs](#where-the-search-runs).

## Actions

`bot.pathfinder.dig`, `place`, `open` and `activate` queue one at a time, take the bot with an
[interrupt](#interrupts) while they act, and walk into range first. Walking replaces the current goal, so a `goto` in
progress rejects with `GoalChanged`.

Options common to all four:

- `approach` (default `true`): walk into range. `false` throws `OutOfReach` instead.
- `reach`, `retries`, `timeout`: defaults from `actions.config`. For `open`, `retries` caps the escalation steps,
  four by default. `activate` has no `timeout`.
- `signal`: cancels the action. `stop()` only cancels it during its walk into range, with `ActionAborted`.

`dig` also takes `equipTool` (default `true`), `requireGrounded` (default `true`) and `pacing`. `place` takes `item`,
`faces`, `sneak`, `requireOpenable`, `requireGrounded`, `settleTicks` and `pacing`. `open` takes `windowTimeout`,
`closeStale` and `reuse`. `activate` takes `sneak` and `settle`.

What each checks:

| | Aim | Standing still | After a server position correction | Afterwards |
|---|---|---|---|---|
| `dig` | The cursor must be on a face | Waits up to a second, then refuses while airborne | Refuses during `forcedMoveGrace` | The block must be gone a few ticks later |
| `place` | Line of sight to the supporting face | Waits up to a second | Refuses during `forcedMoveGrace` | The block, or the one the item makes, must be there |
| `open` | Best effort | Not checked | Waits 8 ticks | A window must open |
| `activate` | Best effort | Not checked | Not checked | Nothing: check the block yourself |

`place` prefers a support it can reach and see. For a shulker box it also skips supports whose opposite side is
blocked, so the box can still open: `requireOpenable` turns this on or off for any block. Items that place a block of
another name, such as a torch on a wall, redstone or seeds, are recognised. Against a block a click would open or use
(a chest, a door, a trapdoor of any wood or copper, a lectern, a crafter) `place` sneaks, unless `sneak: false`.

### Action errors

| `err.name` | Meaning |
|---|---|
| `OutOfReach` | Too far, with `approach: false`. |
| `Unreachable` | No path to a spot within reach. |
| `Occluded` | No clear line to a face. |
| `NoTarget` | The chunk is not loaded, or the cell holds another block than the one asked for. A `dig` whose block is already gone resolves. |
| `MissingItem` | Nothing to place. |
| `DigFailed`, `PlaceFailed`, `OpenFailed`, `ActivateFailed` | Every attempt failed, or the `timeout` ran out. `place` also fails at once when the cell holds another block, the bot stands in it, or no face can support it. |
| `ActionAborted` | The `signal` fired, the walk was ended by something else, the bot disconnected, or `dispose()`. |

`err.refused === true` means the action stopped before acting, and moving and retrying is reasonable. Errors from
mineflayer itself, or from your own overrides, come through unchanged.

### actions.config

Change its fields. The actions keep this object, so replacing it has no effect.

| Field | Default | Meaning |
|---|---|---|
| `reach` | `4.5` | Interaction range. |
| `retries` | `3` | Attempts for `dig`, `place` and `activate`. `open` escalates through up to four steps: as is, re-aim, a jump, a walk closer. |
| `timeout` | `30000` | Ms after which `dig`, `place` and `open` start no new attempt, counted from when they start acting, after their turn and their walk into range. `0` removes the cap. |
| `pacing` | `'default'` | Spacing between breaks and placements: `'none'`, `'default'` or `'drill'`. Use `'none'` on a server you control. |
| `windowTimeout` | `3000` | Ms to wait for a window. |
| `forcedMoveGrace` | `800` | Ms after a position correction during which `dig` and `place` refuse to click. |

### actions.wrap(name, wrapper)

Layer your own code over `'dig'`, `'place'`, `'open'`, `'activate'` or `'equip'`, keeping the built-in checks. Returns a
function that removes the layer, in any order. The path's own digs and doors go through the same table.

```js
const unwrap = bot.pathfinder.actions.wrap('dig', (next) => async (block, options) => {
  if (protectedRegion.contains(block.position)) throw new Error('not here') // your own check runs first
  return await next(block, options) // then the normal dig
})

unwrap() // removes this layer again
```

### Replacing an action

If you have your own implementation that should not use any of the built-in behaviour, assign it instead of wrapping:

```js
const builtIn = bot.pathfinder.actions.dig     // keep it to restore later

bot.pathfinder.actions.dig = async (block, options) => {
  await myOwnDig(block)                        // runs instead of the built-in dig, also for the path's own digs
}

bot.pathfinder.actions.dig = builtIn           // back to normal
```

Your function then does everything itself: the built-in reach check, aiming, retries and the check that the block is
really gone no longer run, and any layer another plugin added with `wrap` is discarded. Use `wrap` when you only want to
add a check or run code around the normal action.

### Calling actions from your own code

An action called inside another action, or inside your own `withInterrupt`, runs at once instead of queueing behind the
hold its caller already has. Inside another action it can still walk into range: the outer hold is released for the
walk and taken back after it. Inside your own `withInterrupt` it cannot, so expect `OutOfReach` when the block is too
far. Holding a handle
from `interrupt()` instead, call `bot.pathfinder.actions.dig` and the others directly: they take no hold of their own.

## Interrupts

```js
await bot.pathfinder.withInterrupt('totem', () => bot.equip(totem, 'off-hand'))

const handle = await bot.pathfinder.interrupt('pvp', { force: true })
// ... drive the bot yourself ...
handle.release()
```

A request waits for a safe moment: on the ground, in water or on a ladder, not mid-jump or mid-dig. The path is kept,
no `goto` rejects, and the walk resumes from the same node on release. Requests are exclusive and served in order.

- `timeout` (default `5000`): how long to wait for a safe moment. **When it runs out, the request is granted anyway**,
  even mid-jump. `0` waits as long as it takes.
- `force`: take the bot on the next tick, without waiting.
- `exclusive` (default `true`): `false` is for an observer that only needs the bot to stand still, and can share.
- `signal`: cancels a request still waiting. A request whose `timeout` ran out behind it is then granted by a timer,
  without waiting for a physics tick.

No option overrides another exclusive holder, so the wait can be longer than `timeout`. Nor does any override an open
[route](#botpathfinderfollowroutehost-options): every request, `force` and an expired `timeout` included, waits for
it to end. A dig or door the path had
started is abandoned when a request is granted in its middle.

While an exclusive request is held, every control is yours: the executor releases its keys and writes none until the
release, not even jump in water. With no goal at all, the executor also leaves the controls alone, apart from braking
its own last stop until the bot is still or something else presses a movement key. When the brake ends it lets go of
a sneak only if it pressed it and nobody pressed it since through `bot.setControlState` (or `bot.controlState.sneak`),
also while it was down. While it brakes, the brake can let go of your sneak if only an unsneaking key keeps the bot on
its support, as in 0.2.0. A sneak let go of and pressed again by a wrapper, as a screen that gives the keys back as it
closes, counts as pressed: it stays down. To see those presses the plugin wraps `bot.setControlState` until
`dispose()`, which puts it back if nothing wrapped it since; else it passes everything on, and the next instance takes
it off if it finds it on top. A `dispose()` while the brake still brakes lets go of its forward or back key, and leaves
its sneak down unless the bot is still: the drift could carry the bot off an edge.

## Fall recovery

The pathfinder counts every fall the way the server does, also with no goal set. When the bot falls in a way the path
did not plan, and the landing will hurt, it predicts where it lands and what that costs. Planned drops and jumps are
not reported, unless the bot ends up well below where the path meant to land. These count as unplanned:

- `knockback`: a hit or a push from the server.
- `explosion`: an explosion, a wind charge included.
- `airborne`: falling while the path is not driving, such as with no goal or during your own interrupt.
- `missed_landing`: a planned flight that ended up well below the path.

```js
bot.pathfinder.fallRecovery.mode = 'recover'
bot.on('pathfinder:fall_start', (info) => console.log(`falling ${info.cause}, plan: ${info.plan.kind}`))
bot.on('pathfinder:fall_lethal', (info) => console.log(`no way out, ${info.ticksToImpact} ticks left`))
bot.on('pathfinder:fall_finish', (o) => console.log(`lost ${o.damage} health`))
```

### Modes

| `mode` | |
|---|---|
| `'observe'` (default) | Reports the fall and writes nothing. `info.plan` says what `'recover'` would do, with `executed: false`. |
| `'recover'` | Also steers in the air toward the cheapest landing it can reach (water, a higher block, slime, hay), and uses a fall breaker from the inventory just before landing. It takes the controls from the path and from the auto-eat adapter, and hands them back on landing. An exclusive interrupt of your own keeps its controls: recovery then only reports. |
| `'off'` | Nothing. A bucket already staged for a planned clutch drop is put back on the first tick the bot stands, with no exclusive interrupt held (auto-eat's included), no action of the pathfinder's in flight (that one for at most 5 s) and no window open, once the server has confirmed the staging click (1.16.5 and older wait for it, at most 5 s, and never click back a staging that did not land, as far as item names tell: two items of the same name, such as fish buckets of different fish, can trade places). See [clutch drops](#planned-clutch-drops). |

In `'recover'` mode a recovery ends a `dig`, `place`, `open` or `activate` in progress with an abort error, and the
path is planned again from where the bot landed (`path_reset`, reason `'fall'`).

### What breaks a fall

| Kind | Items (`defaultFallItems`) | Cost | How |
|---|---|---|---|
| `water` | water bucket | 0.5 | Poured on the landing block. Taken back after the landing. Not in the Nether. |
| `water` | cod, salmon, pufferfish, tropical fish, axolotl and tadpole buckets | 4 | The same; the fish stays behind. |
| `cobweb` | cobweb | 2 | Placed on the landing block. |
| `cushion` | hay bale | 3 | Placed on the landing block. The bot lands on it and takes a fifth of the damage. |

An item is only used when it saves more health than its cost, so a 1-point fall does not spend a hay bale. With several,
the bot picks the one that leaves it the most health, counting the chance that a one-tick window is missed. It can use
two: hay on leaves (where water would soak in), then water on the hay.

Hotbar and offhand items are used directly. An item in the main inventory is swapped into the held hotbar slot with one
click while falling, and swapped back after; with a container window open, only the hotbar and offhand are used. If a
window is open when the recovery ends, there is no swap back: the item stays in the hotbar. A totem in the hotbar is
held when no plan survives (`equipTotem`).

### Options

```js
const fr = bot.pathfinder.fallRecovery
fr.mode = 'recover'
fr.pickUpWater = true        // take the water back after a bucket clutch
fr.equipTotem = true         // hold a hotbar totem when no plan survives
// Which items do what. Order matters only between rules that match the same item.
fr.items = [
  ...defaultFallItems,
  { kind: 'water', match: (item) => item.customName === 'Clutch', cost: 0 },
  { kind: 'cushion', match: 'hay_block', cost: 1000 }  // hay only when nothing else helps
]
// Which items recovery may spend. Default: the whole inventory.
fr.inventory = (bot) => myOwnedSlots().map(slot => bot.inventory.slots[slot])
```

`match` takes an item name, a list of names, an item id, or a function of the item. A function that throws counts as no
match, and an `inventory` function that throws leaves nothing to use. Both are called on every tick of a fall, so keep
them fast and synchronous.

`choose(options, info)` (experimental) is called once per fall with the best plan and the plan of doing nothing. Return
one of them, `null` for no item and no steering, or `undefined` for the default.

### Events

`pathfinder:fall_start` and `pathfinder:fall_lethal` pass a `FallInfo`:

| Field | |
|---|---|
| `id` | The fall's number. |
| `cause` | See above. |
| `fallDistance` | Blocks fallen so far. |
| `ticksToImpact` | Ticks until the predicted landing. |
| `unaided` | The landing if nothing is done: `landing` (position and medium), `loss`, `healthAfter`. |
| `plan` | The chosen plan: `kind` (`'none'`, `'steer'`, `'clutch'` or `'totem'`), `item`, `landing`, `loss`, `healthAfter`, `windowTicks`, and `failLoss`, the cost if the item use fails. |
| `executed` | `false` in `'observe'` mode. |
| `health`, `minHealth`, `breachesMinHealth` | |
| `lethal` | The landing kills: no known plan survives, or in `'observe'` mode the fall itself. A later tick can still find a way out. |

`pathfinder:fall_start` fires once per fall, when the landing is predicted to cost health. `pathfinder:fall_lethal`
fires once, as soon as no plan survives, usually well before the landing. `pathfinder:fall_finish` passes a
`FallOutcome`: `damage` (health lost from the start of the fall until shortly after landing), `health`, `clutched`,
`pickedUp`, the `plan`, and `aborted` when the fall ended by `'death'`, `'teleport'`, `'disconnect'`, `'disposed'` or
`'mode_off'`.

`fall_lethal` usually comes well before the landing (`ticksToImpact`), so your own code has time to act, for example
to let someone else save the bot.

### Planned clutch drops

With `movements.maxClutchDropDown` set, a path may plan a drop deeper than `maxDropDown` onto a plain full block, and
land it by placing water just before touchdown:

```js
bot.pathfinder.fallRecovery.mode = 'recover'
const movements = new Movements(bot)
movements.maxClutchDropDown = 40
bot.pathfinder.setMovements(movements)
```

Such a drop is only planned with a usable water-type bucket (through `items` and `inventory`), in `'recover'` mode, from
solid ground, and outside the Nether. The drop costs its height plus `clutchCost`, so a staircase still wins unless the
drop saves real distance. The executor puts the bucket in hand before stepping off, places the water, and takes it back
before walking on. A bucket put in hand for a drop that does not follow goes back about 5 s later, or at once in `'off'`
mode, once the bot stands, no window is open and no exclusive interrupt is held (auto-eat's and the pathfinder's own
actions' included). An action of the pathfinder's in flight holds it back too, but at most 5 s more, so actions run back
to back cannot keep the bucket in hand for good. Without route hosting, the click mineflayer's `openBlock` starts for an
`open` is not counted, so the put-back does not wait for one an aborted `open` left running, as before. The slot held
before is selected again only if staging selected another and that one is still selected. The bucket goes back only
while it, or the bucket it emptied into, is still in that hotbar slot and the slot it came from is empty (an equip took the
displaced item to a free hotbar slot) or still holds the item it displaced (by name); otherwise it stays where it is. Staging sends no second click while
one of fall recovery's is unanswered (1.16.5 and older), since two can cancel out; a click sent again after the server
refused one, or after mineflayer gave up on it (5 s), is put back from its own slots. A click given up on can still land
later. A bucket staging already put in the hand is used, even with another earlier in the inventory. A partial path never ends past such a drop. The planner cannot tell a full block that
holds water (leaves, a top slab) from stone, so a drop onto one is planned, then refused before stepping off
(`path_reset`, reason `'clutch_unfit'`), and the path is planned again without that landing.

A failed clutch takes the whole fall. That can happen with a lag spike, an anticheat that rejects the placement, or a
mob in the landing cell. `minHealth` does not limit these drops; set `maxClutchDropDown` to what you are willing to risk.

### Health and the health floor

- With no `minHealth`, unplanned falls still use breakers whenever that saves health, and `fall_lethal` reports a fall
  that kills.
- With `minHealth` set, recovery behaves the same: it always takes the landing that costs least. `breachesMinHealth`
  says the plan lands below the floor, and the goal then stops with `low_health` once the bot is on the ground.
- Planned drops (not clutch drops) stay limited to what health above the floor can pay for, as before.

The pathfinder does not wait to regenerate before a drop. Natural regeneration is 1 health every 4 seconds at 18 food or
more, only faster while saturation lasts, and none below 18, so a route that waits for health is rarely faster than one
that goes around. When the only way down needs health the bot does not have, `goto` rejects with `NoPath`. To wait
instead, catch it, wait for `health`, and call `goto` again.

### Limits

- Water timing depends on the connection staying in order, not on its speed: the water packet goes out right after the
  movement packet it is judged from. A server correction mid-fall makes the fall distance uncertain, and recovery then
  assumes the worst.
- Slime, powder snow, beds, ladders and vines in the world are used as landings when steering, but not placed.
- Water in a cell that holds water itself (leaves, slabs, stairs, fences) soaks in, so buckets are not used on those.
- A block that opens or reacts to a click (chests, doors, beds) is never used to place against.

## Auto-eat

An adapter for [mineflayer-auto-eat](https://github.com/linkle69/mineflayer-auto-eat), which eats through an
interrupt so it never happens mid-jump:

```js
import { pathfinder, autoEatIntegration } from 'bulba-pathfinder'
import { loader as autoEat } from 'mineflayer-auto-eat'

bot.loadPlugin(pathfinder)
bot.loadPlugin(autoEat)
bot.loadPlugin(autoEatIntegration({ startAt: 16 }))
```

Options: `startAt` (food level, default `16`), `healthBelow` (also eat at or below this health, default `0`, off),
`checkEveryTicks` (default `20`), `waitForSafe` (ms to wait for a safe moment before eating anyway, default `10000`,
`0` waits as long as it takes), `skipWhenWindowOpen` (default `true`), `eatOptions`, `reason`.

`bot.pathfinderAutoEat` has `eatNow()`, `suspend()`, `resume()` and `detach()`. `eatNow()` resolves `false` when it did
not eat.

## Where the search runs

The search runs on the worker thread unless it has to call your code, which the worker cannot. It runs on the main
thread, in `tickTimeout` slices, for a custom `Goal` subclass, with `exclusionAreasStep` (cost volumes do not need
it), with `canDig` and `exclusionAreasBreak` together, with `useWorkerThreads: false`, or after the worker has failed.
That search finds fewer parkour routes: the physics-checked jumps are only searched for on the worker.

Taking the snapshot of the world always happens on the main thread. Its size is bounded by `maxSnapshotCells`.

## The physics patch

The prismarine-physics that mineflayer uses differs from the game in two places: it does not climb nether and cave
vines, and from 1.21 a jump should keep its faster upward speed, so that a jump held on a slime rebound keeps the
rebound. The pathfinder detects what your copy does, leaves those vines out of its paths and simulates the jump the bot
will actually make. Installing the package changes nothing in other packages.

`npx bulba-pathfinder-patch-physics` edits prismarine-physics in your `node_modules` to match the game. It is safe to run
again. An install can replace the file, so add it as a `postinstall` script to keep it:

```json
{ "scripts": { "postinstall": "bulba-pathfinder-patch-physics" } }
```

## Differences from mineflayer-pathfinder

| Here | mineflayer-pathfinder |
|---|---|
| `canDig` defaults to `false` | Digs by default |
| No block placement in paths: `allow1by1towers` and `scafoldingBlocks` are ignored, and `isBuilding()` is only true at doors | Builds towers and bridges |
| A failed `goto` ends its goal | Rejects and keeps walking the partial path |
| An unreachable goal rejects `NoPath` even when the path is empty | Resolves, as if the bot had arrived |
| The goal ends when the bot dies, unless `stopOnDeath = false` | Walks back after respawning |
| `stop()` while idle does nothing | Latches a flag that stops your next goal |
| `goal_reached` fires after the goal is cleared | Fires before, so a listener's next goal can be wiped |
| `GoalFollow` ends when its entity is no longer valid | Keeps walking to where it was |
| `GoalLookAtBlock` measures reach from the eye | Measures from the feet, and misses blocks above the bot |
| Nether and cave vines are climbed when the physics can | Not climbed |
| `getPathFromTo` needs a real start position | Also accepts `null` |
| No per-move generators such as `getMoveForward` | Available |

Costs for the moves both have follow the same model, and the tests check paths against mineflayer-pathfinder's.

Uninstall mineflayer-pathfinder when you switch: both declare `bot.pathfinder`, and with both in a TypeScript program
the type depends on which loads first.

## Limits

- No breath budget or flowing-water model, so a planned swim can be abandoned part way.
- No vertical moves in water, and no block placement in paths.
- The physics simulation is calibrated to prismarine-physics 1.11.
- Raced live only on Paper 1.21.11. The unit tests use world data from Minecraft 1.8.9 to 1.21.1.
