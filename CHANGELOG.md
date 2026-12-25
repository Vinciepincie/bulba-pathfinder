# Changelog

This project follows [semantic versioning](https://semver.org/). Before 1.0, a minor version can break the API.
`bulba-pathfinder/internals` and `PF_*` environment variables carry no stability promise at any version.

## Unreleased

### Added

- `movements.closeDoorsBehind` (off by default): the bot closes each door and gate its walk opened, once it is out of it.
  A door it found open stays open.
- Iron doors, with `canOpenDoors`: a path goes through one that stands open, or that a pressure plate in front of it or
  a button beside or above it opens. The bot steps on the plate or presses the button. All other iron doors stay walls. `computePath`,
  `getPathTo` and `reachable` follow the same rules. `movements.canOpenIronDoors` limits which ones the bot opens: `false` for
  none, or a function that gets the door's position and says yes or no.
- Route hosting, opt-in with `createPathfinder({ routeHosting: true, hitboxPrecisionFix: false, useWorkerThreads: false })`
  (route hosting needs the other two off): `bot.pathfinder.followRoute(host)` stands
  aside while your own code drives the bot, for example step programs run in your own physics wrapper. While the route
  is open the pathfinder writes no key, look, velocity, position, inventory or hotbar slot, plans nothing, keeps fall
  recovery out, holds back interrupts and its own `dig`, `place`, `open` and `activate`, and refuses its own
  goals and helpers with `RouteRefused` (`route_active`). `stop()`, `dispose()` and a disconnect end the route
  through its `AbortSignal`.
  - A route the pathfinder cannot stand aside for now is refused before anything opens, with a `RouteRefused` error
    whose `code` says why: `route_hosting_off`, `route_active`, `ended`, `aborted`, `pf_busy`,
    `interrupt_held`, `interrupt_wanted`, `fall_active`, `fall_staged` or `pf_leftover`.
  - A `dig` given up on (aborted or timed out) keeps routes refused (`pf_busy`) while its mineflayer call still runs,
    but at most 5 s after the dig's own timeout, since a dig whose chunk unloads never settles. A limit: a `bot.dig`
    wrapper that writes more than 5 s after the pathfinder's dig gave up is not covered.
  - Each admitted route gets the instance's next number (1, 2, 3, never reused; a refusal takes none). `run` gets it
    as its second argument, and `bot.pathfinder.openRoute` reads the open route's number or `null`.
  - Events `pathfinder:route_start`, `pathfinder:route_step` and `pathfinder:route_end`, each with its route's
    number, told on a microtask after the ticks they come from. A listener that throws is warned about.
  - `bot.pathfinder.routeHosting` tells whether an instance allows it.
  - Replacing an instance on the same bot (a `dispose()`, then a new instance) is supported only once the old
    instance's work has settled: let its helpers, actions, stop and clicks settle, and let go of keys a failed wait
    left down, before a new instance hosts a route. A new route-hosting instance refuses routes (`pf_busy`) while the
    old instance's actions and fall recovery swap clicks still run, and its helpers if it hosted routes. It does not
    see helpers of an instance without route hosting, or a `stop()` still running when a `path_stop` listener
    replaces the instance.
  - On a route-hosting instance a pause writes nothing unless the pathfinder has something of its own to stop, and a
    brake in water ends once the drift is gone (in a current, once a movement key is pressed).
  - Types `RouteHost`, `RouteStepInfo`, `RouteRunResult`, `FollowRouteOptions`, `RouteRefusedError`,
    `RouteRefusedCode`, `RouteAbortedError`, `RouteAbortReason`, `RouteStartEvent`, `RouteStepEvent` and
    `RouteEndEvent`.

  Without the option nothing changes, apart from the clutch put-back, stop brake sneak and interrupt entries under
  Changed and Fixed, which apply to every instance.
- Honest no-path results. `computePath` results and `path_update` results carry `boundaryLimited` (the search reached
  the edge of its box), `unloadedLimited` (it touched a chunk next to an unloaded one) and `radiusLimited`
  (`searchRadius` pruned moves), all from the final attempt after any larger boxes. With a `noPath` status and all three
  false the goal is unreachable with that profile at that moment: forbidden cost volumes of the search are walls, and
  entities and take-offs failed in the last two minutes are priced (`entityCost`) as they were then, so it can become
  reachable later. The `NoPath` error of `goto` carries the same three flags and
  `result`, the final search's result with its partial path. Type `NoPathError`.
- A movement profile per goal: `goto(goal, { movements })` plans and walks that goal with its own `Movements`, through
  replans, execution and fall recovery, and leaves the installed profile alone. The installed one drives again when
  the goal ends (arrival, any stop, a replacing goal, or the landing after a failed `goto`). `setMovements` during
  such a goal changes only the default, with no `path_reset`. `bot.pathfinder.activeMovements` reads the profile in
  effect, and `bot.pathfinder.movements` stays the installed one. A profile of another bot rejects with
  `InvalidMovements` (a `TypeError`, `code` `'invalid_movements'`) before the goal changes. Type
  `InvalidMovementsError`.

  `computePath` and `reachable` with no `movements` plan with the installed profile, never a running goal's own. A goal object that
  is installed again with another profile counts as a new goal: the earlier `goto` rejects with `GoalChanged`. Two
  `goto` calls without the option still share one goal object as before. `goto` still installs its goal through
  `bot.pathfinder.setGoal`, so a wrapper of it sees every goal; the goal's own options go with it when the original
  `setGoal` installs that same goal object while the `goto` is pending, also when a wrapper calls through later.
  Through a wrapper, a stop pending for the old goal and flushed by the install no longer rejects the new `goto`, a
  `goto` aborted inside the wrapper stops the goal the wrapper then installs, and a wrapper that throws after calling
  through stops the goal.
- Cost volumes: shapes (box, sphere, cylinder, capsule, a list of cells) the planner prices or keeps out of, given
  on a profile (`movements.costVolumes`), per goal (`goto(goal, { costVolumes })`, a list or a function called before
  every search of the goal) or per query (`computePath`, `reachable`, `getPathFromTo`). A number is added once per path node in the
  volume, `'forbidden'` keeps every node and move out (walks, jumps, drops and falls), and `'clear'` frees the cells
  of earlier volumes, for a passage through a forbidden room. A bot standing in a forbidden volume walks out at its
  `whenInside` price. Volumes are data, so the search stays on the worker and in wasm, unlike `exclusionAreasStep`.
  The path shortcut and the corner cut never take a line across a priced or forbidden cell, jump skips and sprint hops
  are not tried next to one, a back-off before a jump never backs into one, and free motion to an entity is off while
  the goal has volumes. A replan whose volumes newly forbid cells on the path still being walked stops the walk short
  of them until the new path arrives. The worker's physics hop search is off while a volume paints a cell in the
  search's box. A bad list rejects with `InvalidCostVolume` (a `RangeError`, `code` `'invalid_cost_volume'`, with
  `index` and `id`) before the goal changes; a volume function that throws stops the goal with `PathStopped`, reason
  `volumes_failed`, and the thrown value as `cause` (in the air, `goto` rejects at once and the goal ends once the bot
  lands). `computePath` and `reachable` reject with `InvalidCostVolume` for a bad list of their own or of their
  profile, and `setMovements` and `setGoal` throw it for a profile whose list is bad. A query never paints a running
  goal's volumes. Two `goto` calls of
  one goal object share it only when neither gives `movements` or `costVolumes`. The `onNoPath` dump has the search's
  `volume` grid. Types `CostVolume`, `CostVolumes`, `CostVolumeShape`, `XYZ` and `InvalidCostVolumeError`. Without
  volumes nothing changes.
- A path check per goal: `goto(goal, { checkPath })` calls a synchronous function with every path of the goal before
  the bot walks it (the first, each replacement, each streamed part, and each `bestEffort` walk toward the closest
  point). It accepts the path, rejects it, keeps only its first nodes (`keep: n`, then the goal ends), or asks for a
  replan with cost volumes to avoid, which are added to the goal's for the rest of the goal. A rejected streamed part
  is not walked while the search goes on. A rejected final path ends the goal once the body is supported: `goto`
  rejects with `PathRejected` (`code` `path_rejected`) and `path_stop` says `path_rejected`. More replans than
  `maxPathReplans` (default 3) fail with `path_replan_limit`, a check that throws with `path_check_failed`, and a
  return that is no valid verdict, a promise included, with `invalid_path_check_result`. A path the check does not
  take changes nothing the bot is doing, so a flight under way still lands. A check that calls `stop`, `goto` or
  `setGoal` has its verdict ignored. Free motion to an entity is off while the goal has a check,
  and while such a goal waits for a path on the ground the bot does not walk on. A failed search's path (`NoPath`,
  `Timeout`) is not walked. `bestEffort` walks count toward `maxBestEffortLegs` only when accepted.
  `computePath` and `reachable` never run it, nor see its avoids. Two `goto` calls of one goal object share it only when neither gives a check either.
  Types `PathCheck`, `PathCheckInfo`, `PathVerdict`, `PathRejectedCode` and `PathRejectedError`. Without the option
  nothing changes.
- `bot.pathfinder.replan()` searches again for the running goal while the bot walks the old path; `replan({ hold:
  true })` drops the old path, lets go of the controls and waits for the new one, also with free motion to an entity.
  `path_reset` says `'replan'` when a path was dropped. Refused with `RouteRefused` while a route is open.
- `bot.pathfinder.reachable(targets, options)`: one snapshot and one search answer for many goals or positions. Each
  target comes back `'reached'` (with `cost` and the `end` cell), `'unreachable'` (a proof for that profile at that
  moment: no box edge, unloaded chunk or cost limit in the way; forbidden cost volumes count as walls) or `'unknown'` with `why` (`'timeout'`, `'outside'`,
  `'boundary'`, `'unloaded'`, `'cost'`). The default search goes to the nearest open target first; `exact: true`
  runs Dijkstra for the cheapest costs. Options `from`, `movements` (default the installed profile), `costVolumes`,
  `timeout` (snapshot build included), `maxCost` and `signal`. The box covers the start and all targets and never
  grows; no paths are returned and physics hops are not searched. Coordinate goals run on the worker's wasm core
  (new exports `reach_init`, `reach_run`, `reach_finalize`; the solve path is unchanged). Bad input rejects with
  `InvalidReachability` (`invalid_target`, `invalid_max_cost`, `invalid_from` for a start that is not finite), and a bad volume list with `InvalidCostVolume`. Types `ReachableOptions`, `ReachableResult`,
  `ReachTarget`, `InvalidReachabilityError`.

### Changed

- Ladder towers are faster and fail less. The bot catches ladders around pillars and from side ledges, takes the
  highest rung worth catching, switches to the ladder of the next column on the same wall, and no longer climbs back
  down to a node a sideways climb has already risen past. It only presses onto a ladder's top when leaving it would
  not land carried.
- Jumps whose landing is narrow hold the landing on servers without fall damage, where no velocity reset stops the
  bot.
- A take-off that fails its first search tries the other stands at once instead of after a stall.
- A long plan whose hop checks run out of time no longer goes through a jump that was never checked.
- The put-back of a bucket staged for a planned clutch drop that did not come, in every `fallRecovery` mode, with or
  without route hosting:
  - It waits while any exclusive interrupt holds the controls (auto-eat's and the pathfinder's own actions' included),
    so it no longer changes the held item under them. While an action of the pathfinder's is in flight, or its
    mineflayer call still runs, it waits too, but at most 5 s more: after 5 s of such ticks it goes back in a gap
    between two actions, so actions run back to back (one `dig` after another) cannot keep it in hand for good.
    Before, it waited only for an exclusive interrupt that was not auto-eat's, and not for an action queued or a
    mineflayer call still running.
  - Without route hosting, `open` calls mineflayer's `openBlock` as before, so the put-back does not wait for the
    click an aborted `open` left running. A route-hosting instance counts that click, and handles its rejection.
  - It selects the slot held before staging again only if staging selected another and that one is still selected,
    so a slot chosen since stays. Before, the old slot was always selected again.
  - With a window open at the 5 s mark it waits for the window to close and then puts the bucket back. Before, the
    staging was dropped and the bucket stayed in the hotbar for good.
  - It clicks back only a staging that landed: the bucket, or the bucket it emptied into, is in the hotbar slot, and
    the slot it came from is empty or still holds the item it displaced (by name). Otherwise the bucket stays where
    it is.
    Before, the click came whatever that slot held, so an item moved there since went into the hotbar, and with
    empty buckets in the hotbar slot, a staging the server never applied (1.16.5 and older) was carried out late.
  - Staging sends no second click while one of fall recovery's is unanswered (1.16.5 and older), and a click sent again
    after the server refused one, or after mineflayer gave up on it (5 s), is put back from its own slots. A click
    given up on can still land later. Before, a second click 1 s after an unanswered one could cancel it out and leave
    the bucket staged with nothing left to put it back, also after takeoff, and a retry into another hotbar slot was
    judged by the first click's slots, so the bucket stayed there.
  - A water bucket staging already put in the hand is used, even with another earlier in the main inventory. Before,
    staging swapped the two buckets every second instead.
- Doors and fence gates come from the bot's block registry, not from mineflayer-pathfinder's static list. With
  `canOpenDoors`, paths now open cherry, bamboo, mangrove, crimson, warped and pale oak doors and gates, the eight
  copper doors, and the 1.8 to 1.12 oak door (`wooden_door`). Iron doors and every trapdoor stay out. With
  `allowParkourExtended`, an open gate of a newer wood no longer counts as a hazard cell next to a path, as older
  woods already did not. `interactableBlocks` also gains every door, gate and trapdoor name of the version.
- `place` sneaks against every block a click would open or use, as fall recovery already judges them: newer
  trapdoors and doors, lecterns, crafters, decorated pots and more. Before, only names on the static list made it
  sneak, so placing against a cherry trapdoor opened it instead. The 1.8 to 1.12 names `noteblock` and `bed`, which
  fall recovery's pattern misses, count too.

### Fixed

- Doors that move by themselves. A walk no longer clicks a door shut that a pressure plate or someone else has opened, and
  it opens one that shuts on the way, where both stood still for 3.5 s before. `closeDoorsBehind` no longer opens a door
  again that has just shut.
- A movement packet carries the yaw its step was made with, as the vanilla client's does. Before, a turn went out one
  step early, and most turns were smoothed over several ticks on top, so an anticheat that simulates the player saw
  steps in a direction the bot was not facing. The walk itself is unchanged. It costs one `bot.look` a tick, as
  before: the extra one that sets the packet uses the look the bot had when the pathfinder loaded, so a look limiter
  put on later does not count it.
- Doors: a path through a door aims at the middle of the free part of the doorway, on the floor. Before, a closed door
  and every node behind it kept the block's corner as their target, so the bot walked into the doorpost, and an open
  door was aimed at the top of its panel, so the bot jumped at it.
- Doors: the bot clicks a door only when its panel is in the way. A door that stands sideways is passed closed, and
  closed first when it is open. Before, every closed door was clicked and no open one.
- Doors: no diagonal step into, out of or past a doorway (with `canOpenDoors` and `canOpenRealDoors`), where a body
  does not fit beside the wall. A bot that stands in a doorway behind its closed panel opens that door first.
- A goal set while the bot already stands on it, on top of a slab or another partial block, now ends with
  `goal_reached`. Before, `goto` resolved but the goal stayed installed.
- A `goto` that failed in the air still ends its goal at the landing when the bot dies and respawns first with
  `stopOnDeath` off. Before, the failed goal kept running after the respawn.
- A `goto` whose install throws (a `goal_updated` listener, or a callback of the goal or the profile) rejects and ends
  its goal. Before, the goal and the `goto`'s listeners stayed behind.
- A goal set from the `onNoPath` hook is no longer failed by the result of the search that called the hook.
- With a start that is not a finite number, `computePath` rejects and `getPathFromTo` throws a `RangeError`. Before,
  the snapshot box never fitted and the call hung the main thread.
- The wasm core looks entity cells up in a hash table and, like the JS core, uses the weight listed last for a cell.
  Before, it used the first one, so a take-off ban on a cell that also held an entity was no ban on wasm, and a
  search with many entity cells was slow (about 15 times slower at 1,000 cells).
- With `allowParkourExtended`, an open fence gate is no longer floor. Open gates have no collision box, but the
  extended profile kept them as supports, so a path could walk across open gates over a pit and fall. Oak gates did
  this before, and the registry gates would have spread it to every newer wood.
- Fall recovery warns through the `logger` when the server rejects a click that puts a staged or used item back.
  The pathfinder does not click again, since a late confirmation could still land, so the item stays in the hotbar
  unless that confirmation comes or you move it.
  A route is refused with `fall_staged` until that hotbar slot holds something other than it did when the server said
  no (another item or count), unless the slot already holds what the put-back brings. The slot is checked on each
  physics tick with no window open, so a route asked for before the next such tick is still refused. Before, the
  failure was silent.
- `allowStopSnap` no longer centres the bot into a ladder's plate or a fence post beside it.
- A bucket staged for a planned clutch drop is put back once `fallRecovery.mode` is set to `'off'`, on the first
  tick the bot stands with free hands and no window open (the rules under Changed). Before, it stayed in hand for
  good. On 1.16.5 and older it first waits, at most 5 s, for the server to confirm the staging click, also when the held
  slot already held empty buckets; a staging click that never lands is not clicked back. Set back to
  `'recover'`, the executor stages the bucket again: one more click pair and up to 1 s at the edge, or
  until fall recovery's last click is answered if that takes longer (1.16.5 and older: at most mineflayer's 5 s).
- A stop's brake that pressed sneak to keep the bot on an edge (with `allowStopSnap: false`, for one) lets go of it
  when the brake ends. Before, the sneak stayed down after the bot came to rest, so a route or your own code started
  crouching. A sneak you pressed through `bot.setControlState` stays down when the brake ends, also one pressed while
  the brake held it down. While it brakes, the brake can still let go of your sneak if only an unsneaking key keeps the
  bot on its support, as before. A sneak let go of and pressed again by a wrapper (a screen that gives the keys back
  as it closes) stays down too. To see such presses the plugin wraps `bot.setControlState` until `dispose()`, which
  puts it back if nothing wrapped it since; else it passes everything on, and the next instance takes it off if it
  finds it on top. A `dispose()` while the brake still brakes lets go of its forward or back key, and leaves its sneak
  down unless the bot is still.
- An interrupt request whose `timeout` ran out behind one that waits longer is granted by a timer once that one is
  cancelled through its `signal`. Before, it waited for the next physics tick.

## 0.2.0 (2026-11-13)

### Added

- Fall recovery (`bot.pathfinder.fallRecovery`). The pathfinder counts falls the way the server does and notices a
  fall the path did not plan (knockback, explosions, a floor broken away, or falling with no goal).
  - Events `pathfinder:fall_start`, `pathfinder:fall_lethal` and `pathfinder:fall_finish`.
  - In `'recover'` mode it steers in the air toward the cheapest landing and uses a fall breaker just before landing:
    water or fish buckets, cobweb or hay bales, then takes the water back.
  - Items are chosen with `items` rules (name, id or a function) and limited with an `inventory` function.
- `movements.maxClutchDropDown`: paths may plan drops deeper than `maxDropDown` and land them with a water bucket. Off
  by default; needs `'recover'` mode and a usable bucket.
- `motion.phase` can be `'recovering'`; `path_reset` can carry `'fall'`, `'clutch_missing'` and `'clutch_unfit'`.

The default mode, `'observe'`, only emits events: paths are walked as before.

## 0.1.0 (2026-11-13)

First public release.

### Added

- `Movements.applyPreset('parkour')`: turns on the full physics-verified parkour engine in one call.
- `goto(goal, { signal })`: cancel a goal from outside.
- `computePath(goal, options)`: plan on the worker without moving the bot or touching its goal.
- `minHealth`: stop a goal below a health threshold, and limit each planned fall to what health can pay for.
- `stopOnDeath`, plus an end to goals when the connection drops, so `goto` can no longer hang on a dead bot.
- `dispose()`: take the plugin off a live bot.
- `actions.wrap(name, wrapper)`: composable action overrides that can be removed in any order.
- `PathStopped` errors and `path_stop` events carry a `reason`.
- `logger` plugin option.
- TypeScript types for `bot.pathfinder` and the events on `bot.on`.

### Changed

- The solver, snapshot and worker building blocks moved from the package root to `bulba-pathfinder/internals`.
- Installing no longer edits prismarine-physics. The patch is now an explicit, optional command,
  `bulba-pathfinder-patch-physics`, and an unpatched install leaves nether and cave vines out of its plans.
- Node 22 or newer, mineflayer 4.37 or newer.
- A `goto` that rejects with `NoPath` or `Timeout`, or a best-effort `goto` that resolves short of its goal, now ends the
  goal. It used to keep walking the partial path.
- An unreachable goal with an empty path now rejects with `NoPath` or `Timeout`. It used to resolve as if it had arrived.
- A walk that an action started and something else ended fails the action with `ActionAborted`. It used to start a second
  walk.
- While an exclusive interrupt is held the executor writes no controls at all, and with no goal it writes none either,
  apart from braking its own last stop.
- `goal_reached` is emitted after the goal is cleared, so a listener can set the next one.
- `GoalFollow` ends when its entity is no longer valid. `GoalLookAtBlock` measures reach from the eye.
- `place` only keeps the opposite side of its support clear for shulker boxes, unless told otherwise, and accepts a
  block that differs from the item's name when the item places it (a torch on a wall, redstone, seeds).
- An action called inside another action or a `withInterrupt` runs inline instead of waiting forever for its turn.
- `actions.config` is read-only as a property: change its fields.

### Fixed

- An interrupted dig no longer removes other plugins' `diggingAborted` and `diggingCompleted` listeners.
- `dig` treats an unloaded chunk as "unknown" instead of as "already broken".
- `dig` and `place` equip through `actions.equip`, so an override of it covers them too.
- An idle worker thread no longer holds the process open.
- Actions and `goto` calls can no longer hang after a disconnect or `dispose()`.
- CommonJS TypeScript consumers get CommonJS declarations.
- A dig that takes longer than about 6 seconds can finish; its timeout used to fire first.
- `dig` waits for the server's answer before judging the result, so a refused break is reported as `DigFailed`.
- The path's own digs stop when the goal does, even while still aiming.
- A worker that dies during a cancelled solve can no longer crash the process, and neither can an interrupt timer firing
  before login.
- TypeScript: `pf.dig` and the other actions accept prismarine-block blocks, `autoEatIntegration()` can be loaded,
  exclusion callbacks receive a typed `Block`, and `bot.pathfinderAutoEat` is declared.
- A block from a second copy of vec3 is still accepted as a target. An option passed as `undefined` keeps its default.
- The physics patch replaces the file instead of writing into it, so a pnpm store shared by other projects is left alone.
