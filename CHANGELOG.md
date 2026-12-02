# Changelog

This project follows [semantic versioning](https://semver.org/). Before 1.0, a minor version can break the API.
`bulba-pathfinder/internals` and `PF_*` environment variables carry no stability promise at any version.

## Unreleased

## 0.3.0-route.2 (2026-12-02)

A prerelease from the `route-host` branch, packed for the litematica builder's tests. Not published on npm.

### Added

- Route numbers: each admitted route gets the instance's next number (1, 2, 3, never reused; a refused
  `followRoute` takes none). `run` gets it as its second argument, `pathfinder:route_start` now passes `{ route }`,
  `route_step` and `route_end` carry `route` too, and `bot.pathfinder.openRoute` reads the open route's number or
  `null`. A late listener can tell whether the route it hears is still the open one. In the `RouteHost` type `run`'s
  second parameter is required, so code that calls `host.run(signal)` itself, or emits `pathfinder:route_start`
  with no payload, no longer typechecks; a host that declares `run(signal)` still does.

### Fixed

- A bucket staged for a planned clutch drop is put back once `fallRecovery.mode` is set to `'off'` and the bot stands
  with no exclusive interrupt held (auto-eat's included), no action of the pathfinder's in flight and no window open.
  Before, it stayed in hand for good, and a route-hosting instance refused every `followRoute` with `fall_staged`.
  On 1.16.5 and older it first waits, at most 5 s, for the server to confirm the staging click. Set back to `'recover'`,
  the executor stages the bucket again: one more click pair and up to 1 s at the edge.
- The put-back of a staging whose drop did not come, in every mode, waits while auto-eat holds the controls or an
  action of the pathfinder's is in flight, so it no longer changes the held item under them. It selects the slot held
  before staging again only if staging selected another and that one is still selected, so a slot chosen since stays.
- An unused staging is no longer lost when a window is open at the 5 s mark: it waits for the window to close. Before,
  the bucket stayed in the hotbar for good.
- `followRoute` called from an inventory or held-item listener while a staged bucket is being put back is refused
  with `pf_busy`. Before, the route could open between the put-back's click and its held-slot write.

## 0.3.0-route.1 (2026-12-02)

A prerelease from the `route-host` branch, packed for the litematica builder's tests. Not published on npm.

### Added

- Route hosting, opt-in with `createPathfinder({ routeHosting: true })`: `bot.pathfinder.followRoute(host)` stands
  aside while your own code drives the bot, for example step programs run in your own physics wrapper. While the route
  is open the pathfinder writes no key, look, velocity or position, plans nothing, keeps fall recovery out, holds back
  interrupts and its own `dig`, `place`, `open` and `activate`, and refuses its own goals and helpers with
  `RouteRefused` (`route_active`). `stop()`, `dispose()` and a disconnect end the route through its `AbortSignal`.
  Events `pathfinder:route_start`, `pathfinder:route_step` and `pathfinder:route_end`. `bot.pathfinder.routeHosting`
  tells whether an instance allows it. Route hosting needs `hitboxPrecisionFix: false` and `useWorkerThreads: false`.
  Without the option nothing changes.

### Changed

- Ladder towers are faster and fail less. The bot catches ladders around pillars and from side ledges, takes the
  highest rung worth catching, switches to the ladder of the next column on the same wall, and no longer climbs back
  down to a node a sideways climb has already risen past. It only presses onto a ladder's top when leaving it would
  not land carried.
- Jumps whose landing is narrow hold the landing on servers without fall damage, where no velocity reset stops the
  bot.
- A take-off that fails its first search tries the other stands at once instead of after a stall.
- A long plan whose hop checks run out of time no longer goes through a jump that was never checked.

### Fixed

- `allowStopSnap` no longer centres the bot into a ladder's plate or a fence post beside it.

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
