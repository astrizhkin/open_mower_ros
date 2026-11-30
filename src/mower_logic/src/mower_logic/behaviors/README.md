# mower_logic behaviours — the state machine, the pause model, and the action registry

**Tier: contract.** This directory is the behaviour set the
[supervisor page](../../../README.md) runs but does not describe. It is 17 files: nine behaviour classes
(`Behavior.h` 206, `MowingBehavior` 818/104, `AreaRecordingBehavior` 581/129, `PerimeterDocking` 376/112,
`DockingBehavior` 341/76, `DebugBehavior` 300/73, `UndockingBehavior` 219/69, `IdleBehavior` 217/71,
`ManualBehavior` 116/54) and one header-only base. There was no README here.

## The lifecycle contract — this is the migration surface

`Behavior.h` defines an abstract class the supervisor drives through a fixed sequence
([`Behavior.h:92-203`](Behavior.h#L92)):

| hook | who calls it | contract in the header |
|---|---|---|
| `start(config, shared_state)` | supervisor only | resets `aborted`, calls `setContinue()`, copies the config snapshot, stamps `startTime`, clears `isGPSGood` and `sub_state`, then calls `enter()` ([`:144-157`](Behavior.h#L144)) |
| `enter()` | via `start` | *"Called ONCE on state enter"* ([`:92-95`](Behavior.h#L92)) |
| `execute()` | supervisor loop | *"This call should **block** until the behavior is executed fully"* and returns the next behaviour, **which may be itself** ([`:159-163`](Behavior.h#L159)) |
| `exit()` | supervisor | *"Called ONCE before state exits"* ([`:165-168`](Behavior.h#L165)) |
| `reset()` | supervisor | *"Reset the internal state"* ([`:170-173`](Behavior.h#L170)) |
| `abort()` | supervisor / gates | sets an `std::atomic<bool>`; *"If called, save state internally and return the execute() method asap"* ([`:175-184`](Behavior.h#L175)) |
| `needs_gps()` / `redirect_joystick()` | supervisor | the first means *"the state will be aborted if GPS is lost and resumed at some later point"* ([`:186-191`](Behavior.h#L186)) |
| `command_home/start/s1/s2` | supervisor | default **no-ops** ([`:193-196`](Behavior.h#L193)) |
| `get_state()` / `get_sub_state()` | supervisor | feed the packed status byte — owned by [the `mower_msgs` page](../../../../mower_msgs/README.md), not restated here |
| `handle_action(action, parameters)` | action dispatch | pure virtual ([`:203`](Behavior.h#L203)) |

**The shape matters more than the names.** `execute()` blocking means the supervisor's main loop is *inside* the
behaviour for the whole duration of a state, so there is no supervisor tick: every gate, pause and emergency
reaches a running behaviour by **setting an atomic flag that `execute()` must poll**. A port that turns
`execute()` into a non-blocking callback (the Nav2 behaviour-tree shape) has to add the polling that is currently
implicit, and every behaviour's internal loop is written assuming it owns the thread.

State carried into every behaviour: `config` is a **copy** of `mower_logic::MowerLogicConfig` taken at `start()`
([`:89,151`](Behavior.h#L89)) — a behaviour does not see parameter changes until it is re-entered — and
`shared_state` is a `shared_ptr<sSharedState>` with two booleans, `active_semiautomatic_task` and
`semiautomatic_task_paused` ([`:33-38,90`](Behavior.h#L33)).

## The pause model: three reasons recorded, one switch released

`ePauseReason { PAUSE_FORCE = 0b100, PAUSE_MANUAL = 0b1, PAUSE_AUTO = 0b10 }`
([`:31`](Behavior.h#L31)) and `requested_pause_flag` is an `atomic<uint8_t>` mask
([`:54`](Behavior.h#L54)). Reading the four methods together
([`:111-133`](Behavior.h#L111)) gives three consequences that are not visible from any single one:

1. **`requestContinue()` is a no-op unless the behaviour is already paused.** It returns early when
   `!paused || !requested_pause_flag` ([`:112-114`](Behavior.h#L112)), so a continue request that arrives before
   `setPause()` is silently dropped.
2. **`setContinue()` clears the entire mask**, not one reason ([`:131`](Behavior.h#L131)). Pause *sources* are
   tracked as distinct bits, but release is global: clearing an automatic pause also clears a manual and a forced
   one.
3. **`setPause()` overwrites the saved blade state.** It snapshots
   `mower_enabled_flag_before_pause = mower_enabled_flag` and then clears the flag
   ([`:123-127`](Behavior.h#L123)); `setContinue()` restores that snapshot
   ([`:132`](Behavior.h#L132)). If `setPause()` runs while already paused, the snapshot is overwritten with the
   already-cleared value, so the restore leaves the blade off. **Whether the supervisor ever calls `setPause()`
   twice without an intervening `setContinue()` is a supervisor question, not a header one** — the header
   statement above is what the code does, and the supervisor page owns the call sites.

`eAutoMode { MANUAL = 0, SEMIAUTO = 1, AUTO = 2 }` ([`:29`](Behavior.h#L29)) and the licence header is
CC BY-NC-SA 4.0 ([`:4`](Behavior.h#L4)).

## The action registry — stated once, here

Every behaviour builds its own `std::vector<xbot_msgs::ActionInfo>` and pushes it through
`extern void registerActions(std::string prefix, const actions&)`, declared in each behaviour and defined at
[`mower_logic.cpp:203`](../mower_logic.cpp#L203), which calls the `xbot/register_actions` service
([`mower_logic.cpp:1001`](../mower_logic.cpp#L1001)).

| prefix | keys | actions | registered at |
|---|---|---|---|
| `mower_logic:idle` | `0x0300–0x0303` | start_mowing, start_area_recording, start_manual_mode, start_debug | [`IdleBehavior.cpp:198-201`](IdleBehavior.cpp#L198) |
| `mower_logic:manual_mode` | `0x0320–0x0324` | start_manual_mowing, stop_manual_mowing, start_area_recording, start_docking, abort_manual | [`ManualBehavior.cpp:99-103`](ManualBehavior.cpp#L99) |
| `mower_logic:area_recording` | `0x0340–0x034B` | 12 recording actions (start/stop recording, save navigation/mowing/prohibited, exit, discard, record_dock, auto-point enable/disable, collect_point, cancel_dock) | [`AreaRecordingBehavior.cpp:504-515`](AreaRecordingBehavior.cpp#L504) |
| `mower_logic:docking` | `0x0360` | abort_docking | [`DockingBehavior.cpp:39`](DockingBehavior.cpp#L39) |
| `mower_logic:undocking` | `0x0380` | abort_undocking | [`UndockingBehavior.cpp:192`](UndockingBehavior.cpp#L192) |
| `mower_logic:behavior` | `0x03A0` | abort (Stop Debug) | [`DebugBehavior.cpp:267`](DebugBehavior.cpp#L267) |
| `mower_logic:mowing` | `0x03C0–0x03C4` | pause, continue, abort_mowing, skip_area, skip_path | [`MowingBehavior.cpp:698-702`](MowingBehavior.cpp#L698) |
| `mower_logic` (root) | `0x03E0`, `0x03E1` | reset_emergency, new_map | [`mower_logic.cpp:954-967`](../mower_logic.cpp#L954), registered at [`:1192`](../mower_logic.cpp#L1192) |

**That is 29 behaviour actions + 2 root actions = 31 keys.** The divergence from `e3_keys.json` (30 keys,
`0x03E1` missing) is owned by [the `e3_lib` page](../../../../lib/e3_lib/README.md) and is **not re-argued here**;
what this page adds is the *shape* of the table a fixture has to reproduce: contiguous blocks of 0x20 per
behaviour, with `0x03E0–0x03E1` reserved for the supervisor.

Three details of the mechanism that a reader needs before trusting the table:

- **Behaviour actions are registered disabled.** `createAction()` sets `enabled = false`
  ([`Behavior.h:65-72`](Behavior.h#L65)); the two root actions are built by hand with
  `enabled = true` ([`mower_logic.cpp:957,964`](../mower_logic.cpp#L957)). So "registered" and "offered to the
  app" are different states, and `disableAllActions()` ([`Behavior.h:74-78`](Behavior.h#L74)) is how a behaviour
  withdraws them mid-state.
- **`registerActions` is called from several points in the same behaviour** — e.g. `IdleBehavior.cpp:139` and
  `:146`, `AreaRecordingBehavior.cpp:163` and `:563`, `ManualBehavior.cpp:46` and `:113` — so the same prefix is
  re-registered with different `enabled` sets during a state's life.
- **`getAction(id)` throws** `std::runtime_error("Action not found!")`
  ([`Behavior.h:80-87`](Behavior.h#L80)). An action id that reaches `handle_action` without being in the vector
  raises rather than logs; whether anything catches it is per-behaviour.

## The transition graph as this repo ships it

**Every behaviour is a process-wide singleton.** The supervisor holds
`Behavior *currentBehavior = &IdleBehavior::INSTANCE` ([`mower_logic.cpp:102`](../mower_logic.cpp#L102)) and
compares it against other singletons by address. Two consequences:

- **`IDLE` is two distinct instances**: `IdleBehavior::INSTANCE` and `IdleBehavior::DOCKED_INSTANCE`, and
  `UndockingBehavior` has `INSTANCE` plus `UndockingBehavior::RETRY_INSTANCE`. The supervisor's guards enumerate
  them explicitly — the docking-needed guard excludes `DockingBehavior::INSTANCE`,
  `UndockingBehavior::RETRY_INSTANCE`, `IdleBehavior::INSTANCE` **and** `IdleBehavior::DOCKED_INSTANCE`
  ([`mower_logic.cpp:795-797`](../mower_logic.cpp#L795)), and the delete-map / new-map guards likewise
  ([`:838-839`](../mower_logic.cpp#L838), [`:865-866`](../mower_logic.cpp#L865)). A new state is therefore not just
  a new class: it has to be added to each of those hand-maintained exclusion lists.
- **Singletons mean no re-entrancy and no two states of the same kind.** `start()` mutates the object in place
  ([`Behavior.h:144-157`](Behavior.h#L144)), so a behaviour cannot be entered twice concurrently, and its
  `actions` vector persists across entries.

Transitions are the return value of `execute()` — a behaviour decides its own successor — while the supervisor
adds the guarded ones: `command_home` aborts the current behaviour unless it is one of the excluded instances
([`mower_logic.cpp:814-849`](../mower_logic.cpp#L814)), the new-map path refuses unless the current behaviour is
one of the permitted instances ([`:865-866`](../mower_logic.cpp#L865)), and an emergency aborts whatever is running
([`:301-302`](../mower_logic.cpp#L301), [`:885`](../mower_logic.cpp#L885)).

**A citation correction worth recording:** the task brief pointed at `mower_logic.cpp:962-967` for the
*"new_map only from IDLE / AREA_RECORDING"* guard. Those lines are the **root action definition** —
`new_map`, `enabled = true`, `e3_key = 0x03E1` ([`:962-967`](../mower_logic.cpp#L962)). The state guard is the
instance comparison at [`:865-866`](../mower_logic.cpp#L865) (and the matching one for delete-map at
[`:838-839`](../mower_logic.cpp#L838)). The rule is real; the line number in the brief was not.

## `PerimeterDocking.cpp` — five classes in one file, and how they are reached

The file name undersells it. [`PerimeterDocking.h`](PerimeterDocking.h#L36) declares a **family**:

| class | base | notes |
|---|---|---|
| `PerimeterBase` | `Behavior` | [`:36`](PerimeterDocking.h#L36) |
| `PerimeterFollowBehavior` | `PerimeterBase` | [`:51`](PerimeterDocking.h#L51); adds `virtual Behavior *arrived()` — *"We arrived and should continue with the returned Behavior"* ([`:61-63`](PerimeterDocking.h#L61)) |
| `PerimeterDockingBehavior` | `PerimeterFollowBehavior` | [`:66`](PerimeterDocking.h#L66), singleton `INSTANCE` ([`:71`](PerimeterDocking.h#L71)) |
| `PerimeterSearchBehavior` | `PerimeterBase` | [`:78`](PerimeterDocking.h#L78), singleton, `static int configured(config)` ([`:84`](PerimeterDocking.h#L84)) |
| `PerimeterUndockingBehavior` | `PerimeterBase` | [`:90`](PerimeterDocking.h#L90), singleton, `configured()` ([`:96`](PerimeterDocking.h#L96)) |
| `PerimeterMoveToGpsBehavior` | `PerimeterFollowBehavior` | [`:102`](PerimeterDocking.h#L102), singleton |

It is **in the build** ([`mower_logic/CMakeLists.txt:181-182`](../../../CMakeLists.txt#L181)) and it is
**reachable, but only through configuration predicates**:

- `DockingBehavior.cpp:268`: `if (PerimeterSearchBehavior::configured(config)) return &PerimeterSearchBehavior::INSTANCE;`
- `IdleBehavior.cpp:96-97`: `if (PerimeterUndockingBehavior::configured(config)) return &PerimeterUndockingBehavior::INSTANCE;`
- `PerimeterDocking.cpp:137` returns `&PerimeterDockingBehavior::INSTANCE` from the search step that walks the
  mower ~30 cm past the perimeter ([`:131-135`](PerimeterDocking.cpp#L131)).

So: **as this repo ships it, the perimeter family is compiled and wired, and whether it ever runs depends on the
`configured(config)` predicates** — which read the `MowerLogicConfig` snapshot, i.e. on parameters, not on wiring.
`DockingBehavior.cpp:20` and `IdleBehavior.cpp:20` include the header for exactly those two call sites.

What the family does that the rest of the behaviour set does not: it drives navigation through **actionlib**
against `mbf_msgs/ExePathAction` and `mbf_msgs/MoveBaseAction`
([`PerimeterDocking.h:24-26`](PerimeterDocking.h#L24)) rather than through the move-base wrapper the other
behaviours use, and it opens a raw TCP connection for the perimeter signal — the `perimeter_listen` client and the
queue-0 subscriber documented on [the `mower_msgs` page](../../../../mower_msgs/README.md) are set up by
`PerimeterBase::setupConnections()` in this file, which subscribes `/mower/perimeter` with a **queue length of 0**
and `tcpNoDelay` ([`PerimeterDocking.cpp:352-354`](PerimeterDocking.cpp#L352)). On a signal timeout it
`shutdownConnections()` and gives up ([`:126-129`](PerimeterDocking.cpp#L126)).

**And the reachability answer has a second half.** [The `mower_msgs` page](../../../../mower_msgs/README.md)
establishes that **no node in this repository publishes `/mower/perimeter`** and **no node serves
`/mower_service/perimeter_listen`** — it records the same two call sites above
([`mower_msgs/README.md:36`](../../../../mower_msgs/README.md#L36),
[`:198-205`](../../../../mower_msgs/README.md#L198)). So the honest statement is: the perimeter family is compiled,
wired behind a configuration predicate, and **driven by a signal source that is not in this tree**. Whether a given
machine ever enters it is settled by the config parameters and by what is running outside the repository — not by
reading these files.

## Safety trip, in the order the supervisor applies it

- An emergency aborts the running behaviour
  ([`mower_logic.cpp:301-302`](../mower_logic.cpp#L301)).
- Automatic pause is requested and released as `PAUSE_AUTO`
  ([`:496-515`](../mower_logic.cpp#L496)) — which, per the pause model above, is released by a global
  `setContinue()`.
- GPS health is pushed into the behaviour only if it declared `needs_gps()`
  ([`:689-690`](../mower_logic.cpp#L689)).
- The blade is gated by three things multiplied together: `enable_mower && currentBehavior->mower_enabled() &&
  mower_power_max*mower_power > 0` ([`:607-608`](../mower_logic.cpp#L607)).

## ROS 2

- **The blocking `execute()` is the port's problem, not the class names.** Nav2's behaviour trees expect
  tick-based, non-blocking nodes; here every behaviour owns the thread and polls `aborted`. The atomic flags
  ([`Behavior.h:48-57`](Behavior.h#L48)) are the interface that has to survive.
- **Singletons plus address comparison are a design choice with a cost**: adding a state means editing the
  supervisor's exclusion lists ([`mower_logic.cpp:795-797, 838-839, 865-866`](../mower_logic.cpp#L795)). A port
  should replace those comparisons with a capability the behaviour reports.
- **The action registry is a fixture, not a comment.** 31 keys in 0x20-aligned blocks with two supervisor keys;
  the `e3_keys.json` divergence is tracked on the `e3_lib` page. A generated table from these call sites is the
  cheapest way to stop the drift.
- **`mbf_msgs` action clients in the perimeter family** inherit the same unreleased-plugin problem as the
  costmap layers — see [the navigation layers pages](../../../../lib/navigation_layers/contact_sensor_layer/README.md).
