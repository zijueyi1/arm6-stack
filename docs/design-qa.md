# Design Q&A

Decisions a reviewer of this tree will actually challenge, and the measurement
behind each: why the structure stops where it does, why the layers are cut this
way, where each constant came from, what was deliberately left open, and what
would change next.

Every answer names its evidence — a path with a line number, a measured count,
or a command that was run. Where an answer rests on design reasoning rather than
a measurement, it states its basis explicitly; unresolved hardware checks are
collected at the end under **Open questions / measurements owed**.

Counts used throughout, measured 2026-11-29: 156 tracked files, `stack/` 24 C++
files / 5 092 lines and 32 Python files / 3 445 lines, `tests/host/` 32 files
/ 3 243 lines, `third_party/` 6 headers / 4 641 lines.

---

## Q1. Why is the layering *inside* the packages, and why is the workspace `stack/` instead of `src/`?

Two separate decisions that get confused because both are visible in the same
directory listing.

**Inside the plugin.** `docs/layers.md` puts one concern per directory —
`system_interface/`, `command/`, `feedback/`, `startup/`, `transport/` — and
states the rules that keep the split honest: `transport/` knows
`mjbots::moteus::CanFdFrame` and nothing about joints; `feedback/` and `command/`
may not open a socket; `system_interface/` may not build a Moteus frame. The
result is seven translation units in one shared library: `canfd_transport.cpp`
371, `lifecycle.cpp` 351, `feedback.cpp` 192, `command.cpp` 158, `gripper.cpp`
146, `param_util.cpp` 81, `startup.cpp` 50.

These are *not* separate ament packages, and the reason is that an ament package
is a dependency and release boundary, not a code boundary. `ros2_control` loads
one plugin from one library: `arm6_hw_plugins.xml` declares a single
`<library path="arm6_hw">`, and `CMakeLists.txt` builds one
`add_library(${PROJECT_NAME} SHARED …)` from the seven units. Splitting them into
seven packages would mean seven `package.xml`, seven `CMakeLists.txt` and seven
install trees, while the export macro would still sit in exactly one of them. The
standalone-compilation property the transport needs — "this unit must stay
compilable on its own" (`docs/layers.md`) — is bought with one `g++` line
(`tools/check_transport.sh` lines 23–26) instead of a package.

**The workspace root.** The packages live in `stack/`, not `src/`, and every
build command therefore carries `--base-paths stack` (`docs/BUILD-NOTES.md` §2,
`docs/flash-budget.md` §1, `tools/check_transport.sh`). The reason is that the
repository root is not a workspace: it also holds `docs/`, `tools/` and
`third_party/`. A root `src/` would suggest that `colcon build` works from the
root, which would drop `build/`, `install/` and `log/` next to the
documentation — the mistake `.gitignore` lines 1–5 exist to absorb.

**What it costs.** Forgetting the flag produces `Summary: 0 packages finished`,
which is *the same output* the Colima empty-mount produces
(`docs/BUILD-NOTES.md` §2). Two unrelated faults — a wrong base path and a
silently empty bind mount — share one symptom, and the symptom reads like
success. That collision is the real price of the `stack/` layout, and the only
defence is documenting it alongside every build command in
`docs/BUILD-NOTES.md`.

Reasoning rather than measurement: each of the seven units answers one distinct
question that `docs/layers.md` states in one sentence and each unit's header
restates (e.g. `feedback.cpp` lines 4–7, `startup.cpp` lines 4–7), and the
split brought the worst case from 1 245 to 371 lines.

**One-line answer.** A package is a dependency boundary and a directory is not,
so the layering that matters lives inside the plugin's one shared library — and
the `stack/` root costs a flag in every command, with a failure mode that looks
like success.

---

## Q2. Why 700 lines and 200 MB — and which of the two numbers actually does any work?

Only the line ceiling does work; the byte budget is a sanity check that passes by
nearly a factor of two.

Measured, `arm6-build:humble`, aarch64, after `rm -rf build install log` and a
full build of all seven packages: `install/` 28 MB, `build/` 82 MB, 110 MB total
against a 200 MB budget — 90 MB of headroom (`docs/flash-budget.md` §1). The
budget is met with room to spare and nothing in the design was ever chosen to
protect it. The baseline build was 22 MB + 64 MB = 86 MB, and the 24 MB
difference is not growth but coverage: the baseline counted four packages because
colcon skipped the two MoveIt packages behind the failed hardware package
(`docs/build-baseline.md` "Size of the baseline build products").

The line ceiling is where the decisions were made. Before the splits the two
worst units were 1 245 (`moteus_system.cpp`) and 1 106
(`joy_stick_controller2.cpp`); after them the largest non-third-party unit is 650
(`joy_stick_controller.cpp`) and the second is 536 (`joy_servo_run.cpp`). 700 sits
above both and below the point where the ceiling would force a split that makes
the code worse.

That upper bound is not hypothetical. `joy_servo_run.cpp` is a single function,
`run()`, whose loop reads the pad, integrates a Cartesian target, solves and
publishes in one pass over shared state; cutting it up would mean threading eight
locals through signatures or promoting them to members — more coupling, not less
(`docs/flash-budget.md` §2 note). A ceiling of, say, 500 would be violated by the
one file that is right to leave whole, and a ceiling that its own tree violates is
decoration. So the number is set just above the largest unit that survives review,
which is also why it is 700 and not 1 000: at 1 000 the 1 106-line node and the
483-line TCP node would both have passed and neither split would have happened.

`This is a judgement; the basis is` the two post-split maxima (650 and 536) and
the fact that 536 cannot be reduced without adding coupling.

**What it costs.** A line count is not a coupling metric. `joy_servo_run.cpp` at
536 lines is a more entangled unit than the 483-line
`tool_center_point_controller.cpp` it outranks, and the ceiling says nothing about
that. It is a review-cost proxy that happens to be `wc -l`-checkable, which is the
only reason it is in the document at all: "no unit over 700 lines" can be checked
by a reviewer in one command, "the code should be modular" cannot.

**One-line answer.** The 200 MB budget passes cleanly and constrains nothing; the
700-line ceiling is set just above the largest unit that is right to keep whole,
which is what stops it from being decoration.

---

## Q3. Why are the bus thresholds 5 lost polls, 0.2 s of staleness, and 5 × 20 ms at startup?

Because they have to be ordered, and the ordering is the design; the values
themselves are inherited defaults.

The numbers, all from `stack/arm6_hw/src/lifecycle/lifecycle.cpp` and confirmed
in `stack/arm6_moveit/config/arm6.real.ros2_control.xacro`:
`read_timeout_ms` 50.0 (line 52) becomes `options.min_rcv_wait_ns` = 50 000 000 ns
(line 187); `max_lost_polls` 5 (line 50); `stale_after_s` 0.2 (lines 55–56);
`startup_query_attempts` 5 and `startup_query_sleep_ms` 20.0 (lines 57–60). A
fault-clear stop is sent and followed by a 50 ms sleep before the gate runs
(lines 224–225), and activation adds a 20 ms sleep (lines 278–279).

The arithmetic that ties them together: a poll that gets nothing costs up to the
receive wait, so 5 consecutive failures is roughly 5 × 50 ms = 250 ms of tolerated
silence. `stale_after_s` is 200 ms, i.e. deliberately *inside* that window, so a
joint is reported stale before the poll counter runs out. The two thresholds are
warn-then-act on one timeline rather than two independent knobs:
`handle_feedback_result` returns OK while the other joints are fresh
(`feedback.cpp` lines 153–162) and only escalates when both the count and the
staleness agree.

For scale: 250 ms is 25 control cycles at the 100 Hz teleop rate
(`include/arm6_ctrl/joy_servo.hpp` line 34, `DEF_CONTROL_RATE = 100.0`). A joint
that is not answering will keep receiving position commands for 25 cycles before
the plugin reports ERROR. What protects it in that window is not the plugin but
the Moteus watchdog: `guard_timeout_s` 0.1 is written into every position command
(`command.cpp` lines 89–91) and declared in the wire format only when it is
non-zero (`lifecycle.cpp` lines 146–148). 100 ms is inside the 250 ms, and that is
the actual safety argument.

**What is not proven.** These values are inherited defaults that survived the
split unchanged; nothing in this repository has measured a poll cycle on a real
bus. Closing that gap requires a CAN bus timing capture (`Open questions` item 1).

**One-line answer.** 5 polls at a 50 ms receive wait is 250 ms of tolerated
silence and 0.2 s of staleness fires first on purpose; the real protection inside
that window is the 100 ms Moteus watchdog, not the plugin.

---

## Q4. Why is the Moteus driver vendored, and why is the package described as "integrates and adapts" rather than "implements"?

Because the driver is 4 641 lines of somebody else's protocol, and the honest
sentence is the one the tree can prove.

The third-party component is six headers under `third_party/moteus/` — `moteus.h`,
`moteus_protocol.h`, `moteus_transport.h`, `moteus_multiplex.h`,
`moteus_optional.h`, `moteus_tokenizer.h`, 4 641 lines — Apache-2.0,
`Copyright 2023 mjbots Robotic Systems, LLC`, licence headers intact, full text in
`third_party/moteus/LICENSE`, provenance recorded in `NOTICE`.

Vendoring was a repair, not a preference. The original `CMakeLists.txt` pointed
its include path at `../../../acuator/moteus/lib/cpp/mjbots/moteus` —
misspelled (`acuator`) and one level short — so `arm6_hw` could not compile from
a clean clone. The baseline records the failure verbatim (`docs/build-baseline.md`
"The one failure, verbatim": `fatal error: moteus.h: No such file or directory`),
and the build repair replaced the path with six copied headers plus an explicit
cache variable, `MOTEUS_INCLUDE_DIR` (`stack/arm6_hw/CMakeLists.txt` lines 28–30).
Because the fix was measured both ways, the claim is two-sided and stays that way
in the docs: with the vendored headers `Finished <<< arm6_hw [16.6s]`, without
them the fatal error (`docs/BUILD-NOTES.md` §6.1).

Why not a submodule or a fetch step: the only consumer is `arm6_hw`, which has no
network step, a fetch would make an offline container build impossible
(`--network=none` works today, `docs/BUILD-NOTES.md` §3), and the provenance pin
would move from `NOTICE` — where a reviewer reads it next to the licence — into
`.gitmodules`.

Why not reimplement: `moteus_protocol.h` alone is 1 548 lines of register
definitions, and the framing, the query encoding and the joint firmware belong to
mjbots. A reimplementation would be untestable here (no bus) and would be exactly
the claim this repository must not make, which is why `NOTICE` and
`third_party/moteus/README.md` both spell the rule out: the package
**integrates and adapts** the driver; it is not a Moteus protocol implementation.
`mjbots::moteus::CanFdFrame`, `Transport`, `Controller`, `Query`, `PositionMode`
and `Options::rx_extra_wait_ns` are third-party API and their names are not
changed.

**What it costs.** 4 641 vendored lines are 35% of the C++/Python line count and
0% of this project's authorship (`docs/flash-budget.md` §4). Any "lines of code"
figure quoted for this repository has to be the `stack/` number — 5 092 C++ and
3 445 Python — and has to say so, or it is inflated by a third.

**One-line answer.** The driver is somebody else's 4 641 lines, vendoring was the
repair for a broken include path measured both ways, and the only defensible
sentence is that this tree integrates and adapts it.

---

## Q5. The Moteus library ships a `Socketcan` transport — why does `arm6_hw` carry a second one?

Because the two are not the same kind of object, and the difference is one word
that the class name no longer carries.

`moteus_transport.h` line 773 declares `mjbots::moteus::Socketcan : public
details::TimeoutTransport`, and `TimeoutTransport` is built on
`details::ThreadedEventLoop`, whose constructor starts a thread
(`moteus_transport.h` lines 156–167). The library's transport is asynchronous:
frames go out through a background event loop and results arrive through a
`CompletionCallback`.

`stack/arm6_hw/src/transport/canfd_transport.cpp` (371 lines) implements
`mjbots::moteus::Transport` directly and synchronously: `BlockingCycle` does the
whole exchange inline, `Cycle` calls `do_cycle` and then `completed_callback(0)`
in the same stack frame (lines 54–66), and `Post` just calls the callback (lines
78–81). It has no thread. That is the point: a `ros2_control` `SystemInterface`
has `read()` and `write()` invoked from the controller manager's update thread,
and a synchronous bus exchange with a bounded poll is the shape that thread wants.
Reusing `moteus::Socketcan` would mean turning an async transport back into a
blocking one at the call site — an extra thread and an extra way to deadlock, for
the same syscalls.

The class is nevertheless an *adaptation* of the library's socket implementation.
Its `open_socket`, `round_up_dlc`, frame packing and `consume_data` correspond
line-for-line in shape to the library's `CHILD_SendCanFdFrame`, `RoundUpDlc` and
`CHILD_ConsumeData` (`moteus_transport.h` lines 810–900); what changed is the
control flow around them. The `Options` struct mirrors
`TimeoutTransport::Options` with two deliberate departures:
`min_ok_wait_ns` 0 against the library's 2 000 000, and `poll_grace_ns` 2 000 000
against the library's `rx_extra_wait_ns` 50 000 000
(`include/arm6_hw/canfd_transport.hpp` lines 28–38). The two fields are spelled
differently on purpose so parameter updates do not collide with
`mjbots::moteus::Fdcanusb::Options` (`docs/BUILD-NOTES.md` §6.3).

**What it costs.** 371 lines that mirror the library's socket implementation, and
a second copy that mjbots may fix without this tree noticing. Naming the class
`CanFdTransport` instead of `SynchronousSocketcanTransport` also dropped the
word that explained why the class exists: the current name says what it speaks,
not why it is not `moteus::Socketcan`. Comments have to carry that now (header
lines 4–8), and comments drift.

There is a second, larger cost: the plugin supports two transports —
`transport_type_` defaults to `socketcan` in `moteus_system.hpp` line 146, while
the shipped MoveIt deployment file defaults to `fdcanusb`
(`arm6.real.urdf.xacro` line 5) — and the `fdcanusb` branch
(`lifecycle.cpp` lines 172–180) cannot be exercised here because no USB adapter is
attached. Checking whether that branch works in practice requires a hardware run
with a USB adapter (`Open questions` item 3).

**One-line answer.** The library's transport runs frames on a background event
loop and this one is synchronous on purpose, because `read()`/`write()` are
called from the controller update thread — and dropping "Synchronous" from the
name hid the reason.

---

## Q6. What does "seven packages finished" actually prove?

It proves the include paths and the `find_package` list are complete. It does not
prove the plugin works, and the documents keep two separate sentences so the two
claims cannot be confused.

The green block, measured in `arm6-build:humble` on the current tree
(`docs/BUILD-NOTES.md` §6.2):

```text
Finished <<< arm6_desc      [0.50s]
Finished <<< arm6_dyn       [0.36s]
Finished <<< arm6_msgs      [8.95s]
Finished <<< arm6_hw        [16.6s]
Finished <<< arm6_moveit    [1.35s]
Finished <<< arm6_can       [0.71s]
Finished <<< arm6_ctrl      [25.9s]
Summary: 7 packages finished [26.1s]
```

The green build depends on one repair: the vendored headers plus an explicit
`MOTEUS_INCLUDE_DIR`. Without those headers, `arm6_hw` fails on the `moteus.h`
error recorded in `docs/build-baseline.md`.

The honest statement for `arm6_hw` is therefore two-sided and stays two-sided:
**builds with the vendored header, does not build without it** — both halves
measured (`docs/BUILD-NOTES.md` §6.1). The narrower statement comes from
`tools/check_transport.sh`, which compiles exactly one file
(`canfd_transport.cpp`) with `-fsyntax-only` and no ROS headers. Two details of
that script are worth knowing:

- it needs no `-DMJBOTS_MOTEUS_ENABLE_SOCKETCAN`, and that is not an oversight:
  `moteus_transport.h` includes `<linux/can.h>` unconditionally (lines 15–33) and
  then derives the macro from `CANFD_FDF` (lines 48–51), so in the container the
  flag is already on by the time `canfd_transport.hpp` tests it at line 24. The
  macro-off path is reachable only by a translation unit that never includes
  `moteus.h`.
- it is container-only by construction. Measured on the macOS host without stubs,
  any file that includes `moteus.h` fails at `moteus_transport.h` line 19 with
  `'linux/can.h' file not found` — the reason `docs/BUILD-NOTES.md` §1 gives for
  the container in the first place. Native ROS 2 / MoveIt C++ builds therefore
  run in the Linux container, while `sh tests/host/run.sh` exercises the real
  C++ units (`canfd_transport.cpp`, `lifecycle.cpp` and siblings,
  `tcp_kinematics.cpp`, `tool_center_point_controller.cpp`) and Python nodes on
  the macOS host via lightweight SocketCAN, ROS 2, and MoveIt stubs in
  `tests/host/stubs/`.

What the green build says nothing about, and what the docs list rather than imply
(`docs/BUILD-NOTES.md` §5): live CAN hardware I/O, the stall-seek homing
sequence, Pinocchio runtime execution (`pinocchio` is not in the image and the
node imports it at runtime), and real MoveIt planning. On the test side,
`sh tests/host/run.sh` provides host behavioral regression checks, whereas the
package `ament_*` hooks under `BUILD_TESTING` (`arm6_ctrl`, `arm6_hw`,
`arm6_msgs`) and `arm6_can/test/` + `arm6_desc/test/` (`test_copyright.py`
skipped in `arm6_can`, `test_flake8.py`, `test_pep257.py`) are scaffold linters
only (`docs/BUILD-NOTES.md` §7.4).

**One-line answer.** "Seven packages finished" says the include paths and the
dependency list are complete; the honest rule for the plugin is "builds with the
vendored header, does not build without it", and neither sentence is about a motor.

---

## Q7. Which parts of `arm6_hw` are actually specific to *this* arm?

Four, three of them silent. The plugin is narrower than its generic
`SystemInterface` shape suggests, and the narrowness is deliberate but not
declared anywhere a config author would look.

1. **Gravity feedforward is keyed on motor id.** `command.cpp` lines 97–102 look
   for `joint.motor_id == 2` and `== 3` and add `grav_k2_ * cos(j2)` and
   `grav_k3_ * cos(j2 + j3)`. A seventh joint, a re-indexed arm, or a joint whose
   link geometry differs gets no compensation and no warning. The defaults are
   `0.0` (`moteus_system.hpp` lines 172–173), so the term is inert until someone
   sets it — which means the seam exists but is untested in both states.
2. **The gripper is a fixed pair of facts.** `gripper_motor_id_` defaults to `7`,
   `gripper_command_topic_` to `/arm6_gripper/command`, and `gripper_joint_name_`
   to `Joint7` (`moteus_system.hpp` lines 181–183). These are parameters, so they
   are configurable, but every default names this arm.
3. **The first joint's direction defaults to −1.** `lifecycle.cpp` line 121:
   `const double default_direction = (i == 0) ? -1.0 : 1.0;`. A mounting
   convention encoded as an index test.
4. **Effort is computed and then never used.** `parse_and_update_replies` assigns
   `joint.state_effort = result.torque` when it is finite
   (`feedback.cpp` lines 101–103), but the query format asks for torque as
   `kIgnore` (`lifecycle.cpp` line 135), so `result.torque` stays at its `NaN`
   default (`moteus_protocol.h` line 301) and the assignment never fires; and
   `export_state_interfaces` publishes position and velocity only
   (`lifecycle.cpp` lines 323–332). The field is dead in both directions.

Item 4 is the interesting one because the trade is real: dropping torque from the
query shortens every reply frame by one `kFloat`, which is bus time on a cycle
that runs at the controller rate; the cost is that no torque telemetry exists, and
the leftover assignment makes the code look as if it does. It is kept rather than
deleted for the same reason as the unused `stop_decel_time_`/`stop_final_vel_`
members: a refactor that also deletes things is a refactor whose diff cannot be
read as "nothing changed" (`docs/BUILD-NOTES.md` §7.2). That is a defensible policy
with a real price — dead code that a reader must re-derive as dead.

**What it costs.** A second arm needs code edits, not a configuration file, for
item 1 and item 4. The generic-looking `SystemInterface` invites the opposite
assumption.

Unmeasured; the reasoning is that all four are parameters with this arm's values
as defaults, and only item 4 changes behaviour without any parameter being set.
Establishing `grav_k2`/`grav_k3` requires joint torque measurements on hardware
(`Open questions` item 4).

**One-line answer.** The plugin is arm6's, not generic — gravity keyed on motor 2
and 3, the gripper on Joint7/motor 7, the first joint's direction as −1 — and it
carries a torque path that is dead at both ends because the query asks for
`kIgnore`.

---

## Q8. If this were done again, what would change?

Three things, in order of how much they cost the first time.

**1. The checkout would live under `$HOME` from the first command.** Colima mounts
`$HOME` and nothing else, and a bind mount of a path under `/Volumes` is created
and left empty with exit code 0 (`docs/BUILD-NOTES.md` §2). The cost was not the
discovery — it takes two `docker run` calls to prove — it was that the symptom is
`Summary: 0 packages finished`, which reads as an empty workspace. That forced the
`rsync`-to-`$HOME` ritual in every build recipe (`docs/BUILD-NOTES.md` §2,
`docs/flash-budget.md` §1, `tools/check_transport.sh` lines 17–18) and the
explanation in `README.md`. If redone: one wrapper script that refuses to build
from `/Volumes`, so the trap is a one-line error instead of a silent zero.

**2. Every count in a document would be generated or omitted.** Whenever source
lines, file counts or package disk sizes change, manual counts in prose go stale.
A reader who checks one line count and finds it off stops trusting the rest of
the table. Counts should either be regenerated from a single command quoted next
to them or omitted from prose.

**3. The transport rename would keep the word that explains it.**
`SynchronousSocketcanTransport` → `CanFdTransport` made the class name consistent
with the rest of the tree and dropped the only word that says why the class
exists rather than using `mjbots::moteus::Socketcan` (see Q5). If redone:
`BlockingCanFdTransport`, or the same name with the rationale in the file header
and a line in `docs/layers.md`.

**One-line answer.** Put the checkout under `$HOME` before the first build, keep
every doc count tied to a reproducible command, and keep "Blocking" or
"Synchronous" in the transport class name.

---

## Open questions / measurements owed

Each of these is a claim this repository does not make, because making it would
require hardware it has never had. They are listed with the check that would
close them and the file that would record the result.

1. **CAN bus timing.** Requires a CAN bus timing capture: the worst-case
   duration of one `BlockingCycle` with six joints plus a gripper on a real
   interface, at the configured bit rates, and whether 50 ms `min_rcv_wait_ns`,
   2 ms `poll_grace_ns`, 5 `max_lost_polls` and 0.2 s `stale_after_s` are the
   right four numbers for it (Q3, Q5). Record in `docs/BUILD-NOTES.md` §5, which
   currently lists the same gap as prose.
2. **Whether the plugin drives a joint at all.** Requires a bench run with a CAN
   interface and one motor: `on_configure`'s startup gate, the per-joint
   seen/missing accounting, and the 100 ms watchdog actually stopping a command
   stream when the host stops writing (Q6, Q7).
3. **The `fdcanusb` branch.** Requires a hardware test with a USB adapter: the
   branch at `lifecycle.cpp` lines 172–180 is the default in the shipped
   deployment file (`arm6.real.urdf.xacro` line 5) and is exercised by nothing in
   this repository (Q5).
4. **Gravity coefficients.** Requires joint torque calibration on hardware:
   `grav_k2` and `grav_k3` default to `0.0`, so the compensation in `command.cpp`
   lines 98–102 is currently inert; the correct values are load- and
   assembly-specific (Q7, and `README.md` "Documented limits").
5. **Whether torque deserves the bytes.** Requires a bus-load measurement: what
   one extra `kFloat` per reply costs at the control rate, and therefore whether
   `query_format_.torque` should stay `kIgnore` while `state_effort` is computed
   (Q7).
6. **Whether the 700-line ceiling survives the next unit.** Not a measurement but
   an open number: the next split (Circle demos, or `joy_stick_controller.cpp` at
   650) will show whether the ceiling is doing work or merely being obeyed (Q2).
