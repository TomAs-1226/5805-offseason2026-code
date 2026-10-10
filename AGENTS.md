# AGENTS.md: Numbers (team 5805)

Instructions for AI coding agents working in this repo. For humans, `README.md` and `docs/` are the
guide.

From 2026-10-08 the GPT agents write the code here and Claude checks it. Read, in this order:

1. `~/dev/devtools/AGENTS.md` - the method every repo on this machine shares: the `devtools` commands,
   the push rule, the toolchain.
2. `docs/HANDOFF.md` - where this robot stands today: what is on it, what has never run on hardware,
   what Thomas still has to answer.
3. `docs/SHOP_PLAN.md` - the order of work for the next session on the robot.
4. `docs/CATALYST_DELTAS.md` and `docs/NOTES.md` before changing behaviour that came from Team 581.

## What this is

This checkout is the 2026-10-08 SoCal preparation branch `codex/socal-alpha7`, based on `fac4c7b`.
It uses installed WPILib 2027 alpha-7, Phoenix 26.70.0-alpha-2, and an included source build of
`../FrcCatalyst-alpha7`; no local Maven release is overwritten. Use this checkout to build the
migration. Deployment and hardware/firmware changes require the shop checks in `docs/SHOP_PLAN.md`.
The alpha-6 `systemcore` checkout remains the previously established robot line. The following
handoff describes that older line and is retained as context:

Team 5805's competition robot "Numbers": a port of Team 581's 2026 robot onto Systemcore and the
Catalyst library. WPILib 2027 alpha-6, Commands v3, Phoenix 6 26.50.0-alpha-1, Catalyst
`2.0.0-rc.4-a6` from the local Maven repository (built from
`~/dev/_worktrees/FrcCatalyst-systemcore-alpha6`). First competition: about 2026-10-09.

| Checkout | Branch | |
|---|---|---|
| `~/dev/_worktrees/5805-offseason2026-code-systemcore` | `systemcore` | **this one: the robot's code. Build and deploy from here.** |
| `~/Desktop/5805-offseason2026-code` | `master` | the roboRIO / WPILib 2026 line. Not what the robot runs. |
| `~/dev/_worktrees/5805-offseason2026-code-optimize`, `-aiming`, `-integration` | | merged or superseded. Do not edit. |

The remote is GitHub only (`TomAs-1226/5805-offseason2026-code`). There is no Forgejo copy of this repo.

## Commands

    devtools gradle -- build                         # compile and every test, about 6 minutes
    devtools gradle -- test --tests '*SweepPathsTest'   # one class
    devtools gradle -- simulateJava                  # the simulator
    python tools/deploy.py                           # deploy; refuses while enabled; checks the commit on the robot
    python tools/preflight.py                        # read-only advisory robot/camera report; --camera 10.58.5.11 adds an explicit camera
    python tools/record.py                           # one CSV per enabled stretch, into recordings/<date>/

- There is no `java` on PATH. Always `devtools gradle`, never `./gradlew` directly.
- Tests run one JVM per class. Gradle replays a cached pass for an unchanged re-run: to repeat a test,
  `cleanTest test --no-build-cache`.
- `NumbersShootingSimTest` sometimes fails when the whole suite runs under load and passes alone. Run it
  alone before believing a failure.
- The robot is `10.58.5.2`. `curl "http://10.58.5.2:1250/?action=getdevices"` lists every CAN device.

## Rules

- **Team code lives here and only here.** Nothing specific to 5805 goes into a Catalyst repo, and
  nothing is pasted from a Catalyst repo into this one: the library is a dependency.
- **No other team's libraries.** 581's field model and numbers are fine as data. Path following, logging
  and behaviours are Catalyst's or this repo's own.
- **The robot shoots only while the button is held.** No latched shooting, anywhere.
- **The CAN ids and names in Tuner X are the truth.** Change the code to match the robot, never the
  robot to match the code.
- **Never push unless Thomas asked in the session.** Never bypass the pre-push hook.
- **Preflight is advisory only.** `python tools/preflight.py` and Driver Station Bring-up > System check (available after its updated build is deployed) report diagnostics; they never gate field loading, robot startup, or DS enable. Do not confuse the read-only System check with Bring-up > Wheel directions (on blocks), which is an actual motor test. E-stop, calibration/travel/current protections and the disabled-only deploy guard remain active.
- **Deploy only to a disabled robot,** with `tools/deploy.py`. Nobody types on the Driver Station laptop
  while the robot is enabled: the 2027 Driver Station e-stops on the space bar even when unfocused.
- Files are UTF-8 without a BOM. Do not write them with Windows PowerShell 5.1.
- Fix what poses a real problem. Do not tidy this code for the sake of tidying, this close to an event.

## Traps in this code

- **`TunableNumber` is switched off at boot** (`TunableNumber.disableTuning()` in `Numbers`). Anything
  built on it returns its default whatever a dashboard says. A live knob here is a plain NetworkTables
  entry: `/Catalyst/Numbers/Shooter/RpmTrim`, `/Catalyst/Numbers/Hopper/*`. Twelve shot/intake settings
  now persist separately in `numbers-tuning.properties`; flywheel kP/kS/kV apply asynchronously while
  disabled and report native acceptance under `Numbers/Shooter/Gains`. Check saved/applied status.
- **Driver Station options go back to their code default at every restart** (`config/DSOptions.java`).
  A switch flipped in the pit does not survive. To turn something off for a match, change the default.
- **`/home/systemcore/numbers-setup.properties` stores wheel zeros and intake/hood travel.**
  Without it the drive guard refuses to drive. Thomas waived the separate backup stage for the
  October 8 shop session. Reuse existing calibration; if erased, redo zeros/travel before driving.
- **The heading is the gyro's alone.** Vision never corrects it after the first fix while disabled.
  The robot must be powered on square to the field, facing away from the driver station.
- **Commands v3 needs two `--add-opens` JVM flags** (already in `build.gradle`). Without them the robot
  boots and dies on its first command.
- **Check both alliances.** Paths and poses are written for Blue and flipped; Red has been wrong before.
- **The intake rests in, and a shot brings it out.** An auto has to cancel the stow before it can fire.
- Placeholders (`Constants.isPlaceholder`, `/Catalyst/Numbers/Placeholders`) mark numbers that are still
  another team's or a guess. The camera mount is one of them.
