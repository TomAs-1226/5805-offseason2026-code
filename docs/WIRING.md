# Numbers — wiring plan

For the person holding the crimper. Every number here is either from the Catalyst
[Wiring Planner](https://tomas-1226.github.io/FrcCatalyst/tools/wiring/) and
[CAN ID Planner](https://tomas-1226.github.io/FrcCatalyst/tools/canids/), or marked as a guess in
[Unverified / assumed](#unverified--assumed) at the bottom. Nothing in between.

Both planners are single-file browser pages with no headless entry point, so their logic was read out
of the source and applied by hand — `CAT` (device table), `PDUS` (channel map), `BREAKOUTS` (MPM),
`FRAME_RATES` and `utilizationOf()` (CAN load). The numbers are the tools' own; the arithmetic was
done here. Open either tool and type the plan in if you want the same answer from the page.

---

## 1. Read this first — my interpretation

Correct me here and the rest of the document follows. Three readings of what you said:

| You said | I read it as |
|---|---|
| "the back 4 motors occupy the 4 middle slots from 4567" | The **two rear swerve modules' four motors** — back-left drive, back-left steer, back-right drive, back-right steer — on PDP channels 4, 5, 6, 7. Your "4 middle slots" is exactly the PDP's 30 A block (4–11), which is physically between the two 40 A blocks. |
| "the front should be 2 minipdps taking 2 slots on the left and the drive taking slots elsewhere" | Two **REV Mini Power Modules**, each fed from its own PDP channel, both channels in the left-hand column; the MPMs sit at the front of the robot. The **front two modules' four motors go on the other column**. |
| "we are using a can range and not a canivore" | Two separate facts, both checked below: **there is no CANivore** (§4a), and **the CANrange replaces 581's beam-break** (§5). |
| "the can bus on the systemcore is canfd capable … push the 5mbit to 8 mbits" | Half right, and the half that is wrong matters. The silicon **is** FD-capable (MCP2518FD); the shipped OS brings all five buses up as **classic CAN 2.0 at 1 Mbit**, and the motors do not decide that. Settle it with one line on the robot — **§2c** and **§4a**. |

**If "the back 4 motors" meant something else** — the four shooter motors, say, or the four motors at
the physical back of the superstructure — stop and tell me, because §3's table is wrong and nothing
downstream of it is worth reading.

---

## 2. STOP — two things to settle before anyone crimps

### 2a. The motor count does not fit the PDP. Short by 7 channels.

`Constants.java` lists **21 motors**: 4 drive, 4 steer, 2 deploy, 2 intake, 2 conveyor, 2 feeder,
1 hood, 4 shooter. Every one is a TalonFX and the Wiring Planner gives every TalonFX-family motor its
own breaker channel (`feed:'breaker'`).

```
21 motor channels + 2 MPM feed channels = 23 channels needed
CTRE PDP                                = 16 channels
                                          ---------------
                                          7 short
```

A REV PDH would not save it either (20 breaker channels, still 1 short before the MPMs).
**The MPMs cannot absorb the overflow**: an MPM output is a fused low-current output
(`BREAKOUTS.MPM.accepts = ['fused','can']`) and a motor is neither.

Three ways out, in the order I'd try them:

1. **Count the motors actually on Numbers.** The device list in `Constants.java` is team 581's comp
   bot copied wholesale as a proposal — the file says so itself. If Numbers has one intake roller
   instead of two, or two shooter wheels instead of four, the problem disappears. This costs five
   minutes and is the first thing to do. (Partly answered on 2026-10-06: 18 of the 21 motors showed
   up on the buses, including all four shooter wheels and both deploy motors. The two intake rollers
   and the hood did not answer, so the count on the robot is not known yet: it is between 18 and 21.
   With the 2 MPM feeds that is 20 to 23 channels against the PDP's 16, so it is short either way.)
2. **Double up the mechanically-coupled leader/follower pairs** on one channel each. Deploy, intake,
   conveyor and feeder are each a leader plus an opposed follower; the shooter is one leader plus
   three followers. Collapsing them saves 6 channels and brings the total to 17 — still 1 over.
   **I am not signing this off**: whether one PDP channel may feed two motor controllers is an
   FRC rule question (the "one branch circuit, one breaker" rules and their exceptions), the 2026
   REBUILT manual is not in front of me, and the Wiring Planner does not model it. Look up the
   R-number yourselves before you do it.
3. **Reduce the mechanism count on purpose** for the offseason — e.g. run the shooter as two motors.

Until one of those is decided, §3's table stops at the 10 channels your instruction pins down and
leaves the mechanism motors in a named overflow list. That is deliberate: a slot table with invented
assignments is worse than a short one.

### 2b. Channels 4–7 are 30 A bays, and two Kraken X60s are going in them

The Wiring Planner's channel map for a CTRE PDP:

```js
PDP: chans: [ 0,1,2,3 → 40 A ] + [ 4..11 → 30 A ] + [ 12,13,14,15 → 40 A ]
note: 'Channels 0–3 and 12–15 are the 40 A bays; 4–11 are 30 A.'
```

The same tool gives **Kraken X60 → 40 A breaker, 12 AWG** and **Kraken X44 → 40 A breaker, 12 AWG**.
So channels 4 and 6, carrying the two rear **drive** Krakens, are asking for a 40 A branch out of a
30 A bay. That is a real conflict, not a formality — the bay's rating is what sets the breaker, and
the breaker is what sets the wire.

The two rear **steer** motors (Kraken X44, 8 A running) are genuinely happy at 30 A / 14 AWG. The two
rear **drive** motors are not.

**One-line fix that keeps the spirit of your layout** — every X60 in a 40 A bay, every X44 in a 30 A
bay, MPMs on 30 A bays:

| | your layout | the fix |
|---|---|---|
| rear drive motors | 4, 6 (30 A bays) | **0, 1** (40 A bays) |
| rear steer motors | 5, 7 | **4, 5** (30 A bays, 14 AWG) |
| MPM feeds | 0, 1 (40 A bays) | **10, 11** (30 A bays) |
| front four motors | 12–15 | 12–15, unchanged |

It uses the same ten channels and leaves the same six free, so it fixes 2b and does nothing for 2a.
§3 gives your layout; take the fix if you agree with it.

### 2c. Not a blocker, but measure it in the first ten minutes: is `can_s2` FD?

**The wiring in §4c is identical whether the bus is CAN FD or classic CAN 2.0** — that is why this is
not in the STOP list. But the answer decides your odometry rate (250 Hz vs 100 Hz) and whether every
utilisation figure in this document is right or pessimistic by about 2×, so it is worth one line on the
robot before the session gets busy:

```java
CatalystCANBus.of("can_s2").isFD();
```

You are right that the silicon is FD-capable — Systemcore's buses are MCP2518FD controllers. You are
not right that using X60s and X44s makes the bus run FD, and the 8 Mbit figure does not survive the
arithmetic. **§4a** has all of it: what the library actually says, what FD is worth on an 8-byte Phoenix
frame (about 2× at 5 Mbit, not 5×), the utilisation table worked both ways, and what to do under each
answer.

---

## 3. PDP — slot by slot

**CTRE Power Distribution Panel.** Battery → 120 A main breaker → PDP V+, 6 AWG. Battery − → PDP V−,
6 AWG.

Breaker and gauge come from the Wiring Planner: *"40 A motor runs → 12 AWG; 30 A → 14 AWG; Systemcore,
radio, LEDs → 18 AWG"*, and per device from its `CAT` table. `typ` is **running** current, never stall.

| Ch | Bay | Device | Motor | Breaker | Gauge | Running | Notes |
|---:|---|---|---|---:|---|---:|---|
| 0 | 40 A | **MPM #1** feed | — | 20 A | 14 AWG | ~10 A | see §3b. ⚠ a 40 A bay spent on a 10 A load |
| 1 | 40 A | **MPM #2** feed | — | 20 A | 14 AWG | ~5 A | see §3c. ⚠ same |
| 2 | 40 A | *free* | | | | | available for a mechanism motor |
| 3 | 40 A | *free* | | | | | available for a mechanism motor |
| 4 | 30 A | Back-left **drive** | Kraken X60 | ⚠ **see 2b** | ⚠ | 12 A | tool wants 40 A / 12 AWG; bay is 30 A |
| 5 | 30 A | Back-left **steer** | Kraken X44 | 30 A | 14 AWG | 8 A | ✓ fits the bay |
| 6 | 30 A | Back-right **drive** | Kraken X60 | ⚠ **see 2b** | ⚠ | 12 A | tool wants 40 A / 12 AWG; bay is 30 A |
| 7 | 30 A | Back-right **steer** | Kraken X44 | 30 A | 14 AWG | 8 A | ✓ fits the bay |
| 8 | 30 A | *free* | | | | | 30 A bay — a steer-class motor only |
| 9 | 30 A | *free* | | | | | " |
| 10 | 30 A | *free* | | | | | " |
| 11 | 30 A | *free* | | | | | " |
| 12 | 40 A | Front-left **drive** | Kraken X60 | 40 A | 12 AWG | 12 A | ✓ |
| 13 | 40 A | Front-left **steer** | Kraken X44 | 40 A | 12 AWG | 8 A | ✓ (30 A / 14 AWG also fine) |
| 14 | 40 A | Front-right **drive** | Kraken X60 | 40 A | 12 AWG | 12 A | ✓ |
| 15 | 40 A | Front-right **steer** | Kraken X44 | 40 A | 12 AWG | 8 A | ✓ (30 A / 14 AWG also fine) |

**Overflow — 13 mechanism motors, 6 free channels.** Not assigned, by choice; see §2a.

| Mechanism | Motors | Wants | Bay needed |
|---|---:|---|---|
| Intake extender (deploy leader + follower) | 2 | 40 A / 12 AWG each | 40 A |
| Intake rollers (left + right) | 2 | 40 A / 12 AWG each | 40 A |
| Conveyor (top + bottom) | 2 | 40 A / 12 AWG each | 40 A |
| Feeder (top + bottom) | 2 | 40 A / 12 AWG each | 40 A |
| Hood | 1 | 40 A / 12 AWG | 40 A |
| Shooter (top-right leader + 3 followers) | 4 | 40 A / 12 AWG each | 40 A |

Only the deploy and the shooter declare a motor model in code (`Kraken X60`). Intake, conveyor, feeder
and hood declare none — but Kraken X60, Kraken X44 and Falcon 500 all price identically in the
Wiring Planner (40 A / 12 AWG), so the breaker and gauge hold whichever of the three they turn out
to be. Running current does not (12 A vs 8 A).

**Nothing else needs a PDP channel.** The Wiring Planner marks every CANcoder, the Pigeon 2 and the
CANrange as `feed:'can'` — *"draws its power from the CAN connector and needs no channel at all"*.

### 3a. Running current

Tool model: `typ` summed over every powered device, plus 3 A for the controller and 1 A for the radio,
against the 120 A main.

```
8 drivetrain motors     4×12 + 4×8   = 80 A
13 mechanism motors     13×12 (worst) = 156 A     ← unknown models; 12 A each is the pessimistic read
3 Limelight 4s          3×3          =  9 A
network switch                        =  1 A
Systemcore                            =  3 A
radio                                 =  1 A
```

Drivetrain + electronics alone is 94 A. Adding 13 mechanism motors at their *running* figure exceeds
the 120 A main on paper. The tool's own wording: *"the 120 A main is time-delayed so brief bursts are
fine, but watch sustained current and battery sag."* Motors never all run at once on this robot — the
shooter and the drivetrain do overlap, though, so this is a thing to watch on the first full-power
run, not a thing to fix on paper. The power manager already caps currents in software
(`frc/robot/managers/`).

### 3b. MPM #1 — vision and network, front left

REV Mini Power Module: six fused outputs from one PDP channel. The tool states no per-output amp
limit — *"Fuse each for its device"* — and the whole module sits behind one channel, so all six
outputs share that one breaker.

| Out | Device | Address | Fuse | Gauge | Running |
|---|---|---|---:|---|---:|
| F0 | Limelight 4 — `limelight-shooter` | 10.58.5.11 | 5 A † | 18 AWG | 3 A |
| F1 | Limelight 4 — `limelight-left` | 10.58.5.12 | 5 A † | 18 AWG | 3 A |
| F2 | Limelight 4 — `limelight-right` | 10.58.5.13 | 5 A † | 18 AWG | 3 A |
| F3 | Network switch | — | 5 A † | 18 AWG | 1 A | 
| F4 | *spare* | | | | |
| F5 | *spare* | | | | |

Module total ~10 A behind a 20 A breaker on channel 0.

† **My number, not the tool's.** The tool gives 20 A as the ceiling a Limelight's `feed:'fused'` entry
allows, which is a wire-and-bay figure. A 3 A camera behind a 20 A fuse is protected by nothing. 5 A
is the smallest standard size comfortably above its draw — confirm against Limelight's own spec.

⚠ The network switch is `feed:'reg'` in the tool — *"needs a regulated supply, never battery
voltage"*, which means a **VRM**, not a fused MPM output. If your switch takes 12 V raw (many FRC
switches do), F3 is fine. If it does not, put a VRM on an MPM output and the switch on the VRM.

### 3c. MPM #2 — control power, front right

**⚠ This module has no confirmed load.** Everything in the robot's device list is either a motor
(needs a breaker channel, not an MPM), a CAN sensor (powered off CAN), or already on MPM #1. Below is
what I'd *guess* you want it for. Every row is an assumption.

| Out | Device | Fuse | Gauge | Running | |
|---|---|---:|---|---:|---|
| F0 | RPM (Radio Power Module) → radio | 20 A | 18 AWG | 1 A | RPM is `feed:'fused'`, so it may hang off an MPM output |
| F1 | VRM, if the switch needs regulated 12 V | 20 A | 18 AWG | — | see §3b |
| F2 | ⚠ Systemcore 12 V | — | 18 AWG | 3 A | **check the PDP first** — see below |
| F3–F5 | *spare* | | | | |

⚠ **Systemcore power is the one row I will not fill in.** The Wiring Planner routes it from
`"PDP (see note)"` and raises a checklist warning of its own: *"Systemcore power — check this against
your hardware."* The CTRE PDP has dedicated small fused outputs alongside its 16 breaker channels and
whether Systemcore belongs on one of those, on an MPM output, or somewhere else is not something I
can answer from here. Read the PDP's own label.

If MPM #2 has no real load, **drop it** and give channel 1 back to a mechanism motor. That is one of
the seven you are short.

---

## 4. CAN — five buses, one per Systemcore port

### 4a. No CANivore — and the CAN FD question, settled in one line on the robot

`Constants.DRIVETRAIN_BUS` used to be `"5805CANivore"` (581's). There is no CANivore, so it is `can_s2`
now, and the thirteen drivetrain devices answered on it on 2026-10-06 (§4c). Whether it came up FD was
not recorded that day; §4a's check is still open.

**The good news up front: the bus assignment in §4c is the same under every answer below.** Nothing in
this section blocks wiring. What it changes is your odometry rate and how much headroom you have — not
which wire goes where.

#### Is `can_s2` CAN FD or CAN 2.0? Capability and configuration are different answers.

**"The CAN bus on the Systemcore is CAN FD capable" — correct, and the library confirms it.** From
`CatalystCANBus.java:19`, read out of the Systemcore OS image:

> *"they are **MCP2518FD** controllers on shared SPI hosts"*

An MCP2518FD is an FD controller. The silicon is not the limit.

**"Since we are using X60 and X44s we should be able to push 5 Mbit to 8 Mbit" — this is where it comes
apart, in three places.**

1. **The motors do not decide the bus rate.** A Kraken X60 and X44 are both TalonFX and both support
   FD, so they are *necessary* and not *sufficient*. The rate is a property of the bus: the OS brings
   the controller up at a bitrate, and **every node on that bus must agree**. One classic-only device
   on an FD bus does not run slower — it errors on frames it cannot parse and takes the bus down.
2. **The shipped OS brings all five up as CAN 2.0, FD off.** Four independent statements in the
   library, all pointing the same way:

   | Source | Says |
   |---|---|
   | `CatalystCANBus.java:78-79` | *"These are the CAN FD capable ones; Systemcore's five run CAN 2.0 at 1 Mbit/s in the shipped OS configuration."* |
   | `CatalystCANBus.java:202-204` | `isFD()` → *"Systemcore's five report false **on the shipped OS**."* |
   | `CANBusPlanner.java:54` | *"Systemcore runs its own buses at 1 Mbit/s **with FD off**, so this is the right frame model for them."* |
   | `CANBusPlanner.java:59-60` | `BUS_BITS_PER_SECOND = 1_000_000.0` — *"Systemcore brings every one of its buses up at 1 Mbit/s, CAN 2.0."* |

   The first of those reads as a contradiction of the MCP2518FD note and is not one: it means "the
   ones brought up *as* FD", contrasting Motioncore with Systemcore. **Capable silicon, classic
   configuration.** That distinction is the whole answer.
3. **I cannot source 8 Mbps, or 5 Mbps, from anything on this machine.** A grep for `Mbps`, `Mbit`,
   `bitrate`, `baud` and `data phase` across the whole Catalyst library and all of its documentation
   returns **only 1 Mbit/s figures**. No CTRE-published FD data rate appears anywhere. I am not
   putting a number in this document that I cannot source. (8 Mbps is plausibly the MCP2518FD's own
   datasheet ceiling rather than anything CTRE supports on a TalonFX — but that is memory of the part,
   not something I read, so treat it as unverified either way.)

#### And CAN FD is worth much less than the ratio suggests

This is the part worth reading even if `isFD()` comes back true. **CAN FD speeds up the data phase
only.** Arbitration, the ID field, ACK, EOF and the inter-frame gap all stay at the *nominal* rate
(1 Mbit/s). Phoenix status frames carry **8 data bytes**, so the fast part of the frame is the small
part.

Per 8-byte extended frame, in microseconds — **my arithmetic, not the tools'; neither planner models
FD at all:**

| | arbitration @1 Mbit | data phase | tail @1 Mbit | total | effective bits/frame |
|---|---:|---:|---:|---:|---:|
| CAN 2.0, 1 Mbit | — | — | — | **135 µs** | 135 (the tools' figure) |
| CAN FD, 1/**5** Mbit | 36 bits → 36 µs | ~95 bits → 19 µs | 13 bits → 13 µs | **~68 µs** | ~68 |
| CAN FD, 1/**8** Mbit | 36 bits → 36 µs | ~95 bits → 12 µs | 13 bits → 13 µs | **~61 µs** | ~61 |

**So FD at 5 Mbit is about 2× the throughput, not 5×. And 8 Mbit over 5 Mbit buys roughly 10%,**
because 49 of those 68 µs are already running at the nominal rate and no data-phase speed touches
them. Chasing 8 Mbit on an 8-byte payload is effort spent on a tenth of a problem.

#### The numbers, worked both ways

**These were worked for the bus plan as drawn, before the first hardware day, and have not been
redone.** On 2026-10-06 the robot showed the conveyor on `can_s0` with the shooter and feeder, the
deploy's two motors on `can_s3`, and nothing on `can_s4` (§4c). So the `can_s0`, `can_s3` and `can_s4`
rows and the two controller rows below are the plan's, not the robot's; the drivetrain row is unchanged.
(`TODO(verify)`: redo them with `CANBusPlanner` for the buses as found.)

Drivetrain on `can_s2`: 8 TalonFX @ 250 f/s + 4 CANcoders @ 100 + Pigeon 2 @ 100 = **2500 frames/s**
(CAN ID Planner's `FRAME_RATES`).

| Bus | frames/s | CAN 2.0 @ 1 Mbit | FD @ 1/5 Mbit | FD @ 1/8 Mbit |
|---|---:|---:|---:|---:|
| `can_s2` drivetrain + Pigeon | 2500 | **33.8%** | 17.0% | 15.3% |
| `can_s0` shooter tower | 1350 | 18.2% | 9.2% | 8.2% |
| `can_s1` hopper CANrange | 200 | 2.7% | 1.4% | 1.2% |
| `can_s3` intake + conveyor | 800 | 10.8% | 5.4% | 4.9% |
| `can_s4` intake extender | 400 | 5.4% | 2.7% | 2.4% |
| **SPI2** (`s0`+`s1`) | 1550 | 20.9% | 10.6% | 9.4% |
| **SPI1** (`s3`+`s4`) | 1200 | 16.2% | 8.2% | 7.3% |

Targets: **60% per bus, 100% per controller pair.** Every cell passes, in every column, by a wide
margin. Only the 1 Mbit column comes from the tools; the two FD columns are the same frame counts
against my effective-bits figures above.

**The drivetrain fits on one classic bus with 26 points to spare** — and that is the pessimistic read
twice over, because the tools price a TalonFX at 250 frames/s, which is the *250 Hz odometry* case. On
a classic bus Phoenix runs odometry at 100 Hz (below), so the real classic-bus figure is lower than
33.8%. **Bandwidth is not, and was never, the constraint on this robot.**

#### What actually changes: 100 Hz vs 250 Hz odometry

This repo's own `TunerConstants.java` carries CTRE's javadoc for the odometry parameter:

> *"The frequency to run the odometry loop. If unspecified or set to 0 Hz, this is **250 Hz on CAN FD,
> and 100 Hz on CAN 2.0**."*

`TunerConstants.createDrivetrain()` calls the constructor that **does not** pass a frequency, so
Phoenix picks. **It drops to 100 Hz by itself, silently, with no error and no code change.** 100 Hz is
still twice the 50 Hz robot loop and Phoenix's latency compensation works the same at either rate;
what you lose is finer interpolation between loops. Real, small, and not a reason to redesign a robot.

#### Check it on the robot — first ten minutes of the session

One line each. Put them in the console or a bring-up mode:

```java
CatalystCANBus.of("can_s2").isFD();                              // true or false, on YOUR OS image
SystemCoreStatus.getInstance().canBusUtilization(2);             // MEASURED, not estimated
CANBusPlanner.calibrate("can_s2", measured);                     // feed it back; a measurement beats a model
```

| `isFD()` | What it means | What to do |
|---|---|---|
| **`false`** (expect this) | Classic CAN 2.0, 1 Mbit. The 1 Mbit column above is live. Odometry is 100 Hz. | **Nothing.** Wire §4c as written. Note the 100 Hz in the build log so nobody hunts for a missing 250 Hz later. |
| **`true`** | The bus really is up as FD. Every estimate the tools produced is **pessimistic by about 2×**, and 250 Hz odometry is back with no code change. | Still wire §4c as written. But **every device on that bus must be FD-capable** — fine for TalonFX / CANcoder / Pigeon 2. ⚠ It rules out putting a **CTRE PDP** on an FD bus (legacy CAN 2.0 device); §7 suggests `can_s1` for it, which is fine because `can_s1` is a different bus. Re-run `calibrate()` per bus so `CANBusPlanner` and Preflight stop reporting doubled numbers. |

**Record the Systemcore OS image number in the build log either way.** This team runs image 13 and 14
for different Catalyst lines, they are not interchangeable, and whether a bus can be brought up FD at
all is a property of the image — so "we measured `isFD()`" is only a fact about the image you measured
it on. Catalyst 2.0.0-beta.2 / WPILib 2027 alpha-7 requires **beta 14**.

⚠ One more note for the shop: `ConsoleFeeds.java:50` and the `Constants` class javadoc both still say
"the CANivore". Comments, not behaviour, but they will mislead somebody at 11 pm. §7 fixes them.

### 4b. Why each bus got what it got

Three SPI controllers, not five independent lanes:

```
SPI2 → can_s0 + can_s1        (paired — they contend)
SPI3 → can_s2                 (alone)
SPI1 → can_s3 + can_s4        (paired — they contend)
```

`can_s2` goes to the drivetrain because you asked and because you are right: it is the heaviest group
(33.8%) and the only bus with a controller to itself.

That leaves four groups for two shared controllers. The CAN ID Planner's `suggest()` is greedy —
heaviest group first onto the **least-loaded controller** — and the point of that is to minimise the
*worst* controller, which means pairing heavy with light rather than light with light:

| Pairing | SPI2 | SPI1 | worst controller |
|---|---:|---:|---:|
| **shooter+CANrange / intake+extender** ✓ | 20.9% | 16.2% | **20.9%** |
| shooter+extender / intake+CANrange | 23.6% | 13.5% | 23.6% |
| shooter+intake / extender+CANrange | 29.0% | 8.1% | 29.0% |

The conveyor rides with the intake rollers rather than the shooter: it sits between them physically,
and it balances the two controllers (18.2 / 10.8 rather than 23.6 / 5.4). **That was the plan; the robot
differs.** On 2026-10-06 the conveyor's two Talons (named "Top Floor" and "Bottom Floor") were on
`can_s0`, the backpack, with the shooter and the feeder, and the deploy's two gearbox motors were on
`can_s3`, so `can_s4` carries nothing. `Constants` follows the robot: `SHOOTER_BUS` holds the conveyor,
`EXTENDER_BUS` is `can_s3`. The team's rule is that what Tuner X shows is the truth, so the pairing
arithmetic above is history, and it no longer fixes which wire goes where.

Every one of these is far under the tool's 60% per-bus and 100% per-pair targets, and every ratio above
is unchanged if the bus turns out to be FD (both columns scale by the same factor). The pairing barely
matters at these loads — which is itself worth knowing, because it means you may move a group for
wiring-length reasons without checking the arithmetic again.

### 4c. The table

Ids and buses are `Constants.java`'s, and since 2026-10-06 most of them were **read from the devices
themselves**: the thirteen on `can_s2`, the eight Talons on `can_s0` (the backpack) and the two intake
gearbox motors on `can_s3`. **The team's rule: the names and ids set in Tuner X are the source of truth,
and devices are never renumbered to suit the code.** The rows marked *plan* did not answer on any bus
that day and are still the plan's numbers: the intake rollers, the hood and the hopper CANrange (the
three Limelights are not on CAN). `can_s1` and `can_s4` showed nothing at all. Utilisation is the
**CAN 2.0 at 1 Mbit** figure from the plan before the first hardware day (§4a: not redone for the buses
as found); halve it if §2c says the bus is FD. Either way the wiring is the same.

**The chain order in this table is a proposal, not a record.** It was written before the ids were read
off the robot, and the physical order was not recorded on 2026-10-06, so check the order and where the
terminators sit against the harness before trusting either. The drivetrain's order is by
corner, which the device names confirm; the other buses' rows were re-laid for the devices found.

| Bus | SPI | Util (plan) | Device | Id | Type | Chain order | |
|---|---|---:|---|---:|---|---:|---|
| **can_s2** | SPI3 alone | **33.8%** | | | | | **drivetrain + Pigeon** |
| | | | *Systemcore can_s2* | | | — | **120 Ω** ⚠ only if it does not terminate itself — see below |
| | | | Pigeon 2 ("Gyro") | 23 | Pigeon2 | 1 | |
| | | | Front-left drive | 12 | TalonFX | 2 | |
| | | | Front-left steer | 11 | TalonFX | 3 | |
| | | | Front-left CANcoder | 19 | CANcoder | 4 | |
| | | | Front-right drive | 15 | TalonFX | 5 | |
| | | | Front-right steer | 14 | TalonFX | 6 | |
| | | | Front-right CANcoder | 16 | CANcoder | 7 | |
| | | | Back-right drive | 18 | TalonFX | 8 | |
| | | | Back-right steer | 17 | TalonFX | 9 | |
| | | | Back-right CANcoder | 13 | CANcoder | 10 | |
| | | | Back-left drive | 21 | TalonFX | 11 | |
| | | | Back-left steer | 20 | TalonFX | 12 | |
| | | | Back-left CANcoder | 22 | CANcoder | 13 | **120 Ω here** |
| **can_s0** | SPI2 | **18.2%** | | | | | **the backpack: shooter, conveyor, feeder (hood is plan)** |
| | | | *Systemcore can_s0* | | | — | **120 Ω** ⚠ |
| | | | Feeder bottom ("Bottom Transport") † | 27 | follower | 1 | |
| | | | Feeder top ("Top Transport") † | 24 | TalonFX | 2 | leads the feeder |
| | | | Conveyor bottom ("Bottom Floor") † | 25 | follower | 3 | |
| | | | Conveyor top ("Top Floor") † | 26 | TalonFX | 4 | leads the conveyor |
| | | | Hood — *plan* | 42 | TalonFX | 5 | did not answer |
| | | | Shooter bottom-left ("left lower") | 31 | follower | 6 | |
| | | | Shooter bottom-right ("right lower") | 32 | follower | 7 | |
| | | | Shooter top-left ("left upper") | 30 | follower | 8 | |
| | | | Shooter top-right ("right upper") | 33 | TalonFX | 9 | **leads the shooter**; **120 Ω here** |
| **can_s1** | SPI2 | **2.7%** | | | | | **hopper CANrange — plan; nothing answered** |
| | | | *Systemcore can_s1* | | | — | **120 Ω** ⚠ |
| | | | Hopper CANrange — *plan* | 43 | CANrange | 1 | **120 Ω here**; did not answer |
| **can_s3** | SPI1 | **10.8%** | | | | | **intake: the deploy gearbox motors; the rollers are plan** |
| | | | *Systemcore can_s3* | | | — | **120 Ω** ⚠ |
| | | | Intake left — *plan* | 26 | TalonFX | 1 | leads the intake; did not answer |
| | | | Intake right — *plan* | 27 | follower | 2 | did not answer |
| | | | Deploy leader ("Right Intake Gearbox") ‡ | 38 | TalonFX | 3 | |
| | | | Deploy follower ("Right Intake Gearbox") ‡ | 39 | follower | 4 | **120 Ω here** |
| **can_s4** | SPI1 | **5.4%** | | | | | **nothing: no device on it** |
| | | | *Systemcore can_s4* | | | — | no device, so no chain and no terminator needed |

† The Talons are named by what they do, and **the code reads Floor as its conveyor and Transport as its
feeder.** That is the programmer's reading of the names, not yet confirmed by the team.

‡ Both gearbox motors carry the same name in Tuner X, so which is the left and which the right is not
known, and `Constants` calls 38 the leader and 39 the follower by id alone. They are Kraken X44s and
are **not Pro-licensed** (`docs/BRING_UP.md`, step 10). Ids 26 and 27 are on both `can_s0` (conveyor
top, feeder bottom) and `can_s3` (the planned intake rollers): legal, since each bus is its own id
space, and a trap for anything that takes an id alone, Find motor included.

Controllers, from the plan's figures and not redone for the buses as found (§4a): SPI2 = 20.9%,
SPI3 = 33.8%, SPI1 = 16.2%. All under the tool's targets.

**Terminators.** The Wiring Planner's rule: *"Daisy-chain CANH/CANL device to device — it is a chain,
not a rail with taps. 120 Ω at both ends of every bus."* Four buses have devices on them (`can_s4` has
none), so **four far-end terminators** at the last device in each chain above.

⚠ **The Systemcore end is an open question and the tool says so.** From
`advanced/systemcore.md`, under *Facts we could not verify*:

> *"Whether Systemcore terminates its own CAN buses. The roboRIO had a 120 Ω terminator built in.
> Nothing in Limelight's or WPILib's documentation says whether Systemcore does, on any of its five
> buses. The wiring tool asks you to check rather than assuming either way."*

Check it with a multimeter across CANH/CANL at the Systemcore port with nothing else connected: ~120 Ω
means it terminates itself and you add nothing; open circuit means you add a terminator at that end
too. Do this once, for one port, before wiring five buses.

**Two constraints the table already respects — don't break them when you move a wire:**

- A Phoenix **follower must be on the same bus as its leader**. Feeder, conveyor, intake, deploy and
  the three shooter followers are all with their leaders.
- A **fused CANcoder must be on the same bus as its steer motor**, and Phoenix swerve needs all four
  modules *and* the Pigeon on one bus. That is why `can_s2` carries 13 devices and is not split.

### 4d. Duplicate-id check

Redone by hand on 2026-10-06 for the ids now in `Constants.java` (`CanPlanTest` is what enforces it in
code). Ids only have to be unique within a bus:

| Bus | Ids | Devices |
|---|---|---:|
| `can_s2` | 23 (Pigeon), 12, 15, 18, 21 (drive), 11, 14, 17, 20 (steer), 19, 16, 13, 22 (CANcoder) | 13 |
| `can_s0` | 30-33 (shooter), 25-26 (conveyor), 24 and 27 (feeder), 42 (hood, plan) | 9 |
| `can_s1` | 43 (CANrange, plan) | 1 |
| `can_s3` | 38-39 (deploy), 26-27 (intake rollers, plan) | 4 |
| `can_s4` | none | 0 |

27 devices in the plan, no id repeated on any bus. **The motor ids are no longer all different across
the robot:** 26 and 27 are each used twice, on `can_s0` (conveyor top, feeder bottom) and on `can_s3`
(the planned intake rollers). That is legal, and it follows from the team's rule that the ids in Tuner X
are never changed to suit the code; if the intake rollers turn up with other ids, the code takes theirs.
The CANrange's 43 is clear of every motor id. The earlier run of `catalyst_can_conflicts` was on 581's
ids and is no longer the check.

---

## 5. The CANrange — does anything need changing? No.

The second half of *"we are using a can range and not a canivore"* checks out clean. The code already
expects a CANrange and has no beam-break anywhere:

- `Constants.Mechanisms.HOPPER_CANRANGE` (id 43) exists.
- `Numbers.java:1264-1269` builds a real `com.ctre.phoenix6.hardware.CANrange` and claims it in
  `CANRegistry`.
- `HopperManager` takes a `hopperFull` boolean, fed from
  `hopperCanRange.getDistance() < HOPPER_FULL_DISTANCE_METERS` (`Numbers.java:316-317`).
- `NumbersChecks.java:55` checks it answers on the bus; `DSOptions.USE_CANRANGE` switches it off.
- `HopperManager`'s own comments record 581's beam-break history as *history*: the fallback when the
  CANrange is unavailable is `intake.hasBeenIntaking()`, not a digital input.
- A grep for `beambreak` / `beam break` across `src/` returns **nothing**.

`SmartIo.TOWER_SENSOR` is a separate sensor (581's tower sensor, moved from DIO 9 to SmartIO 0) and is
not the hopper's.

**So: only the bus assignment moved.** `HOPPER_CANRANGE` is on `SENSOR_BUS` (`can_s1`) in the code now.
No logic change, no new device, nothing to unwire. It did **not** answer on 2026-10-06: id 43 and
`can_s1` are still the plan (`placeholder(...)` in `Constants`), and nothing answered on `can_s1`.

---

## 6. Do this in order

**Steps 1–3 are all checks, they cost about fifteen minutes between them, and each one can invalidate
something downstream. Do them before anyone crimps.**

1. **Count the motors on the robot** and compare against §2a's list of 21. This decides whether the
   PDP plan is possible at all. Five minutes; do it before anything else.
2. **Run `CatalystCANBus.of("can_s2").isFD()` on the robot**, and read
   `SystemCoreStatus.getInstance().canBusUtilization(n)` for each bus in use. §4a has the table of what
   to do under each answer — short version: **the wiring in §4c does not change either way**, but
   `false` means 100 Hz odometry and `true` means every estimate in this document is pessimistic by
   about 2×. Feed the measured numbers back with `CANBusPlanner.calibrate(bus, u)`. **Write the
   Systemcore OS image number in the build log** while you are there.
3. **Meter one Systemcore CAN port** for ~120 Ω across CANH/CANL, nothing else attached (§4c).
   Answers the terminator question for all five buses at once.
4. **Decide 2b** — your channel layout, or the swap that puts every X60 in a 40 A bay.
5. **Read the PDP's label** for where Systemcore's 12 V is meant to come from (§3c).
6. Main breaker and battery leads: 120 A breaker, 6 AWG, breaker cover.
7. **Power, drivetrain first** — the ten channels in §3 that are settled. Label both ends of every
   run with its channel number. Red = +12 V, black = ground.
8. **Power, mechanisms** — only once steps 1 and 4 are resolved.
9. **MPM #1** on its channel, then its four outputs. MPM #2 only if step 5 gave it a load.
10. **CAN, one bus at a time, `can_s2` first.** Daisy-chain device to device in §4c's order; twisted
   yellow/green; 120 Ω at the far end. Ring the chain out end to end before you plug it into
   Systemcore.
11. **Then the other four buses.** Do not start bus two until bus one enumerates.
12. **The code changes** in §7 are applied (2026-10-06): every device is on the bus the robot showed.
13. **Read the ids off the devices** (`docs/BRING_UP.md`, step 3: Tuner X, or `curl
    "http://10.58.5.2:1250/?action=getdevices"`), and put in `Constants.java` the numbers the robot
    actually reported; never renumber a device to suit the code. Done for the drivetrain and ten of the
    thirteen mechanism motors; the intake rollers, the hood and the CANrange are still to find. The robot
    refuses to drive until the drivetrain ids and wheel zeros stop being placeholders; that is
    `DriveGuard` doing its job, not a fault, and it was clear at the end of the day.

---

## 7. The code changes

**Applied.** The bus constants, `canPlan()` and the call sites below are in the code now. The diff is
kept as the record of what was planned, and the code differs from it in these places, because the robot
differed from the plan on 2026-10-06 (§4b, §4c):

- `DRIVETRAIN_BUS` and `SHOOTER_BUS` are plain literals (`"can_s2"`, `"can_s0"`), no longer `wiring(...)`
  or `placeholder(...)`. `SENSOR_BUS` (`can_s1`) and `INTAKE_BUS` (`can_s3`) are still
  `placeholder(...)`.
- `EXTENDER_BUS` is `"can_s3"`, not `can_s4`: the deploy's two motors are on the intake's bus.
  `can_s4` is in `allBuses()` but has no device.
- The conveyor is on `SHOOTER_BUS`, not `INTAKE_BUS` (`Conveyor.java`), because the conveyor Talons
  were on `can_s0`.
- `Power.PDH_ID` is 1 and `PDH_BUS_INDEX` is 1 in the code, not the 0 the diff proposes; `PDH_PRESENT`
  is false, so nothing reads them.
- The call-site table's line numbers are from before the change; `grep -rn "_BUS" src/main/java` gives
  the current ones.

### `Constants.java` — the buses

```diff
-  /**
-   * The CANivore the drivetrain lives on, by the name it was given when it was configured. The
-   * CANivore needs CTRE's IPK package installed through the Systemcore web UI before it appears at
-   * all (docs/BRING_UP.md, step 1).
-   */
-  public static final String DRIVETRAIN_BUS = wiring("DRIVETRAIN_BUS", "5805CANivore");
-
-  /** Every mechanism and the hopper CANrange. See the class comment for why {@code can_s2}. */
-  public static final String MECHANISM_BUS = placeholder("MECHANISM_BUS", "can_s2");
+  /**
+   * The drivetrain and the Pigeon, on {@code can_s2} - the one Systemcore bus with an SPI controller
+   * to itself. There is no CANivore on Numbers.
+   *
+   * <p><b>The odometry rate follows the bus, and Phoenix chooses it.</b>
+   * {@code TunerSwerveDrivetrain}'s no-frequency constructor takes CTRE's default: "250 Hz on CAN FD,
+   * and 100 Hz on CAN 2.0". Systemcore's buses are MCP2518FD silicon, so they are FD <em>capable</em>,
+   * but the shipped OS brings all five up as CAN 2.0 at 1 Mbit/s - which makes this 100 Hz, dropped
+   * silently with no error. Settle it on the robot rather than from here:
+   * {@code CatalystCANBus.of(DRIVETRAIN_BUS).isFD()}.
+   *
+   * <p>Bandwidth is not the constraint either way. 4 drive + 4 steer TalonFX + 4 CANcoders + the
+   * Pigeon price at 33.8% of a 1 Mbit bus against a 60% target, and about half that if the bus is
+   * ever brought up FD (docs/WIRING.md section 4a).
+   */
+  public static final String DRIVETRAIN_BUS = wiring("DRIVETRAIN_BUS", "can_s2");
+
+  /** The shooter tower: four shooter motors, the hood and the feeder pair. SPI2, paired with can_s1. */
+  public static final String SHOOTER_BUS = placeholder("SHOOTER_BUS", "can_s0");
+
+  /** The hopper CANrange, alone. SPI2, paired with can_s0 - the lightest load on that controller. */
+  public static final String SENSOR_BUS = placeholder("SENSOR_BUS", "can_s1");
+
+  /** The intake rollers and the conveyor pair. SPI1, paired with can_s4. */
+  public static final String INTAKE_BUS = placeholder("INTAKE_BUS", "can_s3");
+
+  /** The intake extender (deploy), alone. SPI1, paired with can_s3. */
+  public static final String EXTENDER_BUS = placeholder("EXTENDER_BUS", "can_s4");
```

### `Constants.java` — the class javadoc

Replace the whole `<ul>` under *"Two buses, one constant each"* (lines 31-44). Before:

> Two buses, one constant each, so moving either is a one-line change: … `DRIVETRAIN_BUS`: the
> CANivore, CAN FD … `MECHANISM_BUS`: `can_s2`, the one Systemcore bus with an SPI controller to
> itself …

After: five buses, one Systemcore port each, one constant each — `DRIVETRAIN_BUS` = `can_s2` (its own
SPI controller), `SHOOTER_BUS` = `can_s0` and `SENSOR_BUS` = `can_s1` (SPI2), `INTAKE_BUS` = `can_s3`
and `EXTENDER_BUS` = `can_s4` (SPI1). No CANivore. Point at `docs/WIRING.md` for the load arithmetic.

### `Constants.java` — `canPlan()`

```diff
   public static List<CanDevice> canPlan() {
     String d = DRIVETRAIN_BUS;
-    String m = MECHANISM_BUS;
+    String sh = SHOOTER_BUS;
+    String sn = SENSOR_BUS;
+    String in = INTAKE_BUS;
+    String ex = EXTENDER_BUS;
```

then, in the body:

| Line | before | after |
|---|---|---|
| `DeployLeader`, `DeployFollower` | `m` | `ex` |
| `IntakeLeft`, `IntakeRight` | `m` | `in` |
| `ConveyorTop`, `ConveyorBottom` | `m` | `in` |
| `FeederTop`, `FeederBottom` | `m` | `sh` |
| `Hood` | `m` | `sh` |
| `ShooterBottomLeft/BottomRight/TopLeft/TopRight` | `m` | `sh` |
| `HopperCANrange` | `m` | `sn` |

### `Constants.Power` — the PDP is not a PDH

```diff
-    public static final boolean PDH_PRESENT = placeholder("Power.PDH_PRESENT", false);
-    public static final int PDH_BUS_INDEX = placeholder("Power.PDH_BUS_INDEX", 2);
-    public static final int PDH_ID = placeholder("Power.PDH_ID", 1);
+    public static final boolean PDH_PRESENT = placeholder("Power.PDH_PRESENT", false);
+    /** can_s1, the lightest bus: a PDU reporting per-channel current is not worth crowding can_s2. */
+    public static final int PDH_BUS_INDEX = placeholder("Power.PDH_BUS_INDEX", 1);
+    /** PLACEHOLDER: Numbers uses a CTRE PDP, whose default CAN id is 0, not the REV PDH's 1. */
+    public static final int PDH_ID = placeholder("Power.PDH_ID", 0);
```

⚠ Both of those are guesses I am flagging rather than asserting — see §8. Leave `PDH_PRESENT` false
until a PDU actually answers on the bus; the class comment already warns that a `PowerDistribution`
for a device that is not there logs a CAN error on every read.

### The call sites `MECHANISM_BUS` disappearing from — all of them

The build breaks until every one is changed. This is the part that makes it a multi-file change rather
than a one-line one:

| File | Line(s) | New constant |
|---|---|---|
| `frc/robot/deploy/Deploy.java` | 158, 159, 164 | `EXTENDER_BUS` |
| `frc/robot/intake/Intake.java` | 16 (javadoc), 43 | `INTAKE_BUS` |
| `frc/robot/conveyor/Conveyor.java` | 44 | `INTAKE_BUS` |
| `frc/robot/feeder/Feeder.java` | 43 | `SHOOTER_BUS` |
| `frc/robot/hood/Hood.java` | 115 | `SHOOTER_BUS` |
| `frc/robot/shooter/Shooter.java` | 53 | `SHOOTER_BUS` |
| `frc/robot/Numbers.java` | 301, 303 (deploy roster) | `EXTENDER_BUS` |
| `frc/robot/Numbers.java` | 1267, 1269 (CANrange) | `SENSOR_BUS` |
| `frc/robot/MotorFinder.java` | 93 | **all five buses** — Find motor mode sweeps this list, and a bus missing from it is a mechanism it will never find |
| `frc/robot/ConsoleFeeds.java` | 50 (javadoc) | says "the CANivore"; delete the phrase |

---

## 8. Unverified / assumed

Every guess in this document, named.

**Interpretation**

1. "The back 4 motors" = the two rear swerve modules' four motors. §1. Everything in §3 rests on it.
2. "2 slots on the left" = two channels in the 0–7 column. I cannot confirm which column you call
   left; if it is 8–15, swap the MPMs and the front motors in §3.
3. Which mechanisms count as "the shooter" — I put the four shooter motors, the hood and the feeder
   pair on `can_s0`, and the conveyor with the intake rollers on `can_s3`. Your five-bus list left
   the hood, feeder and conveyor unassigned. The robot settled it differently on 2026-10-06: the
   conveyor is on `can_s0` too, and `can_s3` carries the deploy (§4b, §4c).

**CAN ids — all of them**

4. **The CAN ids are now the robot's own for 23 of the 27 planned devices, and the rest are guesses.**
   On 2026-10-06 the thirteen drivetrain devices, the eight Talons on `can_s0` and the two deploy
   motors were read from the devices (Tuner X names and ids; the team's rule is that they are the
   source of truth and are never renumbered for the code). Still guesses, because they did not answer
   on any bus: the intake rollers (26 and 27 on `can_s3`), the hood (42 on `can_s0`) and the hopper
   CANrange (43 on `can_s1`); also `INTAKE_BUS` and `SENSOR_BUS`, which only they sit on. They remain
   `placeholder(...)` in `Constants.java`. **Wiring to a wrong id is an afternoon lost.**
5. Unconfirmed readings of the names: that "Floor" is the code's conveyor and "Transport" its feeder
   (the programmer's reading, not yet the team's), and which of the two gearbox motors named "Right
   Intake Gearbox" is the left or right one (unknown; `Constants` calls 38 the leader by id alone).
   `DEPLOY_FOLLOWER` is 39, beside the leader's 38.

**Power**

6. **Motor models for the intake, conveyor, feeder and hood are not in the code.** Only the deploy and
   the shooter declare Kraken X60. Breaker and gauge hold for any of X60/X44/Falcon 500 (all 40 A /
   12 AWG in the tool); running current does not.
7. **Whether two motor controllers may share one PDP channel.** The 2026 REBUILT manual is not in
   front of me. This is the pivot in §2a and I am not guessing at it.
8. **MPM per-output current limit.** The Wiring Planner declines to state one (`amps:null`). REV's own
   spec is the authority; all six outputs share one PDP channel's breaker regardless.
9. **Fuse sizes on the MPM outputs (5 A).** Mine, not the tool's — the tool gives 20 A as a ceiling.
10. **Where Systemcore's 12 V comes from.** The tool routes it from `"PDP (see note)"` and raises its
    own warning. Unresolved; §3c.
11. **Whether the network switch tolerates unregulated battery voltage.** The tool classes it `'reg'`,
    meaning it should be on a VRM.
12. **Radio power.** An RPM is assumed. The 2027 radio's requirements are not checked here.
13. **Whether a CTRE PDP works on Systemcore at all**, and its CAN id. The default for a CTRE PDP is
    0 where a REV PDH's is 1, which is why §7 changes it — but that is from memory of the part, not
    read off the board. Check in Phoenix Tuner. WPILib addresses a PDU by *bus index*, so it cannot
    sit on a CANivore even if one appears later.
14. The Wiring Planner says of its own catalogue: *"the usual figures for these parts, not values read
    off a datasheet in front of us … confirm anything you are about to cut wire for against the
    vendor's own spec."*

**CAN**

15. **Whether Systemcore terminates its own buses.** Documented as unverified upstream. §4c says how
    to settle it with a multimeter.
16. Chain orders in §4c are my reading of where things sit on the robot, not measured. Shortest total
    harness wins; the electrical requirement is only that it is a chain with 120 Ω at each end.
17. The CANrange's physical connectors — whether it can pass CAN through, or terminates the chain
    because it has one connection. It is last on `can_s1` either way.
18. Utilisation figures are the CAN ID Planner's *estimate*. Measure on the real robot under load:
    `CANBusHealth`, or `SystemCoreStatus.canBusUtilization(n)`, then
    `CANBusPlanner.calibrate(bus, u)`. A bus at idle tells you nothing.
19. Frame rates assume Phoenix defaults. Numbers uses Catalyst motors, and `optimizeCanBus(...)`
    would change every figure here — downward.
20. The CANrange is priced at the planner's 200 frames/s default, because nobody has measured one.
21. **Whether `can_s2` comes up FD on your OS image.** Everything on this machine says CAN 2.0 at
    1 Mbit with FD off; none of it was read off a running Systemcore. `isFD()` on the robot is the
    only answer that counts, and it is an answer about *that image*. §4a, step 2 of §6.
22. **The two FD columns in §4a's utilisation table are mine, not the tools'.** Neither the
    `CANBusPlanner` nor the CAN ID Planner models CAN FD at all — both hardcode
    `BUS_BITS_PER_SECOND = 1_000_000`. The effective-bits-per-frame figures (~68 at 1/5 Mbit, ~61 at
    1/8) are computed here from the CAN FD frame layout for an 8-byte extended frame, with the
    arbitration and tail phases left at the nominal rate. Field-by-field arithmetic, not a measurement.
23. **Any FD data-phase rate at all — 5 Mbps or 8 Mbps.** Nothing in the Catalyst library or its
    documentation states one; a grep for `Mbps`/`Mbit`/`bitrate`/`data phase` finds only 1 Mbit
    figures. The 8 Mbps number is most likely the MCP2518FD's own datasheet ceiling rather than
    anything CTRE supports on a TalonFX, but that is memory of the part and not something I read.
    If it matters, it wants CTRE's own documentation — and per §4a it buys about 10% over 5 Mbps on an
    8-byte payload, so it probably does not matter.

**Both branches**

21. This document is committed on `optimize/systemcore`. `systemcore` — the branch the team deploys
    from — is a strict ancestor of it (0 commits behind, 8 ahead), so `systemcore` can fast-forward
    to pick this up whenever the optimize work lands. If you need it on `systemcore` **today**,
    cherry-pick this one commit; it touches nothing but `docs/`.
