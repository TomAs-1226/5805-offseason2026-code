# Parallel two-pass return - October 12

Prepared while Numbers is offline for maintenance. The latest failed match has not been retrieved;
the last independently verified live robot commit remains d22a76d. These changes need a disabled
deployment before they can affect the robot.

## Collection and return

The registered deep first and second collection legs begin shooter prespin at their existing safe
START_INTAKE marker. Intake collection remains active while the drivetrain follows the path. The
hood stays down; the feeder retains reverse intake (or idle when full/stowed) rather than forward staging. Warmup's synchronous scoring-power transition is followed
immediately by the existing autonomous travel allowance, preserving 70 A drive supply and the
existing intake allowance. Current limits, shot tables and readiness checks are unchanged.

After collection, STOP_INTAKE, STOW_INTAKE, WARMUP_SCORE and the travel-power restore now run in order
as the return path starts. The compiler consolidates these four nonblocking actions into the return
command, removing four scheduler handovers with zero drive between the legs. The route's exported
actions and waypoints still describe the same operations; no commanded wait is added.

Retraction and its existing bounded release/retry continue while the chassis returns and aligns.
The bump entry opens on the next path frame after both fresh, calibrated carriage sides are at or
inside 10.5 inches and the chassis is aligned in the safe lane. It does not wait for the normal
7-inch target or for the recovery timer to finish. An active outward release is canceled when
partial clearance is established. Fresh side data, square heading and safe lane remain required.
The bounded paired release cannot safely correct a severely racked carriage or prove a hard bind
has cleared; a side outside physical clearance must still hold the entry.

The preceding bump run-up remains: after verified entry, acceleration up to 5.0 m/s2, at most
3.5 m/s for one 0.60-second approach window, carrying the request onto a fresh detected incline.
Alignment begins on clear floor before the ramp. Whole-body clearance and level confirmation
are required before moving-shot aim and feeding can take over.

## Two passes and shot completion

The existing deep geometry is retained: canonical Blue collection X=7.24 m, 2.00 m first strip and
1.20 m second strip, reflected for Right and rotated for Red. The complete deployed footprint stays
at least 0.40 m below midfield. This is the closer-center follow-up to the original 0.70 m undercut buffer. Both return paths cross the mapped bump and
reach the 2.10 m clear-shot endpoint. Collection prespin and fewer scheduler handovers recover time
without increasing the turn/corridor speed caps that previously caused overshoot.

The first stationary finish retains its adaptive 0.6-1.4-second bound and reserves 9.3 seconds for
the second cycle. The final volley uses the remaining auto time, with cleanup before the absolute
19.8-second deadline. A physical obstruction or prolonged readiness failure can still exhaust that
budget; software cannot guarantee two complete passes and every ball scored under those conditions.

An aimed volley now finishes early only after actual feeding has begun and valid empty CANrange
feedback persists for 0.35 seconds while feeding. Sensor loss, a zero/invalid occupancy threshold,
fresh Fuel, a readiness pause or a clock discontinuity resets empty confirmation. The maximum
volley time remains authoritative. This fixes missing range being interpreted as hopper clear.
CANrange remains bulk occupancy, so it cannot count individual shots or establish that every ball
scored. Normal pose, aim, hood and speed guards remain in force.

## Verification and next robot check

Use the local field kit's Build Verification.json for the exact tested source and build commit.
Focused checks include complete native Red/Blue two-pass runs, actual collection prespin with
INTAKING and reverse/idle feeder outputs, simultaneous return stow/warmup/travel power, immediate
partial-clearance release with exact full-stow still false, paired recovery protections, and
valid-empty/invalid-range/readiness-pause completion regressions.

After maintenance: confirm free carriage motion and sound intake pulleys, deploy disabled, verify
the running commit, then record one controlled loaded return and volley. Observe BumpStatus,
HoldingAtGate, IntakeBumpReady, actual wheel speed and battery voltage; retain saved hood, wheel,
intake and shot calibration. Actual loaded run-up, jam-release effectiveness and scoring accuracy
need robot measurement. System checks remain advisory and never inhibit DS enabling.
