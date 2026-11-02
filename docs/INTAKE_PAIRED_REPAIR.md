# Intake after pulley repair

Thomas confirmed that both roller drives are mechanically usable again. This source restores CAN 50
as the counterclockwise-positive leader and CAN 31 as its opposed follower on `can_s4`. Both retain
coast neutral and the existing 60 A stator ceiling. This is a source change; compilation, deployment
and a loaded physical check must be reported separately.

The final integrated checks and deployment are pending. The last verified robot deployment was
the earlier dirty `0deb021` build; do not assume this repaired-pair source is already running.
Earlier right-only notes describe the pulley-damage workaround and remain historical evidence.

Forward collection receives one final 4% voltage reduction. The existing saved/live
`/Catalyst/Numbers/Intake/CollectionVolts` value remains a request: 7.2 V produces 6.912 V, and its
two-second boosted 8.1 V produces 7.776 V. The same reduction applies to a custom saved request,
without rewriting or repeatedly migrating that value. The request bounds remain 3.6–9 V.
Telemetry `Numbers/Intake/CommandedVolts` reports the actual reduced command. Shooting/agitation
3.25 V, retract assist 2.75 V, eject −6 V and automatic clearing reverse −4 V are unchanged.

Collection stall evidence now checks both motors. A fresh low-speed/high-current observation from
either roller can trigger the existing bounded recovery, even if the other roller's sample is stale.
Speed and current always come from the same motor. Stale/nonfinite samples cannot invent a stall.
The existing startup/confirmation timing, stop/reverse/settle phases, three-retry lock, disabled
neutral and independent reverse-expiry guard remain. Active shooting/feed collection never reverses.

The default 12.55-inch opening, optional stick-click reach, 7-inch ramp tuck, physical calibration
and deploy travel protections are unchanged. Before using the repaired assembly, confirm both rollers
turn inward together and can move Fuel without pulley slip; software checks cannot prove the repair.

Hold LT to collect. Right-stick click with LT selects +0.10 inch; left-stick click with LT selects
+0.20 inch; both selects the larger level without accumulation. Releasing the clicks retains that
deployment's reach, including after releasing LT. D-pad up retracts and resets it. Autos use the
ordinary 12.55-inch opening and retain the 7-inch tucked crossing guards. B retains the existing
manual unjam; the bounded automatic reverse remains collection-only.

The same prepared batch corrects coherent Physics Core drivetrain samples and aim observer
ownership, integrates heading-reference updates in at most 20 ms substeps, and reserves 0.35 seconds
of the final auto volley's remaining time for command cleanup. Normal shooting readiness and the
independent 19.8-second auto timeout remain; these changes do not establish physical shooting or
bump reliability. See `FIELD_FOLLOWUP_2026-10-10.md` for current controls and status.
