# Drive response and intake recovery check

This revision is prepared offline. Deploy through **Numbers Field Kit > Guarded offline deploy**
when the laptop is on the robot network and Driver Station is disabled. Read the verified commit
printed by deployment before testing.

## Quick drive check

1. In Console > Tuning > Driver feel, leave **Teleop closed-loop drive velocity** on.
2. In a clear area, enable Teleop and use small stick inputs first. Check forward, backward and
   both strafe directions. Release the sticks: the wheels should brake without oscillating.
3. Try a short left-to-right strafe reversal, then diagonal movement. Response should be firmer;
   maximum speed and the existing current limits have not increased.
4. Hold the normal shoot button while moving slowly. The existing 0.75 m/s scoring cap remains.
   Release it: speed should ramp back rather than jump. Shooting still requires the usual readiness.

If driving oscillates or behaves worse, disable first and turn **Teleop closed-loop drive velocity**
off. The topic is `/Catalyst/Numbers/Driver/ClosedLoopVelocity`. It restores the previous native
open-loop voltage requests for both normal teleop and aimed teleop. This is a live switch and resets
to on when the robot program restarts; it is not part of saved shot tuning. Autonomous request mode
and its launch limits remain unchanged.

Normal un-aimed teleop uses 95% of the model's physical acceleration limit instead of 85%, still
bounded by the driver's preset and the existing minimum limits. Aiming retains its established
85% constraint. Native wheel-speed feedback uses the already configured voltage-output drive gains;
no gain or current increase was made. Desktop checks establish request routing and software bounds.
Stopping distance and loaded behavior still need this physical check.

## Intake recovery check

Use ordinary held intake with the carriage homed and deployed. A loaded stall sustained after
startup grace should stop the usable right roller briefly, reverse gently for 0.20 seconds, settle,
then collect forward again. There are at most three clearing attempts in one continuous collection
request. Another confirmed stall holds that roller stopped until you release the intake request.
The damaged left CAN50 stays neutral. Auto collection uses the same recovery.

Console telemetry shows `Numbers/Intake/JamRecoveryPhase` and `JamRecoveryAttempts`. A pulley that
slips while the motor continues spinning will not qualify as a motor stall. Combined shooting or
shuttling collection and shot agitation do not start an automatic reverse. Keep clear of powered
rollers; do not create a jam by hand.

Existing shot tuning, travel measurements, 12.55-inch full extension and 7-inch tuck are preserved.

Collection is now 7.2 V by default, boosted to 8.1 V after two seconds, with a 60 A stator limit.
Old saved collection voltages migrate once to 90%; shot settings remain unchanged.

## New reversal and reach check

A new normal-drive reversal may discard an unattained high retained command only when fresh,
trusted native motion proves the robot is moving slower in the same old direction. Physical
acceleration/braking limits remain. Compare Numbers/Shared/ReversalReanchored with measured speed;
desktop regression timing describes requests, not physical stopping.

LT + right-stick click selects 12.65 inches; LT + both stick clicks selects 12.75. Release the clicks
and keep LT held to continue at that reach. LT release stops the rollers and keeps the reach.
D-pad up/retract restores the default 12.55-inch reach for the next deployment. These settings are
temporary. Current limits and the existing stall recovery remain.
