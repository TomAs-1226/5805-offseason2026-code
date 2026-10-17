# Shooting simulation failure review — 2026-10-15

This isolated review fixes the desktop model and test fixture. It does not change real-robot
shooting tables, RPM/hood settings, drive gains, current limits, CAN wiring, calibration, or
localization/shot permission policy. It has not been deployed.

## Reproduced failure

`NumbersShootingSimTest` failed the 0.1 m/s translation-release requirement while the driver
continued turning. With the correct framework backend installed but the old motor plant,
the final measured translation was 0.1697 m/s despite a zero translation request.
Individual drive rotor speeds oscillated around a constant reference, even after steering
had settled. This establishes a plant/control-sampling problem, rather than a missing driver cap.

The uninitialized original fixture also published roughly 200 full warning stacks because
it constructed Numbers without RobotBase's Tunables backend. Excessive loop gaps could invalidate
motion, stop ShotAim, and remove its cap. The fixture now installs the actual framework backend;
it does not silence warnings or relax freshness/permission rules. Simulation resources are
stopped and closed before HAL shutdown even when a test fails.

## Physical cause and correction

Phoenix's independent drive-wheel plants previously used 0.001 kg·m² at each output wheel.
At the configured two-inch radius this represents only 1.55 kg of total translational load,
while Numbers' confirmed chassis mass is 139.8 lb (63.412213326 kg).

For the installed Kraken X60 FOC model, gearing and unchanged drive proportional gain,
the old plant has a 1.105 ms time constant. Its sampled feedback stability boundary is
approximately 1.198 ms; the existing simulation callback interval is 5 ms. Exact plant
discretization does not fix an undersampled feedback loop. The observed oscillations are
consistent with this instability.

The desktop drive plant now includes equal-share chassis load reflected to each wheel:

`J_sim = 0.001 + (mass_kg / 4) * wheel_radius_m² = 0.0419110235494 kg·m²`.

This is derived from the measured mass and configured nominal radius, not a fitted gain or changed robot tune.
`driveInertiaKgM2(false)` explicitly retains 0.001 for the real robot before native marshaling.
The library's 5 ms callback, voltage/PID/feedforward, and all shooting assertions remain unchanged.

Phoenix's native model still assumes perfect traction and independent wheel loads. This
correction represents straight-line chassis load; it does not prove physical bump crossing,
collision/slip behavior, yaw inertia fidelity, or real shot accuracy. Its missing mechanical
drive/steer coupling was investigated; that alone cannot explain oscillation with stationary
azimuths, and no guessed sensor-compensation change was made.

## Evidence and regression checks

With the mass correction, diagnostic run 03 passed the unchanged shooting test: approximately
0.7529 m/s during the capped manual turn (0.75 m/s request), and 0.00171 m/s after translation
release while yaw remained commanded. Runs 01–02 preserved the failing evidence; no assertion
or tuning value was weakened to obtain the pass.

`SwerveSimulationModelTest` independently exercises the actual WPILib motor model with the
configured drive gains under steady and jittered sampling. The original native integration
test remains the end-to-end check for real native requests, steering, aim ownership and release.
Final build/repeat outcomes are recorded in the accompanying review report and results JSON.

Primary references: installed Phoenix 26.70.0-alpha-2 sources (`SimSwerveDrivetrain` and
`SwerveModuleConstants`), installed WPILib 2027 motor/discretization sources, and CTRE's
[swerve simulation](https://v6.docs.ctr-electronics.com/en/latest/docs/api-reference/mechanisms/swerve/swerve-simulation.html)
and [simulation API](https://v6.docs.ctr-electronics.com/en/latest/docs/api-reference/simulation/simulation-intro.html).
