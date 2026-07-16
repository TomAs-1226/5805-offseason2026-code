package frc.robot.config;

import edu.wpi.first.wpilibj.RobotBase;

public final class GlobalConfig {
  /**
   * Ported verbatim from 581, and it is worth understanding what it implies: because this is tied
   * to simulation, every {@link FeatureFlag} collapses to a hard-coded constant on a real robot.
   * 581's workflow is to tune in the simulator, hard-code the result, and redeploy — flags are not
   * flippable at an event.
   *
   * <p>Catalyst's {@code TunableNumber} does the opposite: it reads live on a real robot unless
   * {@code disableTuning()} is called. See docs/CATALYST_DELTAS.md.
   */
  public static final boolean IS_DEVELOPMENT = RobotBase.isSimulation();

  private GlobalConfig() {}
}
