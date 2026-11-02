package frc.robot.drive;

import frc.lib.catalyst.autonomy.SharedControl;
import frc.robot.Constants;

/** Explicit held-LB steering follows the left stick; manual yaw always wins in SharedControl. */
public final class IntakeFacing {
  private IntakeFacing() {}

  public static SharedControl.HeadingProposal proposal(double targetRad, double headingRad, double kP, double maxRate,
      double freshYawRateRadps) {
    return proposal(targetRad, headingRad, kP, maxRate, freshYawRateRadps, false);
  }

  public static SharedControl.HeadingProposal proposal(double targetRad, double headingRad, double kP,
      double maxRate, double freshYawRateRadps, boolean bumpOffered) {
    boolean rateUsable = Double.isFinite(freshYawRateRadps);
    // Without fresh feedback retain the earlier lower gains rather than running a fast undamped turn.
    double gain = rateUsable ? kP : Math.min(kP, 5.0);
    double cap = rateUsable ? maxRate : Math.min(maxRate, 4.0);
    // SharedControl applies kP*wrappedError. Moving its reference by D*rate/kP adds signed
    // gyro damping without changing shared-control ownership or giving other assists new gains.
    double damping = rateUsable && gain > 0
        ? Math.clamp(Constants.Driving.FACE_TRAVEL_YAW_DAMPING * freshYawRateRadps / gain, -.20, .20) : 0;
    // Wrap the ORIGINAL error before damping: shifting a near-180-degree target first can
    // wrap onto the other branch and reverse its turn. Stay strictly inside that branch boundary.
    double error = Math.atan2(Math.sin(targetRad - headingRad), Math.cos(targetRad - headingRad));
    double correctedError = Math.clamp(error - damping, -Math.PI + 1e-6, Math.PI - 1e-6);
    // This is a requested turn, not a passive hold. Returning from manual yaw need not wait
    // for its old 0.3-second settling gate; the driver's active turn still wins the same loop.
    // When BUMP is offered, FACE waits too: otherwise its own rotation can keep BUMP from settling.
    return new SharedControl.HeadingProposal("FACE", headingRad + correctedError, gain, cap,
        bumpOffered, false, "facing the way it drives");
  }

  public static double rampSeconds(boolean held, double targetRad, boolean manualTurn,
      boolean aiming, boolean bumpOffered, double normalRamp) {
    // Conservatively keep the ordinary ramp whenever a higher-priority proposal is offered.
    // In particular, a temporarily ineligible BUMP cannot accidentally inherit FACE's fast ramp.
    return held && Double.isFinite(targetRad) && !manualTurn && !aiming && !bumpOffered
        ? Constants.Driving.FACE_TRAVEL_RAMP_SECONDS : normalRamp;
  }
}
