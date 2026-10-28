package frc.robot.managers;

/** Two inward passes with one small, encoder-confirmed release. All timers use active shot time. */
final class ScoreAgitation {
  static final double REOPEN_INCHES = .25;
  static final double REOPEN_SECONDS = .12;
  static final double CONFIRM_SECONDS = .35;
  static final double FIRST_INWARD_FRACTION = .60;
  static final double FIRST_SPEED_MULTIPLIER = .85;
  static final double SECOND_SPEED_MULTIPLIER = 1.5;
  enum Phase { FIRST_IN, WAIT_FIRST, REOPEN, WAIT_REOPEN, SECOND_IN, COMPLETE }
  private final double start, end, firstEnd, reopen, firstDuration, speed, tolerance;
  private Phase phase;
  private double phaseElapsed, goal, secondStart, secondDuration;
  private double firstLeft, firstRight;
  private boolean reopenConfirmed;
  private String skipped = "";

  ScoreAgitation(double start, double end, double referenceSeconds) {
    if (!Double.isFinite(start) || !Double.isFinite(end) || start < end)
      throw new IllegalArgumentException("finite ordered agitation endpoints required");
    this.start = start;
    this.end = end;
    double span = start - end;
    firstEnd = start - span * FIRST_INWARD_FRACTION;
    reopen = Math.min(start, firstEnd + REOPEN_INCHES);
    tolerance = Math.min(.08, span * .1);
    boolean moving = span > .10 && Double.isFinite(referenceSeconds) && referenceSeconds > 0;
    speed = moving ? span / referenceSeconds : 0;
    firstDuration = moving ? referenceSeconds * FIRST_INWARD_FRACTION / FIRST_SPEED_MULTIPLIER : 0;
    phase = moving ? Phase.FIRST_IN : Phase.COMPLETE;
    goal = moving ? start : end;
  }

  double update(double activeDeltaSeconds, double left, double right, boolean trusted) {
    phaseElapsed += Double.isFinite(activeDeltaSeconds) ? Math.max(0, activeDeltaSeconds) : 0;
    boolean paired = trusted && Double.isFinite(left) && Double.isFinite(right)
        && Math.abs(left - right) <= .10;
    for (int transitions = 0; transitions < 6; transitions++) {
      switch (phase) {
        case FIRST_IN -> {
          goal = start - (start - firstEnd) * Math.clamp(phaseElapsed / firstDuration, 0, 1);
          if (phaseElapsed < firstDuration) return goal;
          phaseElapsed -= firstDuration;
          phase = Phase.WAIT_FIRST;
        }
        case WAIT_FIRST -> {
          goal = firstEnd;
          if (paired && near(left, firstEnd) && near(right, firstEnd)) {
            firstLeft = left;
            firstRight = right;
            phaseElapsed = 0;
            phase = Phase.REOPEN;
          } else if (!paired || phaseElapsed >= CONFIRM_SECONDS) {
            skipped = paired ? "FIRST PASS NOT CONFIRMED" : "POSITION DATA UNTRUSTED";
            beginSecond(firstEnd, paired ? phaseElapsed - CONFIRM_SECONDS : phaseElapsed);
          } else return goal;
        }
        case REOPEN -> {
          if (!paired) {
            skipped = "POSITION DATA LOST DURING REOPEN";
            beginSecond(firstEnd, 0);
            return goal;
          }
          goal = firstEnd + (reopen - firstEnd) * Math.clamp(phaseElapsed / REOPEN_SECONDS, 0, 1);
          if (phaseElapsed < REOPEN_SECONDS) return goal;
          phaseElapsed -= REOPEN_SECONDS;
          phase = Phase.WAIT_REOPEN;
        }
        case WAIT_REOPEN -> {
          goal = reopen;
          double outwardProgress = Math.min(.10, (reopen - firstEnd) * .5);
          if (paired && near(left, reopen) && near(right, reopen)
              && left - firstLeft >= outwardProgress && right - firstRight >= outwardProgress) {
            reopenConfirmed = true;
            beginSecond(reopen, 0);
          } else if (!paired || phaseElapsed >= CONFIRM_SECONDS) {
            skipped = paired ? "REOPEN MOVEMENT NOT CONFIRMED" : "POSITION DATA LOST DURING REOPEN";
            beginSecond(firstEnd, 0);
          } else return goal;
        }
        case SECOND_IN -> {
          if (secondDuration <= 0) { phase = Phase.COMPLETE; goal = end; return goal; }
          goal = secondStart - (secondStart - end) * Math.clamp(phaseElapsed / secondDuration, 0, 1);
          if (phaseElapsed >= secondDuration) phase = Phase.COMPLETE;
          return goal;
        }
        case COMPLETE -> { goal = end; return goal; }
      }
    }
    return goal;
  }

  private void beginSecond(double from, double remainingTime) {
    secondStart = from;
    secondDuration = speed > 0 ? (from - end) / (speed * SECOND_SPEED_MULTIPLIER) : 0;
    phase = Phase.SECOND_IN;
    phaseElapsed = Math.max(0, remainingTime);
    goal = from;
  }

  private boolean near(double position, double target) { return Math.abs(position - target) <= tolerance; }
  Phase phase() { return phase; }
  boolean complete() { return phase == Phase.COMPLETE; }
  boolean reopened() { return reopenConfirmed; }
  String skippedReason() { return skipped; }
  double firstPassEndInches() { return firstEnd; }
  double reopenInches() { return reopen; }
  double targetSpeedInchesPerSecond() {
    return switch (phase) {
      case FIRST_IN -> speed * FIRST_SPEED_MULTIPLIER;
      case REOPEN -> -(reopen - firstEnd) / REOPEN_SECONDS;
      case SECOND_IN -> speed * SECOND_SPEED_MULTIPLIER;
      default -> 0;
    };
  }
}
