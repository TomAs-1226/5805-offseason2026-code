package frc.robot.intake;

import static org.junit.jupiter.api.Assertions.*;
import org.junit.jupiter.api.Test;

/** Pure clock coverage of sustained collection, without HAL or motor simulation. */
class IntakeCollectionBoostTest {
  private double collectThrough(Intake.CollectionBoost boost, double start, double end, double volts) {
    double output = 0;
    for (double now = start; now < end; now += .02) output = boost.voltage(now, true, volts);
    return boost.voltage(end, true, volts);
  }

  @Test
  void boostRequiresMoreThanTwoSecondsOfContinuousEnabledCollection() {
    var boost = new Intake.CollectionBoost();
    assertEquals(7.2, collectThrough(boost, 10, 12, 7.2));
    assertFalse(boost.active(), "exactly two seconds retains the existing collection voltage");
    assertEquals(8.1, boost.voltage(12.001, true, 7.2));
    assertTrue(boost.active());
  }

  @Test
  void disableAndExplicitDirectionOrModeInterruptionsRestartTheWholeWindow() {
    var boost = new Intake.CollectionBoost();
    assertEquals(8.1, collectThrough(boost, 0, 2.1, 7.2));
    assertEquals(0, boost.voltage(2.12, false, 7.2));
    assertFalse(boost.active());
    assertEquals(7.2, collectThrough(boost, 3, 5, 7.2));
    assertEquals(8.1, boost.voltage(5.01, true, 7.2));
    boost.reset(); // idle/eject/retract/shoot all call this, tested on actual requests separately.
    assertEquals(7.2, boost.voltage(5.02, true, 7.2));
    assertFalse(boost.active());
  }

  @Test
  void missedLoopsBackwardsClockAndUnknownClockCannotBorrowBoost() {
    var boost = new Intake.CollectionBoost();
    assertEquals(8.1, collectThrough(boost, 0, 2.1, 7.2));
    assertEquals(7.2, boost.voltage(2.4, true, 7.2), "a request gap is not continuous collection");
    assertEquals(8.1, collectThrough(boost, 2.4, 4.5, 7.2));
    assertEquals(7.2, boost.voltage(1, true, 7.2), "a clock reset discards elapsed time");
    assertEquals(7.2, boost.voltage(Double.NaN, true, 7.2));
    assertFalse(boost.active());
    assertEquals(7.2, boost.voltage(6, true, 7.2));
  }

  @Test
  void boostedLiveVoltageIsBoundedAndInvalidSettingsKeepTheSafeBaseline() {
    var boost = new Intake.CollectionBoost();
    assertEquals(9, collectThrough(boost, 0, 2.1, 9.5));
    assertEquals(9, boost.voltage(2.12, true, 30));
    assertEquals(4.5, boost.voltage(2.14, true, -2));
    assertEquals(8.1, boost.voltage(2.16, true, Double.NaN));
    assertEquals(8.1, boost.voltage(2.18, true, Double.POSITIVE_INFINITY));
  }
}
