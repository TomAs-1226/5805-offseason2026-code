package frc.robot;

/** Test-only access to the robot constructor for command lifecycle tests in the autos package. */
public final class NumbersAutoTestFixture {
    private NumbersAutoTestFixture() {}

    public static Numbers create() {
        return new Numbers();
    }

    /** Exercise the real mode-exit cleanup without widening the production method's visibility. */
    public static void endTeleop(Numbers robot) {
        robot.endTeleop();
    }
}
