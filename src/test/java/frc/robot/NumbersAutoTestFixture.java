package frc.robot;

/** Test-only access to the robot constructor for command lifecycle tests in the autos package. */
public final class NumbersAutoTestFixture {
    private NumbersAutoTestFixture() {}

    public static Numbers create() {
        return new Numbers();
    }
}
