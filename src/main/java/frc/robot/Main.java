package frc.robot;

import org.wpilib.framework.RobotBase;

/** Select one complete lifecycle at startup; the original 2027 OpMode path remains available. */
public final class Main {
    private Main() {}

    public static void main(String... args) {
        if (DriverStationCompatibility.isNi()) {
            RobotBase.startRobot(NiDriverStationRobot::new);
        } else {
            RobotBase.startRobot(Robot::new);
        }
    }
}
