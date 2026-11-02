package frc.robot.autos;

/** The authored clear-return yaw acquires the hub before a qualified moving aim owns rotation. */
final class AutoShotYawHandoff {
    private boolean acquired;

    double fallbackTurn(double authoredTurn, boolean clearShootingRegion, boolean aimed) {
        if (!clearShootingRegion) {
            acquired = false;
            return authoredTurn;
        }
        if (aimed) acquired = true;
        // Once validated aim has owned yaw, do not jump back to the coarse path on a brief loss.
        // Before that first acquisition, freezing yaw can leave the rear camera facing away.
        return acquired ? 0 : authoredTurn;
    }

    void reset() { acquired = false; }
}
