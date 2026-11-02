package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.networktables.NetworkTableInstance;

class NumbersVisionSourceTest {
    @Test void fusedTwoTagPoseSurvivesChangingPrimaryIdAndTxWithoutFallingBackToMegaTag1() throws Exception {
        var nt = NetworkTableInstance.getDefault();
        var table = nt.getTable("limelight-test-numbers-multitag");
        var source = Numbers.newTagCamera(new Constants.Vision.Camera(
                "limelight-test-numbers-multitag", "127.0.0.1", new Transform3d()));
        assertTrue(source.isUsingMegaTag2());
        table.getEntry("tv").setDouble(1);
        table.getEntry("botpose_wpiblue").setDoubleArray(new double[] {7, 6, 0, 0, 0, 80, 0, 1, 0, 4, 1});
        for (int i = 0; i < 4; i++) {
            source.setRobotOrientation(180, 0, 0, 0);
            table.getEntry("hb").setDouble(i + 1);
            table.getEntry("tid").setDouble(i % 2 == 0 ? 20 : 21);
            table.getEntry("tx").setDouble(i % 2 == 0 ? -19 : 19);
            double expectedX = 3 + i * .001;
            table.getEntry("botpose_orb_wpiblue").setDoubleArray(
                    new double[] {expectedX, 4, 0, 0, 0, 180, 0, 2, .5, 3, 1});
            nt.flush();
            Thread.sleep(5);
            var pose = source.getEstimatedPose().orElseThrow();
            assertEquals(2, pose.tagCount(), "retain solver tag count instead of counting the primary ID");
            assertEquals(expectedX, pose.pose().getX(), 1e-9);
            assertEquals(4, pose.pose().getY(), 1e-9);
            assertEquals(180, Math.abs(pose.pose().getRotation().getDegrees()), 1e-9);
        }
    }
}
