package com.mercury1089.detection;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Subsystem;
import org.junit.jupiter.api.Test;

public class ReviewBugsTest {
    /** A NaN angle becomes a robot "seen" at NaN,NaN with status OK. */
    @Test
    public void reviewNaNAngleIsReportedAsARobot() {
        CameraTest.TestCamera camera = CameraTest.camera();
        camera.show(new double[] {1, Double.NaN, 0});
        System.out.println("NaN case: seesRobot=" + camera.seesRobot() + " status=" + camera.getStatus()
                + " robots=" + camera.getRobots());
        assertFalse(camera.seesRobot(), "a NaN angle should not count as seeing a robot");
    }

    /**
     * Without usePose, when the locked piece disappears under the bumper (close, straight ahead) and
     * another piece is in view, the command switches to the other piece instead of the blind push.
     */
    @Test
    public void reviewHopsToAnotherPieceWhenTheCloseOneGoesUnderTheBumper() {
        double[] t = {100.0};
        DriveToGamePieceTest.TestCamera camera = new DriveToGamePieceTest.TestCamera() {
            @Override
            protected double now() {
                return t[0];
            }
        };
        ChassisSpeeds[] last = {new ChassisSpeeds()};
        DriveToGamePieceCommand command = new DriveToGamePieceCommand(camera, s -> last[0] = s, 2.0, false, 0.5, new Subsystem() {}) {
            @Override
            double now() {
                return t[0];
            }
        };
        camera.pieces.add(new Translation2d(0.9, 0));
        camera.pieces.add(new Translation2d(3.0, 2.0));
        command.initialize();
        t[0] += 0.02;
        command.execute();
        assertEquals(0.0, last[0].omegaRadiansPerSecond, 1e-9);

        camera.pieces.clear();
        camera.pieces.add(new Translation2d(3.0, 2.0)); // our piece is now under the bumper
        t[0] += 0.02;
        command.execute();
        System.out.println("after losing close piece: " + last[0]);
        assertEquals(0.0, last[0].omegaRadiansPerSecond, 1e-9, "should keep pushing straight onto the close piece");
        assertEquals(0.75, last[0].vxMetersPerSecond, 1e-9, "should do the blind push");
    }
}
