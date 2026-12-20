package com.mercury1089.detection;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import org.junit.jupiter.api.Test;

/** Third review: cut-off sightings, pose resets, camera facing. */
public class Review3Test {
    private static final double CLOSE = 1e-6;

    @Test
    public void aRobotCutOffAtTheBottomSaysSo() {
        CameraTest.TestCamera camera = new CameraTest.TestCamera();
        camera.mountedAt(0, 0, 1.0, 45, 0).redRobotClasses(1).imageHeight(480);
        camera.next = new Camera.Frame(camera.time);
        Camera.Detection cut = new Camera.Detection(1, 0, 10);
        cut.setFloorPoint(0, 0, 479);
        camera.next.detections.add(cut);
        assertTrue(camera.getClosestRobot().isCutOff());

        camera.time += 0.02;
        camera.next = new Camera.Frame(camera.time);
        Camera.Detection whole = new Camera.Detection(1, 0, 10);
        whole.setFloorPoint(0, 0, 300);
        camera.next.detections.add(whole);
        assertFalse(camera.getClosestRobot().isCutOff());
    }

    // a picture taken just before the team reset the pose (start of auto) must not use the old pose
    @Test
    public void aPictureFromBeforeAPoseResetUsesTheNewPose() {
        CameraTest.TestCamera camera = CameraTest.camera();
        Pose2d[] robot = {new Pose2d(7, 4, Rotation2d.kZero)};
        camera.usePose(() -> robot[0]);
        camera.getStatus(); // saves the old pose
        double takenAt = camera.time;
        camera.time += 0.02;
        robot[0] = new Pose2d(2, 1, Rotation2d.kZero); // reset: 5 m in 20 ms
        camera.next = new Camera.Frame(takenAt);
        camera.next.detections.add(new Camera.Detection(0, 0, 0)); // a piece 1 m ahead
        assertEquals(3.0, camera.getClosestGamePiece().getFieldPosition().getX(), CLOSE);
        assertEquals(1.0, camera.getClosestGamePiece().getFieldPosition().getY(), CLOSE);
    }

    // sightings made with the old pose are dropped right away when the pose is reset
    @Test
    public void aPoseResetDropsSightingsPlacedWithTheOldPose() {
        CameraTest.TestCamera camera = CameraTest.camera();
        Pose2d[] robot = {new Pose2d(7, 4, Rotation2d.kZero)};
        camera.usePose(() -> robot[0]);
        camera.show(new double[] {0, 0, 0});
        assertTrue(camera.seesGamePiece());
        robot[0] = new Pose2d(2, 1, Rotation2d.kZero);
        camera.time += 0.02;
        assertFalse(camera.seesGamePiece());
    }

    @Test
    public void tellsWhichWayItFaces() {
        CameraTest.TestCamera camera = new CameraTest.TestCamera();
        camera.mountedAt(-0.3, 0, 0.5, 10, 180);
        assertEquals(180, camera.getFacingDegrees(), CLOSE);
        assertEquals(0, Camera.simulated(() -> null, () -> null).getFacingDegrees(), CLOSE);
    }
}
