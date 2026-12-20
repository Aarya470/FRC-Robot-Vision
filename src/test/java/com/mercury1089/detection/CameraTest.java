package com.mercury1089.detection;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;

public class CameraTest {
    private static final double CLOSE = 1e-6;

    static class TestCamera extends Camera {
        double time = 100.0;
        Frame next = null;

        void show(double[]... things) {
            next = new Frame(time);
            for (double[] thing : things) {
                next.detections.add(new Detection((int) thing[0], thing[1], thing[2]));
            }
            time += 0.02;
        }

        @Override
        Frame readFrame() {
            Frame frame = next;
            next = null;
            return frame;
        }

        @Override
        protected double now() {
            return time;
        }
    }

    static TestCamera camera() {
        TestCamera camera = new TestCamera();
        camera.mountedAt(0, 0, 1.0, 45, 0).gamePieceHeight(0).robotHeight(0).gamePieceClasses(0);
        camera.redRobotClasses(1).blueRobotClasses(2);
        return camera;
    }

    @Test
    public void straightAheadOnTheFloor() {
        Translation2d p = camera().anglesToPosition(0, 0, 0);
        assertEquals(1.0, p.getX(), CLOSE);
        assertEquals(0.0, p.getY(), CLOSE);
    }

    @Test
    public void higherInThePictureIsFarther() {
        TestCamera camera = new TestCamera();
        camera.mountedAt(0, 0, 1.0, 30, 0);
        assertEquals(1.0 / Math.tan(Math.toRadians(20)), camera.anglesToPosition(0, 10, 0).getX(), CLOSE);
    }

    @Test
    public void positiveTxIsToTheRight() {
        Translation2d p = camera().anglesToPosition(20, 0, 0);
        assertTrue(p.getY() < 0);
        assertTrue(p.getX() > 0);
    }

    @Test
    public void aBackwardCameraBehindTheCenter() {
        TestCamera camera = new TestCamera();
        camera.mountedAt(-0.3, 0, 1.0, 45, 180);
        Translation2d p = camera.anglesToPosition(0, 0, 0);
        assertEquals(-1.3, p.getX(), CLOSE);
        assertEquals(0.0, p.getY(), CLOSE);
    }

    @Test
    public void aTallerThingIsCloser() {
        assertEquals(0.5, camera().anglesToPosition(0, 0, 0.5).getX(), CLOSE);
    }

    @Test
    public void aLowCameraLooksUpAtARobot() {
        TestCamera camera = new TestCamera();
        camera.mountedAt(0, 0, 0.13, 0, 0);
        double ty = Math.toDegrees(Math.atan(0.27 / 2.0));
        assertEquals(2.0, camera.anglesToPosition(0, ty, 0.4).getX(), CLOSE);
    }

    @Test
    public void aboveTheHorizonCantBePlaced() {
        TestCamera camera = new TestCamera();
        camera.mountedAt(0, 0, 1.0, 0, 0);
        assertNull(camera.anglesToPosition(0, 5, 0));
    }

    @Test
    public void photonPitchTurnsIntoTy() {
        double ny = -0.35 / 3.0;
        double yaw = Math.toDegrees(Math.atan(1.2 / 3.0));
        double photonPitch = Math.toDegrees(Math.atan(ny * Math.cos(Math.toRadians(yaw))));
        assertEquals(Math.toDegrees(Math.atan(ny)), PhotonVisionCamera.pitchToTy(yaw, photonPitch), 1e-9);
    }

    @Test
    public void readsLimelightNumbers() {
        double[] raw = new double[24];
        raw[0] = 3;
        raw[1] = -5;
        raw[2] = 2;
        raw[12] = 1;
        raw[13] = 7;
        raw[14] = -4;
        Camera.Frame frame = new Camera.Frame(0);
        LimelightCamera.readDetections(raw, frame);
        assertEquals(2, frame.detections.size());
        assertEquals(3, frame.detections.get(0).classId);
        assertEquals(7, frame.detections.get(1).txDegrees, CLOSE);
        assertEquals(-4, frame.detections.get(1).tyDegrees, CLOSE);
    }

    @Test
    public void sortsRobotsAndGamePieces() {
        TestCamera camera = camera();
        camera.show(new double[] {0, 0, 0}, new double[] {1, 10, 0}, new double[] {2, -10, 0});
        assertTrue(camera.seesSomething());
        assertTrue(camera.seesGamePiece());
        assertEquals(2, camera.getRobots().size());
        assertEquals(1, camera.getGamePieces().size());
        assertEquals("OK", camera.getStatus());

        List<Sighting.Color> colors = new ArrayList<>();
        for (Sighting robot : camera.getRobots()) {
            colors.add(robot.getColor());
        }
        assertTrue(colors.contains(Sighting.Color.RED));
        assertTrue(colors.contains(Sighting.Color.BLUE));
    }

    @Test
    public void closestAndWithin() {
        TestCamera camera = camera();
        camera.show(new double[] {0, 0, 0}, new double[] {0, 0, -20});
        assertEquals(camera.anglesToPosition(0, -20, 0).getNorm(), camera.getClosestGamePiece().getDistanceMeters(), CLOSE);
        assertTrue(camera.seesGamePieceWithin(1.0));
        assertFalse(camera.seesRobot());
        assertNull(camera.getClosestRobot());
    }

    @Test
    public void ignoresClassesItWasntToldAbout() {
        TestCamera camera = camera();
        camera.show(new double[] {9, 0, 0});
        assertFalse(camera.seesSomething());
        assertEquals("Ignored class 9", camera.getStatus());
    }

    @Test
    public void needsClassesAndAMount() {
        TestCamera noClasses = new TestCamera();
        noClasses.mountedAt(0, 0, 1, 45, 0);
        assertFalse(noClasses.hasClassesSet());
        noClasses.show(new double[] {0, 0, 0});
        assertFalse(noClasses.seesSomething());
        assertTrue(noClasses.getStatus().startsWith("No classes set"));

        TestCamera notMounted = new TestCamera();
        notMounted.gamePieceClasses(0);
        notMounted.show(new double[] {0, 0, 0});
        assertEquals("Not mounted: call mountedAt(...)", notMounted.getStatus());
    }

    @Test
    public void ignoresThingsTooFarAway() {
        TestCamera camera = camera();
        camera.maxDistance(0.5);
        camera.show(new double[] {0, 0, 0});
        assertFalse(camera.seesSomething());
        assertEquals("Farther than maxDistance", camera.getStatus());
    }

    @Test
    public void forgetsOldSightings() {
        TestCamera camera = camera();
        camera.show(new double[] {0, 0, 0});
        assertTrue(camera.seesGamePiece());
        camera.time += 1.0;
        assertFalse(camera.seesGamePiece());
        assertEquals("Sees nothing", camera.getStatus());
    }

    @Test
    public void givesFieldPositionsWithAPose() {
        TestCamera camera = camera();
        camera.usePose(() -> new Pose2d(5, 3, Rotation2d.fromDegrees(90)));
        camera.show(new double[] {0, 0, 0});
        Translation2d field = camera.getClosestGamePiece().getFieldPosition();
        assertEquals(5.0, field.getX(), CLOSE);
        assertEquals(4.0, field.getY(), CLOSE);
    }

    @Test
    public void usesThePoseFromWhenThePictureWasTaken() {
        TestCamera camera = camera();
        Pose2d[] robot = {new Pose2d()};
        camera.usePose(() -> robot[0]);

        double takenAt = camera.time;
        camera.getStatus();
        camera.time += 0.1;
        robot[0] = new Pose2d(2, 0, Rotation2d.kZero);

        camera.next = new Camera.Frame(takenAt);
        camera.next.detections.add(new Camera.Detection(0, 0, 0));
        assertEquals(1.0, camera.getClosestGamePiece().getFieldPosition().getX(), CLOSE);
    }

    static Camera simulated() {
        return new Camera.SimulatedCamera(() -> List.of(new Translation2d(4, 3)), () -> List.of(new Translation2d(2, 5))) {
            @Override
            protected double now() {
                return 100.0;
            }
        };
    }

    @Test
    public void theSimulatedCameraSeesWhatIsOnTheField() {
        Camera camera = simulated();
        assertFalse(camera.seesSomething());
        assertEquals("Needs the robot's pose: call usePose(...)", camera.getStatus());

        Camera withPose = simulated().usePose(() -> new Pose2d(2, 3, Rotation2d.fromDegrees(90)));
        assertTrue(withPose.hasClassesSet());
        Sighting robot = withPose.getClosestRobot();
        assertEquals(2.0, robot.getDistanceMeters(), CLOSE);
        assertEquals(-2.0, robot.getRobotRelativePosition().getY(), CLOSE);
        assertEquals(4.0, robot.getFieldPosition().getX(), CLOSE);
        Sighting piece = withPose.getClosestGamePiece();
        assertEquals(2.0, piece.getRobotRelativePosition().getX(), CLOSE);
    }

    static void showTakenAt(TestCamera camera, double takenAt, double[] thing) {
        camera.next = new Camera.Frame(takenAt);
        camera.next.detections.add(new Camera.Detection((int) thing[0], thing[1], thing[2]));
    }

    @Test
    public void aCameraClockThatIsBehindStillCounts() {
        TestCamera camera = camera();
        showTakenAt(camera, camera.time - 500, new double[] {1, 0, 0});
        assertEquals(1, camera.getRobots().size());
        assertEquals("OK", camera.getStatus());
    }

    @Test
    public void aCameraClockThatIsAheadStillCounts() {
        TestCamera camera = camera();
        showTakenAt(camera, camera.time + 500, new double[] {1, 0, 0});
        assertEquals(1, camera.getRobots().size());
        camera.time += 0.3;
        assertEquals(0, camera.getRobots().size());
    }

    @Test
    public void aNormalDelayStillCounts() {
        TestCamera camera = camera();
        showTakenAt(camera, camera.time - 0.08, new double[] {1, 0, 0});
        assertEquals(1, camera.getRobots().size());
    }

    @Test
    public void robotsArePlacedAtTheirMiddleNotTheirNearSide() {
        TestCamera camera = camera();
        camera.show(new double[] {1, 0, 0}, new double[] {0, 0, 0});
        assertEquals(1.0 + Camera.ROBOT_HALF_DEPTH, camera.getClosestRobot().getDistanceMeters(), CLOSE);
        assertEquals(1.0, camera.getClosestGamePiece().getDistanceMeters(), CLOSE);
    }

    // ---------------------------------------------------------------- 2.0.3

    static final double FX = 320 / Math.tan(Math.toRadians(30));

    @Test
    public void bottomOfTheBoxBecomesAngles() {
        // a box from x 300..380, y 200..330 in a 640x480 picture
        double[] angles = PhotonVisionCamera.bottomCenterAngles(
                new double[] {300, 380, 380, 300}, new double[] {200, 200, 330, 330}, FX, FX, 320, 240, null);
        assertEquals(Math.toDegrees(Math.atan(20 / FX)), angles[0], 1e-9);
        assertEquals(Math.toDegrees(Math.atan(-90 / FX)), angles[1], 1e-9);
    }

    @Test
    public void noCornersOrNoCalibrationGivesNoAngles() {
        assertNull(PhotonVisionCamera.bottomCenterAngles(new double[0], new double[0], FX, FX, 320, 240, null));
        assertNull(PhotonVisionCamera.bottomCenterAngles(null, null, FX, FX, 320, 240, null));
        assertNull(PhotonVisionCamera.bottomCenterAngles(new double[] {1, 2}, new double[] {3, 4}, 0, 0, 320, 240, null));
    }

    @Test
    public void undoesTheLensBend() {
        double[] d = {0.12, -0.25, 0.001, -0.002, 0.08, 0, 0, 0};
        double x = 0.3;
        double y = 0.25;
        // bend the point the way the lens does (OpenCV's model)
        double r2 = x * x + y * y;
        double radial = 1 + d[0] * r2 + d[1] * r2 * r2 + d[4] * r2 * r2 * r2;
        double bentX = x * radial + 2 * d[2] * x * y + d[3] * (r2 + 2 * x * x);
        double bentY = y * radial + d[2] * (r2 + 2 * y * y) + 2 * d[3] * x * y;
        double u = 320 + FX * bentX;
        double v = 240 + FX * bentY;
        double[] angles = PhotonVisionCamera.bottomCenterAngles(new double[] {u, u}, new double[] {v - 50, v}, FX, FX, 320, 240, d);
        assertEquals(Math.toDegrees(Math.atan(x)), angles[0], 1e-6);
        assertEquals(Math.toDegrees(Math.atan(-y)), angles[1], 1e-6);
    }

    @Test
    public void robotsUseTheFloorPointAndGamePiecesUseTheMiddle() {
        TestCamera camera = new TestCamera();
        camera.mountedAt(0, 0, 1.0, 45, 0).robotHeight(0.4).gamePieceHeight(0.08).redRobotClasses(1).gamePieceClasses(0);
        camera.next = new Camera.Frame(camera.time);
        Camera.Detection robot = new Camera.Detection(1, 0, 10);
        robot.setFloorPoint(0, 0, 300);
        Camera.Detection piece = new Camera.Detection(0, 0, -20);
        piece.setFloorPoint(0, -22, 300);
        camera.next.detections.add(robot);
        camera.next.detections.add(piece);
        assertEquals(1.0 + Camera.ROBOT_HALF_DEPTH, camera.getClosestRobot().getDistanceMeters(), CLOSE);
        assertEquals(camera.anglesToPosition(0, -20, 0.08).getNorm(), camera.getClosestGamePiece().getDistanceMeters(), CLOSE);
        assertEquals("OK", camera.getStatus());
    }

    @Test
    public void aRobotCutOffAtTheBottomIsPlacedCloser() {
        // floor at the bottom row is 1.0 m ahead of the camera; the robot's real bottom is closer than that
        TestCamera camera = new TestCamera();
        camera.mountedAt(0, 0, 1.0, 45, 0).redRobotClasses(1).imageHeight(480);
        camera.next = new Camera.Frame(camera.time);
        Camera.Detection robot = new Camera.Detection(1, 0, 10);
        robot.setFloorPoint(0, 0, 479);
        camera.next.detections.add(robot);
        assertTrue(camera.seesRobotWithin(1.0 - Camera.CUT_OFF_MARGIN + Camera.ROBOT_HALF_DEPTH + CLOSE));
        assertEquals(1.0 - Camera.CUT_OFF_MARGIN + Camera.ROBOT_HALF_DEPTH, camera.getClosestRobot().getDistanceMeters(), CLOSE);
        assertEquals("Robot is closer than the bottom of the picture", camera.getStatus());
        camera.time += 0.5;
        assertFalse(camera.seesRobot());
        assertEquals("Sees nothing", camera.getStatus());

        // without imageHeight it can't tell, so it uses the bottom of the box as it is
        TestCamera unknown = new TestCamera();
        unknown.mountedAt(0, 0, 1.0, 45, 0).redRobotClasses(1);
        unknown.next = new Camera.Frame(unknown.time);
        Camera.Detection same = new Camera.Detection(1, 0, 10);
        same.setFloorPoint(0, 0, 479);
        unknown.next.detections.add(same);
        assertEquals(1.0 + Camera.ROBOT_HALF_DEPTH, unknown.getClosestRobot().getDistanceMeters(), CLOSE);
        assertEquals("OK", unknown.getStatus());
    }

    // the real robot's camera, with the middle-of-the-box way (no calibration)
    static TestCamera realMount() {
        TestCamera camera = new TestCamera();
        camera.mountedAt(-0.2286, 0, 0.5715, 12, 0).redRobotClasses(1).gamePieceClasses(0);
        return camera;
    }

    @Test
    public void withoutCalibrationTheMiddleOfTheBoxStillWorks() {
        // a robot whose middle is at robotHeight (0.4 m), 3 m ahead of the camera
        TestCamera camera = realMount();
        double ty = Math.toDegrees(Math.atan((0.4 - 0.5715) / 3.0)) + 12;
        camera.show(new double[] {1, 0, ty});
        assertEquals("OK", camera.getStatus());
        assertEquals(3.0 - 0.2286 + Camera.ROBOT_HALF_DEPTH, camera.getClosestRobot().getDistanceMeters(), 1e-3);
    }

    @Test
    public void aTallRobotWithoutCalibrationSaysWhy() {
        TestCamera camera = realMount();
        camera.next = new Camera.Frame(camera.time);
        camera.next.hint = PhotonVisionCamera.CALIBRATE_HINT;
        camera.next.detections.add(new Camera.Detection(1, 0, 15));
        assertFalse(camera.seesRobot());
        assertTrue(camera.getStatus().startsWith("Can't place what it sees"));
        assertTrue(camera.getStatus().contains("taller than robotHeight"), camera.getStatus());
        assertTrue(camera.getStatus().contains("calibrate the camera in PhotonVision"), camera.getStatus());

        TestCamera far = realMount();
        far.next = new Camera.Frame(far.time);
        far.next.detections.add(new Camera.Detection(1, 0, 11.0));
        assertFalse(far.seesRobot());
        assertEquals("Farther than maxDistance (the robot may be taller than robotHeight(...) says)", far.getStatus());
    }

    @Test
    public void notANumberIsNeverSeen() {
        TestCamera camera = camera();
        camera.show(new double[] {1, 0, Double.NaN}, new double[] {2, Double.POSITIVE_INFINITY, 0}, new double[] {0, Double.NaN, Double.NaN});
        assertFalse(camera.seesSomething());
        assertTrue(camera.getStatus().startsWith("Can't place what it sees"));

        TestCamera badMount = new TestCamera();
        badMount.mountedAt(0, 0, Double.NaN, 45, 0).redRobotClasses(1);
        assertNull(badMount.anglesToPosition(0, 0, 0));
        badMount.show(new double[] {1, 0, 0});
        assertFalse(badMount.seesRobot());

        TestCamera badPosition = camera();
        badPosition.next = new Camera.Frame(badPosition.time);
        badPosition.next.detections.add(new Camera.Detection(1, new Translation2d(Double.NaN, 1)));
        assertFalse(badPosition.seesRobot());

        TestCamera badPose = camera();
        badPose.usePose(() -> new Pose2d(Double.NaN, 0, Rotation2d.kZero));
        badPose.show(new double[] {1, 0, 0});
        assertTrue(badPose.seesRobot());
        assertNull(badPose.getClosestRobot().getFieldPosition());
    }

    @Test
    public void aLatePictureIsKeptFor025SecondsAfterItArrives() {
        TestCamera camera = camera();
        showTakenAt(camera, camera.time - 0.4, new double[] {1, 0, 0});
        assertTrue(camera.seesRobot(), "0.4 s old on arrival is still used");
        camera.time += 0.2;
        assertTrue(camera.seesRobot(), "0.2 s after it arrived");
        camera.time += 0.1;
        assertFalse(camera.seesRobot(), "0.3 s after it arrived");
        assertEquals("Sees nothing", camera.getStatus());
    }

    @Test
    public void aPictureThatArrivesTooLateIsDropped() {
        TestCamera camera = camera();
        showTakenAt(camera, camera.time - 0.6, new double[] {1, 0, 0});
        assertFalse(camera.seesRobot());
        assertTrue(camera.getStatus().startsWith("Pictures arrive too late"), camera.getStatus());

        // a good picture after that works again
        camera.time += 0.02;
        showTakenAt(camera, camera.time - 0.05, new double[] {1, 0, 0});
        assertTrue(camera.seesRobot());
        assertEquals("OK", camera.getStatus());
    }

    @Test
    public void aDroppedPictureSaysWhenTimeSyncIsntWorking() {
        TestCamera camera = camera();
        showTakenAt(camera, camera.time - 0.7, new double[] {1, 0, 0});
        camera.next.lateNote = " (time sync not working)";
        assertFalse(camera.seesRobot());
        assertTrue(camera.getStatus().startsWith("Pictures arrive too late"));
        assertTrue(camera.getStatus().endsWith(" (time sync not working)"), camera.getStatus());
    }

    @Test
    public void photonVisionSaysWhenPicturesStop() {
        assertTrue(PhotonVisionCamera.frameWithNoResults("cam", false, 10.0, 9.9).problem.startsWith("No data from cam"));
        assertNull(PhotonVisionCamera.frameWithNoResults("cam", true, 10.0, 9.7));
        assertEquals("No new pictures from cam", PhotonVisionCamera.frameWithNoResults("cam", true, 10.0, 9.4).problem);
    }
}
