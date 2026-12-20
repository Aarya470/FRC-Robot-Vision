package com.mercury1089.detection;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Subsystem;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;

/**
 * Second review. Uses PhotonVision's own LifeCam HD-3000 640x480 calibration
 * (test-resources/calibration/lifecam480p.json at tag v2026.3.4) and the real mount
 * (9 in behind center, 22.5 in high, 12 deg down, facing forward).
 */
public class Review2Test {
    static final double FX = 699.3778103, FY = 677.7161226393, CX = 345.6059345, CY = 207.12741326;
    static final double[] DIST = {0.17842191662635046, -1.5061050103964713, 0.0045503870319334875, -0.001883521164583945, 3.0777378558802435, 0, 0, 0};
    static final double IN = 0.0254;
    static final double MF = -9 * IN, MH = 22.5 * IN, TILT = 12;

    // OpenCV forward model: undistorted normalized (x right, y down) -> distorted normalized
    static double[] distort(double x, double y, double[] d) {
        double r2 = x * x + y * y;
        double radial = (1 + d[0] * r2 + d[1] * r2 * r2 + d[4] * r2 * r2 * r2) / (1 + d[5] * r2 + d[6] * r2 * r2 + d[7] * r2 * r2 * r2);
        double xd = x * radial + 2 * d[2] * x * y + d[3] * (r2 + 2 * x * x);
        double yd = y * radial + d[2] * (r2 + 2 * y * y) + 2 * d[3] * x * y;
        return new double[] {xd, yd};
    }

    // robot frame point (x fwd, y left, z up) -> raw (distorted) pixel {u, v}, or null if behind
    static double[] pixel(double px, double py, double pz) {
        double t = Math.toRadians(TILT);
        double dx = px - MF, dy = py, dz = pz - MH;
        double X = dx * Math.cos(t) - dz * Math.sin(t); // along the lens axis
        double Z = dx * Math.sin(t) + dz * Math.cos(t); // camera up
        if (X <= 0.01) {
            return null;
        }
        double[] d = distort(-dy / X, -Z / X, DIST);
        return new double[] {CX + FX * d[0], CY + FY * d[1]};
    }

    static CameraTest.TestCamera realCamera() {
        CameraTest.TestCamera camera = new CameraTest.TestCamera();
        camera.mountedAt(MF, 0, MH, TILT, 0).redRobotClasses(1).gamePieceClasses(0);
        return camera;
    }

    // what the library reports for a box given by its pixel extent.
    // (changed by the fix: PhotonVisionCamera now sends the middle-of-box angles, which PhotonVision
    // works out with the calibration, plus the floor point and its pixel row. The picture is 480 tall,
    // and the game piece height is the note's middle, as a team would set it)
    static Translation2d reported(int classId, double uMin, double uMax, double vMin, double vMax) {
        double[] angles = PhotonVisionCamera.bottomCenterAngles(new double[] {uMin, uMax, uMax, uMin}, new double[] {vMax, vMax, vMin, vMin}, FX, FY, CX, CY, DIST);
        double[] mid = PhotonVisionCamera.undistort(((uMin + uMax) / 2 - CX) / FX, ((vMin + vMax) / 2 - CY) / FY, DIST);
        CameraTest.TestCamera camera = realCamera();
        camera.imageHeight(480).gamePieceHeight(IN);
        camera.next = new Camera.Frame(camera.time);
        Camera.Detection detection = new Camera.Detection(classId, Math.toDegrees(Math.atan(mid[0])), Math.toDegrees(Math.atan(-mid[1])));
        detection.setFloorPoint(angles[0], angles[1], vMax);
        camera.next.detections.add(detection);
        Sighting s;
        if (classId == 1) {
            s = camera.getClosestRobot();
        } else {
            s = camera.getClosestGamePiece();
        }
        if (s == null) {
            return null;
        }
        return s.getRobotRelativePosition();
    }

    // ---------------------------------------------------------------- verified fine

    @Test
    public void review2UndistortInvertsPhotonVisionsLifecamCalibrationOverTheWholeImage() {
        double worstPx = 0;
        for (int u = 0; u <= 640; u += 8) {
            for (int v = 0; v <= 480; v += 8) {
                double[] und = PhotonVisionCamera.undistort((u - CX) / FX, (v - CY) / FY, DIST);
                double[] back = distort(und[0], und[1], DIST);
                double err = Math.hypot(CX + FX * back[0] - u, CY + FY * back[1] - v);
                worstPx = Math.max(worstPx, err);
            }
        }
        System.out.println("Review2 undistort worst reprojection error over 640x480: " + worstPx + " px");
        assertTrue(worstPx < 0.01, "worst " + worstPx);
    }

    @Test
    public void review2FloorPointRoundTripWithDistortion() {
        double worst = 0;
        String worstCase = "";
        int n = 0;
        for (double x = 0.6; x <= 8.0; x += 0.1) {
            for (double y = -4; y <= 4; y += 0.1) {
                double[] p = pixel(x, y, 0);
                if (p == null || p[0] < 0 || p[0] > 640 || p[1] < 0 || p[1] > 480) {
                    continue;
                }
                double[] angles = PhotonVisionCamera.bottomCenterAngles(new double[] {p[0], p[0]}, new double[] {p[1], p[1] - 30}, FX, FY, CX, CY, DIST);
                Translation2d got = realCamera().anglesToPosition(angles[0], angles[1], 0);
                double err = got.getDistance(new Translation2d(x, y));
                n++;
                if (err > worst) {
                    worst = err;
                    worstCase = String.format("true (%.2f, %.2f) px (%.1f, %.1f) got %s", x, y, p[0], p[1], got);
                }
            }
        }
        System.out.println("Review2 floor round trip with distortion: " + n + " points, worst error " + worst + " m at " + worstCase);
        assertTrue(worst < 1e-6, worstCase);
    }

    // ---------------------------------------------------------------- findings

    // A robot whose bumper goes under the bottom of the picture: the box's bottom is the image's
    // last row, not the floor contact, so it is reported farther than it is.
    @Test
    public void review2RobotWithBumperBelowTheImageIsReportedTooFar() {
        // where the last row (v = 480) meets the floor, straight ahead
        double lastRowX = 0;
        for (double x = 0.2; x < 3; x += 0.0005) {
            double[] p = pixel(x, 0, 0);
            if (p != null && p[1] <= 480) {
                lastRowX = x;
                break;
            }
        }
        System.out.println("Review2 floor at the bottom row of the image is " + lastRowX + " m ahead of robot center");

        // opponent near face 0.45 m ahead of our center (bumpers touching), middle 0.45 m further
        double nearFace = 0.45;
        double[] top = pixel(nearFace, 0, 0.75);
        double[] left = pixel(nearFace, 0.45, 0);
        double[] right = pixel(nearFace, -0.45, 0);
        double vTop = Math.max(0, top[1]);
        Translation2d got = reported(1, Math.max(0, left[0]), Math.min(640, right[0]), vTop, 480); // box cut off at the bottom
        double truth = nearFace + Camera.ROBOT_HALF_DEPTH;
        System.out.println("Review2 clipped robot: true middle " + truth + " m ahead, reported " + got);
        assertEquals(truth, got.getX(), 0.1, "a robot touching our bumper is reported " + (got.getX() - truth) + " m farther away");
    }

    // A game piece is placed at the near edge of its box (the lowest point), not its middle.
    // 2024 note: 14 in outer diameter, 2 in thick, lying flat 2 m ahead of robot center.
    @Test
    public void review2GamePieceIsPlacedAtItsNearEdgeNotItsMiddle() {
        double cxNote = 2.0, r = 7 * IN, h = 2 * IN;
        double uMin = 1e9, uMax = -1e9, vMin = 1e9, vMax = -1e9;
        for (int i = 0; i < 360; i++) {
            double a = Math.toRadians(i);
            for (double z : new double[] {0, h}) {
                double[] p = pixel(cxNote + r * Math.cos(a), r * Math.sin(a), z);
                uMin = Math.min(uMin, p[0]);
                uMax = Math.max(uMax, p[0]);
                vMin = Math.min(vMin, p[1]);
                vMax = Math.max(vMax, p[1]);
            }
        }
        Translation2d got = reported(0, uMin, uMax, vMin, vMax);

        // the 2.0.2 way: middle of the box at gamePieceHeight (set to the note's middle, 1 in)
        double[] mid = PhotonVisionCamera.undistort(((uMin + uMax) / 2 - CX) / FX, ((vMin + vMax) / 2 - CY) / FY, DIST);
        Translation2d old = realCamera().anglesToPosition(Math.toDegrees(Math.atan(mid[0])), Math.toDegrees(Math.atan(-mid[1])), h / 2);
        System.out.println("Review2 note at 2.0 m: floor-point way gives " + got + ", middle-of-box way gives " + old);
        assertEquals(cxNote, got.getX(), 0.08, "the note is reported " + (cxNote - got.getX()) + " m short of its middle");
    }

    // Without usePose, the locked piece's robot-relative spot is only moved during the blind push.
    // While driving at it normally, a gap of a few pictures moves it more than SAME_PIECE_DISTANCE,
    // so the command stops and never finds the piece again (2.0.2 picked it up again).
    static double time = 100.0;

    static class PieceCamera extends Camera {
        List<Translation2d> pieces = new ArrayList<>();

        PieceCamera() {
            mountedAt(0, 0, 0, 0, 0);
            gamePieceClasses(0);
        }

        @Override
        Frame readFrame() {
            Frame frame = new Frame(time);
            for (Translation2d piece : pieces) {
                frame.detections.add(new Detection(0, piece));
            }
            return frame;
        }

        @Override
        protected double now() {
            return time;
        }
    }

    @Test
    public void review2WithoutAPoseAShortDetectionGapLosesThePieceForGood() {
        PieceCamera camera = new PieceCamera();
        List<ChassisSpeeds> sent = new ArrayList<>();
        DriveToGamePieceCommand command = new DriveToGamePieceCommand(camera, sent::add, 3.0, false, 0.5, new Subsystem() {}) {
                    @Override
                    double now() {
                        return time;
                    }
                };
        double x = 3.0;
        camera.pieces.add(new Translation2d(x, 0));
        command.initialize();
        time += 0.02;
        command.execute();
        double speed = sent.get(sent.size() - 1).vxMetersPerSecond;
        assertEquals(3.0, speed, 1e-9);
        // the model misses the piece for 0.2 s (3 pictures at 15 fps); the robot keeps going at 3 m/s
        // (Camera keeps the last sighting for 0.25 s, simulated here by showing the same spot)
        for (int i = 0; i < 10; i++) {
            time += 0.02;
            command.execute();
        }
        x -= 3.0 * 0.2;
        camera.pieces.clear();
        camera.pieces.add(new Translation2d(x, 0)); // the same piece, now 0.6 m closer
        for (int i = 0; i < 40 && !command.isFinished(); i++) {
            time += 0.02;
            command.execute();
        }
        ChassisSpeeds last = sent.get(sent.size() - 1);
        assertFalse(command.isFinished(), "gave up on the only piece in view, 2.4 m straight ahead");
        assertTrue(last.vxMetersPerSecond > 0, "stopped instead of driving at the only piece in view");
    }

    // Sightings now age from picture time. At 7.5 fps (LifeCam auto exposure in a dim venue) with
    // 0.13 s from picture to robot, the sighting disappears for a loop before every new picture.
    @Test
    public void review2SlowCameraFlickers() {
        CameraTest.TestCamera camera = realCamera();
        double period = 1 / 7.5, latency = 0.13;
        double nextTaken = camera.time - latency;
        int loops = 0, blind = 0;
        for (int i = 0; i < 100; i++) {
            if (camera.time >= nextTaken + latency) {
                camera.next = new Camera.Frame(nextTaken);
                camera.next.detections.add(new Camera.Detection(1, 0, -5));
                nextTaken += period;
            }
            loops++;
            if (!camera.seesRobot()) {
                blind++;
            }
            camera.time += 0.02;
        }
        System.out.println("Review2 7.5 fps + 0.13 s latency: robot not seen in " + blind + " of " + loops + " loops");
        assertEquals(0, blind, "a robot in view the whole time is missing in " + blind + " of " + loops + " loops");
    }
}
