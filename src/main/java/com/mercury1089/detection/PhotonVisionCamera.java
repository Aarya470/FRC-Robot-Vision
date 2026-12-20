package com.mercury1089.detection;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.numbers.N8;
import edu.wpi.first.wpilibj.DriverStation;
import java.util.List;
import java.util.Optional;
import org.photonvision.PhotonCamera;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;
import org.photonvision.targeting.TargetCorner;

/** A PhotonVision camera running an object detection pipeline. Made with {@link Camera#photonVision}. */
// It's in its own file so teams without PhotonLib can still use everything else.
// Each box gives the angles to its middle (PhotonVision's yaw and pitch). If the camera is calibrated
// in PhotonVision, we also work out the angles to the bottom of the box (where it touches the floor),
// so a robot's distance doesn't depend on how tall it is. Game pieces still use the middle.
class PhotonVisionCamera extends Camera {
    static final double NO_NEW_PICTURES_SECONDS = 0.5; // say so if no new picture for this long
    static final String CALIBRATE_HINT = "calibrate the camera in PhotonVision for accurate distances";
    static final long TIME_SYNC_BROKEN_MICROS = 1000000; // no answer from the robot's time sync for this long

    private final PhotonCamera camera;
    private double lastNewPictureTime = -1;
    private boolean warnedNoCalibration = false;

    PhotonVisionCamera(String name) {
        camera = new PhotonCamera(name);
    }

    @Override
    Frame readFrame() {
        double now = now();
        List<PhotonPipelineResult> results = camera.getAllUnreadResults();
        if (results.isEmpty()) {
            return frameWithNoResults(camera.getName(), camera.isConnected(), now, lastNewPictureTime);
        }
        lastNewPictureTime = now;

        // the calibration for the pipeline's resolution (empty if it isn't calibrated)
        Optional<Matrix<N3, N3>> cameraMatrix = camera.getCameraMatrix();
        Optional<Matrix<N8, N1>> distCoeffs = camera.getDistCoeffs();
        boolean calibrated = cameraMatrix.isPresent() && cameraMatrix.get().get(0, 0) > 0;
        double[] distortion = null;
        if (distCoeffs.isPresent()) {
            distortion = distCoeffs.get().getData();
        }

        // we only care about the newest picture
        PhotonPipelineResult newest = results.get(results.size() - 1);
        Frame frame;
        if (newest.metadata.timeSinceLastPong > TIME_SYNC_BROKEN_MICROS) {
            // time sync isn't working, so the picture's time isn't in the robot's time. go by how long
            // PhotonVision took (the network adds a little more)
            frame = new Frame(now - newest.metadata.getLatencyMillis() / 1000.0);
            frame.lateNote = " (time sync not working)";
        } else {
            frame = new Frame(newest.getTimestampSeconds());
        }
        for (PhotonTrackedTarget target : newest.getTargets()) {
            Detection detection = new Detection(target.getDetectedObjectClassID(), target.getYaw(), pitchToTy(target.getYaw(), target.getPitch()));
            if (calibrated) {
                Matrix<N3, N3> k = cameraMatrix.get();
                double[] ys = cornerYs(target);
                double[] angles = bottomCenterAngles(cornerXs(target), ys, k.get(0, 0), k.get(1, 1), k.get(0, 2), k.get(1, 2), distortion);
                if (angles != null) {
                    detection.setFloorPoint(angles[0], angles[1], lowest(ys));
                }
            }
            frame.detections.add(detection);
        }

        if (!calibrated && !frame.detections.isEmpty()) {
            frame.hint = CALIBRATE_HINT;
            if (!warnedNoCalibration) {
                warnedNoCalibration = true;
                DriverStation.reportWarning("Robot Detection: " + camera.getName() + " has no calibration, so robot distances use the middle of each box and robotHeight. "
                        + "For accurate distances, calibrate it in PhotonVision at the pipeline's resolution.", false);
            }
        }
        return frame;
    }

    // no new picture: is it not connected, or connected but quiet for a while? (null = fine, just wait)
    static Frame frameWithNoResults(String name, boolean connected, double now, double lastNewPictureTime) {
        if (!connected) {
            Frame frame = new Frame(now);
            frame.problem = "No data from " + name + " (check the name, and that PhotonLib matches PhotonVision's version)";
            return frame;
        }
        if (now - lastNewPictureTime > NO_NEW_PICTURES_SECONDS) {
            Frame frame = new Frame(now);
            frame.problem = "No new pictures from " + name;
            return frame;
        }
        return null;
    }

    private static double[] cornerXs(PhotonTrackedTarget target) {
        List<TargetCorner> corners = target.getMinAreaRectCorners();
        double[] xs = new double[corners.size()];
        for (int i = 0; i < xs.length; i++) {
            xs[i] = corners.get(i).x;
        }
        return xs;
    }

    private static double[] cornerYs(PhotonTrackedTarget target) {
        List<TargetCorner> corners = target.getMinAreaRectCorners();
        double[] ys = new double[corners.size()];
        for (int i = 0; i < ys.length; i++) {
            ys[i] = corners.get(i).y;
        }
        return ys;
    }

    // the biggest pixel y (the lowest point, since pixel y goes down)
    static double lowest(double[] ys) {
        double bottomY = ys[0];
        for (int i = 1; i < ys.length; i++) {
            bottomY = Math.max(bottomY, ys[i]);
        }
        return bottomY;
    }

    // the angles to the bottom middle of a box, from its corners in pixels and the camera's calibration.
    // returns {tx, ty} in degrees (tx right = positive, ty up = positive), or null if there are no corners.
    // distortion is PhotonVision's list (k1, k2, p1, p2, k3, k4, k5, k6), or null for none
    static double[] bottomCenterAngles(double[] xs, double[] ys, double fx, double fy, double cx, double cy, double[] distortion) {
        if (xs == null || ys == null || xs.length == 0 || xs.length != ys.length || fx <= 0 || fy <= 0) {
            return null;
        }
        // bottom middle: halfway across, at the lowest corner (pixel y goes down)
        double sumX = 0;
        for (int i = 0; i < xs.length; i++) {
            sumX += xs[i];
        }
        double u = sumX / xs.length;
        double bottomY = lowest(ys);

        // pixel -> a point on a screen 1 m in front of the lens (x right, y down), without lens bend
        double[] point = undistort((u - cx) / fx, (bottomY - cy) / fy, distortion);
        double tx = Math.toDegrees(Math.atan(point[0]));
        double ty = Math.toDegrees(Math.atan(-point[1]));
        if (!Double.isFinite(tx) || !Double.isFinite(ty)) {
            return null;
        }
        return new double[] {tx, ty};
    }

    // undo the lens bend (OpenCV's model, the same one PhotonVision calibrates). a few rounds of
    // "guess, bend the guess, fix by the difference" is plenty for FRC lenses
    static double[] undistort(double x, double y, double[] d) {
        if (d == null || d.length < 4) {
            return new double[] {x, y};
        }
        double k1 = d[0];
        double k2 = d[1];
        double p1 = d[2];
        double p2 = d[3];
        double k3 = coefficient(d, 4);
        double k4 = coefficient(d, 5);
        double k5 = coefficient(d, 6);
        double k6 = coefficient(d, 7);
        double ux = x;
        double uy = y;
        for (int i = 0; i < 20; i++) {
            double r2 = ux * ux + uy * uy;
            double radial = (1 + k4 * r2 + k5 * r2 * r2 + k6 * r2 * r2 * r2) / (1 + k1 * r2 + k2 * r2 * r2 + k3 * r2 * r2 * r2);
            double shiftX = 2 * p1 * ux * uy + p2 * (r2 + 2 * ux * ux);
            double shiftY = p1 * (r2 + 2 * uy * uy) + 2 * p2 * ux * uy;
            double nextX = (x - shiftX) * radial;
            double nextY = (y - shiftY) * radial;
            if (!Double.isFinite(nextX) || !Double.isFinite(nextY) || radial <= 0) {
                return new double[] {x, y};
            }
            ux = nextX;
            uy = nextY;
        }
        return new double[] {ux, uy};
    }

    private static double coefficient(double[] d, int index) {
        if (index < d.length) {
            return d[index];
        }
        return 0;
    }

    // PhotonVision and Limelight measure the up/down angle a little differently.
    // this converts PhotonVision's so Camera can use the same math for both
    static double pitchToTy(double yawDegrees, double pitchDegrees) {
        double tanPitch = Math.tan(Math.toRadians(pitchDegrees));
        double cosYaw = Math.cos(Math.toRadians(yawDegrees));
        return Math.toDegrees(Math.atan(tanPitch / cosYaw));
    }
}
