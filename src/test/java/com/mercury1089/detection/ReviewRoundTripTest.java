package com.mercury1089.detection;

import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.math.geometry.Translation2d;
import org.junit.jupiter.api.Test;

/**
 * Round trip: put a 3D point somewhere, compute the yaw/pitch PhotonVision (v2026.3.4,
 * TargetCalculations.calculateYawPitch) would report through a pinhole camera, feed it through the
 * library and compare.
 */
public class ReviewRoundTripTest {
    // LifeCam HD-3000 at 640x480: about 60 deg horizontal FOV -> fx = 320 / tan(30 deg)
    static final double FX = 320 / Math.tan(Math.toRadians(30));
    static final double FY = FX;
    static final double CX = 320, CY = 240;

    /** returns {yawDeg, pitchDeg, u, v} or null if behind camera / outside the image */
    static double[] photonYawPitch(double[] mount, double px, double py, double pz) {
        double fwd = mount[0], left = mount[1], h = mount[2], tilt = Math.toRadians(mount[3]), facing = Math.toRadians(mount[4]);
        double dx = px - fwd, dy = py - left, dz = pz - h;
        // into the camera's heading frame
        double hx = dx * Math.cos(-facing) - dy * Math.sin(-facing);
        double hy = dx * Math.sin(-facing) + dy * Math.cos(-facing);
        // camera axes: forward (cos t, 0, -sin t), left (0,1,0), up (sin t, 0, cos t)
        double X = hx * Math.cos(tilt) - dz * Math.sin(tilt);
        double Y = hy;
        double Z = hx * Math.sin(tilt) + dz * Math.cos(tilt);
        if (X <= 0.05) return null;
        double u = CX + FX * (-Y / X);
        double v = CY + FY * (-Z / X);
        if (u < 0 || u > 640 || v < 0 || v > 480) return null;
        // PhotonVision's formula
        double yaw = Math.atan((u - CX) / FX);
        double pitch = Math.atan((CY - v) / (FY / Math.cos(yaw)));
        return new double[] {Math.toDegrees(yaw), Math.toDegrees(pitch), u, v};
    }

    static CameraTest.TestCamera cam(double[] m) {
        CameraTest.TestCamera c = new CameraTest.TestCamera();
        c.mountedAt(m[0], m[1], m[2], m[3], m[4]);
        return c;
    }

    @Test
    public void reviewPointRoundTripAcrossMountsAndGrid() {
        double in = 0.0254;
        double[][] mounts = {
            {-9 * in, 0, 22.5 * in, 12, 0}, // the real robot
            {-9 * in, 0, 22.5 * in, 12, 180},
            {0.2, 0.25, 0.9, 20, 90},
            {0.2, -0.25, 0.9, 20, -90},
            {0.3, 0.1, 0.15, -10, 0}, // low camera tilted UP, below robotHeight
            {0.3, 0.1, 0.15, -10, 180},
            {0.0, 0.0, 1.2, 35, 30},
        };
        double[] heights = {0.0, 0.08, 0.4};
        double worst = 0;
        String worstCase = "";
        int checked = 0;
        for (double[] m : mounts) {
            for (double th : heights) {
                if (Math.abs(th - m[2]) < 0.1) continue; // can't range at same height
                CameraTest.TestCamera c = cam(m);
                for (double r = 0.5; r <= 6.0; r += 0.25) {
                    for (double bearing = -180; bearing < 180; bearing += 5) {
                        // place the point around the camera, in the direction it faces
                        double b = Math.toRadians(bearing + m[4]);
                        double px = m[0] + r * Math.cos(b), py = m[1] + r * Math.sin(b);
                        double[] yp = photonYawPitch(m, px, py, th);
                        if (yp == null) continue;
                        double ty = PhotonVisionCamera.pitchToTy(yp[0], yp[1]);
                        Translation2d got = c.anglesToPosition(yp[0], ty, th);
                        checked++;
                        double err = got == null ? Double.POSITIVE_INFINITY : got.getDistance(new Translation2d(px, py));
                        if (err > worst) {
                            worst = err;
                            worstCase = String.format("mount=%s h=%.2f true=(%.2f,%.2f) got=%s", java.util.Arrays.toString(m), th, px, py, got);
                        }
                    }
                }
            }
        }
        System.out.println("ROUNDTRIP checked=" + checked + " worst=" + worst + " " + worstCase);
        assertTrue(checked > 1000);
        assertTrue(worst < 0.02, "worst " + worst + " at " + worstCase);
    }

    /**
     * A realistic robot: a 0.8 m wide box of some height, ahead of the real mount. PhotonVision's
     * object box is the 2D bounding box of the robot. With the default "Center" target offset point
     * the yaw/pitch refer to the box center, which is only right if the robot's middle is at
     * robotHeight. With a calibrated camera the library uses the bottom of the box (the floor) instead.
     *
     * <p>Changed from the first version of this test: it used to require the box-center method to
     * be within 0.5 m for a 1.0 m tall robot, which can't work (the middle of that box is 0.5 m up,
     * not robotHeight = 0.4 m). Now it checks the bottom-of-box method for every height, and the
     * box-center method only for the robot whose middle really is at robotHeight.
     */
    @Test
    public void reviewRealisticRobotBoxCenterRange() {
        double in = 0.0254;
        double[] m = {-9 * in, 0, 22.5 * in, 12, 0};
        double worstBottom = 0;
        double worstBottomSpot = 0;
        double worstCenter = 0;
        int checked = 0;
        StringBuilder sb = new StringBuilder();
        for (double tiltCase : new double[] {12, 0}) {
        m[3] = tiltCase;
        CameraTest.TestCamera c = cam(m);
        c.redRobotClasses(1);
        CameraTest.TestCamera centerCamera = cam(m);
        centerCamera.redRobotClasses(1);
        for (double top : new double[] {0.8, 0.5, 1.0, 1.2}) {
        for (double centerY : new double[] {0.0, 0.6, -1.0}) {
        for (double centerX = 1.5; centerX <= 6.0; centerX += 0.5) {
            double half = 0.4;
            double umin = 1e9, umax = -1e9, vmin = 1e9, vmax = -1e9;
            boolean ok = true;
            for (int i = 0; i < 8; i++) {
                double x = centerX + ((i & 1) == 0 ? -half : half);
                double y = centerY + ((i & 2) == 0 ? -half : half);
                double z = ((i & 4) == 0 ? 0 : top);
                double[] yp = photonYawPitch(m, x, y, z);
                if (yp == null) { ok = false; break; }
                umin = Math.min(umin, yp[2]); umax = Math.max(umax, yp[2]);
                vmin = Math.min(vmin, yp[3]); vmax = Math.max(vmax, yp[3]);
            }
            if (!ok) continue;
            Translation2d truth = new Translation2d(centerX, centerY);

            // the library's way with a calibrated camera: the bottom of the box
            double[] angles = PhotonVisionCamera.bottomCenterAngles(
                    new double[] {umin, umax, umax, umin}, new double[] {vmin, vmin, vmax, vmax}, FX, FY, CX, CY, null);
            c.next = new Camera.Frame(c.time);
            Camera.Detection detection = new Camera.Detection(1, 0, 0); // middle angles not used for a robot with a floor point
            detection.setFloorPoint(angles[0], angles[1], vmax);
            c.next.detections.add(detection);
            Sighting s = c.getClosestRobot();
            double errBottom = s == null ? Double.POSITIVE_INFINITY : Math.abs(s.getDistanceMeters() - truth.getNorm());
            double errBottomSpot = s == null ? Double.POSITIVE_INFINITY : s.getRobotRelativePosition().getDistance(truth);
            worstBottom = Math.max(worstBottom, errBottom);
            worstBottomSpot = Math.max(worstBottomSpot, errBottomSpot);
            checked++;

            // the fallback without a calibration: the middle of the box at robotHeight
            double u = (umin + umax) / 2, v = (vmin + vmax) / 2;
            double yaw = Math.atan((u - CX) / FX);
            double pitch = Math.atan((CY - v) / (FY / Math.cos(yaw)));
            centerCamera.show(new double[] {1, Math.toDegrees(yaw), PhotonVisionCamera.pitchToTy(Math.toDegrees(yaw), Math.toDegrees(pitch))});
            Sighting sc = centerCamera.getClosestRobot();
            double errCenter = sc == null ? Double.POSITIVE_INFINITY : sc.getRobotRelativePosition().getDistance(truth);
            if (tiltCase == 12 && top == 0.8 && centerY == 0.0) worstCenter = Math.max(worstCenter, errCenter);
            String centerText = sc == null ? "not seen: " + centerCamera.getStatus() : String.format("%.2f", errCenter);
            sb.append(String.format("%n tilt %.0f top %.1f true (%.2f, %.2f)  bottom-method distance err %.3f spot err %.3f  center-method err %s",
                    tiltCase, top, centerX, centerY, errBottom, errBottomSpot, centerText));
            c.time += 1.0;
            centerCamera.time += 1.0;
        }}}}
        System.out.println("REALISTIC" + sb);
        assertTrue(checked > 100, "checked " + checked);
        assertTrue(worstBottom < 0.15, "bottom-of-box distance error up to " + worstBottom + sb);
        assertTrue(worstBottomSpot < 0.25, "bottom-of-box spot error up to " + worstBottomSpot + sb);
        assertTrue(worstCenter < 0.5, "box-center error up to " + worstCenter + sb);
    }
}
