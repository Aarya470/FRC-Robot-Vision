package com.mercury1089.detection;

import java.util.List;
import org.photonvision.PhotonCamera;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;

/** A PhotonVision camera running an object detection pipeline. Made with {@link Camera#photonVision}. */
// It's in its own file so teams without PhotonLib can still use everything else.
class PhotonVisionCamera extends Camera {
    private final PhotonCamera camera;

    PhotonVisionCamera(String name) {
        camera = new PhotonCamera(name);
    }

    @Override
    Frame readFrame() {
        List<PhotonPipelineResult> results = camera.getAllUnreadResults();
        if (results.isEmpty()) {
            if (!camera.isConnected()) {
                Frame frame = new Frame(now());
                frame.problem = "No data from " + camera.getName() + " (check the name, and that PhotonLib matches PhotonVision's version)";
                return frame;
            }
            return null;
        }

        // we only care about the newest picture
        PhotonPipelineResult newest = results.get(results.size() - 1);
        Frame frame = new Frame(newest.getTimestampSeconds());
        for (PhotonTrackedTarget target : newest.getTargets()) {
            frame.detections.add(new Detection(target.getDetectedObjectClassID(), target.getYaw(), pitchToTy(target.getYaw(), target.getPitch())));
        }
        return frame;
    }

    // PhotonVision and Limelight measure the up/down angle a little differently.
    // this converts PhotonVision's so Camera can use the same math for both
    static double pitchToTy(double yawDegrees, double pitchDegrees) {
        double tanPitch = Math.tan(Math.toRadians(pitchDegrees));
        double cosYaw = Math.cos(Math.toRadians(yawDegrees));
        return Math.toDegrees(Math.atan(tanPitch / cosYaw));
    }
}
