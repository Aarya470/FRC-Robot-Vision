package com.mercury1089.detection;

import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;

/** A Limelight running a neural detector pipeline. Made with {@link Camera#limelight}. */
// Reads what the Limelight puts on NetworkTables:
//   "rawdetections" = 12 numbers per thing it sees. we only need the first 3: class, tx, ty
//   "hb"            = heartbeat, goes up by 1 every new picture
//   "tl" + "cl"     = how old the picture is, in ms
class LimelightCamera extends Camera {
    private final String name;
    private final NetworkTable table;
    private double lastHeartbeat = -1;
    private double lastNewPictureTime = -1;

    LimelightCamera(String name) {
        if (name == null || name.isBlank()) {
            name = "limelight";
        }
        this.name = name;
        this.table = NetworkTableInstance.getDefault().getTable(name);
    }

    @Override
    Frame readFrame() {
        double now = now();
        double heartbeat = table.getEntry("hb").getDouble(-1);

        // no heartbeat at all = wrong name or it's off
        if (heartbeat < 0) {
            Frame frame = new Frame(now);
            frame.problem = "No data from " + name + " (check the name and that it is on)";
            return frame;
        }
        // same heartbeat = no new picture yet (and if it's been a while, say so)
        if (heartbeat == lastHeartbeat) {
            if (now - lastNewPictureTime > 0.5) {
                Frame frame = new Frame(now);
                frame.problem = "No new pictures from " + name;
                return frame;
            }
            return null;
        }
        lastHeartbeat = heartbeat;
        lastNewPictureTime = now;

        // the picture was taken a little while ago, so back the time up by that much
        double latencyMs = table.getEntry("tl").getDouble(0) + table.getEntry("cl").getDouble(0);
        Frame frame = new Frame(now - latencyMs / 1000.0);
        readDetections(table.getEntry("rawdetections").getDoubleArray(new double[0]), frame);
        return frame;
    }

    // chop the big list into chunks of 12
    static void readDetections(double[] raw, Frame frame) {
        for (int start = 0; start + 12 <= raw.length; start += 12) {
            int classId = (int) raw[start];
            double tx = raw[start + 1];
            double ty = raw[start + 2];
            frame.detections.add(new Detection(classId, tx, ty));
        }
    }
}
