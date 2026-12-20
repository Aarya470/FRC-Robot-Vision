package com.mercury1089.detection;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.interpolation.TimeInterpolatableBuffer;
import edu.wpi.first.util.sendable.Sendable;
import edu.wpi.first.util.sendable.SendableBuilder;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.WaitUntilCommand;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Optional;
import java.util.Set;
import java.util.function.Supplier;

/**
 * A camera that sees robots and game pieces.
 *
 * <pre>{@code
 * Camera camera = Camera.limelight("limelight-front")
 *     .mountedAt(0.3, 0.0, 0.5, 15, 0)   // forward, left, height (m), tilted down, facing (deg)
 *     .redRobotClasses(1)
 *     .blueRobotClasses(2)
 *     .gamePieceClasses(0)
 *     .usePose(drivetrain::getPose);     // optional: also gives field positions
 *
 * if (camera.seesGamePiece()) { ... }
 * }</pre>
 *
 * <p>How it works: the camera says which way each thing is (an angle left-right and up-down). We
 * know how high the camera is and how high the thing is, so we follow that line from the camera
 * until it reaches the thing's height. That is where the thing is. A calibrated PhotonVision camera
 * gives the bottom of each box instead, where the thing touches the floor (height 0), so then the
 * thing's height doesn't matter.
 */
// This is the main file. LimelightCamera and PhotonVisionCamera only read the boxes from the
// camera. Everything else (turning angles into spots, sorting robots vs pieces) happens in here.
public abstract class Camera implements Sendable {
    static final double MAX_AGE_SECONDS = 0.25; // forget what we saw if no new picture for this long
    static final double MAX_PICTURE_AGE_SECONDS = 0.5; // a picture older than this when it gets here is dropped
    static final double CUT_OFF_MARGIN = 0.2; // a robot cut off by the bottom of the picture is at least this much closer
    static final String CLOSER_THAN_PICTURE = "Robot is closer than the bottom of the picture";
    static final double ROBOT_HALF_DEPTH = 0.45; // the camera sees the near side of a robot, the middle is about this much further
    static final double FASTEST_ROBOT = 8.0; // m/s. the pose moving faster than this = it was reset (like at the start of auto)
    static final double POSE_JUMP_SLACK = 2.0; // m, extra room (vision corrections, slow updates) before a move counts as a reset

    // where the camera is on the robot (from mountedAt)
    private boolean mounted = false;
    private double mountForward;
    private double mountLeft;
    private double mountHeight;
    private double mountTiltDown;
    private double mountFacing;

    // which class numbers from the model are robots / pieces
    private final Set<Integer> robotClasses = new HashSet<>();
    private final Set<Integer> redRobotClasses = new HashSet<>();
    private final Set<Integer> blueRobotClasses = new HashSet<>();
    private final Set<Integer> gamePieceClasses = new HashSet<>();

    private double robotHeight = 0.4;
    private double gamePieceHeight = 0.08;
    private double maxDistance = 8.0;
    private int imageHeight = 0; // 0 = unknown
    private Supplier<Pose2d> robotPose = null;

    // what we see right now
    private List<Sighting> sightings = new ArrayList<>();
    private String status = "No pictures yet";
    private double lastUpdateTime = -1;
    private double sightingsArrivedAt = -1;

    // where the robot was over the last 1.5 s. pictures are a bit old by the time they get here,
    // so we use where the robot WAS when the picture was taken
    private final TimeInterpolatableBuffer<Pose2d> poseHistory = TimeInterpolatableBuffer.createBuffer(1.5);
    private Pose2d lastPose = null;
    private double lastPoseTime = -1;

    Camera() {}

    /**
     * A Limelight running a neural detector pipeline.
     *
     * @param name the Limelight's name, such as "limelight" or "limelight-front"
     */
    public static Camera limelight(String name) {
        return new LimelightCamera(name);
    }

    /**
     * A PhotonVision camera running an object detection pipeline. Needs the PhotonLib vendor library.
     *
     * @param name the camera's name in PhotonVision
     */
    public static Camera photonVision(String name) {
        try {
            return new PhotonVisionCamera(name);
        } catch (NoClassDefFoundError e) {
            throw new IllegalStateException("Camera.photonVision(\"" + name + "\") needs the PhotonLib vendor library. "
                    + "Install it with WPILib: Manage Vendor Libraries, or use Camera.limelight(...) instead.");
        }
    }

    /**
     * A pretend camera for simulation: it sees robots and game pieces where you say they are on the
     * field. It needs {@link #usePose}. Don't call mountedAt or the class settings on it.
     *
     * @param robots where robots are on the field
     * @param gamePieces where game pieces are on the field
     */
    public static Camera simulated(Supplier<List<Translation2d>> robots, Supplier<List<Translation2d>> gamePieces) {
        return new SimulatedCamera(robots, gamePieces);
    }

    /**
     * Where the camera is on the robot. Needed before it can see anything.
     *
     * @param forwardMeters how far in front of the robot's center (negative = behind)
     * @param leftMeters how far left of the robot's center (negative = right)
     * @param heightMeters how high the lens is above the floor
     * @param tiltDownDegrees how far it is tilted down (negative = up)
     * @param facingDegrees which way it faces: 0 = forward, 90 = left, 180 = backward, -90 = right
     */
    public Camera mountedAt(double forwardMeters, double leftMeters, double heightMeters, double tiltDownDegrees, double facingDegrees) {
        mounted = true;
        mountForward = forwardMeters;
        mountLeft = leftMeters;
        mountHeight = heightMeters;
        mountTiltDown = tiltDownDegrees;
        mountFacing = facingDegrees;
        return this;
    }

    /** Class numbers that are robots, when the model can't tell their color. */
    public Camera robotClasses(int... classIds) {
        addAll(robotClasses, classIds);
        return this;
    }

    /** Class numbers that are red robots. */
    public Camera redRobotClasses(int... classIds) {
        addAll(redRobotClasses, classIds);
        return this;
    }

    /** Class numbers that are blue robots. */
    public Camera blueRobotClasses(int... classIds) {
        addAll(blueRobotClasses, classIds);
        return this;
    }

    /** Class numbers that are game pieces. */
    public Camera gamePieceClasses(int... classIds) {
        addAll(gamePieceClasses, classIds);
        return this;
    }

    /**
     * How high the middle of a robot is above the floor, in meters. Default 0.4. Only used for the
     * middle of the box (a Limelight, or PhotonVision without a calibration).
     */
    public Camera robotHeight(double meters) {
        robotHeight = meters;
        return this;
    }

    /**
     * How high the middle of a game piece is above the floor, in meters. Default 0.08. Only used for
     * the middle of the box (a Limelight, or PhotonVision without a calibration).
     */
    public Camera gamePieceHeight(double meters) {
        gamePieceHeight = meters;
        return this;
    }

    /** Ignore things farther than this from the robot's center, in meters. Default 8. */
    public Camera maxDistance(double meters) {
        maxDistance = meters;
        return this;
    }

    /**
     * How tall the camera's picture is, in pixels: 480 for a LifeCam at 640x480. Optional, for a
     * calibrated PhotonVision camera. With it, a robot whose box runs off the bottom of the picture
     * (so its bottom can't be seen) is placed closer instead of too far.
     */
    public Camera imageHeight(int pixels) {
        imageHeight = pixels;
        return this;
    }

    /** @return which way the camera faces on the robot, from mountedAt: 0 = forward, 90 = left, 180 = backward, -90 = right */
    public double getFacingDegrees() {
        return mountFacing;
    }

    /** Give the camera the robot's pose, so sightings also get field positions. */
    public Camera usePose(Supplier<Pose2d> poseSupplier) {
        robotPose = poseSupplier;
        return this;
    }

    /** @return true if any class numbers were given. Without them, the camera sees nothing. */
    public boolean hasClassesSet() {
        return !robotClasses.isEmpty() || !redRobotClasses.isEmpty() || !blueRobotClasses.isEmpty() || !gamePieceClasses.isEmpty();
    }

    /** @return every robot it sees right now */
    public List<Sighting> getRobots() {
        return getAll(Sighting.Type.ROBOT);
    }

    /** @return every game piece it sees right now */
    public List<Sighting> getGamePieces() {
        return getAll(Sighting.Type.GAME_PIECE);
    }

    /** @return true if it sees a robot or a game piece */
    public boolean seesSomething() {
        update();
        return !sightings.isEmpty();
    }

    /** @return true if it sees a robot */
    public boolean seesRobot() {
        return !getRobots().isEmpty();
    }

    /** @return true if it sees a game piece */
    public boolean seesGamePiece() {
        return !getGamePieces().isEmpty();
    }

    /** @return true if it sees a robot closer than this to the robot's center, in meters */
    public boolean seesRobotWithin(double meters) {
        Sighting closest = getClosestRobot();
        return closest != null && closest.getDistanceMeters() <= meters;
    }

    /** @return true if it sees a game piece closer than this to the robot's center, in meters */
    public boolean seesGamePieceWithin(double meters) {
        Sighting closest = getClosestGamePiece();
        return closest != null && closest.getDistanceMeters() <= meters;
    }

    /** @return the closest robot it sees, or null if none */
    public Sighting getClosestRobot() {
        return closest(getRobots());
    }

    /** @return the closest game piece it sees, or null if none */
    public Sighting getClosestGamePiece() {
        return closest(getGamePieces());
    }

    /**
     * @return "OK", or why it sees nothing, such as "Sees nothing" or "Not mounted: call
     *     mountedAt(...)". It also shows on the dashboard.
     */
    public String getStatus() {
        update();
        return status;
    }

    /** A trigger that is true while a robot is closer than this, in meters. */
    public Trigger robotNearby(double meters) {
        return new Trigger(() -> seesRobotWithin(meters));
    }

    /** A trigger that is true while it sees a game piece. */
    public Trigger gamePieceSeen() {
        return new Trigger(() -> seesGamePiece());
    }

    /** A command that waits until it sees a game piece. */
    public Command waitUntilSeesGamePiece() {
        return new WaitUntilCommand(() -> seesGamePiece());
    }

    /** A command that waits until it sees a robot. */
    public Command waitUntilSeesRobot() {
        return new WaitUntilCommand(() -> seesRobot());
    }

    /** A command that waits until no robot is closer than this, in meters. */
    public Command waitUntilNoRobotWithin(double meters) {
        return new WaitUntilCommand(() -> !seesRobotWithin(meters));
    }

    @Override
    public void initSendable(SendableBuilder builder) {
        builder.addStringProperty("Status", () -> getStatus(), null);
        builder.addIntegerProperty("Robots seen", () -> getRobots().size(), null);
        builder.addIntegerProperty("Game pieces seen", () -> getGamePieces().size(), null);
    }

    // ---------------------------------------------------------------- the inside stuff

    // one box from the camera: its class and which way its middle is (angles), or a spot (sim camera).
    // a calibrated PhotonVision camera also gives the angles to the bottom of the box (the floor point)
    static class Detection {
        final int classId;
        final double txDegrees;
        final double tyDegrees;
        final Translation2d position;
        boolean hasFloorPoint = false;
        double floorTxDegrees;
        double floorTyDegrees;
        double floorPixelY = Double.NaN; // which pixel row the bottom of the box is on

        Detection(int classId, double txDegrees, double tyDegrees) {
            this.classId = classId;
            this.txDegrees = txDegrees;
            this.tyDegrees = tyDegrees;
            this.position = null;
        }

        Detection(int classId, Translation2d position) {
            this.classId = classId;
            this.txDegrees = 0;
            this.tyDegrees = 0;
            this.position = position;
        }

        void setFloorPoint(double txDegrees, double tyDegrees, double pixelY) {
            hasFloorPoint = true;
            floorTxDegrees = txDegrees;
            floorTyDegrees = tyDegrees;
            floorPixelY = pixelY;
        }
    }

    // one picture's worth of boxes
    static class Frame {
        final double timestampSeconds;
        final List<Detection> detections = new ArrayList<>();
        String problem = null;
        String hint = null; // a tip added to the status if a robot can't be placed, like "calibrate the camera"
        String lateNote = ""; // added to the status if the picture is too old, like " (time sync not working)"

        Frame(double timestampSeconds) {
            this.timestampSeconds = timestampSeconds;
        }
    }

    // each camera type reads its newest picture here (null = no new picture)
    abstract Frame readFrame();

    /** @return the time now, in seconds. Tests replace this. */
    protected double now() {
        return Timer.getFPGATimestamp();
    }

    // grab the newest picture. every getter calls this, so we skip it if we already did it this loop
    private void update() {
        double now = now();
        if (lastUpdateTime >= 0 && now - lastUpdateTime < 0.005) {
            return;
        }
        lastUpdateTime = now;

        if (robotPose != null) {
            addPose(now, robotPose.get());
        }

        Frame frame = readFrame();
        if (frame != null) {
            sightings = makeSightings(frame);
            sightingsArrivedAt = now;
        }

        // forget what we saw if no new picture came for a while (slow cameras are fine, see makeSightings)
        if (!sightings.isEmpty() && now - sightingsArrivedAt > MAX_AGE_SECONDS) {
            sightings = new ArrayList<>();
        }
        if ((status.equals("OK") || status.equals(CLOSER_THAN_PICTURE)) && sightings.isEmpty()) {
            status = "Sees nothing";
        }
    }

    // turns a picture's boxes into sightings. also sets the status, so you can see WHY it sees nothing
    List<Sighting> makeSightings(Frame frame) {
        List<Sighting> found = new ArrayList<>();
        if (frame.problem != null) {
            status = frame.problem;
            return found;
        }
        if (!hasClassesSet()) {
            status = "No classes set: call robotClasses(...) or gamePieceClasses(...)";
            return found;
        }
        if (!mounted) {
            status = "Not mounted: call mountedAt(...)";
            return found;
        }

        double takenAt = believableTime(frame.timestampSeconds);
        if (now() - takenAt > MAX_PICTURE_AGE_SECONDS) {
            status = "Pictures arrive too late (over " + MAX_PICTURE_AGE_SECONDS + " s old): check the camera's network connection" + frame.lateNote;
            return found;
        }
        boolean cutOff = false;
        Pose2d pose = poseWhenTaken(takenAt);
        String whyNothing = "Sees nothing";
        for (Detection detection : frame.detections) {
            Sighting.Type type = typeOf(detection.classId);
            if (type == null) {
                whyNothing = "Ignored class " + detection.classId;
                continue;
            }

            Translation2d position = detection.position;
            boolean thisCutOff = false;
            if (position == null) {
                if (type == Sighting.Type.ROBOT && detection.hasFloorPoint) {
                    // robots: where the box touches the floor, so the robot's height doesn't matter
                    position = anglesToPosition(detection.floorTxDegrees, detection.floorTyDegrees, 0);
                    // if the box runs off the bottom of the picture, the real bottom is closer than that
                    thisCutOff = imageHeight > 0 && detection.floorPixelY >= imageHeight - 2;
                    if (position != null && thisCutOff) {
                        position = awayFromCamera(position, -CUT_OFF_MARGIN);
                    }
                } else {
                    // game pieces (their height is known from the game rules), or no floor point
                    double height = gamePieceHeight;
                    if (type == Sighting.Type.ROBOT) {
                        height = robotHeight;
                    }
                    position = anglesToPosition(detection.txDegrees, detection.tyDegrees, height);
                }
                if (position != null && type == Sighting.Type.ROBOT) {
                    position = awayFromCamera(position, ROBOT_HALF_DEPTH);
                }
            }
            if (position == null || !isFinite(position)) {
                whyNothing = "Can't place what it sees: check the height and tilt in mountedAt(...), "
                        + "and mount it well above or below the things it looks for" + tallerHint(type, detection, frame);
                continue;
            }
            if (!(position.getNorm() <= maxDistance)) {
                whyNothing = "Farther than maxDistance" + tallerHint(type, detection, frame);
                continue;
            }

            Translation2d fieldPosition = null;
            if (pose != null) {
                fieldPosition = pose.getTranslation().plus(position.rotateBy(pose.getRotation()));
                if (!isFinite(fieldPosition)) {
                    fieldPosition = null;
                }
            }
            found.add(new Sighting(type, colorOf(detection.classId), detection.classId, position, fieldPosition, takenAt, thisCutOff));
            if (thisCutOff) {
                cutOff = true;
            }
        }

        if (found.isEmpty()) {
            status = whyNothing;
        } else if (cutOff) {
            status = CLOSER_THAN_PICTURE;
        } else {
            status = "OK";
        }
        return found;
    }

    // the main math: angles from the camera -> a spot on the floor (relative to the robot).
    // 1. make a line pointing where the camera saw the thing
    // 2. tilt it by how the camera is tilted
    // 3. follow it until it gets to the thing's height (like a robot's middle, or a piece on the floor)
    // 4. turn and move it by where the camera is on the robot
    // returns null if the line never gets to that height (like looking up at something on the floor)
    Translation2d anglesToPosition(double txDegrees, double tyDegrees, double thingHeight) {
        if (!allFinite(txDegrees, tyDegrees, thingHeight, mountForward, mountLeft, mountHeight, mountTiltDown, mountFacing)) {
            return null;
        }
        double x = 1.0;
        double y = -Math.tan(Math.toRadians(txDegrees));
        double z = Math.tan(Math.toRadians(tyDegrees));

        double tilt = Math.toRadians(mountTiltDown);
        double tiltedX = x * Math.cos(tilt) + z * Math.sin(tilt);
        double tiltedZ = -x * Math.sin(tilt) + z * Math.cos(tilt);

        double heightChange = thingHeight - mountHeight;
        double steps = heightChange / tiltedZ;
        double slope = Math.abs(tiltedZ) / Math.hypot(tiltedX, y);
        if (steps <= 0 || slope < 0.01) {
            return null;
        }

        Translation2d fromCamera = new Translation2d(steps * tiltedX, steps * y);
        fromCamera = fromCamera.rotateBy(Rotation2d.fromDegrees(mountFacing));
        Translation2d position = new Translation2d(mountForward, mountLeft).plus(fromCamera);
        if (!isFinite(position)) {
            return null;
        }
        return position;
    }

    // a robot placed by the middle of its box is placed wrong if it is taller than robotHeight says
    private static String tallerHint(Sighting.Type type, Detection detection, Frame frame) {
        if (type != Sighting.Type.ROBOT || detection.position != null || detection.hasFloorPoint) {
            return "";
        }
        String hint = " (the robot may be taller than robotHeight(...) says";
        if (frame.hint != null) {
            hint = hint + "; " + frame.hint;
        }
        return hint + ")";
    }

    private static boolean isFinite(Translation2d position) {
        return Double.isFinite(position.getX()) && Double.isFinite(position.getY());
    }

    private static boolean allFinite(double... values) {
        for (double value : values) {
            if (!Double.isFinite(value)) {
                return false;
            }
        }
        return true;
    }

    // move a spot this much farther from the camera (negative = closer, but not past the camera).
    // used to push a robot's spot from its near side to its middle
    private Translation2d awayFromCamera(Translation2d spot, double meters) {
        Translation2d camera = new Translation2d(mountForward, mountLeft);
        Translation2d fromCamera = spot.minus(camera);
        double distance = fromCamera.getNorm();
        if (distance < 1e-6) {
            return spot;
        }
        double newDistance = Math.max(0.0, distance + meters);
        return camera.plus(fromCamera.times(newDistance / distance));
    }

    private Sighting.Type typeOf(int classId) {
        if (robotClasses.contains(classId) || redRobotClasses.contains(classId) || blueRobotClasses.contains(classId)) {
            return Sighting.Type.ROBOT;
        }
        if (gamePieceClasses.contains(classId)) {
            return Sighting.Type.GAME_PIECE;
        }
        return null;
    }

    private Sighting.Color colorOf(int classId) {
        if (redRobotClasses.contains(classId)) {
            return Sighting.Color.RED;
        }
        if (blueRobotClasses.contains(classId)) {
            return Sighting.Color.BLUE;
        }
        return Sighting.Color.UNKNOWN;
    }

    // in the future or over 1 s old = the camera's clock isn't synced (another time base), so use now; up to 1 s old is a real (maybe late) time
    private double believableTime(double cameraTime) {
        double now = now();
        if (!Double.isFinite(cameraTime) || cameraTime > now + 0.05 || cameraTime < now - 1.0) {
            return now;
        }
        return cameraTime;
    }

    // saves where the robot is now. if the pose jumped farther than a robot can drive (the team
    // reset it, like at the start of auto), forget the old poses: they're in the old "frame", and a
    // picture taken before the reset would put things at the wrong field spot. the robot didn't
    // really move, so after this, pictures from just before the reset use the new pose
    private void addPose(double now, Pose2d pose) {
        if (lastPose != null) {
            double seconds = Math.max(0.0, now - lastPoseTime);
            double moved = pose.getTranslation().getDistance(lastPose.getTranslation());
            if (moved > POSE_JUMP_SLACK + FASTEST_ROBOT * seconds) {
                poseHistory.clear();
                sightings = new ArrayList<>(); // their field spots used the old pose
            }
        }
        lastPose = pose;
        lastPoseTime = now;
        poseHistory.addSample(now, pose);
    }

    // where the robot was when the picture was taken
    private Pose2d poseWhenTaken(double timestampSeconds) {
        if (robotPose == null) {
            return null;
        }
        Optional<Pose2d> then = poseHistory.getSample(timestampSeconds);
        if (then.isPresent()) {
            return then.get();
        }
        return robotPose.get();
    }

    Pose2d getRobotPoseOrNull() {
        if (robotPose == null) {
            return null;
        }
        return robotPose.get();
    }

    private List<Sighting> getAll(Sighting.Type type) {
        update();
        List<Sighting> result = new ArrayList<>();
        for (Sighting sighting : sightings) {
            if (sighting.getType() == type) {
                result.add(sighting);
            }
        }
        return result;
    }

    private static Sighting closest(List<Sighting> list) {
        Sighting best = null;
        for (Sighting sighting : list) {
            if (best == null || sighting.getDistanceMeters() < best.getDistanceMeters()) {
                best = sighting;
            }
        }
        return best;
    }

    private static void addAll(Set<Integer> set, int[] classIds) {
        for (int id : classIds) {
            set.add(id);
        }
    }

    // a fake camera for the simulator: you tell it where things are, it "sees" them
    static class SimulatedCamera extends Camera {
        private static final int ROBOT_CLASS = 0;
        private static final int GAME_PIECE_CLASS = 1;

        private final Supplier<List<Translation2d>> robots;
        private final Supplier<List<Translation2d>> gamePieces;

        SimulatedCamera(Supplier<List<Translation2d>> robots, Supplier<List<Translation2d>> gamePieces) {
            this.robots = robots;
            this.gamePieces = gamePieces;
            mountedAt(0, 0, 0, 0, 0);
            robotClasses(ROBOT_CLASS);
            gamePieceClasses(GAME_PIECE_CLASS);
        }

        @Override
        Frame readFrame() {
            Frame frame = new Frame(now());
            Pose2d pose = getRobotPoseOrNull();
            if (pose == null) {
                frame.problem = "Needs the robot's pose: call usePose(...)";
                return frame;
            }
            addThingsOnField(frame, robots.get(), ROBOT_CLASS, pose);
            addThingsOnField(frame, gamePieces.get(), GAME_PIECE_CLASS, pose);
            return frame;
        }

        private static void addThingsOnField(Frame frame, List<Translation2d> onField, int classId, Pose2d pose) {
            if (onField == null) {
                return;
            }
            for (Translation2d fieldPosition : onField) {
                Translation2d fromRobot = fieldPosition.minus(pose.getTranslation()).rotateBy(pose.getRotation().unaryMinus());
                frame.detections.add(new Detection(classId, fromRobot));
            }
        }
    }
}
