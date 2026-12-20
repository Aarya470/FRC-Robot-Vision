package com.mercury1089.detection;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.interpolation.TimeInterpolatableBuffer;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Subsystem;
import java.util.Optional;
import java.util.function.Consumer;

/**
 * Drives to a game piece the camera sees, turning to face it. Works with any drivetrain that can
 * drive forward and turn. Add {@code .withTimeout(3)} if something could block it.
 *
 * <pre>{@code
 * new DriveToGamePieceCommand(
 *         intakeCamera,
 *         drivetrain::driveRobotRelative, // your method that takes robot-relative ChassisSpeeds
 *         2.0,                            // top speed, meters per second
 *         false,                          // true if the intake is on the back
 *         0.5,                            // stop when the piece is this close to the robot's center
 *         drivetrain)
 *     .deadlineFor(yourIntakeCommand);
 * }</pre>
 */
// How it works:
//   1. pick the closest piece and STICK with that one (don't jump to a different piece)
//   2. turn toward it and drive at it, slowing down as it gets close
//   3. right at the end the piece goes under the bumper and the camera can't see it. if it was
//      close and almost straight ahead, keep driving slowly "blind" for as long as it should take
//   4. stop when it's close enough, after the blind push, or if a far away piece disappears
public class DriveToGamePieceCommand extends Command {
    static final double TURN_GAIN = 3.0; // how hard it turns toward the piece
    static final double DRIVE_GAIN = 1.5; // how fast it drives for how far away the piece is
    static final double MAX_TURN_SPEED = 3.0; // rad/s
    static final double LOST_TIMEOUT = 0.5; // give up if a piece vanishes for this long
    static final double CLOSE_DISTANCE = 1.2; // a piece closer than this can do the blind push
    static final double BLIND_SPEED = 0.75; // how fast the blind push goes (m/s)
    static final double SAME_PIECE_DISTANCE = 0.5; // a sighting this close to our piece is still our piece
    static final double BLIND_MAX_ANGLE_DEGREES = 15.0; // only blind push if the piece was almost straight ahead
    static final double MAX_EXTRA_MATCH_DISTANCE = 0.5; // without a pose, how much farther off our piece may be after a gap

    private final Camera camera;
    private final Consumer<ChassisSpeeds> driveRobotRelative;
    private final double maxSpeed;
    private final boolean intakeOnBack;
    private final double arriveDistance;
    private boolean arrived = false;
    private double lastSeenTime = 0.0;
    private Translation2d lockedPiece = null; // the piece we picked (from the robot)
    private Translation2d lockedPieceOnField = null; // same piece, on the field (if the camera has usePose)
    private boolean drivingBlind = false;
    private double blindSeconds = 0.0;

    // without usePose: where we think the robot went, from the speeds we sent it (a rough pose of our own).
    // the locked piece is kept in this pose's frame so it stays put while the robot drives
    private Pose2d guessedPose = new Pose2d();
    private final TimeInterpolatableBuffer<Pose2d> guessedPoseHistory = TimeInterpolatableBuffer.createBuffer(1.5);
    private ChassisSpeeds lastSent = new ChassisSpeeds();
    private double lastExecuteTime = -1;
    private double lastMatchTime = 0.0;
    private Translation2d lockedPieceGuessed = null; // the locked piece, in the guessed pose's frame

    /**
     * @param camera the camera that sees game pieces
     * @param driveRobotRelative your drivetrain's method that takes robot-relative ChassisSpeeds
     * @param maxSpeed the fastest to drive, in meters per second
     * @param intakeOnBack true if the intake is on the back, so the robot backs onto the piece
     * @param arriveDistance stop when the piece is this close to the robot's center, in meters. Use
     *     about half your robot's length with bumpers, where the intake grabs it.
     * @param drivetrain your drivetrain subsystem
     */
    public DriveToGamePieceCommand(
            Camera camera,
            Consumer<ChassisSpeeds> driveRobotRelative,
            double maxSpeed,
            boolean intakeOnBack,
            double arriveDistance,
            Subsystem drivetrain) {
        this.camera = camera;
        this.driveRobotRelative = driveRobotRelative;
        this.maxSpeed = maxSpeed;
        this.intakeOnBack = intakeOnBack;
        this.arriveDistance = arriveDistance;
        addRequirements(drivetrain);
    }

    @Override
    public void initialize() {
        arrived = false;
        lockedPiece = null;
        lockedPieceOnField = null;
        drivingBlind = false;
        lastSeenTime = now();
        lastMatchTime = now();
        guessedPose = new Pose2d();
        guessedPoseHistory.clear();
        lastSent = new ChassisSpeeds();
        lastExecuteTime = now();
        lockedPieceGuessed = null;
    }

    @Override
    public void execute() {
        updateGuessedPose();
        Sighting seen = findLockedPiece();

        // we can see it: drive at it
        if (seen != null) {
            Translation2d piece = seen.getRobotRelativePosition();
            lockedPiece = piece;
            lockedPieceOnField = seen.getFieldPosition();
            Pose2d then = guessedPoseAt(seen.getTimestampSeconds());
            lockedPieceGuessed = then.getTranslation().plus(piece.rotateBy(then.getRotation()));
            drivingBlind = false;
            lastSeenTime = now();
            lastMatchTime = now();
            if (piece.getNorm() <= arriveDistance) {
                arrived = true;
                drive(new ChassisSpeeds());
                return;
            }
            drive(speedsToward(piece, maxSpeed, intakeOnBack));
            return;
        }

        // we can't see it. if it was close and straight ahead, do the blind push. otherwise wait
        boolean wasClose = lockedPiece != null && lockedPiece.getNorm() < CLOSE_DISTANCE;
        boolean wasAhead = lockedPiece != null && Math.abs(angleFromIntake(lockedPiece)) <= BLIND_MAX_ANGLE_DEGREES;
        if (!wasClose || !wasAhead) {
            drive(new ChassisSpeeds());
            return;
        }

        // start the blind push: work out how long it should take to get there
        if (!drivingBlind) {
            drivingBlind = true;
            double distanceLeft = Math.max(0.0, lockedPiece.getNorm() - arriveDistance);
            blindSeconds = distanceLeft / blindSpeed();
            lastSeenTime = now();
        }
        if (now() - lastSeenTime >= blindSeconds) {
            arrived = true;
            drive(new ChassisSpeeds());
            return;
        }
        drive(blindSpeeds());
    }

    @Override
    public boolean isFinished() {
        if (arrived) {
            return true;
        }
        return !drivingBlind && now() - lastSeenTime >= LOST_TIMEOUT;
    }

    @Override
    public void end(boolean interrupted) {
        driveRobotRelative.accept(new ChassisSpeeds());
    }

    // find our piece in what the camera sees now (null if it's not there)
    private Sighting findLockedPiece() {
        if (lockedPiece == null) {
            return camera.getClosestGamePiece();
        }

        // without a pose the guessed pose isn't exact (the robot doesn't move exactly as told), so
        // the longer since we last matched, the farther off our piece may be
        double extra = Math.min(maxSpeed * (now() - lastMatchTime), MAX_EXTRA_MATCH_DISTANCE);

        Sighting best = null;
        double bestDistance = Double.POSITIVE_INFINITY;
        for (Sighting sighting : camera.getGamePieces()) {
            double distance;
            double allowed;
            if (lockedPieceOnField != null && sighting.getFieldPosition() != null) {
                distance = sighting.getFieldPosition().getDistance(lockedPieceOnField);
                allowed = SAME_PIECE_DISTANCE;
            } else {
                // where our piece should be in this picture, from the guessed pose when it was taken
                Pose2d then = guessedPoseAt(sighting.getTimestampSeconds());
                Translation2d expected = lockedPieceGuessed.minus(then.getTranslation()).rotateBy(then.getRotation().unaryMinus());
                distance = sighting.getRobotRelativePosition().getDistance(expected);
                allowed = SAME_PIECE_DISTANCE + extra;
            }
            if (distance <= allowed && distance < bestDistance) {
                best = sighting;
                bestDistance = distance;
            }
        }
        // null if our piece isn't there. never switch to a different piece
        return best;
    }

    // move the guessed pose by the speeds we sent last loop
    private void updateGuessedPose() {
        double now = now();
        double dt = Math.max(0.0, now - lastExecuteTime);
        lastExecuteTime = now;
        guessedPose = guessedPose.exp(new Twist2d(lastSent.vxMetersPerSecond * dt, lastSent.vyMetersPerSecond * dt, lastSent.omegaRadiansPerSecond * dt));
        guessedPoseHistory.addSample(now, guessedPose);
    }

    private Pose2d guessedPoseAt(double timestampSeconds) {
        Optional<Pose2d> then = guessedPoseHistory.getSample(timestampSeconds);
        if (then.isPresent()) {
            return then.get();
        }
        return guessedPose;
    }

    private void drive(ChassisSpeeds speeds) {
        lastSent = speeds;
        driveRobotRelative.accept(speeds);
    }

    // which way the piece is from the intake (0 = right in front of it)
    private double angleFromIntake(Translation2d piece) {
        double angle = Math.toDegrees(Math.atan2(piece.getY(), piece.getX()));
        if (intakeOnBack) {
            angle = MathUtil.inputModulus(angle - 180.0, -180.0, 180.0);
        }
        return angle;
    }

    // the time now (tests swap this out)
    double now() {
        return Timer.getFPGATimestamp();
    }

    private double blindSpeed() {
        return Math.min(BLIND_SPEED, maxSpeed);
    }

    private ChassisSpeeds blindSpeeds() {
        double speed = blindSpeed();
        if (intakeOnBack) {
            speed = -speed;
        }
        return new ChassisSpeeds(speed, 0.0, 0.0);
    }

    // turn toward the target, and drive forward more the more we're facing it
    // (cos = 1 when facing it, 0 when it's off to the side, so we don't drive sideways past it)
    static ChassisSpeeds speedsToward(Translation2d target, double maxSpeed, boolean intakeOnBack) {
        double angleToTarget = Math.atan2(target.getY(), target.getX());
        if (intakeOnBack) {
            angleToTarget = MathUtil.angleModulus(angleToTarget - Math.PI);
        }

        double turnSpeed = TURN_GAIN * angleToTarget;
        turnSpeed = MathUtil.clamp(turnSpeed, -MAX_TURN_SPEED, MAX_TURN_SPEED);

        double driveSpeed = Math.min(maxSpeed, DRIVE_GAIN * target.getNorm());
        driveSpeed = driveSpeed * Math.max(0.0, Math.cos(angleToTarget));
        if (intakeOnBack) {
            driveSpeed = -driveSpeed;
        }
        return new ChassisSpeeds(driveSpeed, 0.0, turnSpeed);
    }
}
