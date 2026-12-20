# Robot Detection

See **robots** and **game pieces** with a Limelight or PhotonVision camera, and find out where they are. Made by Aaryan Roy on FRC Team 1089 Mercury.

It works on its own: you don't need PathPlanner or any other library.

```java
if (frontCamera.seesRobotWithin(1.5)) {
    // a robot is close
}

Sighting piece = intakeCamera.getClosestGamePiece();   // null if it sees none
if (piece != null) {
    System.out.println("Game piece " + piece.getDistanceMeters() + " m away");
}
```

## Install

In WPILib VS Code, run **WPILib: Manage Vendor Libraries > Install new libraries (online)** and paste:

```
https://aarya470.github.io/FRC-Robot-Vision/RobotDetection.json
```

For PhotonVision cameras, also install the [PhotonLib](https://docs.photonvision.org/en/latest/docs/programming/photonlib/adding-vendordep.html) vendor library (its version must match PhotonVision on your coprocessor). Limelights need nothing extra.

## Set up a camera

Make one `Camera` per camera, once, for example as a field in `RobotContainer`:

```java
import com.mercury1089.detection.Camera;
import com.mercury1089.detection.Sighting;

Camera frontCamera = Camera.limelight("limelight-front")   // or Camera.photonVision("CameraName")
    .mountedAt(0.30, 0.0, 0.75, 15, 0)
    .redRobotClasses(1)
    .blueRobotClasses(2)
    .gamePieceClasses(0)
    .usePose(() -> drivetrain.getPose());   // optional
```

**`mountedAt(forward, left, height, tiltDown, facing)`**, measured from the robot's center on the floor:

- **forward**, **left**: meters from the center (negative = behind, right)
- **height**: meters from the floor up to the lens
- **tiltDown**: degrees tilted down (0 = level)
- **facing**: 0 = forward, 90 = left, 180 = backward, -90 = right

**How it finds where things are.** The camera says which way each box is. A Limelight, or a PhotonVision camera without a calibration, gives the middle of the box, and the library uses `robotHeight(...)` / `gamePieceHeight(...)` as how high that is. With a **calibrated PhotonVision camera**, robots use the bottom of their box instead, where they touch the floor, so a robot's height doesn't matter. Robots are then moved from their near side to their middle. Game pieces always use the middle of the box and `gamePieceHeight(...)`. So for PhotonVision, calibrate the detection camera on PhotonVision's Cameras page at the same resolution as the object detection pipeline, and set `imageHeight(...)` (below).

Mount the camera well above (or below) the middle of the things it looks for. A camera at the same height looks straight across at them, so it can't tell how far away they are. `tools/camera_check.py` checks your numbers with one tape measurement (`python tools/camera_check.py --help`).

**Classes.** Your detection model gives each thing a class number. Tell the camera which is which: `redRobotClasses(...)` and `blueRobotClasses(...)` if the model tells alliances apart, `robotClasses(...)` if it doesn't, and `gamePieceClasses(...)`. Classes you don't list are ignored. With no classes at all, it sees nothing.

**Optional:**

- `usePose(() -> drivetrain.getPose())`: sightings also get field positions
- `robotHeight(meters)` (default 0.4) and `gamePieceHeight(meters)` (default 0.08): how high the middle of each is. `robotHeight` isn't used by a calibrated PhotonVision camera
- `imageHeight(pixels)`: how tall the picture is, in pixels (480 for a LifeCam at 640x480). For a calibrated PhotonVision camera: a robot so close that its box runs off the bottom of the picture is then placed closer instead of too far
- `maxDistance(meters)` (default 8): ignore anything farther

## Ask what it sees

| Method | Gives |
| --- | --- |
| `seesSomething()`, `seesRobot()`, `seesGamePiece()` | `true` or `false` |
| `seesRobotWithin(meters)`, `seesGamePieceWithin(meters)` | `true` if one is that close |
| `getClosestRobot()`, `getClosestGamePiece()` | a `Sighting`, or `null` if there is none |
| `getRobots()`, `getGamePieces()` | a list of `Sighting`s |
| `getStatus()` | `"OK"`, or why it sees nothing |

A `Sighting` has `getDistanceMeters()`, `getAngleDegrees()` (0 ahead, 90 left), `getRobotRelativePosition()` (x forward, y left), `getFieldPosition()` (`null` without `usePose`), `isRobot()`, `isGamePiece()`, `getColor()` (`RED`, `BLUE` or `UNKNOWN`), `getClassId()` and `isCutOff()` (the robot's box ran off the bottom of the picture, so it is at least this close and maybe closer; needs `imageHeight(...)`).

`getFacingDegrees()` gives which way the camera faces on the robot. If the robot's pose is reset (it jumps farther than a robot can drive), the camera forgets what it saw with the old pose.

## Commands and triggers

```java
frontCamera.robotNearby(1.5).onTrue(new PrintCommand("Robot close!"));
intakeCamera.gamePieceSeen().whileTrue(leds.showGreen());

Command waitForPiece = intakeCamera.waitUntilSeesGamePiece();
Command waitForClearPath = frontCamera.waitUntilNoRobotWithin(2.0);

Command getPiece = new DriveToGamePieceCommand(
        intakeCamera,
        (speeds) -> drivetrain.driveRobotRelative(speeds),   // your method that takes robot-relative ChassisSpeeds
        2.0,                              // top speed, meters per second
        true,                             // true if the intake is on the back
        0.5,                              // stop when the piece is this close to the robot's center
        drivetrain)                       // your drivetrain subsystem
    .deadlineFor(yourIntakeCommand);      // runs your intake until it gets there
```

`DriveToGamePieceCommand` drives forward and turns, so it works on any drivetrain. It sticks with the closest piece and stops when it gets there. If the piece goes under the bumper (out of view) while close and straight ahead, it creeps the rest of the way. If something could block the robot, add `.withTimeout(3)`.

## A detection model for a new game

Each season has new game pieces, so you need a new model after kickoff. Nothing in this library changes. Only the class numbers and heights in your robot code do.

1. **Take pictures** with the camera that will be on the robot, mounted where it will be. Get robots and game pieces at many distances, angles and lighting. A few hundred is a good start.
2. **Label them.** Draw boxes and give each kind of thing a name, for example `piece`, `red-robot`, `blue-robot`. Roboflow is a common free tool for this.
3. **Train and convert** the model for your camera:
   - **Limelight**: train a model for the Neural Detector pipeline and upload it, with its labels file, on the Limelight's web page. See the [Limelight docs](https://docs.limelightvision.io).
   - **PhotonVision**: PhotonVision runs models on an Orange Pi 5 or Rubik Pi 3. It doesn't train models, but it has a notebook that converts them. Upload the model on the **Object Detection** tab of its settings page. See [About Object Detection](https://docs.photonvision.org/en/latest/docs/objectDetection/about-object-detection.html).
4. **Find the class numbers.** The camera's web page shows the class number of each box. They follow the order of the names in your labels.
5. **Update your robot code** in one place: the `...Classes(...)` numbers, `gamePieceHeight(...)` (the middle of the new game piece, in meters), and `robotHeight(...)` if needed.
6. **Calibrate the camera (PhotonVision).** Calibrate it in PhotonVision at the pipeline's resolution, so robot distances use the bottom of each box, and set `imageHeight(...)` to the picture's height in pixels.
7. **Check the camera height.** The camera's lens must be at least about 0.15 m above or below the middle of what it looks for, or it can't tell how far away it is. Run `tools/camera_check.py` with a game piece at a measured distance.
8. **Test it**: put the dashboard entry on screen and check the status says `OK` and the distances are right.

## Staying up to date (automatic)

The **Follow WPILib and PhotonLib** workflow (`.github/workflows/dependency-sync.yml`, using `tools/dependency_sync.py`) runs every morning:

- **A newer WPILib or PhotonLib in the same FRC year:** it builds and tests Robot Detection with them and, if that passes, pushes the change to main. No release: teams' projects choose their own versions, so this just checks Robot Detection still works with the newest ones.
- **A new FRC year** (once WPILib and PhotonLib both have a stable release for it): it builds and tests with them and, if that passes, publishes the next version marked for the new year. Reactive Autonomous Pathing's own update waits for this release.

If the build or a test fails, it pushes the work to a `dependency-sync` branch and opens an issue instead. Run it any time from **Actions > Follow WPILib and PhotonLib > Run workflow**.

## Simulation

`Camera.simulated(() -> robotPositions, () -> gamePiecePositions)` makes a pretend camera that sees robots and game pieces where you say they are on the field. Give it `usePose(...)`.

## Dashboard and problems

```java
SmartDashboard.putData("Front camera", frontCamera);
```

This shows the status and how many robots and game pieces it sees. If the status isn't `OK`, it says why:

| Status | What to do |
| --- | --- |
| `Sees nothing` | Working, but nothing is in view. If the camera's own page shows a box anyway, use version 2.0.1 or newer |
| `No data from limelight-front ...` | Check the name, and that the camera is on. For PhotonVision, also that PhotonLib's version matches |
| `No new pictures from limelight-front` | The camera stopped sending pictures. Check it is running a neural detector (Limelight) or object detection (PhotonVision) pipeline |
| `Robot is closer than the bottom of the picture` | Working: a robot is so close its box runs off the bottom of the picture (needs `imageHeight(...)`) |
| `Pictures arrive too late ...` | Pictures are more than 0.5 s old when they get to the robot. Check the camera's network connection, and PhotonVision's time sync if it says so |
| `No classes set: ...` | Add `robotClasses(...)` or `gamePieceClasses(...)` |
| `Not mounted: call mountedAt(...)` | Add `mountedAt(...)` |
| `Ignored class 3` | The model sees class 3 but you didn't list it |
| `Can't place what it sees: ...` | Check the height and tilt in `mountedAt(...)`. If it says the robot may be taller than `robotHeight(...)`, calibrate the PhotonVision camera or set `robotHeight(...)` |
| `Farther than maxDistance` | It only sees things farther than `maxDistance(...)`. If it says the robot may be taller, see the line above |

## Making a release (maintainers)

Add a `## X.Y.Z` section to `CHANGELOG.md`, then push a tag like `vX.Y.Z`. The release workflow builds the library and puts it, with `RobotDetection.json`, on GitHub Pages.

## Use it with PathPlanner

[Mercurial](https://github.com/Aarya470/Mercurial-Reactive-Pathing) can use these cameras to wait, divert or pick up game pieces in the middle of an auto.

## License

MIT. See `LICENSE`.
