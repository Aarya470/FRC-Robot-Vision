# Changelog

## 2.0.3

- Fixed: robot distances from PhotonVision were wrong for robots that aren't about 0.8 m tall, and tall robots weren't seen at all. A calibrated PhotonVision camera now places robots by the bottom of their box, where they touch the floor, so the distance doesn't depend on how tall they are. `robotHeight(...)` is then not used. Game pieces still use the middle of the box and `gamePieceHeight(...)`.
- **Calibrate your detection camera in PhotonVision, at the same resolution as the object detection pipeline**, so robot distances use the bottom of the box. Without a calibration it uses the middle of the box like before, prints a warning once, and the "Can't place" and "Farther than maxDistance" statuses say the robot may be taller than `robotHeight(...)`.
- New: `imageHeight(pixels)`, how tall the camera's picture is (480 for a LifeCam at 640x480). With it, a robot so close that its bumper runs off the bottom of the picture is placed closer instead of too far, and the status says `Robot is closer than the bottom of the picture`.
- Fixed: a bad angle or mount number (NaN or infinity) could show up as a robot at "NaN" with status `OK`. Those are now never reported.
- Fixed: `DriveToGamePieceCommand` without `usePose` could switch to a different game piece when its piece went under the bumper. It now does the blind push or stops, the same as with a pose. Without a pose it keeps track of its piece from the speeds it sends, so a short gap in what the camera sees doesn't lose it.
- Pictures that are more than 0.5 s old when they arrive are dropped, with the status `Pictures arrive too late ...`. If PhotonVision's time sync isn't working, the picture's age comes from PhotonVision's own latency instead.
- A PhotonVision camera that stays connected but stops sending pictures now shows `No new pictures from ...`, like a Limelight.
- New: `Sighting.isCutOff()`, true when a robot's box ran off the bottom of the picture (with `imageHeight(...)`). Its distance is then only "at least this close", so code that tracks robots can tell not to trust it moving away.
- New: `Camera.getFacingDegrees()`, which way the camera faces on the robot (from `mountedAt`).
- Fixed: when the robot's pose is reset (a jump farther than a robot can drive, like at the start of auto), the camera forgets its old poses and what it saw with them. Before, a picture taken just before the reset could put a robot at its pre-reset spot on the field.

## 2.0.2

- The code is rewritten in the same simple style as FRC Team 1089's robot code: 4-space indents, plain `if`/`else` instead of `? :`, `new WaitUntilCommand(...)` instead of `Commands.waitUntil(...)`, and fewer comments. Nothing a team calls has changed, and every test still passes.
- This library now follows new WPILib and PhotonLib releases on its own: every day it checks for new versions, and in a new FRC year it releases a version built for that year.

## 2.0.1

- Fixed: a PhotonVision camera could show a box around a robot or game piece while the robot code saw nothing ("Robots seen" stayed 0). This happened when PhotonVision's clock wasn't synced with the robot's, so every picture looked too old. Sightings now go by when the picture arrives, and the camera's time is only used when it makes sense.
- Robots are placed at their middle. The box around a robot is mostly its near side, so robots used to be placed about 0.4 m closer than they are. Game pieces are small, so they don't change.

## 2.0.0

Renamed from Mercury Vision to **Robot Detection**, and made much simpler: 5 files instead of 15.

- New install link: `https://aarya470.github.io/FRC-Robot-Vision/RobotDetection.json`. Remove `MercuryVision.json` from `vendordeps/`.
- The package is now `com.mercury1089.detection`.
- `ThingType` and `TeamColor` are now `Sighting.Type` and `Sighting.Color`.
- The wait commands are on the camera: `camera.waitUntilSeesGamePiece()`, `camera.waitUntilSeesRobot()`, `camera.waitUntilNoRobotWithin(meters)`.
- `VisionCommands.driveToClosestGamePiece(...)` is now `new DriveToGamePieceCommand(...)`, with the same arguments.
- `Camera.fromFieldPositions(...)` is now `Camera.simulated(robots, gamePieces)`.
- Removed: `Camera.fromAngles(...)`, the `OTHER` type (a camera with no classes now sees nothing), `minConfidence`, `maxAge`, `getSightings()`, `getClosest()` and `seesSomethingWithin()`. Set confidence on the Limelight or PhotonVision page instead.
- PhotonVision cameras use the angles to each box's middle, the same as Limelights.
- The dashboard shows the status and how many robots and game pieces it sees. The closest-distance entries are gone.
- `tools/camera_check.py` only takes `--tx` and `--ty` now (no `--lens` or `--pixel`).

## 1.0.0

- First release. Object detection for FRC robots with a Limelight, a PhotonVision camera, or any other camera.
- `Camera.limelight(...)`, `Camera.photonVision(...)`, `Camera.fromAngles(...)` and `Camera.fromFieldPositions(...)`.
- Ask what it sees: `seesRobot()`, `seesGamePiece()`, `seesRobotWithin(meters)`, `getClosestRobot()`, `getClosestGamePiece()`, and more.
- `getStatus()` and the dashboard explain why nothing comes through.
- Ready-made commands and triggers: `VisionCommands.driveToClosestGamePiece(...)`, `waitUntilNoRobotWithin(...)`, `camera.robotNearby(meters)`, `camera.gamePieceSeen()`.
