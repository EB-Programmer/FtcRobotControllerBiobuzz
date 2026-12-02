# TeamCode

Robot code for BIOBUZZ. Driving and autonomous paths use [Pedro Pathing](https://pedropathing.com/)
2.0.2 with a goBILDA Pinpoint for odometry.

## OpModes

| OpMode | File | What it does |
|---|---|---|
| EB Auton | `BiobuzzAuton.java` | Runs a route chosen from a menu during INIT, with live telemetry and an end-of-run summary |
| EB Teleop | `BiobuzzTeleop.java` | Driver control, plus the shooter, intake, and Limelight auto-aim at the HIVE (controls listed at the top of the file) |
| Tuning | `pedro/Tuning.java` | Pedro Pathing's tuning OpModes |
| EB Auton: Rotate 45 CW | `examples/ExampleRotateAuton.java` | Turn-in-place test |

## Packages

- `pedro/` -- Pedro Pathing setup. `Constants.java` holds the drivetrain motor names and directions,
  Pinpoint pod offsets, path constraints, and follower constants (mass and PIDFs, still untuned).
- `routes/` -- the autonomous routes, two classes each, side by side: the route's paths
  (e.g. `DownCell4Path`), pasted from the online path visualizer and holding only pasted code so
  they can be re-pasted after a change in the visualizer; and its `Route` (e.g. `DownCell4Route`),
  pairing those paths with what the robot does at the start and after each path, using the helpers
  in `RouteActions`.
- `subsystems/` -- robot mechanisms: `Shooter`, `Intake`, `IndicatorLights`, and `HiveAim` (Limelight auto-aim) with its helpers
  `TagCorners`, `TagTilt`, `TagCluster`, `HiveMemory`, `LimelightMount`, and `TagDebugTelemetry`;
  plus `RobotHardware`, which sets them all up the same way for both OpModes and reports what it
  found on the init screen.
- `util/` -- general helpers: the INIT settings menu (`InitMenu`), the INFO/DEBUG telemetry switch
  (`LogLevel`; X + d-pad left/right on either gamepad, in both OpModes), what EB Auton hands on
  to EB Teleop (`MatchSettings`: the alliance and where the robot ended up), follower telemetry,
  pose history, loop timing, and `Utils`.
- `com/pedropathing/` (next to `org/`) -- a small compatibility layer that lets the path visualizer's
  output, written for Pedro Pathing 3.0, compile against 2.0.2. **If this project upgrades to Pedro
  Pathing 3.0, delete it**: its classes would clash with the real 3.0 ones.

## Hardware configuration names

| Name | Device | Required? |
|---|---|---|
| `leftFrontDrive`, `rightFrontDrive`, `leftRearDrive`, `rightRearDrive` | drive motors | yes |
| `pinpoint` | goBILDA Pinpoint | yes |
| `limelight` | Limelight 3A | no -- teleop auto-aim is disabled and route `waitForCellReady()` calls are skipped without it |
| `shooter1`, `shooter2` | shooter motors, on one shared flywheel axle and always run together | no -- teleop shooter controls are disabled without them |
| `shooterGatePollen`, `shooterGateNectar` | shooter gate servos, one in front of each shooter | no -- a missing gate is skipped; a gate whose positions in `ShooterGates` aren't set never moves |
| `intake` | intake motor | no -- intake controls and route intake actions do nothing without it |
| `indicatorLight1`, `indicatorLight2` | RGB indicator lights, configured as servos | no -- each is green while tags aiming can use are in view, otherwise off; a missing one is skipped |
| `flowerPlower1`, `flowerPlower2` | flower plower servos, both turning one horizontal bar | no -- with `FlowerPlower.MOVES_ENABLED` on (it's off for now), goes UP at Start in auton and teleop and gamepad 2 X holds it DOWN in teleop; either way, right stick button (held) + d-pad nudges each servo for tuning |

## Limelight pipeline settings

Auto-aim uses pipeline slot 4, set up in the Limelight's web interface (connect the Limelight to a
laptop by USB and browse to `http://limelight.local:5801`):

- **Standard tab:** Family *AprilTag Classic 36h11*, Marker Size **82.55 mm** (3.25 in).
- **Advanced tab:** **Full 3D** on. Without it, auto-aim still works on tags in view but can't
  remember where the HIVE is or spot the down CELL's flat tags, and the Aim telemetry line warns
  "NO 3D".
- **Output tab:** corner output on. Without it, upside-down tags can't be spotted, and the Aim
  telemetry line warns "NO CORNERS".

## Adding an autonomous route

See `routes/package-info.java`. In short: paste the visualizer's code into a new class in
`routes/`, make a matching `Route` next to it (see `DownCell4Route`), and add it to the `routes`
list at the top of `BiobuzzAuton`.

## Constants worth knowing about

- `BiobuzzAuton.DRIVE_POWERS` -- the init menu's choices for top drive power while following auton
  paths; the first is the default.
- `HiveAim` -- auto-aim tuning: `KP`, `KD`, `MIN_TURN`, `MAX_TURN`, `TOLERANCE_DEG`,
  `SETTLED_TOLERANCE_DEG`, `TARGET_SMOOTHING`, `TARGET_SNAP_DEG`, and the Limelight pipeline slot.
- `LimelightMount` -- where the camera is mounted (forward/left offset and upward tilt).
- `TagCluster.OFFSETS_IN` -- AprilTag spacing within a cluster, in ID order as seen with the CELL up.
