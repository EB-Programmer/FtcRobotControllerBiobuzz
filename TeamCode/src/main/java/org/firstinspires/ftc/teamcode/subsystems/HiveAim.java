package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.follower.Follower;
import com.pedropathing.ftc.localization.localizers.PinpointLocalizer;
import com.pedropathing.geometry.Pose;
import com.pedropathing.localization.Localizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.util.PoseHistory;
import org.firstinspires.ftc.teamcode.util.Utils;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Aims the robot at its alliance's HIVE using the Limelight's view of the AprilTag Clusters on
 * the HIVE CELLS: each alliance has two CELLS with a cluster of four tags each, and which CELL is
 * up changes after each HIVE TIP. The up CELL's cluster is the one to aim at, at its middle; the
 * other CELL's tags are seen either upside down (see TagCorners) or lying nearly flat (see
 * TagTilt), and left out.
 *
 * It also remembers where on the field the HIVE was last seen (see HiveMemory). With no tags in
 * view, getTurn() turns the robot toward that remembered spot from wherever the robot is now,
 * until tags come back into view and the camera takes over again. Before any tags have been
 * seen, it turns toward the nearer of our alliance's two CELLS on the field map instead, as long
 * as the robot's pose is in field coordinates (it is after EB Auton). Once the robot faces
 * either spot and still can't see any tags (say, something's in the way), aiming hands turning
 * back to the driver -- see isControllingTurn() -- until the aim buttons are released or tags
 * come into view.
 *
 * What gets pointed at the HIVE is one of the robot's two shooters, picked by the driver (see
 * ShooterMount). They shoot out the robot's back, so aiming turns the back toward the HIVE; and
 * each sits off to the side of the robot's center, so the robot turns a little further to line
 * that shooter up, more the closer the HIVE is.
 *
 * Either way, the turning itself steers by the Pinpoint's heading, which is up to date every
 * loop: the camera only decides which heading faces the tags. Each camera frame is some
 * milliseconds old by the time it arrives, and steering straight off it would keep the robot
 * turning after it got there, swinging back and forth past the target.
 *
 * Two things keep camera noise from jittering the robot once it's on target: the heading that
 * faces the tags is smoothed from frame to frame, and after stopping on it the robot stays put
 * until it's more than SETTLED_TOLERANCE_DEG off.
 *
 * It also tracks whether the up CELL has stopped moving, for an auton waiting on a HIVE TIP --
 * see CellReadiness and isCellReady().
 *
 * The Limelight is optional hardware: without one named "limelight" configured, aiming only has
 * the field map to go on.
 */
public class HiveAim {
    // AprilTag IDs on the HIVE CELLS: red 30-37, blue 38-45
    private static final int RED_TAG_MIN_ID = 30;
    private static final int RED_TAG_MAX_ID = 37;
    private static final int BLUE_TAG_MIN_ID = 38;
    private static final int BLUE_TAG_MAX_ID = 45;
    private static final int APRILTAG_PIPELINE = 4;  // Limelight pipeline slot
    private static final double KP = 0.02;  // turn power per degree off target
    // Turn power pushing against the turning, per degree per second the robot is turning, so it
    // slows down on the way in rather than swinging past. Raise it if the robot still overshoots;
    // lower it if it creeps in too slowly at the end.
    private static final double KD = 0.003;
    private static final double MAX_TURN = 0.5;
    // Least turn power used when the robot has stopped short of its target, so it doesn't stall
    // there when KP alone asks for too little power to move. Too high makes it overshoot back
    // and forth; tune on the robot.
    private static final double MIN_TURN = 0.06;
    private static final double TOLERANCE_DEG = 1.0;
    // Once stopped within TOLERANCE_DEG of the tags, how far off the robot can get before it turns
    // again. Raise it if the robot still jitters on target; lower it if shots land too far off.
    private static final double SETTLED_TOLERANCE_DEG = 2.5;
    // How much each new frame moves the heading that faces the tags (0-1); lower smooths more,
    // but lags more behind the tags while the robot drives. Turning doesn't add any lag, since
    // this heading stays the same as the robot turns.
    private static final double TARGET_SMOOTHING = 0.2;
    // A frame this far from the smoothed heading is taken straight away, as when a different CELL
    // comes up after a HIVE TIP
    private static final double TARGET_SNAP_DEG = 5.0;
    // Turning slower than this counts as stopped
    private static final double STOPPED_TURN_RATE_DEG = 5.0;  // degrees per second
    private static final long MAX_RESULT_STALENESS = 100;  // milliseconds
    // Frames taken while spinning faster than this are blurry and timing-sensitive, so they
    // don't update the memory
    private static final double MAX_MEMORY_UPDATE_TURN_RATE_DEG = 90.0;  // degrees per second
    // Where our alliance's two CELLS are on the field, for aiming before any tags have been
    // seen. In the red alliance's coordinates, which every OpMode uses whichever alliance we're
    // on: the blue side of the field is the red side turned halfway around.
    private static final Pose[] MAP_CELL_POSITIONS = {new Pose(58, 55.25), new Pose(58, 86.25)};

    private final Limelight3A limelight;
    private final Follower follower;
    private final GoBildaPinpointDriver pinpoint;
    private final boolean poseOnField;
    private final PoseHistory poseHistory = new PoseHistory();
    private final HiveMemory memory = new HiveMemory();
    // This frame's alliance tags: upright, standing ones, all on the up CELL, to aim at; and
    // upside-down or flat ones, on the down CELL, left out
    private final TagCluster aimTags = new TagCluster();
    private final List<LLResultTypes.FiducialResult> upsideDownTags = new ArrayList<>();
    private final List<LLResultTypes.FiducialResult> flatTags = new ArrayList<>();
    private final CellReadiness cellReadiness = new CellReadiness();
    private boolean cornersMissing = false;
    private boolean tiltMissing = false;
    // The heading, in radians, that points the robot's front at the middle of the tags in view,
    // and how far that middle is from the robot's center in inches (NaN without 3D positions),
    // from the latest frame; only meaningful while hasTarget()
    private double cameraTargetHeading = 0;
    private double cameraTargetDistance = Double.NaN;
    private long lastResultMillis = -1;

    private Boolean memoryRedAlliance = null;
    // The shooter being aimed, or null while no aim button is held
    private ShooterMount aimShooter = null;
    private boolean reachedExpectedHeading = false;
    private boolean settledOnTags = false;

    /**
     * poseOnField is whether the follower's pose is in field coordinates, so the field map can be
     * used to aim before any tags have been seen.
     */
    public HiveAim(HardwareMap hardwareMap, Follower follower, boolean poseOnField) {
        this.follower = follower;
        this.poseOnField = poseOnField;
        Localizer localizer = follower.getPoseTracker().getLocalizer();
        pinpoint = localizer instanceof PinpointLocalizer
                ? ((PinpointLocalizer) localizer).getPinpoint()
                : null;
        limelight = hardwareMap.tryGet(Limelight3A.class, "limelight");
        if (limelight != null) {
            limelight.setPollRateHz(100);  // how many times/sec to request data
            limelight.pipelineSwitch(APRILTAG_PIPELINE);
        }
    }

    /** Starts the Limelight sending results; call before update(). */
    public void start() {
        if (limelight != null) {
            limelight.start();
        }
    }

    public void stop() {
        if (limelight != null) {
            limelight.stop();
        }
    }

    /**
     * Forgets what's tied to the robot's previous pose -- the remembered HIVE, and the recent
     * poses camera frames are matched to -- after the follower's pose is set to a new one, so
     * the HIVE is worked out again from the next frame.
     */
    public void forgetPose() {
        memory.clear();
        poseHistory.clear();
        lastResultMillis = -1;  // so the current frame is re-read against the new pose
    }

    /**
     * Re-reads the Limelight's latest result, picks out the up CELL's tags from our alliance's
     * tags, and updates the remembered HIVE position from it. aimShooter is the shooter the driver
     * is holding the aim button for, or null when none is held. Call once per loop, in a loop that
     * also calls follower.update().
     */
    public void update(boolean redAlliance, ShooterMount aimShooter) {
        if (aimShooter != this.aimShooter) {
            // Each shooter has its own heading, so being on one's heading says nothing about
            // the other's
            reachedExpectedHeading = false;
            settledOnTags = false;
            this.aimShooter = aimShooter;
        }
        boolean aimHeld = aimShooter != null;
        poseHistory.record(follower.getPose());
        if (memoryRedAlliance == null || memoryRedAlliance != redAlliance) {
            memoryRedAlliance = redAlliance;
            memory.clear();
            cellReadiness.clear();
            lastResultMillis = -1;  // so the current frame is re-read for the new alliance's tags
        }

        readCamera(redAlliance);

        // Latched, so the driver turning off the expected heading doesn't make aiming take
        // turning back and snap the robot back onto it
        Pose expected = expectedTarget();
        if (!aimHeld || hasTarget()) {
            reachedExpectedHeading = false;
        } else if (expected != null
                && Math.abs(headingErrorTo(follower.getPose(), expected, aimShooter))
                < TOLERANCE_DEG
                && isTurnStopped()) {
            reachedExpectedHeading = true;
        }

        // Latched, so camera noise around TOLERANCE_DEG doesn't keep restarting the turn
        if (!aimHeld || !hasTarget()) {
            settledOnTags = false;
        } else {
            double errorDeg = Math.abs(headingErrorDeg());
            settledOnTags = settledOnTags
                    ? errorDeg <= SETTLED_TOLERANCE_DEG
                    : errorDeg < TOLERANCE_DEG && isTurnStopped();
        }
    }

    private void readCamera(boolean redAlliance) {
        LLResult result = limelight == null ? null : limelight.getLatestResult();
        if (result == null || !result.isValid() || result.getStaleness() >= MAX_RESULT_STALENESS) {
            aimTags.clear();
            upsideDownTags.clear();
            flatTags.clear();
            cornersMissing = false;
            tiltMissing = false;
            cellReadiness.clear();
            return;
        }
        // The same result comes back until the Limelight sends a new one, which can take several
        // loops; handling each only once keeps a frame from counting more than once in memory
        if (result.getControlHubTimeStamp() == lastResultMillis) {
            return;
        }
        lastResultMillis = result.getControlHubTimeStamp();

        long captureMillis = result.getControlHubTimeStamp()
                - Math.round(result.getCaptureLatency() + result.getTargetingLatency());
        Pose robotAtCapture = poseHistory.poseAt(captureMillis);

        // Only one of our alliance's two CELLS is up at a time, so once the upside-down and flat
        // tags -- on the CELL that's down -- are set aside, every tag left is on the up CELL
        boolean hadTarget = hasTarget();
        aimTags.clear();
        upsideDownTags.clear();
        flatTags.clear();
        cornersMissing = false;
        tiltMissing = false;
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            if (!isAllianceTag(tag.getFiducialId(), redAlliance)) {
                continue;
            }
            if (!TagCorners.hasCorners(tag)) {
                cornersMissing = true;
            }
            if (!TagTilt.hasTilt(tag)) {
                tiltMissing = true;
            }
            if (TagCorners.isUpsideDown(tag)) {
                upsideDownTags.add(tag);
            } else if (TagTilt.isLyingFlat(tag)) {
                flatTags.add(tag);
            } else {
                aimTags.add(tag, LimelightMount.tagRobotPosition(tag.getTargetPoseCameraSpace()));
            }
        }
        if (aimTags.isEmpty()) {
            cellReadiness.clear();
            return;
        }
        cellReadiness.addFrame(captureMillis, aimTags.middleTy());

        // The camera sits off to the side of the robot's center (see LimelightMount), so turning
        // until the tags are straight in front of the camera would leave the robot pointed beside
        // them. With 3D positions, work out the heading that points the robot's front at them
        // instead, which the shooter's offset is added to when aiming (see headingErrorDeg());
        // without, the camera's angle is the best there is, and with no distance there's no
        // allowance for the shooter's offset to the side either.
        Pose middle = aimTags.middleRobotPosition();
        double aimErrorDeg = middle != null
                ? Math.toDegrees(Math.atan2(middle.getY(), middle.getX()))
                // Positive tx means the tags are to the camera's right
                : LimelightMount.CAMERA_YAW_DEG - aimTags.middleTx();
        cameraTargetDistance = middle != null
                ? Math.hypot(middle.getX(), middle.getY())
                : Double.NaN;
        // The frame shows the tags as they were when it was captured, so the heading that faces
        // them is worked out from where the robot was facing then
        Pose facing = robotAtCapture != null ? robotAtCapture : follower.getPose();
        cameraTargetHeading = smoothedTargetHeading(
                facing.getHeading() + Math.toRadians(aimErrorDeg), hadTarget);

        boolean turningSlowly = Math.abs(turnRateDeg()) < MAX_MEMORY_UPDATE_TURN_RATE_DEG;
        if (middle != null && robotAtCapture != null && turningSlowly) {
            memory.remember(LimelightMount.fieldPosition(middle, robotAtCapture));
        }
    }

    /**
     * The heading to aim at given this frame's heading in radians, blended into the smoothed one
     * unless there's nothing to blend with (hadTarget is whether the last frame had tags) or the
     * two are too far apart.
     */
    private double smoothedTargetHeading(double frameHeading, boolean hadTarget) {
        double differenceDeg = wrapDeg(Math.toDegrees(frameHeading - cameraTargetHeading));
        if (!hadTarget || Math.abs(differenceDeg) > TARGET_SNAP_DEG) {
            return frameHeading;
        }
        return cameraTargetHeading + TARGET_SMOOTHING * Math.toRadians(differenceDeg);
    }

    /**
     * Whether the up CELL's tags have been in view and still for a moment (see CellReadiness):
     * the CELL has finished swinging up after a HIVE TIP, or wasn't moving to begin with. Only
     * meaningful while the robot itself holds still.
     */
    public boolean isCellReady() {
        return cellReadiness.isReady();
    }

    /** How close the up CELL is to counting as ready, for telemetry; see isCellReady(). */
    public String describeCellReadiness() {
        return cellReadiness.describe();
    }

    /** Whether a Limelight is configured; without one, hasTarget() is always false. */
    public boolean hasCamera() {
        return limelight != null;
    }

    /**
     * Whether any of our alliance's upright, standing HIVE tags -- the ones aiming uses -- are in
     * view.
     */
    public boolean hasTarget() {
        return !aimTags.isEmpty();
    }

    /**
     * Whether aiming should replace the driver's turning: an aim button is held, there's
     * something to aim at (tags in view, or else see expectedTarget()), and the robot hasn't
     * already reached the expected heading without seeing any tags there.
     */
    public boolean isControllingTurn() {
        return aimShooter != null && (hasTarget() || expectedTarget() != null)
                && !reachedExpectedHeading;
    }

    /**
     * Where to aim with no tags in view: the remembered HIVE, or before any tags have been seen,
     * the nearer of our two CELLS on the field map. Null with neither.
     */
    private Pose expectedTarget() {
        return memory.isEmpty() ? nearestMapCell() : memory.getPosition();
    }

    /** The field map's CELL nearest the robot; null unless the pose is in field coordinates. */
    private Pose nearestMapCell() {
        if (!poseOnField) {
            return null;
        }
        Pose robot = follower.getPose();
        Pose nearest = null;
        for (Pose cell : MAP_CELL_POSITIONS) {
            if (nearest == null || robot.distanceFrom(cell) < robot.distanceFrom(nearest)) {
                nearest = cell;
            }
        }
        return nearest;
    }

    /**
     * Turn power that points the shooter being aimed at the HIVE, in Pedro Pathing's convention
     * (positive turns counterclockwise): toward the tags when they're in view, otherwise toward
     * expectedTarget(). 0 with nothing to aim at, or once stopped within tolerance, or while
     * settled on the tags.
     */
    public double getTurn() {
        double errorDeg = headingErrorDeg();
        if (Double.isNaN(errorDeg) || settledOnTags) {
            return 0;
        }
        boolean onTarget = Math.abs(errorDeg) < TOLERANCE_DEG;
        if (onTarget && isTurnStopped()) {
            return 0;
        }
        // Pushes toward the target harder the farther off it is, and against the turning harder
        // the faster it's turning -- like a shock absorber
        double power = KP * errorDeg - KD * turnRateDeg();
        if (!onTarget && isTurnStopped()) {
            power = Math.signum(errorDeg) * Math.max(Math.abs(power), MIN_TURN);
        }
        return Math.max(-MAX_TURN, Math.min(MAX_TURN, power));
    }

    /**
     * Degrees to turn from the robot's heading to point the shooter being aimed at its target,
     * in (-180, 180], positive counterclockwise (left): the tags in view, otherwise
     * expectedTarget(). With no aim button held, it's the robot's center line, pointed the way the
     * shooters shoot. NaN with nothing to aim at.
     */
    private double headingErrorDeg() {
        Pose robot = follower.getPose();
        if (hasTarget()) {
            double target = cameraTargetHeading + shooterOffset(aimShooter, cameraTargetDistance);
            return wrapDeg(Math.toDegrees(target - robot.getHeading()));
        }
        Pose expected = expectedTarget();
        return expected == null ? Double.NaN : headingErrorTo(robot, expected, aimShooter);
    }

    /**
     * Signed degrees from robot's heading to point shooter at point, in (-180, 180]; a null
     * shooter means the robot's center line, pointed the way the shooters shoot.
     */
    private static double headingErrorTo(Pose robot, Pose point, ShooterMount shooter) {
        double bearing = Math.atan2(point.getY() - robot.getY(), point.getX() - robot.getX())
                + shooterOffset(shooter, robot.distanceFrom(point));
        return wrapDeg(Math.toDegrees(bearing - robot.getHeading()));
    }

    /**
     * Radians to add to the heading that points the robot's front at a target distance inches
     * away, to point shooter at it instead (see ShooterMount.headingOffset()); for a null
     * shooter, the robot's center line, pointed the way the shooters shoot.
     */
    private static double shooterOffset(ShooterMount shooter, double distance) {
        return shooter == null
                ? ShooterMount.centerLineOffset()
                : shooter.headingOffset(distance);
    }

    /** An angle in degrees, wrapped into (-180, 180]. */
    private static double wrapDeg(double degrees) {
        double radians = Math.toRadians(degrees);
        return Math.toDegrees(Math.atan2(Math.sin(radians), Math.cos(radians)));
    }

    /**
     * How fast the robot is turning, in degrees per second, positive counterclockwise, as of the
     * last follower.update(). Read from the Pinpoint itself: in Pedro Pathing 2.0.2,
     * follower.getAngularVelocity() with a Pinpoint returns the robot's heading instead.
     */
    private double turnRateDeg() {
        return pinpoint == null ? 0 : pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES);
    }

    /**
     * Whether the robot has stopped turning, as of the last follower.update(). Always true without
     * a Pinpoint, which is what the turn rate comes from.
     */
    public boolean isTurnStopped() {
        return Math.abs(turnRateDeg()) < STOPPED_TURN_RATE_DEG;
    }

    /**
     * What aiming is doing, or would do if an aim button were held, for telemetry. With no aim
     * button held, headings are for the robot's center.
     */
    public String describeStatus() {
        boolean aimHeld = aimShooter != null;
        String shooter = aimHeld ? " " + aimShooter.label : "";
        if (hasTarget()) {
            double aimErrorDeg = headingErrorDeg();
            String state = Math.abs(aimErrorDeg) < TOLERANCE_DEG || settledOnTags
                    ? "LOCKED" + shooter + " (camera)"
                    : aimHeld ? "TURNING" + shooter + " to tags (camera)"
                    : "tags in view (camera)";
            return String.format(Locale.US, "%s, %d tags, %.1f° %s%s",
                    state, aimTags.size(), Math.abs(aimErrorDeg),
                    aimErrorDeg >= 0 ? "left" : "right", describeIgnored());
        }
        String notes = limelight == null
                ? "; no camera -- no \"limelight\" configured" : describeIgnored();
        Pose expected = expectedTarget();
        if (expected == null) {
            return "no data" + notes;
        }
        String target = memory.isEmpty() ? "nearest CELL (field map)" : "remembered HIVE";
        String state = reachedExpectedHeading
                ? "ON HEADING" + shooter + " to " + target + " -- no tags in view, gamepad 1 turns"
                : aimHeld ? "TURNING" + shooter + " to " + target
                : target;
        Pose robot = follower.getPose();
        double headingDeg = Utils.degrees(robot.getHeading());
        double targetDeg = Utils.degrees(
                robot.getHeading() + Math.toRadians(headingErrorTo(robot, expected, aimShooter)));
        return String.format(Locale.US, "%s, heading %.0f° -> %.0f°%s",
                state, headingDeg, targetDeg, notes);
    }

    /**
     * Where the remembered HIVE is, for telemetry: how far away and which way to turn to point the
     * shooting side at it from where the robot is now, and how long ago tags last updated it.
     * Before any tags have been seen, the same for the field map's nearest CELL.
     */
    public String describeHive() {
        if (!memory.isEmpty()) {
            return String.format(Locale.US, "%s, seen %.1fs ago",
                    describeFromRobot(memory.getPosition()), memory.secondsSinceSeen());
        }
        String notSeen = limelight == null ? "no camera"
                : "not seen yet (needs tags in view)";
        Pose cell = nearestMapCell();
        return cell == null ? notSeen
                : notSeen + "; nearest CELL on field map " + describeFromRobot(cell);
    }

    /**
     * How far away point is and which way to turn to point the robot's center line at it the way
     * the shooters shoot, e.g. "4'8\" away, 12° left".
     */
    private String describeFromRobot(Pose point) {
        Pose robot = follower.getPose();
        // Positive is counterclockwise (left)
        double turnDeg = headingErrorTo(robot, point, null);
        long inches = Math.round(robot.distanceFrom(point));
        return String.format(Locale.US, "%d'%d\" away, %.0f° %s",
                inches / 12, inches % 12, Math.abs(turnDeg), turnDeg >= 0 ? "left" : "right");
    }

    /** A line per visible alliance tag, for debugging; see TagDebugTelemetry. */
    public void addTagTelemetry(Telemetry telemetry) {
        TagDebugTelemetry.add(telemetry, aimTags, upsideDownTags, flatTags);
    }

    /**
     * Notes for the end of the status line: which tags were left out and why, e.g.
     * "; ignoring upside-down 31, 33; ignoring flat 30, 32", and a warning when tags arrive
     * without the corners or 3D pose needed to check them. "" when there's nothing to note.
     */
    private String describeIgnored() {
        StringBuilder result = new StringBuilder();
        appendIgnored(result, "upside-down", upsideDownTags);
        appendIgnored(result, "flat", flatTags);
        if (cornersMissing) {
            result.append("; NO CORNERS from Limelight -- can't spot upside-down tags");
        }
        if (tiltMissing) {
            result.append("; NO 3D from Limelight -- can't spot flat tags");
        }
        return result.toString();
    }

    /** Appends e.g. "; ignoring flat 30, 32", or nothing when tags is empty. */
    private static void appendIgnored(StringBuilder result, String why,
                                      List<LLResultTypes.FiducialResult> tags) {
        if (tags.isEmpty()) {
            return;
        }
        result.append("; ignoring ").append(why);
        for (int i = 0; i < tags.size(); i++) {
            result.append(i == 0 ? " " : ", ").append(tags.get(i).getFiducialId());
        }
    }

    private static boolean isAllianceTag(int id, boolean redAlliance) {
        return redAlliance
                ? RED_TAG_MIN_ID <= id && id <= RED_TAG_MAX_ID
                : BLUE_TAG_MIN_ID <= id && id <= BLUE_TAG_MAX_ID;
    }
}
