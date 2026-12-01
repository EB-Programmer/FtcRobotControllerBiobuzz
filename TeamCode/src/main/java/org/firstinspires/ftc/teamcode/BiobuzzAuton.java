package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.ftc.drivetrains.Mecanum;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.routes.DownCell4Route;
import org.firstinspires.ftc.teamcode.routes.Route;
import org.firstinspires.ftc.teamcode.routes.RouteActions;
import org.firstinspires.ftc.teamcode.routes.UpCell8Route;
import org.firstinspires.ftc.teamcode.routes.UpCell8TransitRoute;
import org.firstinspires.ftc.teamcode.subsystems.HiveAim;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.RobotHardware;
import org.firstinspires.ftc.teamcode.util.FollowerTelemetry;
import org.firstinspires.ftc.teamcode.util.InitMenu;
import org.firstinspires.ftc.teamcode.util.LogLevel;
import org.firstinspires.ftc.teamcode.util.LoopTimer;
import org.firstinspires.ftc.teamcode.util.MatchSettings;
import org.firstinspires.ftc.teamcode.util.Utils;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Runs a Route from the routes package: its atStart() actions, then path1(), path2(), ... in
 * order, each followed by its afterPath() actions while the robot holds that path's end pose.
 * During init the driver picks the alliance, the route (the first one in routes, unless changed),
 * and the drive power from a settings menu on the d-pad. The alliance and where the robot ends up
 * are handed on to EB Teleop through MatchSettings. See the routes package for how to add a new
 * route from the online path visualizer. On either gamepad, Start + d-pad left/right switches
 * telemetry between INFO and DEBUG (see LogLevel).
 */
@Autonomous(name = "EB Auton", group = "EBBiobuzz", preselectTeleOp = "EB Teleop")
public class BiobuzzAuton extends LinearOpMode {

    /**
     * Every Route the init menu offers, listed by name (see Route.getName()). The first is the
     * default.
     */
    private final Route[] routes = {
            new DownCell4Route(),
            new UpCell8Route(),
            new UpCell8TransitRoute(),
    };

    // RouteActions.jostle(): wheel power and how long each of its two strafes lasts
    private static final double JOSTLE_POWER = 1.0;
    private static final long JOSTLE_STRAFE_MILLIS = 100;
    // The line down the middle of the field, between the alliances' sides, which the jostle
    // strafes away from first. In the red alliance's coordinates, like the paths: on either
    // alliance, our side is x below it.
    private static final double FIELD_MID_LINE_X = 141.5 / 2;

    // How far another route's next path can start from where the robot's path ended and still be
    // switched to (see switchRoute())
    private static final double ROUTE_SWITCH_MAX_OFF_IN = 0.5;
    private static final double ROUTE_SWITCH_MAX_OFF_DEG = 1.0;

    /**
     * The init menu's choices for top drive power while following paths. The first is the default;
     * the list wraps around, so stepping down from it goes to the value just below it.
     */
    private static final Double[] DRIVE_POWERS = {0.7, 0.8, 0.9, 1.0, 0.2, 0.3, 0.4, 0.5, 0.6};

    private RobotHardware hardware;
    private Follower follower;
    private FollowerTelemetry followerTelemetry;
    private Intake intake;
    private HiveAim hiveAim;
    private boolean redAlliance;
    private Route route;
    private String routeName;
    private List<Path> pathSequence = new ArrayList<>();
    private String routeError;
    private RouteActions routeActions;
    private final ElapsedTime autonTimer = new ElapsedTime();
    private final LoopTimer loopTimer = new LoopTimer();
    private final LogLevel logLevel = new LogLevel();
    private InitMenu.Choice<Boolean> redAllianceChoice;
    private InitMenu.Choice<Double> drivePowerChoice;
    private double drivePower;

    /** Which step's actions are running and the pose held meanwhile, for the hold loop. */
    private String actionStep;
    private Pose holdPose;

    @Override
    public void runOpMode() throws InterruptedException {
        // Routes are in field coordinates, so odometry is too
        hardware = new RobotHardware(hardwareMap, telemetry, true);
        follower = hardware.follower;
        followerTelemetry = hardware.followerTelemetry;
        intake = hardware.intake;
        hiveAim = hardware.hiveAim;

        // Init and the route line their values up with Utils.column(); the end-of-run summary is
        // long sentences, which fit better in the regular font
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE);
        runInitMenu();
        if (isStopRequested()) {
            telemetry.setDisplayFormat(Telemetry.DisplayFormat.CLASSIC);
            hardware.stop();
            return;
        }
        redAlliance = redAllianceChoice.get();
        MatchSettings.redAlliance = redAlliance;
        drivePower = drivePowerChoice.get();

        List<String> results = runRoute();
        intake.set(Intake.State.OFF);  // a route can leave it running after its last path
        hardware.shotControl.stop();  // and the shooter, after warmUpShooter()
        // Saved even when Stop cut the route short, so teleop starts from wherever the robot is
        MatchSettings.autonEndPose = follower.getPose();
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.CLASSIC);
        showSummaryUntilStop(results);
        hardware.stop();
    }

    /** Shows the setup menu until Start (or Stop), loading whichever route is chosen. */
    private void runInitMenu() {
        InitMenu menu = new InitMenu("Auton Setup");
        redAllianceChoice = menu.choice("Alliance", new Boolean[]{true, false},
                red -> red ? "RED" : "BLUE");
        InitMenu.Choice<Route> routeChoice =
                menu.choice("Route", routes, Route::getName);
        drivePowerChoice = menu.choice("Drive Power", DRIVE_POWERS);

        while (opModeInInit()) {
            follower.update();  // keeps odometry, and so the Pinpoint status, current
            logLevel.update(gamepad1, gamepad2);
            menu.update(gamepad1, gamepad2, telemetry);
            hardware.updateHiveAim(redAllianceChoice.get(), null);  // keeps the lights current
            if (routeChoice.changed()) {
                loadRoute(routeChoice.get());
            }
            if (routeError == null) {
                telemetry.addData(Utils.column("Status"), "Ready to run");
            } else {
                telemetry.addData(Utils.column("Status"), "ROUTE ERROR -- robot won't move");
                telemetry.addLine(routeError);
            }
            hardware.addInitTelemetry(telemetry);
            telemetry.addData(Utils.column("Log"), logLevel.describe());
            telemetry.update();
        }
    }

    /**
     * Builds the chosen route's paths and sets the robot's pose to the route's start. The
     * follower already exists by now, so each path picks up Constants.pathConstraints, which
     * createFollower installs as the default constraints for newly constructed paths.
     *
     * This uses setPose() rather than setStartingPose(): the menu can load several routes in a
     * row, and Pedro's Pinpoint code treats every setStartingPose() after the first as a move
     * relative to the previous start, which puts the robot somewhere else entirely.
     *
     * A route whose paths can't be built leaves pathSequence empty, so the robot stays put, and
     * sets routeError so the problem shows on the Driver Station during init instead of crashing.
     */
    private void loadRoute(Route chosen) {
        routeName = chosen.getName();
        route = null;
        pathSequence = new ArrayList<>();
        routeError = null;
        try {
            List<Path> paths = chosen.buildPaths();
            if (paths.isEmpty()) {
                routeError = routeName + "'s paths have no path1() method";
                return;
            }
            route = chosen;
            pathSequence = paths;
            follower.setPose(pathSequence.get(0).getPose(0));
        } catch (RuntimeException e) {
            String reason = e.getMessage() != null ? e.getMessage() : e.toString();
            routeError = "Couldn't build " + routeName + "'s paths: " + reason;
        }
    }

    /**
     * Runs the route's start actions, then follows every path in order with its afterPath
     * actions, and returns a summary line for each step that finished.
     */
    private List<String> runRoute() {
        autonTimer.reset();
        List<String> results = new ArrayList<>();
        if (route == null) {
            return results;
        }
        routeActions = new RouteActions(this::opModeIsActive, this::holdLoop,
                this::holdHeadingErrorDeg, autonTimer, intake, hiveAim, hardware.shotControl,
                this::jostle);

        // Set again now, not just when the route was chosen: the robot is often moved into place
        // after INIT, and odometry follows it while the menu runs
        Pose startPose = pathSequence.get(0).getPose(0);
        follower.setPose(startPose);
        hiveAim.forgetPose();
        hardware.flowerPlower.up();
        follower.holdPoint(startPose);
        String startResult = runActions("start", startPose, () -> route.atStart(routeActions));
        if (!startResult.isEmpty()) {
            results.add("Start: " + startResult);
        }

        for (int i = 0; i < pathSequence.size() && opModeIsActive(); i++) {
            int pathNumber = i + 1;
            String result = runPath(i);
            if (!opModeIsActive()) {
                break;
            }
            Pose endPose = pathSequence.get(i).getPose(1);
            String actionResult = runActions("after path " + pathNumber, endPose,
                    () -> route.afterPath(pathNumber, routeActions));
            results.add(actionResult.isEmpty() ? result : result + "; then " + actionResult);
            Route switchTo = routeActions.takeRouteSwitch();
            if (switchTo != null) {
                results.add(switchRoute(switchTo, i));
            }
        }
        follower.breakFollowing();
        return results;
    }

    /**
     * Carries on with next's paths and actions after the path at pathIndex (see
     * RouteActions.switchToRoute()), if next's following path starts where that one ended. Returns
     * a summary line saying whether it switched.
     */
    private String switchRoute(Route next, int pathIndex) {
        int nextPathNumber = pathIndex + 2;
        String nextName = next.getName();
        List<Path> nextPaths;
        try {
            nextPaths = next.buildPaths();
        } catch (RuntimeException e) {
            return "Didn't switch to " + nextName + ": " + e.getMessage();
        }
        if (nextPaths.size() < nextPathNumber) {
            return String.format(Locale.US, "Didn't switch to %s: it has no path %d",
                    nextName, nextPathNumber);
        }
        Pose here = pathSequence.get(pathIndex).getPose(1);
        Pose nextStart = nextPaths.get(pathIndex + 1).getPose(0);
        double headingOffDeg = Math.toDegrees(Math.abs(Math.atan2(
                Math.sin(nextStart.getHeading() - here.getHeading()),
                Math.cos(nextStart.getHeading() - here.getHeading()))));
        if (here.distanceFrom(nextStart) > ROUTE_SWITCH_MAX_OFF_IN
                || headingOffDeg > ROUTE_SWITCH_MAX_OFF_DEG) {
            return String.format(Locale.US,
                    "Didn't switch to %s: its path %d starts at %s, not here (%s)", nextName,
                    nextPathNumber, FollowerTelemetry.describePose(nextStart),
                    FollowerTelemetry.describePose(here));
        }
        route = next;
        pathSequence = nextPaths;
        routeName = routeName + ", then " + nextName;
        return String.format(Locale.US, "Switched to %s from path %d", nextName, nextPathNumber);
    }

    /** Follows one path until it ends, with live telemetry, and returns its summary line. */
    private String runPath(int pathIndex) {
        Path path = pathSequence.get(pathIndex);
        follower.followPath(new PathChain(path), drivePower, true);
        ElapsedTime pathTimer = new ElapsedTime();
        loopTimer.reset();
        boolean stalled = false;

        while (opModeIsActive() && follower.isBusy()) {
            // Sampled before update(), since the update that ends a stalled path also
            // clears the follower's stuck flag.
            stalled = followerTelemetry.isStalled();
            follower.update();
            hardware.updateHiveAim(redAlliance, null);
            logLevel.update(gamepad1, gamepad2);
            addFollowingTelemetry(pathIndex, path, loopTimer.lap());
            telemetry.update();
        }
        return String.format(Locale.US, "Path %d: %.1fs, ended %s%s",
                pathIndex + 1, pathTimer.seconds(),
                followerTelemetry.describeOffset(path.getPose(1)),
                stalled ? " (STALLED)" : "");
    }

    /** Runs one step's route actions while holding holdPose; returns its part of the summary. */
    private String runActions(String step, Pose holdPose, Runnable actions) {
        actionStep = step;
        this.holdPose = holdPose;
        loopTimer.reset();
        return routeActions.run(actions);
    }

    /**
     * Strafes hard one way and then back the other, JOSTLE_STRAFE_MILLIS each, by setting the
     * wheel powers directly, and stops the wheels; see RouteActions.jostle(). The first strafe is
     * the one away from FIELD_MID_LINE_X, so the robot never starts by moving toward the other
     * alliance's side. The follower isn't updated meanwhile, so it doesn't fight the strafe, and
     * goes back to holding position at the next holdLoop().
     */
    private void jostle() {
        Mecanum drivetrain = (Mecanum) follower.getDrivetrain();
        double p = JOSTLE_POWER;
        // Wheel powers in the drivetrain's motor order: left front, left rear, right front, right
        // rear, each positive driving its wheel forward
        double[] left = {-p, p, p, -p};
        double[] right = {p, -p, -p, p};
        // The robot's left points along heading + 90°, whose field x is -sin(heading)
        Pose pose = follower.getPose();
        double leftTowardMidLine =
                -Math.sin(pose.getHeading()) * Math.signum(FIELD_MID_LINE_X - pose.getX());
        boolean leftFirst = leftTowardMidLine <= 0;
        runWheelsFor(drivetrain, leftFirst ? left : right, JOSTLE_STRAFE_MILLIS);
        runWheelsFor(drivetrain, leftFirst ? right : left, JOSTLE_STRAFE_MILLIS);
        drivetrain.runDrive(new double[]{0, 0, 0, 0});
    }

    private void runWheelsFor(Mecanum drivetrain, double[] powers, long milliseconds) {
        drivetrain.runDrive(powers);
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.milliseconds() < milliseconds) {
            idle();
        }
    }

    /** Degrees from the robot's heading to holdPose's, in (-180, 180]. */
    private double holdHeadingErrorDeg() {
        double errorRadians = holdPose.getHeading() - follower.getPose().getHeading();
        return Math.toDegrees(Math.atan2(Math.sin(errorRadians), Math.cos(errorRadians)));
    }

    /** One pass of the loop that runs while route actions wait: hold position and report. */
    private void holdLoop(String activity) {
        follower.update();
        hardware.updateHiveAim(redAlliance, null);
        logLevel.update(gamepad1, gamepad2);
        double loopMs = loopTimer.lap();

        telemetry.addData(Utils.column("Step"), "%s: %s,   %.1fs / 30s total",
                actionStep, activity, autonTimer.seconds());
        followerTelemetry.addPose(holdPose);
        if (logLevel.isDebug()) {
            telemetry.addData(Utils.column("CELL"), hiveAim.describeCellReadiness());
            hiveAim.addTagTelemetry(telemetry);
        }
        followerTelemetry.addHealth(loopMs);
        telemetry.addData(Utils.column("Log"), logLevel.describe());
        followerTelemetry.addWarnings();
        telemetry.update();
    }

    /**
     * The same INFO lines, in the same order, as holdLoop's, so the screen keeps its layout as the
     * robot goes back and forth between driving and route actions. Warnings, which come and go,
     * go last so they never move the other lines.
     */
    private void addFollowingTelemetry(int pathIndex, Path path, double loopMs) {
        telemetry.addData(Utils.column("Step"), "path %d / %d,   %.1fs / 30s total",
                pathIndex + 1, pathSequence.size(), autonTimer.seconds());
        followerTelemetry.addPose(path.getPose(1));
        if (logLevel.isDebug()) {
            telemetry.addData(Utils.column("Off path"), "%.1f in, %.1f° heading",
                    follower.getTranslationalError().getMagnitude(),
                    Math.toDegrees(follower.getHeadingError()));
            telemetry.addData(Utils.column("Progress"), "%.0f%%, %.1f in left",
                    follower.getPathCompletion() * 100, follower.getDistanceRemaining());
            hiveAim.addTagTelemetry(telemetry);
        }
        followerTelemetry.addHealth(loopMs);
        telemetry.addData(Utils.column("Log"), logLevel.describe());

        followerTelemetry.addWarnings();
        if (followerTelemetry.isStalled()) {
            telemetry.addLine("!! STALLED short of the path's end -- path will end early !!");
        }
    }

    /** Shows how the route went, staying running so it remains on screen until Stop is pressed. */
    private void showSummaryUntilStop(List<String> results) {
        if (routeError == null) {
            telemetry.addLine(String.format(Locale.US, "%s finished in %.1fs",
                    routeName, autonTimer.seconds()));
        } else {
            telemetry.addLine("ROUTE ERROR -- robot didn't move");
            telemetry.addLine(routeError);
        }
        for (String result : results) {
            telemetry.addLine(result);
        }
        telemetry.update();
        while (opModeIsActive()) {
            hardware.updateHiveAim(redAlliance, null);  // keeps the lights current
            idle();
        }
    }
}
