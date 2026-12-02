package org.firstinspires.ftc.teamcode.routes;

import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.subsystems.HiveAim;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.ShooterMount;
import org.firstinspires.ftc.teamcode.subsystems.ShotControl;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

/**
 * What a Route can do between paths. Every helper runs the auton's hold loop while it waits, so
 * the robot keeps holding its position and the telemetry keeps updating, and every helper
 * returns as soon as Stop is pressed.
 */
public class RouteActions {

    /** One pass of the auton's hold loop; activity describes what's happening, for telemetry. */
    public interface HoldLoop {
        void run(String activity);
    }

    // A heading this close to the one being held counts as there, even while still turning
    private static final double HEADING_CLOSE_DEG = 2.0;
    // Holding position turns the robot gently, so it can stop short of the heading: this close
    // also counts, once it has stopped turning
    private static final double HEADING_NEAR_DEG = 5.0;
    // Shooter speed for shoot(), which fires only the pollen shooter
    private static final double SHOOT_RPM = 3700;
    // How long each of shoot()'s two bursts lasts once the pollen gate first opens
    private static final long SHOOT_BURST_MILLIS = 2000;
    // Whether shoot() jostles between its bursts; without, the shot runs straight through both,
    // with the shooter running
    private static final boolean SHOOT_JOSTLE = false;
    // About how long shoot()'s jostle and the gate reopening take between its bursts
    private static final double SHOOT_JOSTLE_SECONDS = 0.5;
    // shoot() stops here on the auton clock, wherever it's got to
    private static final double SHOOT_CUTOFF_SECONDS = 26;
    // How long shootIfTagsInView() keeps looking for tags before skipping the shot
    private static final long TAG_LOOK_MILLIS = 500;

    private final BooleanSupplier isActive;
    private final HoldLoop holdLoop;
    private final DoubleSupplier holdHeadingErrorDeg;
    private final ElapsedTime autonTimer;
    private final Intake intake;
    private final HiveAim hiveAim;
    private final ShotControl shotControl;
    private final Runnable jostleDrive;
    private final List<String> notes = new ArrayList<>();
    // How long shootWithIntake() waits, after the gate first opens, before starting the intake
    private static final double SHOT_INTAKE_DELAY_SECONDS = 1.5;
    // Whether the shot under way runs the intake (see shootWithIntake())
    private boolean intakeWhileShooting = false;
    // The route switchToRoute() asked to carry on with, until BiobuzzAuton takes it
    private Route routeSwitch = null;

    /**
     * holdHeadingErrorDeg is how many degrees the robot's heading is from the one it's holding;
     * autonTimer is the auton's clock, started when the route starts; hiveAim must be updated by
     * the hold loop, so it reflects what the camera sees while actions wait; jostleDrive strafes
     * the robot hard to one side and back, briefly, and returns with the wheels stopped.
     */
    public RouteActions(BooleanSupplier isActive, HoldLoop holdLoop,
                        DoubleSupplier holdHeadingErrorDeg, ElapsedTime autonTimer,
                        Intake intake, HiveAim hiveAim, ShotControl shotControl,
                        Runnable jostleDrive) {
        this.isActive = isActive;
        this.holdLoop = holdLoop;
        this.holdHeadingErrorDeg = holdHeadingErrorDeg;
        this.autonTimer = autonTimer;
        this.intake = intake;
        this.hiveAim = hiveAim;
        this.shotControl = shotControl;
        this.jostleDrive = jostleDrive;
    }

    /**
     * Starts the intake pulling game pieces in. It keeps running, through the paths that follow,
     * until intakeOff() or intakeReverse(); it's turned off when the route ends. Does nothing
     * without an "intake" motor.
     */
    public void intakeOn() {
        intake.set(Intake.State.FORWARD);
    }

    /** Starts the intake pushing game pieces out; it keeps running like intakeOn(). */
    public void intakeReverse() {
        intake.set(Intake.State.REVERSE);
    }

    public void intakeOff() {
        intake.set(Intake.State.OFF);
    }

    /**
     * Starts the shooter spinning up to SHOOT_RPM with the gates closed, and returns right away.
     * It keeps running through the paths and actions that follow, so a later shoot() can open the
     * gates as soon as it starts. shoot() stops it when done; otherwise it's stopped when the
     * route ends.
     */
    public void warmUpShooter() {
        shotControl.warmUp(SHOOT_RPM);
    }

    /** Coasts the shooter down and closes the gates, e.g. after warmUpShooter() with no shot. */
    public void stopShooter() {
        shotControl.stop();
    }

    /**
     * Shoots the pollen shooter in two bursts, holding position meanwhile, with a jostle in
     * between to shake loose any balls stuck on the way to the shooter; the nectar gate stays
     * closed throughout:
     * <ol>
     *   <li>runs the shooter at SHOOT_RPM, opens the pollen gate once it's up to speed, and
     *       shoots for SHOOT_BURST_MILLIS, the gate cycling open and closed meanwhile (see
     *       ShotControl);</li>
     *   <li>stops the shooter and closes the gate, and jostles (see jostle());</li>
     *   <li>starts the shooter again -- still close to speed, so the gate reopens soon after --
     *       and shoots another SHOOT_BURST_MILLIS;</li>
     *   <li>stops the shooter and closes the gate.</li>
     * </ol>
     * If, after the first burst, there isn't time before SHOOT_CUTOFF_SECONDS for the jostle and a
     * full second burst, it skips the jostle and keeps shooting until the cutoff instead,
     * so a late shot spends its time shooting. Stops early once the auton clock reaches
     * SHOOT_CUTOFF_SECONDS, and returns right away if it's already past it. Being cut off, and
     * a gate opened by ShotControl's spin-up timeout rather than by the shooter's speed, are noted
     * in the end-of-run summary.
     *
     * With SHOOT_JOSTLE off, there's no stop or jostle between the bursts: the shot runs straight
     * through both, with the shooter running and the gate cycling.
     */
    public void shoot() {
        shoot(false);
    }

    /**
     * shoot(), also running the intake to feed balls to the shooter: it starts once the gate has
     * been open SHOT_INTAKE_DELAY_SECONDS -- counted from when it first opened -- and keeps
     * running through the rest of the shot, then it's turned off.
     */
    public void shootWithIntake() {
        shoot(true);
    }

    private void shoot(boolean withIntake) {
        intakeWhileShooting = withIntake;
        try {
            if (!shootBurst("shoot 1")) {
                return;
            }
            if (!SHOOT_JOSTLE) {
                shootBurst("shoot 2");
                return;
            }
            double secondsLeft = SHOOT_CUTOFF_SECONDS - autonTimer.seconds();
            if (secondsLeft < SHOOT_JOSTLE_SECONDS + SHOOT_BURST_MILLIS / 1000.0) {
                notes.add(String.format(Locale.US,
                        "no time to jostle: kept shooting to the %.0fs cutoff",
                        SHOOT_CUTOFF_SECONDS));
                while (canKeepShooting()) {
                    shotControl.update(true, SHOOT_RPM, ShooterMount.POLLEN);
                    startShotIntakeIfDue();
                    holdLoop.run("shoot 1: shooting until the cutoff");
                }
                return;
            }
            shotControl.stop();
            if (!canKeepShooting()) {
                return;
            }
            jostle();
            shootBurst("shoot 2");
        } finally {
            shotControl.stop();
            if (intakeWhileShooting) {
                intake.set(Intake.State.OFF);
            }
            intakeWhileShooting = false;
        }
    }

    /**
     * One burst of shoot(): spins up until the pollen gate opens, then shoots SHOOT_BURST_MILLIS.
     * Returns whether it ran its full time, rather than being cut off or stopped.
     */
    private boolean shootBurst(String name) {
        while (canKeepShooting() && !shotControl.hasOpened()) {
            shotControl.update(true, SHOOT_RPM, ShooterMount.POLLEN);
            holdLoop.run(String.format(Locale.US, "%s: spinning up, %.1fs",
                    name, shotControl.secondsShooting()));
        }
        if (shotControl.hasOpened() && shotControl.openedOnTimeout()) {
            notes.add(name + ": gate opened on spin-up timeout, not shooter speed");
        }
        ElapsedTime timer = new ElapsedTime();
        while (canKeepShooting() && timer.milliseconds() < SHOOT_BURST_MILLIS) {
            shotControl.update(true, SHOOT_RPM, ShooterMount.POLLEN);
            startShotIntakeIfDue();
            holdLoop.run(name + ": shooting");
        }
        boolean finished = timer.milliseconds() >= SHOOT_BURST_MILLIS;
        if (isActive.getAsBoolean() && !finished) {
            notes.add(String.format(Locale.US, "%s cut off at %.0fs%s", name,
                    SHOOT_CUTOFF_SECONDS,
                    shotControl.hasOpened() ? "" : " before the gate opened"));
        }
        return finished;
    }

    /** For shootWithIntake(): starts the intake once the gate has been open long enough. */
    private void startShotIntakeIfDue() {
        if (intakeWhileShooting
                && shotControl.secondsSinceOpened() >= SHOT_INTAKE_DELAY_SECONDS) {
            intake.set(Intake.State.FORWARD);
        }
    }

    /**
     * Strafes the robot hard to one side and back, very briefly -- away from the field's
     * mid-line first -- to shake loose balls stuck on the way to the shooter, then goes back to
     * holding position, which pulls it back to where it was. The strafe drives the wheels
     * directly, so for that moment nothing holds position or updates the telemetry.
     */
    public void jostle() {
        if (isActive.getAsBoolean()) {
            jostleDrive.run();
        }
    }

    /**
     * Shoots (see shoot()) only if our alliance's upright HIVE tags are in view -- the same ones
     * that turn the lights green (HiveAim.hasTarget()). If none are in view, holds position and
     * keeps looking, every loop, for up to TAG_LOOK_MILLIS, shooting as soon as they appear;
     * still none by then, and it skips the shot and stops the shooter, noting the skip in the
     * end-of-run summary. Without a Limelight there's nothing to
     * look with, so it shoots anyway, and notes that. Returns whether it shot.
     */
    public boolean shootIfTagsInView() {
        if (!hiveAim.hasCamera()) {
            notes.add("no Limelight, shot without looking for tags");
            shoot();
            return true;
        }
        ElapsedTime timer = new ElapsedTime();
        while (isActive.getAsBoolean() && !hiveAim.hasTarget()
                && timer.milliseconds() < TAG_LOOK_MILLIS) {
            holdLoop.run("look for tags");
        }
        if (!hiveAim.hasTarget()) {
            notes.add("skipped shot: no tags in view");
            shotControl.stop();
            return false;
        }
        shoot();
        return true;
    }

    private boolean canKeepShooting() {
        return isActive.getAsBoolean() && autonTimer.seconds() < SHOOT_CUTOFF_SECONDS;
    }

    /** Seconds on the auton clock, which starts when the route starts. */
    public double autonSeconds() {
        return autonTimer.seconds();
    }

    /**
     * Has the auton carry on with other's paths and afterPath() actions instead of this route's,
     * from the next path number on: called after path 6, it next drives other's path 7, then runs
     * other's afterPath(7), and so on to other's last path. Takes effect once the current
     * afterPath() actions finish. other's next path has to start where the robot is -- where the
     * path just driven ends -- or BiobuzzAuton doesn't switch, and says why in the end-of-run
     * summary.
     */
    public void switchToRoute(Route other) {
        routeSwitch = other;
    }

    /** The route switchToRoute() asked for, handed over once; null if none. */
    public Route takeRouteSwitch() {
        Route other = routeSwitch;
        routeSwitch = null;
        return other;
    }

    /**
     * Holds position until the auton clock reaches autonSeconds -- a time in the 30 s auton, not a
     * length of wait -- e.g. to stay clear of an alliance partner until they've moved on. Returns
     * right away if the clock is already past it.
     */
    public void waitUntilAutonSeconds(double autonSeconds) {
        String activity = String.format(Locale.US, "wait until %.1fs", autonSeconds);
        while (isActive.getAsBoolean() && autonTimer.seconds() < autonSeconds) {
            holdLoop.run(activity);
        }
    }

    public void waitMillis(long milliseconds) {
        String activity = "wait " + milliseconds + " ms";
        ElapsedTime timer = new ElapsedTime();
        while (isActive.getAsBoolean() && timer.milliseconds() < milliseconds) {
            holdLoop.run(activity);
        }
    }

    /**
     * Holds position until the robot has turned to the heading of the path it just finished. A
     * path can end with its turn unfinished, since Pedro Pathing ends it by position plus a short
     * timeout, so this is for a path that turns a lot over a short distance. Gives up after
     * timeoutMillis. Returns whether the heading got there; giving up is noted in the end-of-run
     * summary, along with how far off it was.
     */
    public boolean waitForHeadingMillis(long timeoutMillis) {
        boolean reached = runUntil("wait for heading", this::isHeadingReached, timeoutMillis);
        if (!reached) {
            notes.add(String.format(Locale.US, "%.1f° off",
                    Math.abs(holdHeadingErrorDeg.getAsDouble())));
        }
        return reached;
    }

    private boolean isHeadingReached() {
        double errorDeg = Math.abs(holdHeadingErrorDeg.getAsDouble());
        return errorDeg < HEADING_CLOSE_DEG
                || (errorDeg < HEADING_NEAR_DEG && hiveAim.isTurnStopped());
    }

    /**
     * Holds position until the up CELL is ready to shoot at: our alliance's upright HIVE tags in
     * view and not moving for a moment, so a CELL still swinging up after a HIVE TIP isn't shot
     * at (see HiveAim.isCellReady()). A CELL that's already up and still takes about half a
     * second. Gives up once the auton clock reaches untilAutonSeconds -- a time in the 30 s auton,
     * not a length of wait -- so there's still time left for the rest of the route, and returns
     * right away if there's no Limelight. Returns whether the CELL got ready; giving up, or
     * having no Limelight, is noted in the end-of-run summary.
     */
    public boolean waitForCellReady(double untilAutonSeconds) {
        return waitForCellReady(untilAutonSeconds, Double.POSITIVE_INFINITY);
    }

    /**
     * waitForCellReady(untilAutonSeconds), also starting the shooter's warm-up (see
     * warmUpShooter()) if the wait is still going once the auton clock reaches
     * warmUpAtAutonSeconds. A CELL ready earlier leaves the shooter as it was.
     */
    public boolean waitForCellReady(double untilAutonSeconds, double warmUpAtAutonSeconds) {
        if (!hiveAim.hasCamera()) {
            notes.add("skipped wait for CELL ready: no Limelight");
            return false;
        }
        long millisLeft = Math.round(untilAutonSeconds * 1000 - autonTimer.milliseconds());
        return runUntil(
                String.format(Locale.US, "wait for CELL ready (until %.1fs)", untilAutonSeconds),
                () -> {
                    if (autonTimer.seconds() >= warmUpAtAutonSeconds) {
                        shotControl.warmUp(SHOOT_RPM);
                    }
                    return hiveAim.isCellReady();
                },
                Math.max(0, millisLeft));
    }

    /**
     * Holds position until done returns true, giving up after timeoutMillis so a condition that
     * never comes true can't stall the auton. Returns whether done came true; a timeout is noted
     * in the end-of-run summary under description.
     */
    public boolean runUntil(String description, BooleanSupplier done, long timeoutMillis) {
        ElapsedTime timer = new ElapsedTime();
        while (isActive.getAsBoolean()) {
            if (done.getAsBoolean()) {
                return true;
            }
            if (timer.milliseconds() >= timeoutMillis) {
                notes.add("timed out: " + description);
                return false;
            }
            holdLoop.run(description);
        }
        return false;
    }

    /**
     * Runs one step's actions, catching anything they throw so a failed action is flagged instead
     * of ending the auton. Returns the step's part of the end-of-run summary -- how long it took,
     * any notes, or the failure -- or "" if it did nothing.
     */
    public String run(Runnable actions) {
        notes.clear();
        ElapsedTime timer = new ElapsedTime();
        String failure = null;
        try {
            actions.run();
        } catch (RuntimeException e) {
            failure = e.toString();
        }
        double seconds = timer.seconds();

        if (failure == null && notes.isEmpty() && seconds < 0.05) {
            return "";
        }
        StringBuilder result = new StringBuilder(String.format(Locale.US, "%.1fs", seconds));
        for (String note : notes) {
            result.append(", ").append(note);
        }
        if (failure != null) {
            result.append(", FAILED: ").append(failure);
        }
        return result.toString();
    }
}
