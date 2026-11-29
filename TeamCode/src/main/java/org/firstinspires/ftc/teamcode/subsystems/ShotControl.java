package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.Locale;

/**
 * Runs the shooter and both gates together, the same way in teleop and auton, so every shot fires
 * both shooters. While shooting, the shooter runs at the requested speed and the gates stay
 * closed until the first of:
 * <ul>
 *   <li>the shooter reaching the requested speed;</li>
 *   <li>NEAR_SPEED_WAIT_SECONDS after it first reached NEAR_SPEED_FRACTION of it, since the speed
 *       can level off just short of its target -- this wait isn't restarted if the speed dips
 *       back below;</li>
 *   <li>SPIN_UP_TIMEOUT_SECONDS after shooting started.</li>
 * </ul>
 * Then the gates open and stay open until shooting stops. While not shooting, the shooter coasts
 * and the gates are closed.
 */
public class ShotControl {
    public static final double NEAR_SPEED_FRACTION = 0.95;
    public static final double NEAR_SPEED_WAIT_SECONDS = 0.25;
    // Opens the gates anyway after this long, so a shooter that never gets up to speed (or a
    // missing encoder reading) can't keep them shut
    public static final double SPIN_UP_TIMEOUT_SECONDS = 3;

    private final Shooter shooter;
    private final ShooterGates gates;
    private final ElapsedTime shootingTimer = new ElapsedTime();
    private boolean shooting = false;
    // When the current shot first reached NEAR_SPEED_FRACTION of its speed (NaN if it hasn't)
    private double nearSpeedSeconds = Double.NaN;
    // For telemetry while tuning: the speed the latest shot started from (NaN before the first),
    // the fastest it got, and when and why its gates opened (NaN and null if they haven't yet)
    private double startRpm = Double.NaN;
    private double peakRpm = 0;
    private double openSeconds = Double.NaN;
    private String openReason = null;

    public ShotControl(Shooter shooter, ShooterGates gates) {
        this.shooter = shooter;
        this.gates = gates;
    }

    /**
     * Shoots while shoot is true, at rpm, and stops when it's false; call once per loop. Shooting
     * starts its spin-up clock on the first call with shoot true.
     */
    public void update(boolean shoot, double rpm) {
        if (!shoot) {
            stop();
            return;
        }
        if (!shooting) {
            shooting = true;
            shootingTimer.reset();
            startRpm = shooter.getRpm();
            peakRpm = startRpm;
            nearSpeedSeconds = Double.NaN;
            openSeconds = Double.NaN;
            openReason = null;
        }
        shooter.setRpm(rpm);
        double currentRpm = shooter.getRpm();
        peakRpm = Math.max(peakRpm, currentRpm);
        double seconds = shootingTimer.seconds();
        // A speed of 0 or less leaves the shooter stopped, which never counts as up to speed
        boolean atSpeed = rpm > 0 && currentRpm >= rpm;
        if (rpm > 0 && currentRpm >= NEAR_SPEED_FRACTION * rpm && Double.isNaN(nearSpeedSeconds)) {
            nearSpeedSeconds = seconds;
        }
        if (openReason != null) {
            return;
        }
        if (atSpeed) {
            openReason = "at speed";
        } else if (seconds - nearSpeedSeconds >= NEAR_SPEED_WAIT_SECONDS) {
            openReason = String.format(Locale.US, "%.0f%% + %.0f ms",
                    NEAR_SPEED_FRACTION * 100, NEAR_SPEED_WAIT_SECONDS * 1000);
        } else if (seconds >= SPIN_UP_TIMEOUT_SECONDS) {
            openReason = "timeout";
        } else {
            return;
        }
        openSeconds = seconds;
        gates.openAll();
    }

    /** Whether the current or latest shot's gates opened on SPIN_UP_TIMEOUT_SECONDS. */
    public boolean openedOnTimeout() {
        return "timeout".equals(openReason);
    }

    /**
     * Runs the shooter at rpm with the gates closed, so a shot that follows starts already up to
     * speed. It keeps running, with no further calls, until update() or stop(). Not shooting:
     * the spin-up clock starts at the next update(shoot = true).
     */
    public void warmUp(double rpm) {
        shooting = false;
        shooter.setRpm(rpm);
        gates.closeAll();
    }

    /** Coasts the shooter down and closes the gates. */
    public void stop() {
        shooting = false;
        shooter.setRpm(0);
        gates.closeAll();
    }

    public boolean isGateOpen() {
        return gates.isOpen();
    }

    /**
     * How the latest shot's spin-up went, for tuning the shooter's speed control: how long until
     * the gates opened and why, e.g. "gates open at 1.42 s (at speed) from 0 RPM, peak 3870 RPM".
     */
    public String describeSpinUp() {
        if (Double.isNaN(startRpm)) {
            return "no shot yet -- hold the trigger to measure";
        }
        String time;
        if (openReason != null) {
            time = String.format(Locale.US, "gates open at %.2f s (%s)", openSeconds, openReason);
        } else if (shooting) {
            time = String.format(Locale.US, "%.1f s so far", shootingTimer.seconds());
        } else {
            time = "stopped before the gates opened";
        }
        return String.format(Locale.US, "%s from %.0f RPM, peak %.0f RPM",
                time, startRpm, peakRpm);
    }

    /** Seconds since shooting started, or 0 while not shooting. */
    public double secondsShooting() {
        return shooting ? shootingTimer.seconds() : 0;
    }
}
