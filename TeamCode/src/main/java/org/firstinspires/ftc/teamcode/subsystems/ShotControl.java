package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.Locale;

/**
 * Runs the shooter and the gates together, the same way in teleop and auton. A shot fires one
 * shooter, opening just its gate, or both, opening both gates. While shooting, the shooter runs at
 * the requested speed and the gates stay closed until the first of:
 * <ul>
 *   <li>the shooter reaching the requested speed;</li>
 *   <li>NEAR_SPEED_WAIT_SECONDS after it first reached NEAR_SPEED_FRACTION of it, since the speed
 *       can level off just short of its target -- this wait isn't restarted if the speed dips
 *       back below;</li>
 *   <li>SPIN_UP_TIMEOUT_SECONDS after shooting started.</li>
 * </ul>
 * From then until shooting stops, the gates cycle: open GATE_OPEN_SECONDS, closed
 * GATE_CLOSED_SECONDS, and again. If the speed drops below NEAR_SPEED_FRACTION of the target --
 * as balls going through slow it -- the gates close and wait for it to come back up to that, then
 * the cycle starts over, open first. (Gates opened by the timeout skip that check, since the
 * speed reading is what didn't get there.) While not shooting, the shooter coasts and the gates
 * are closed.
 */
public class ShotControl {
    public static final double NEAR_SPEED_FRACTION = 0.95;
    public static final double NEAR_SPEED_WAIT_SECONDS = 0.25;
    // Opens the gates anyway after this long, so a shooter that never gets up to speed (or a
    // missing encoder reading) can't keep them shut
    public static final double SPIN_UP_TIMEOUT_SECONDS = 3;
    // Once open, the gates cycle: open this long, then closed this long, and again
    public static final double GATE_OPEN_SECONDS = 1.5;
    public static final double GATE_CLOSED_SECONDS = 0.5;

    private final Shooter shooter;
    private final ShooterGates gates;
    private final ElapsedTime shootingTimer = new ElapsedTime();
    private boolean shooting = false;
    // Which shooter the current shot fires, or null for both
    private ShooterMount shotShooter = null;
    // When the current shot first reached NEAR_SPEED_FRACTION of its speed (NaN if it hasn't)
    private double nearSpeedSeconds = Double.NaN;
    // For telemetry while tuning: the speed the latest shot started from (NaN before the first),
    // the fastest it got, and when and why its gates opened (NaN and null if they haven't yet)
    private double startRpm = Double.NaN;
    private double peakRpm = 0;
    private double openSeconds = Double.NaN;
    private String openReason = null;
    // Once the gates have opened: when the current open-and-closed cycle started, whether they're
    // closed waiting for the speed to come back up, and how many times that's happened
    private double cycleStartSeconds = Double.NaN;
    private boolean waitingForSpeed = false;
    private int speedWaits = 0;

    public ShotControl(Shooter shooter, ShooterGates gates) {
        this.shooter = shooter;
        this.gates = gates;
    }

    /**
     * Shoots while shoot is true, at rpm, and stops when it's false; call once per loop. which is
     * the shooter to fire, whose gate opens, or null for both. Shooting starts its spin-up clock,
     * and settles which shooter it fires, on the first call with shoot true; stop() before
     * switching to the other shooter.
     */
    public void update(boolean shoot, double rpm, ShooterMount which) {
        if (!shoot) {
            stop();
            return;
        }
        if (!shooting) {
            shooting = true;
            shotShooter = which;
            shootingTimer.reset();
            startRpm = shooter.getRpm();
            peakRpm = startRpm;
            nearSpeedSeconds = Double.NaN;
            openSeconds = Double.NaN;
            openReason = null;
            waitingForSpeed = false;
            speedWaits = 0;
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
        if (openReason == null) {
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
            cycleStartSeconds = seconds;
        }
        if (!openedOnTimeout()) {
            boolean inRange = currentRpm >= NEAR_SPEED_FRACTION * rpm;
            if (!inRange && !waitingForSpeed) {
                waitingForSpeed = true;
                speedWaits++;
            } else if (inRange && waitingForSpeed) {
                waitingForSpeed = false;
                cycleStartSeconds = seconds;
            }
        }
        if (waitingForSpeed) {
            setShotGatesOpen(false);
            return;
        }
        double inCycle = (seconds - cycleStartSeconds) % (GATE_OPEN_SECONDS + GATE_CLOSED_SECONDS);
        setShotGatesOpen(inCycle < GATE_OPEN_SECONDS);
    }

    /** Opens or closes the gate of the shooter the current shot fires, or both gates for both. */
    private void setShotGatesOpen(boolean open) {
        if (shotShooter != ShooterMount.NECTAR) {
            gates.pollen.setOpen(open);
        }
        if (shotShooter != ShooterMount.POLLEN) {
            gates.nectar.setOpen(open);
        }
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

    /**
     * Whether the current shot's gates have opened, by speed or timeout, and so are cycling open
     * and closed; false while not shooting.
     */
    public boolean hasOpened() {
        return shooting && openReason != null;
    }

    /**
     * How the latest shot's spin-up went, for tuning the shooter's speed control: how long until
     * the gates opened and why, e.g. "gates open at 1.42 s (at speed) from 0 RPM, peak 3870 RPM",
     * and how often they've closed since to wait for the speed to come back up.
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
        String waits = speedWaits == 0 ? ""
                : String.format(Locale.US, ", %d wait%s for speed%s", speedWaits,
                        speedWaits == 1 ? "" : "s",
                        shooting && waitingForSpeed ? " (waiting)" : "");
        return String.format(Locale.US, "%s from %.0f RPM, peak %.0f RPM%s",
                time, startRpm, peakRpm, waits);
    }

    /** Seconds since the current shot's gates first opened; NaN until they have. */
    public double secondsSinceOpened() {
        return hasOpened() ? shootingTimer.seconds() - openSeconds : Double.NaN;
    }

    /** Seconds since shooting started, or 0 while not shooting. */
    public double secondsShooting() {
        return shooting ? shootingTimer.seconds() : 0;
    }
}
