package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

import java.util.Locale;

/**
 * The two servos that gate balls into the shooter. Each gate is always either closed, which holds
 * balls back and is where both start, or open, which lets them through. They're optional
 * hardware: either one, or both, can be left unconfigured, and the rest still work.
 */
public class ShooterGates {
    // Servo positions, 0 to 1. The servos are goBILDA 2000 Series Dual Mode servos in servo mode
    // -- the pollen gate's a Torque one (2000-0025-0002), the nectar gate's a Super Speed one --
    // which travel 300° over a 500-2500 µs pulse; the SDK's default range of 600-2400 µs makes 0
    // to 1 cover about 270°, about 2.7° per 0.01. Each gate has its own
    // pair, since two servos mounted as mirror images usually need different positions. NaN means
    // not measured yet: a gate doesn't move its servo toward a NaN position, so an unmeasured
    // value can't drive a gate into the frame.
    private static final double POLLEN_CLOSED = Double.NaN;
    private static final double POLLEN_OPEN = Double.NaN;
    private static final double NECTAR_CLOSED = Double.NaN;
    private static final double NECTAR_OPEN = Double.NaN;

    // The gate in front of each shooter (see ShooterMount)
    public final Gate pollen;
    public final Gate nectar;

    /** Finds the servos and closes both gates, so they're closed from init on. */
    public ShooterGates(HardwareMap hardwareMap) {
        pollen = new Gate(hardwareMap, "shooterGatePollen", POLLEN_CLOSED, POLLEN_OPEN);
        nectar = new Gate(hardwareMap, "shooterGateNectar", NECTAR_CLOSED, NECTAR_OPEN);
    }

    public void openAll() {
        pollen.open();
        nectar.open();
    }

    public void closeAll() {
        pollen.close();
        nectar.close();
    }

    /** Whether the gates are open; they open and close together (see ShotControl). */
    public boolean isOpen() {
        return pollen.isOpen() || nectar.isOpen();
    }

    /** Which gates were found and whether they can move, for the init screen. */
    public String describeStatus() {
        int found = (pollen.isPresent() ? 1 : 0) + (nectar.isPresent() ? 1 : 0);
        if (found == 0) {
            return "not found -- gates won't move";
        }
        String status = found == 2 ? "found" : "1 of 2 found";
        boolean unmeasured = (pollen.isPresent() && !pollen.hasPositions())
                || (nectar.isPresent() && !nectar.hasPositions());
        return unmeasured ? status + " -- positions not set, won't move" : status;
    }

    /** One gate's servo. Without the servo configured, every method quietly does nothing. */
    public static class Gate {
        private final Servo servo;
        private final double closedPosition;
        private final double openPosition;
        private boolean open = false;

        private Gate(HardwareMap hardwareMap, String hardwareName,
                     double closedPosition, double openPosition) {
            servo = hardwareMap.tryGet(Servo.class, hardwareName);
            this.closedPosition = closedPosition;
            this.openPosition = openPosition;
            moveServo();
        }

        public boolean isPresent() {
            return servo != null;
        }

        /** Whether both positions are set, so the gate can move both ways. */
        public boolean hasPositions() {
            return !Double.isNaN(closedPosition) && !Double.isNaN(openPosition);
        }

        public boolean isOpen() {
            return open;
        }

        /** The position for the state the gate is in, open or closed; NaN if not set. */
        public double getPosition() {
            return open ? openPosition : closedPosition;
        }

        /**
         * The position the servo was last told to go to, for telemetry, e.g. "0.50": servos don't
         * report where they actually are. "no signal" when it isn't being sent a position, and
         * "not found" without a servo.
         */
        public String describeServo() {
            if (servo == null) {
                return "not found";
            }
            double position = getServoPosition();
            return Double.isNaN(position)
                    ? "no signal" : String.format(Locale.US, "%.2f", position);
        }

        /**
         * The position the servo was last told to go to; NaN without a servo or while it isn't
         * being sent a position.
         */
        public double getServoPosition() {
            if (servo == null
                    || (servo instanceof PwmControl && !((PwmControl) servo).isPwmEnabled())) {
                return Double.NaN;
            }
            return servo.getPosition();
        }

        /**
         * Sends the servo straight to position, without changing the open and closed positions,
         * for finding the values to put in the constants. It stays there until the gate next
         * opens or closes.
         */
        public void moveServoTo(double position) {
            if (servo != null) {
                servo.setPosition(position);
            }
        }

        public void open() {
            setOpen(true);
        }

        public void close() {
            setOpen(false);
        }

        /** Opens or closes the gate. Safe to call every loop; it only moves on a change. */
        public void setOpen(boolean newOpen) {
            if (newOpen == open) {
                return;
            }
            open = newOpen;
            moveServo();
        }

        private void moveServo() {
            double position = getPosition();
            if (servo != null && !Double.isNaN(position)) {
                servo.setPosition(position);
            }
        }
    }
}
