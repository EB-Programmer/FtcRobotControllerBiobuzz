package org.firstinspires.ftc.teamcode.util;

import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

import java.util.Locale;

/**
 * Moving a servo a step at a time from the gamepad, and showing where it was sent, for finding the
 * position values to put in a subsystem's constants. Servos don't report where they actually are,
 * so "where it was sent" is the last position the code told it to go to. A null servo (not in the
 * robot configuration) is skipped.
 */
public final class ServoTuning {
    // Where a servo not yet sent a position goes on the first nudge
    private static final double FIRST_POSITION = 0.5;

    private ServoTuning() {
    }

    /** The position the servo was last sent; NaN if it's null or not being sent a position. */
    public static double sentPosition(Servo servo) {
        if (servo == null
                || (servo instanceof PwmControl && !((PwmControl) servo).isPwmEnabled())) {
            return Double.NaN;
        }
        return servo.getPosition();
    }

    /**
     * Where the servo was sent, for telemetry, to the given number of decimal places: e.g. "0.455",
     * "no signal", or "not found".
     */
    public static String describe(Servo servo, int decimals) {
        if (servo == null) {
            return "not found";
        }
        double position = sentPosition(servo);
        return Double.isNaN(position)
                ? "no signal" : String.format(Locale.US, "%." + decimals + "f", position);
    }

    /**
     * Moves the servo up or down step, or to FIRST_POSITION if it hasn't been sent a position yet.
     * Does nothing unless one of the presses is true. A very small step, like 0.001 (about 0.27°
     * on a servo whose 0 to 1 covers 270°), can be too small for the servo to respond to; it moves
     * once a few have added up.
     */
    public static void nudge(Servo servo, double step, boolean upPressed, boolean downPressed) {
        if (servo == null || !(upPressed || downPressed)) {
            return;
        }
        double position = sentPosition(servo);
        servo.setPosition(Double.isNaN(position)
                ? FIRST_POSITION
                : Utils.tuneConstant(position, upPressed, downPressed, step, 1.0));
    }
}
