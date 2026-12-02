package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.teamcode.util.ServoTuning;

/**
 * The flower plower's two servos, which both turn the one horizontal bar and so always move
 * together, between UP and DOWN. Nothing moves them until up() or down() is first called, so
 * they're left alone during INIT. They're optional hardware, like the rest of the servos.
 */
public class FlowerPlower {
    // Whether up() and down() move the servos. Off, they do nothing -- the servos aren't moved at
    // Start or by the plow button, and are left unpowered -- and only the tuning nudges move them.
    public static final boolean MOVES_ENABLED = false;
    // Servo positions, 0 to 1. The servos are mounted as mirror images, so each has its own pair.
    private static final double SERVO1_UP = 0.5;
    private static final double SERVO1_DOWN = 0.06;
    private static final double SERVO2_UP = 0.11;
    private static final double SERVO2_DOWN = 0.55;
    // Tuning moves a servo this much a press, and telemetry shows its position to match
    private static final double TUNING_STEP = 0.01;
    private static final int TUNING_DECIMALS = 2;

    private final Servo servo1;
    private final Servo servo2;
    // "up" or "down" once moved there, for telemetry; null before the first move
    private String state = null;

    public FlowerPlower(HardwareMap hardwareMap) {
        servo1 = hardwareMap.tryGet(Servo.class, "flowerPlower1");
        servo2 = hardwareMap.tryGet(Servo.class, "flowerPlower2");
    }

    public void up() {
        if (!MOVES_ENABLED) {
            return;
        }
        moveTo(SERVO1_UP, SERVO2_UP);
        state = "up";
    }

    public void down() {
        if (!MOVES_ENABLED) {
            return;
        }
        moveTo(SERVO1_DOWN, SERVO2_DOWN);
        state = "down";
    }

    private void moveTo(double servo1Position, double servo2Position) {
        if (servo1 != null) {
            servo1.setPosition(servo1Position);
        }
        if (servo2 != null) {
            servo2.setPosition(servo2Position);
        }
    }

    /**
     * Moves flowerPlower1 a step (see ServoTuning.nudge()), for finding the values to put in the
     * constants. It stays there until the next up() or down().
     */
    public void nudgeServo1(boolean upPressed, boolean downPressed) {
        ServoTuning.nudge(servo1, TUNING_STEP, upPressed, downPressed);
    }

    /** Moves flowerPlower2 a step, the same way as nudgeServo1(). */
    public void nudgeServo2(boolean upPressed, boolean downPressed) {
        ServoTuning.nudge(servo2, TUNING_STEP, upPressed, downPressed);
    }

    /**
     * Which way it was last moved and where each servo was sent, for telemetry, e.g.
     * "up: 1 at 0.50, 2 at 0.12".
     */
    public String describe() {
        String moved = !MOVES_ENABLED ? "up/down off"
                : state == null ? "not moved yet" : state;
        return moved
                + ": 1 at " + ServoTuning.describe(servo1, TUNING_DECIMALS)
                + ", 2 at " + ServoTuning.describe(servo2, TUNING_DECIMALS);
    }

    /** Which servos were found, for the init screen. */
    public String describeFound() {
        int found = (servo1 != null ? 1 : 0) + (servo2 != null ? 1 : 0);
        String status = found == 0 ? "not found" : found == 2 ? "found" : "1 of 2 found";
        return status + (MOVES_ENABLED ? " -- goes UP at Start" : " -- up/down off, tuning only");
    }
}
