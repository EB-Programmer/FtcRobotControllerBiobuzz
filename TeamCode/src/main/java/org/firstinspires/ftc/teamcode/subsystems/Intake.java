package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * The intake motor. It's optional hardware: if no motor named "intake" is configured, every
 * method quietly does nothing and isPresent() is false, so OpModes still run without it.
 */
public class Intake {
    public static final String HARDWARE_NAME = "intake";
    // Motor power while running, either way; teleop can change it with setPower()
    public static final double DEFAULT_POWER = 0.7;

    public enum State { OFF, FORWARD, REVERSE }

    private final DcMotor motor;
    private State state = State.OFF;
    private double power = DEFAULT_POWER;

    public Intake(HardwareMap hardwareMap) {
        motor = hardwareMap.tryGet(DcMotor.class, HARDWARE_NAME);
        if (motor != null) {
            // Intake.State.FORWARD should pull game pieces in. If it pushes them out instead,
            // change this to FORWARD.
            motor.setDirection(DcMotor.Direction.REVERSE);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }
    }

    public boolean isPresent() {
        return motor != null;
    }

    public State getState() {
        return state;
    }

    public double getPower() {
        return power;
    }

    /** Sets the power used while running, from 0 to 1, taking effect at once if it's running. */
    public void setPower(double newPower) {
        power = newPower;
        set(state);
    }

    public void set(State newState) {
        state = newState;
        if (motor == null) {
            return;
        }
        switch (newState) {
            case FORWARD: motor.setPower(power); break;
            case REVERSE: motor.setPower(-power); break;
            default: motor.setPower(0); break;
        }
    }
}
