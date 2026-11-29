package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import java.util.ArrayList;
import java.util.List;

/**
 * The flower plower's two servos, which move the one appendage together. Nothing moves them yet:
 * they're only looked up, and never sent a position, so the init screen can show whether they're
 * configured. They're optional hardware, like the rest of the servos.
 */
public class FlowerPlower {
    private static final String[] HARDWARE_NAMES = {"flowerPlower1", "flowerPlower2"};

    private final List<Servo> servos = new ArrayList<>();

    public FlowerPlower(HardwareMap hardwareMap) {
        for (String name : HARDWARE_NAMES) {
            Servo servo = hardwareMap.tryGet(Servo.class, name);
            if (servo != null) {
                servos.add(servo);
            }
        }
    }

    /** Which servos were found, for the init screen. */
    public String describeFound() {
        String found = servos.isEmpty() ? "not found"
                : servos.size() == HARDWARE_NAMES.length ? "found"
                : servos.size() + " of " + HARDWARE_NAMES.length + " found";
        return found + " -- not used yet";
    }
}
