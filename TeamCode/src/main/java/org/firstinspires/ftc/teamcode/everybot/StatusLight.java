package org.firstinspires.ftc.teamcode.everybot;

import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * REV Digital LED Indicator (REV-31-2010): OFF, RED, GREEN, or AMBER (both on).
 *
 * Robot configuration: two Digital Devices on the same digital port,
 *   "green" on the even channel (e.g. 0) and "red" on the odd channel (e.g. 1).
 */
public class StatusLight {

    public enum Color { OFF, RED, GREEN, AMBER }

    public static String RED_CHANNEL_NAME   = "red";
    public static String GREEN_CHANNEL_NAME = "green";

    private final DigitalChannel redLed, greenLed;
    private Color current = null;

    public StatusLight(HardwareMap hardwareMap) {
        redLed   = hardwareMap.get(DigitalChannel.class, RED_CHANNEL_NAME);
        greenLed = hardwareMap.get(DigitalChannel.class, GREEN_CHANNEL_NAME);
        redLed.setMode(DigitalChannel.Mode.OUTPUT);
        greenLed.setMode(DigitalChannel.Mode.OUTPUT);
        set(Color.OFF);
    }

    public Color get() {
        return current;
    }

    public void set(Color color) {
        if (color == current) return;   // only talk to hardware when it changes
        current = color;

        // Active LOW: setState(false) turns that LED on.
        boolean redOn   = (color == Color.RED   || color == Color.AMBER);
        boolean greenOn = (color == Color.GREEN || color == Color.AMBER);
        redLed.setState(!redOn);
        greenLed.setState(!greenOn);
    }
}
