package org.firstinspires.ftc.teamcode.biobuzz.teleop;

import static org.firstinspires.ftc.teamcode.biobuzz.teleop.BioBuzzConfig.*;

import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * goBILDA Laser Distance Sensor (DIGITAL port, "Digital Device" named DISTANCE_SENSOR) + goBILDA RGB Indicator Light
 * (Servo named RGB_LIGHT). The sensor sits where the 4th ball ends up, so "ball seen" = robot full.
 *
 * Ball seen for DISTANCE_HOLD_SEC straight = green (flashing at RGB_FLASH_HZ, or solid if 0), otherwise RGB_IDLE.
 * A "no ball" shorter than DISTANCE_DROPOUT_SEC is ignored (ball wobbling at the edge of the beam).
 * The detect distance is set with the sensor's own potentiometer.
 *
 * Either device missing from the config = that part does nothing (no crash); telemetry says NOT FOUND.
 * Call {@link #update()} once per loop and {@link #addTelemetry(Telemetry)} before telemetry.update().
 */
public final class BallIndicator {
    /** Digital output level that means "ball there". If the light acts backwards, flip this. TUNE */
    private static final boolean DETECTED_WHEN_HIGH = true;

    private final DigitalChannel sensor;
    private final Servo light;
    private final WriteCache lightCache = new WriteCache(-1);


    private boolean raw = false;          // last sensor read, already converted to "ball there"
    private long seenSinceNanos = -1;     // start of the current (dropout-filtered) detection, -1 = none
    private long lastSeenNanos = -1;      // last time the raw sensor said "ball there"
    private boolean full = false;

    public BallIndicator(HardwareMap hardwareMap) {
        DigitalChannel s = null;
        try {
            s = hardwareMap.tryGet(DigitalChannel.class, DISTANCE_SENSOR);
            if (s != null) s.setMode(DigitalChannel.Mode.INPUT);
        } catch (Exception e) {
            s = null;
        }
        sensor = s;

        Servo l = null;
        try {
            l = hardwareMap.tryGet(Servo.class, RGB_LIGHT);
        } catch (Exception e) {
            l = null;
        }
        light = l;

        setLight(RGB_IDLE);
    }

    public void update() {
        if (sensor == null) {
            setLight(RGB_IDLE);
            return;
        }
        long now = System.nanoTime();
        try {
            raw = sensor.getState() == DETECTED_WHEN_HIGH;
        } catch (Exception e) {
            raw = false;
        }

        if (raw) {
            lastSeenNanos = now;
            if (seenSinceNanos < 0) seenSinceNanos = now;
        } else if (seenSinceNanos >= 0 && (now - lastSeenNanos) / 1e9 >= DISTANCE_DROPOUT_SEC) {
            seenSinceNanos = -1; // gone long enough to count as "the ball left"
        }

        full = seenSinceNanos >= 0 && (now - seenSinceNanos) / 1e9 >= DISTANCE_HOLD_SEC;

        double pos;
        if (!full) {
            pos = RGB_IDLE;
        } else if (RGB_FLASH_HZ > 0) {
            double t = (now - seenSinceNanos) / 1e9;
            pos = ((long) (t * RGB_FLASH_HZ * 2) % 2 == 0) ? RGB_GREEN : RGB_OFF;
        } else {
            pos = RGB_GREEN;
        }
        setLight(pos);
    }

    /** True once the 4th ball has been seen for DISTANCE_HOLD_SEC. */
    public boolean isFull() {
        return full;
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Ball sensor", sensor == null
                ? "NOT FOUND \"" + DISTANCE_SENSOR + "\" (Digital Device on a digital port)"
                : (raw ? "BALL" : "empty") + (full ? "  -> FULL (green)" : ""));
        if (light == null) telemetry.addData("RGB light", "NOT FOUND \"" + RGB_LIGHT + "\" (add it as a Servo)");
    }

    /** Turns the light off when the OpMode ends. */
    public void stop() {
        try {
            if (light != null) light.setPosition(RGB_OFF);
        } catch (Exception e) {
            // nothing to do
        }
    }

    private void setLight(double pos) {
        if (light != null && lightCache.changed(pos)) light.setPosition(pos);
    }
}
