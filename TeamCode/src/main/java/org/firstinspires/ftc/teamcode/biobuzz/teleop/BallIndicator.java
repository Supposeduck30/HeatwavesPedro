package org.firstinspires.ftc.teamcode.biobuzz.teleop;

import static org.firstinspires.ftc.teamcode.biobuzz.teleop.BioBuzzConfig.*;

import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * Distance sensor ("distance") + goBILDA RGB Indicator Light ("RGB", configured as a Servo).
 * Something closer than DISTANCE_DETECT_CM for DISTANCE_HOLD_SEC straight = light goes green, otherwise off.
 *
 * Either device missing from the config = that part just does nothing (no crash); telemetry says NOT FOUND.
 * Call {@link #update()} once per loop and {@link #addTelemetry(Telemetry)} before telemetry.update().
 */
public final class BallIndicator {
    private final DistanceSensor sensor;
    private final Servo light;
    private final WriteCache lightCache = new WriteCache(0);

    // Written by the reader thread, read by the OpMode loop.
    private volatile double distanceCm = Double.NaN;
    private volatile long readCount = 0;
    private volatile double lastReadMs = Double.NaN, maxReadMs = 0;
    /** Last time the OpMode called update(); the reader thread quits when this goes stale (OpMode stopped). */
    private volatile long lastUpdateNanos = 0;
    private Thread reader;

    private long detectedSinceNanos = -1; // -1 = nothing in front right now
    private boolean green = false;

    public BallIndicator(HardwareMap hardwareMap) {
        sensor = tryGet(hardwareMap, DistanceSensor.class, DISTANCE_SENSOR);
        light  = tryGet(hardwareMap, Servo.class, RGB_LIGHT);
        setLight(RGB_IDLE); // red right away in init = light is powered + configured
    }

    /**
     * Never touches the sensor: the I2C read (slow, and can block for a long time) runs on a background thread, so
     * the OpMode loop only picks up the latest value. Only the light write happens here, and only when it changes.
     */
    public void update() {
        long now = System.nanoTime();
        lastUpdateNanos = now;
        if (sensor == null) return;
        if (reader == null || !reader.isAlive()) startReader();

        double d = distanceCm;
        if (d < DISTANCE_DETECT_CM) {
            if (detectedSinceNanos < 0) detectedSinceNanos = now;
            green = (now - detectedSinceNanos) / 1e9 >= DISTANCE_HOLD_SEC;
        } else {
            detectedSinceNanos = -1;
            green = false;
        }
        setLight(green ? RGB_GREEN : RGB_IDLE);
    }

    private void startReader() {
        reader = new Thread(() -> {
            // Quits by itself ~1 s after the OpMode stops calling update() (OpMode ended), so no stop() is needed.
            while (System.nanoTime() - lastUpdateNanos < 1_000_000_000L && !Thread.currentThread().isInterrupted()) {
                long t0 = System.nanoTime();
                try {
                    distanceCm = sensor.getDistance(DistanceUnit.CM);
                } catch (Exception e) {
                    distanceCm = Double.NaN;
                }
                double ms = (System.nanoTime() - t0) / 1e6;
                lastReadMs = ms;
                if (ms > maxReadMs) maxReadMs = ms;
                readCount++;
                try {
                    Thread.sleep((long) DISTANCE_READ_INTERVAL_MS);
                } catch (InterruptedException e) {
                    return;
                }
            }
        }, "BallIndicator distance reader");
        reader.setDaemon(true);
        reader.start();
    }

    /** True once something has been in front of the sensor for DISTANCE_HOLD_SEC. */
    public boolean isDetected() {
        return green;
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Distance sensor", sensor == null ? "NOT FOUND \"" + DISTANCE_SENSOR + "\""
                : String.format("%.1f cm%s", distanceCm, green ? "  -> GREEN" : ""));
        // Should be a few ms. Hundreds of ms = the sensor isn't answering (wiring / wrong I2C port / wrong config type).
        if (sensor != null) telemetry.addData("Distance read time (ms)", "%.1f  (max %.1f, %d reads)",
                lastReadMs, maxReadMs, readCount);
        if (light == null) telemetry.addData("RGB light", "NOT FOUND \"" + RGB_LIGHT + "\" (add it as a Servo)");
    }

    private void setLight(double pos) {
        if (light != null && lightCache.changed(pos)) light.setPosition(pos);
    }

    private static <T> T tryGet(HardwareMap hardwareMap, Class<T> type, String name) {
        try {
            return hardwareMap.tryGet(type, name);
        } catch (Exception e) {
            return null;
        }
    }
}
