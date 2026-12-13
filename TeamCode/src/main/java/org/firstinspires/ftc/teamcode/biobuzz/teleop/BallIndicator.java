package org.firstinspires.ftc.teamcode.biobuzz.teleop;

import static org.firstinspires.ftc.teamcode.biobuzz.teleop.BioBuzzConfig.*;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * "Robot is full" light: the goBILDA Laser Distance Sensor (3124-0001-0001, DISTANCE_SENSOR) placed where the LAST (4th)
 * ball sits, and the goBILDA RGB light (RGB_LIGHT, configured as a Servo).
 *
 *   no ball                                         -> RGB_IDLE (red)
 *   ball seen for at least DISTANCE_HOLD_SEC (full) -> FLASHES RGB_GREEN / off at RGB_FLASH_HZ (0 = solid green)
 *
 * The goBILDA sensor is NOT an I2C sensor. Two ways to wire it, picked by the robot config (this class tries both):
 *   DIGITAL (recommended): hub DIGITAL port, configured as "Digital Device". The sensor does the detecting itself: its
 *     potentiometer sets the trigger distance (about 25 mm fully counterclockwise up to about 264 mm), the signal goes
 *     HIGH when something is closer than that, and the sensor's own LED turns green. DISTANCE_DETECT_CM is not used.
 *   ANALOG: potentiometer turned fully CLOCKWISE (its LED is blue), hub ANALOG port, configured as "Analog Input".
 *     0-3.3 V = 0-1000 mm (goBILDA's example), "ball" = closer than DISTANCE_DETECT_CM.
 * Both are read with the hub's bulk read (no I2C), so no background thread is needed. If the sensor or the light is
 * missing from the config, it does nothing and says so in telemetry (the teleop keeps running).
 */
public class BallIndicator {

    private DigitalChannel digital;
    private AnalogInput analog;
    private Servo light;
    private String problem = null;      // null = both found

    private boolean detected = false;
    private double analogCm = Double.NaN;
    private long detectedSinceNs = -1;  // when the current detection started (-1 = nothing there)
    private long lastDetectedNs = -1;   // last loop it was detected
    private boolean full = false;
    private double lastLightPos = Double.NaN;

    public BallIndicator(HardwareMap hardwareMap) {
        try {
            digital = hardwareMap.get(DigitalChannel.class, DISTANCE_SENSOR);
            digital.setMode(DigitalChannel.Mode.INPUT);
        } catch (Exception e) {
            digital = null;
            try {
                analog = hardwareMap.get(AnalogInput.class, DISTANCE_SENSOR);
            } catch (Exception e2) {
                problem = "no sensor \"" + DISTANCE_SENSOR + "\" as a Digital Device (digital port) or Analog Input"
                        + " (analog port) in the config";
            }
        }
        try {
            light = hardwareMap.get(Servo.class, RGB_LIGHT);
        } catch (Exception e) {
            problem = (problem == null ? "" : problem + ", ") + "no RGB light \"" + RGB_LIGHT + "\" in the config";
        }
        if (light != null) setLight(RGB_IDLE);
    }

    /** Call every loop (init_loop too): reads the sensor, works out "full" and sets the light. */
    public void update() {
        long now = System.nanoTime();
        if (digital != null) {
            detected = digital.getState(); // active HIGH: true = something closer than the pot's trigger distance
        } else if (analog != null) {
            analogCm = analog.getVoltage() / 3.3 * 100.0; // 0-3.3 V = 0-100 cm
            detected = analogCm < DISTANCE_DETECT_CM;
        } else {
            detected = false;
        }

        if (detected) {
            if (detectedSinceNs < 0) detectedSinceNs = now;
            lastDetectedNs = now;
        } else if (detectedSinceNs >= 0 && (now - lastDetectedNs) / 1e9 > DISTANCE_DROPOUT_SEC) {
            detectedSinceNs = -1; // gone for longer than a short flicker
        }
        full = detectedSinceNs >= 0 && (now - detectedSinceNs) / 1e9 >= DISTANCE_HOLD_SEC;

        if (light == null) return;
        if (!full) {
            setLight(RGB_IDLE);
        } else if (RGB_FLASH_HZ <= 0) {
            setLight(RGB_GREEN);
        } else {
            // On for the first half of each flash period, off for the second half.
            double periodNs = 1e9 / RGB_FLASH_HZ;
            boolean on = ((now - detectedSinceNs) % (long) periodNs) < periodNs / 2;
            setLight(on ? RGB_GREEN : RGB_OFF);
        }
    }

    /** true = the 4th ball has been seen for DISTANCE_HOLD_SEC. */
    public boolean isFull() {
        return full;
    }

    public void addTelemetry(Telemetry telemetry) {
        if (problem != null) telemetry.addData("Ball light", "OFF: " + problem);
        if (digital != null) {
            telemetry.addData("Ball sensor (digital)", "%s  %s", detected ? "BALL" : "no ball",
                    full ? "FULL (4 balls)" : "-");
        } else if (analog != null) {
            telemetry.addData("Ball sensor (analog, cm)", "%.1f  (ball under %.1f)  %s", analogCm, DISTANCE_DETECT_CM,
                    full ? "FULL (4 balls)" : "-");
        } else {
            return;
        }
        telemetry.addData("Ball seen for", detectedSinceNs < 0 ? "-" : String.format("%.2f s (green at %.1f)",
                (System.nanoTime() - detectedSinceNs) / 1e9, DISTANCE_HOLD_SEC));
    }

    /** Turn the light off. Call from the OpMode's stop(). */
    public void stop() {
        if (light != null) setLight(RGB_OFF);
    }

    private void setLight(double pos) {
        if (pos == lastLightPos) return;
        lastLightPos = pos;
        light.setPosition(pos);
    }
}
