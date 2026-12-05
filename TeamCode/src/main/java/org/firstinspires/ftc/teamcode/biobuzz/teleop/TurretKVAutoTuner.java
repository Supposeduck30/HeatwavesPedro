package org.firstinspires.ftc.teamcode.biobuzz.teleop;

import static org.firstinspires.ftc.teamcode.biobuzz.teleop.BioBuzzConfig.*;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import java.util.List;

/**
 * TURRET KV AUTO TUNER: press ONE button, it measures KV by itself (~12 s), then shows the number to paste.
 *
 * What it does: spins the turret at a few fixed raw powers (POWERS below), counter-clockwise then clockwise, waits for
 * the speed to settle, and averages the speed at each power. Then it fits a straight line
 *     power = KS + KV x speed
 * through those points. The slope is KV (paste into BioBuzzConfig.TURRET_KV); the line's start is the friction KS it
 * implies (compare with TURRET_KS, shown for reference only).
 *
 * gamepad1 cross = start (again = stop). Robot does not drive. The turret spins freely (infinite turret): make sure
 * nothing is in the way. Run it on a charged battery, like a match (the speed depends on the voltage).
 */
@TeleOp(name = "Turret KV Auto Tuner", group = "BioBuzz")
public class TurretKVAutoTuner extends OpMode {

    /** Raw powers it tests (each in both directions). All above KS so it never stalls. */
    private static final double[] POWERS = {0.42, 0.50, 0.58, 0.66};
    private static final double SETTLE_SEC = 0.6;   // let it reach a steady speed
    private static final double MEASURE_SEC = 0.6;  // then average the speed this long
    private static final double REST_SEC = 0.4;     // stop between steps

    private BioBuzzTurret turret;
    private List<LynxModule> hubs;
    private VoltageSensor battery;

    private boolean running = false, done = false, lCross = false;
    private int step = 0;            // 0 .. 2 * POWERS.length - 1
    private double stepStart;        // s
    private double speedSum;
    private int speedCount;
    private final double[] powerUsed = new double[2 * POWERS.length];
    private final double[] speedMeasured = new double[2 * POWERS.length];
    private double voltSum;
    private int voltCount;

    @Override
    public void init() {
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        clearBulkCache();
        turret = new BioBuzzTurret(hardwareMap, BioBuzzAlliance.RED); // alliance unused: no aiming here
        battery = hardwareMap.voltageSensor.iterator().next();
        telemetry.addData("Status", "Ready. gamepad1 cross = measure KV (~12 s, turret spins both ways)");
        telemetry.update();
    }

    private double now() {
        return getRuntime();
    }

    @Override
    public void loop() {
        clearBulkCache();

        if (gamepad1.cross && !lCross) {
            if (running) {
                running = false;
            } else {
                running = true;
                done = false;
                step = 0;
                voltSum = 0;
                voltCount = 0;
                java.util.Arrays.fill(speedMeasured, 0);
                startStep();
            }
        }
        lCross = gamepad1.cross;

        double power = 0;
        if (running) {
            int dir = step < POWERS.length ? 1 : -1; // CCW first, then CW (unwinds the cables)
            double p = POWERS[step % POWERS.length];
            double t = now() - stepStart;
            if (t < SETTLE_SEC + MEASURE_SEC) {
                power = dir * p;
            }
            turret.setRawPower(power);
            if (t >= SETTLE_SEC && t < SETTLE_SEC + MEASURE_SEC) {
                speedSum += Math.abs(turret.getVelocity());
                speedCount++;
                voltSum += battery.getVoltage();
                voltCount++;
            } else if (t >= SETTLE_SEC + MEASURE_SEC + REST_SEC) {
                powerUsed[step] = p;
                speedMeasured[step] = speedCount > 0 ? speedSum / speedCount : 0;
                step++;
                if (step >= 2 * POWERS.length) {
                    running = false;
                    done = true;
                } else {
                    startStep();
                }
            }
        } else {
            turret.setRawPower(0);
        }

        // ---------- telemetry ----------
        if (running) {
            telemetry.addData("Measuring", "step %d / %d: %s at %.2f power",
                    step + 1, 2 * POWERS.length, step < POWERS.length ? "CCW" : "CW", POWERS[step % POWERS.length]);
            telemetry.addData("Speed now", "%.0f deg/s", Math.abs(turret.getVelocity()));
        } else if (!done) {
            telemetry.addData("Status", "gamepad1 cross = start");
        }
        if (done) {
            double[] ccw = fit(0, POWERS.length);
            double[] cw = fit(POWERS.length, 2 * POWERS.length);
            double[] all = fit(0, 2 * POWERS.length);
            telemetry.addData(">>> PASTE: TURRET_KV", "%.5f", all[1]);
            telemetry.addData("    (currently)", "%.5f", TURRET_KV);
            telemetry.addData("KV  CCW / CW", "%.5f / %.5f  (very different = turret drags more one way)", ccw[1], cw[1]);
            telemetry.addData("Friction it implies (KS)", "%.3f  (CCW %.3f, CW %.3f; config TURRET_KS %.2f, reference only)",
                    all[0], ccw[0], cw[0], TURRET_KS);
            telemetry.addData("Battery during test", "%.2f V", voltCount > 0 ? voltSum / voltCount : 0);
            telemetry.addData("Again", "gamepad1 cross");
        }
        for (int i = 0; i < 2 * POWERS.length; i++) {
            if (speedMeasured[i] > 0) {
                telemetry.addData("  " + (i < POWERS.length ? "CCW " : "CW  ") + String.format("%.2f", powerUsed[i]),
                        "%.0f deg/s", speedMeasured[i]);
            }
        }
        telemetry.update();
    }

    private void startStep() {
        stepStart = now();
        speedSum = 0;
        speedCount = 0;
        speedMeasured[step] = 0;
    }

    /** Least-squares line power = a + b x speed over steps [from, to). Returns {a (KS), b (KV)}. */
    private double[] fit(int from, int to) {
        int n = 0;
        double sx = 0, sy = 0, sxx = 0, sxy = 0;
        for (int i = from; i < to; i++) {
            if (speedMeasured[i] <= 0) continue;
            double x = speedMeasured[i], y = powerUsed[i];
            n++;
            sx += x;
            sy += y;
            sxx += x * x;
            sxy += x * y;
        }
        double den = n * sxx - sx * sx;
        if (n < 2 || den == 0) return new double[]{Double.NaN, Double.NaN};
        double b = (n * sxy - sx * sy) / den;
        double a = (sy - b * sx) / n;
        return new double[]{a, b};
    }

    private void clearBulkCache() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
    }

    @Override
    public void stop() {
        turret.stop();
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
    }
}
