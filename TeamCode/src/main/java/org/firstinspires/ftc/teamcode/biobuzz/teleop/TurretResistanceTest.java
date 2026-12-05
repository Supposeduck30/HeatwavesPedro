package org.firstinspires.ftc.teamcode.biobuzz.teleop;

import static org.firstinspires.ftc.teamcode.biobuzz.teleop.BioBuzzConfig.*;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import java.util.List;

/**
 * TURRET RESISTANCE TEST: spins the turret at a CONSTANT raw power (no feedback) and records how fast it turns at every
 * angle. Same power everywhere = any spot where it slows down (or stalls) has more friction: a tight gear mesh, an
 * out-of-round gear, a rubbing cable / bearing, wire drag.
 *
 * START: turret pointing straight forward (= 90 deg), then init. Robot does not drive.
 *
 * gamepad1: cross = start / pause, square = flip direction (starts COUNTER-CLOCKWISE; CW and CCW are kept separately),
 *           dpad up / down = power +/- 0.02, dpad right / left = +/- 0.005, share = clear the data
 * Panels: Configurables -> "TurretResistanceTest": POWER. Graph keys: "Speed (deg/s)", "Angle (0-360)".
 *
 * READING IT: let it run 3+ full turns each way. Telemetry lists the SLOWEST 10 deg sections vs the average speed.
 *   - Same angle slow every turn               = something on the turret side (gear runout, cable, bearing at that spot).
 *   - Slow every ~93 deg (116/30 motor turns)  = the motor pinion / motor shaft.
 *   - "stalls" > 0 at an angle                 = it stopped there: that spot needs more than this power.
 *   - Slow one direction only                  = directional (gear mesh preload, cable pulling one way).
 * POWER: KS is 0.34, so 0.30 may stall a lot (that itself shows where it's tight). If it won't go round at all, raise it.
 * Angles come from the encoder (90 = where it pointed at init). Battery voltage changes the speed, so compare within a run.
 */
@Configurable
@TeleOp(name = "Turret Resistance Test", group = "BioBuzz")
public class TurretResistanceTest extends OpMode {

    /** Raw turret power while running (always applied, no feedback). */
    public static double POWER = 0.30;

    private static final int BINS = 36;            // 10 deg each
    private static final double STALL_DEG_PER_SEC = 5.0;

    private BioBuzzTurret turret;
    private List<LynxModule> hubs;
    private TelemetryManager panels;

    private boolean running = false;
    private int dir = 1; // +1 = counter-clockwise, -1 = clockwise
    private boolean lCross, lSquare, lUp, lDown, lLeft, lRight, lShare;

    // [0] = CCW, [1] = CW
    private final double[][] speedSum = new double[2][BINS];
    private final int[][] samples = new int[2][BINS];
    private final double[][] minSpeed = new double[2][BINS];
    private final int[][] stalls = new int[2][BINS];
    private final boolean[] stalledNow = new boolean[2];
    private double startAngle;
    private double turnsDone;

    @Override
    public void init() {
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        clearBulkCache();
        turret = new BioBuzzTurret(hardwareMap, BioBuzzAlliance.RED); // alliance unused: no aiming here
        panels = PanelsTelemetry.INSTANCE.getTelemetry();
        clearData();
        telemetry.addData("Status", "Turret forward, then start. gamepad1 cross = run / pause");
        telemetry.addData("Power", "%.3f  (KS = %.2f)", POWER, TURRET_KS);
        telemetry.update();
    }

    private void clearData() {
        for (int d = 0; d < 2; d++) {
            for (int i = 0; i < BINS; i++) {
                speedSum[d][i] = 0;
                samples[d][i] = 0;
                minSpeed[d][i] = Double.MAX_VALUE;
                stalls[d][i] = 0;
            }
            stalledNow[d] = false;
        }
        startAngle = turret.getAngle();
        turnsDone = 0;
    }

    @Override
    public void loop() {
        clearBulkCache();

        if (gamepad1.cross && !lCross) running = !running;
        if (gamepad1.square && !lSquare) {
            dir = -dir;
            startAngle = turret.getAngle();
        }
        if (gamepad1.dpad_up && !lUp) POWER += 0.02;
        if (gamepad1.dpad_down && !lDown) POWER -= 0.02;
        if (gamepad1.dpad_right && !lRight) POWER += 0.005;
        if (gamepad1.dpad_left && !lLeft) POWER -= 0.005;
        if (gamepad1.share && !lShare) clearData();
        lCross = gamepad1.cross; lSquare = gamepad1.square; lUp = gamepad1.dpad_up; lDown = gamepad1.dpad_down;
        lRight = gamepad1.dpad_right; lLeft = gamepad1.dpad_left; lShare = gamepad1.share;
        POWER = Math.max(0, Math.min(1, POWER));

        turret.setRawPower(running ? dir * POWER : 0); // angle frame: + = counter-clockwise
        double angle = turret.getAngle();
        double wrapped = ((angle % 360) + 360) % 360;
        double speed = turret.getVelocity() * dir; // deg/s in the driven direction (+ = moving the right way)
        int d = dir > 0 ? 0 : 1;
        int bin = (int) (wrapped / (360.0 / BINS)) % BINS;

        if (running) {
            speedSum[d][bin] += speed;
            samples[d][bin]++;
            minSpeed[d][bin] = Math.min(minSpeed[d][bin], speed);
            boolean stalled = speed < STALL_DEG_PER_SEC;
            if (stalled && !stalledNow[d]) stalls[d][bin]++; // count each stall once
            stalledNow[d] = stalled;
            turnsDone = Math.abs(angle - startAngle) / 360.0;
        }

        // ---------- telemetry ----------
        telemetry.addData("Running", running ? (dir > 0 ? "COUNTER-CLOCKWISE" : "CLOCKWISE") : "paused (cross)");
        telemetry.addData("Power", "%.3f  (KS = %.2f)   dpad = change, square = flip", POWER, TURRET_KS);
        telemetry.addData("Angle (0-360) / speed", "%.1f deg / %.0f deg/s", wrapped, speed);
        telemetry.addData("Turns this direction", "%.1f  (run 3+)", turnsDone);
        report("CCW", 0);
        report("CW", 1);
        telemetry.update();

        panels.addData("Speed (deg/s)", speed);
        panels.addData("Angle (0-360)", wrapped);
        panels.update();
    }

    /** Average speed for one direction, then its 6 slowest 10-deg sections (and any stalls). */
    private void report(String name, int d) {
        double total = 0;
        int n = 0;
        for (int i = 0; i < BINS; i++) {
            total += speedSum[d][i];
            n += samples[d][i];
        }
        if (n == 0) {
            telemetry.addData(name, "no data yet");
            return;
        }
        double avg = total / n;
        telemetry.addData(name + " average speed", "%.0f deg/s", avg);

        boolean[] used = new boolean[BINS];
        for (int k = 0; k < 6; k++) {
            int worst = -1;
            double worstAvg = Double.MAX_VALUE;
            for (int i = 0; i < BINS; i++) {
                if (used[i] || samples[d][i] == 0) continue;
                double a = speedSum[d][i] / samples[d][i];
                if (a < worstAvg) {
                    worstAvg = a;
                    worst = i;
                }
            }
            if (worst < 0) break;
            used[worst] = true;
            int from = worst * (360 / BINS);
            telemetry.addData("  " + name + " slow #" + (k + 1), "%3d-%3d deg: avg %.0f (%.0f%% of avg), min %.0f, stalls %d",
                    from, from + 360 / BINS, worstAvg, 100 * worstAvg / avg, minSpeed[d][worst], stalls[d][worst]);
        }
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
