package org.firstinspires.ftc.teamcode.biobuzz.teleop;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.biobuzz.shooter.ShooterMotor;

import java.util.List;

/**
 * Bang-bang graph test / tuner: same idea as ShooterGraphTest (shoot balls while Panels plots ACTUAL vs TARGET speed),
 * but the flywheel is run by a bang-bang controller in THIS code instead of the hub's PIDF. Every number below is
 * editable live in Panels (Configurables tab -> "BangBangGraphTestTuner").
 *
 * THE CONTROLLER (plain bang-bang, two powers you set):
 *   speed BELOW  TARGET - LOWER_BAND  ->  power = HIGH_POWER   (default 1.0 = full power)
 *   speed ABOVE  TARGET + UPPER_BAND  ->  power = LOW_POWER    (default 0.0 = coast)
 *   in between                        ->  keep doing whatever it was doing (hysteresis; bands 0 = switch at TARGET)
 *   Power is never negative: the wheel is never driven backwards, it only coasts down.
 *
 * WHY THESE KNOBS (research summary):
 *   - Bang-bang recovers from a ball faster than P because it uses full power the moment the wheel is slow. The cost
 *     is a small, unavoidable ripple around the target. A heavy wheel makes that ripple small.
 *   - LOW_POWER = 0 is the classic version: big swings between full and coast, so lots of ripple. Setting LOW_POWER
 *     a bit UNDER the power that holds the speed ("Avg power (settled)") makes the "off" state only slow the wheel
 *     a little, so ripple shrinks. It must stay UNDER that power: bang-bang can only push, so if LOW_POWER alone holds
 *     the speed or more, the wheel creeps above the target and nothing pulls it back. (WPILib uses ~0.9 x hold power.)
 *   - Lowering HIGH_POWER gives a gentler spin-up / recovery (less overshoot and current, slower recovery).
 *   - The ripple size is set by LAG: how late you notice the speed crossed the target. The hub's getVelocity() is
 *     counted over ~50 ms (so ~25 ms late) in steps of 20 ticks/s. USE_FAST_VELOCITY controls on the speed from the
 *     encoder over FAST_VEL_WINDOW_MS instead (less lag, more noise). Fast loops matter for the same reason.
 *   - Hysteresis (bands) trades ripple for fewer switches; with lag already there, small bands (0-20) are usual.
 *   - Motor MUST coast (FLOAT): with BRAKE, power 0 shorts the motor and fights the controller. Set below.
 *   - The hub's own PIDF is OFF (RUN_WITHOUT_ENCODER); we only read the encoder.
 *
 * HOW TO TUNE (wheel spinning, no balls first):
 *   1. Start HIGH 1.0 / LOW 0. Wait SETTLE_SEC, read "Avg power (settled)" = about what holds TARGET.
 *   2. Set LOW_POWER to ~0.8-0.9 x that. If "Avg error (settled)" goes negative (wheel sits ABOVE target), lower it.
 *   3. Look at "Ripple p-p (settled)" and "Switches / s". Try USE_FAST_VELOCITY on/off, bands 0 / 10 / 20, keep
 *      what gives the smallest ripple.
 *   4. Shoot bursts. Compare "Last burst dip / time below band" with ShooterGraphTest's numbers at the same TARGET.
 *
 * VIEW IT: laptop on the robot's Wi-Fi, http://192.168.43.1:8001, add GRAPH widgets and tick:
 *   Graph 1 (ticks/s): "Target", "Actual", "Actual (fast)", "Actual (low)", "Upper band", "Lower band", "Shot gate"
 *   Graph 2 (power):   "Power"
 *   Graph 3:           "Error"   (Target - the speed the controller is using; positive = too slow)
 *   GRAPH_SEND_MS, Actual (low) and loop time work the same as in ShooterGraphTest.
 *
 * gamepad1 (PS names; Logitech in brackets):
 *   cross (A)          = spin up / stop
 *   circle (B, hold)   = open the blocker
 *   right bumper / right trigger = intake + transfer,  left bumper = intake only
 *   dpad up / down     = TARGET + / - TARGET_STEP (25)
 *   dpad right / left  = LOW_POWER + / - LOW_STEP (0.02)
 *   triangle (Y)       = clear the stats
 * gamepad2 (same shooting controls as the teleop):
 *   square (X) = spin up / stop, right trigger = SHOOT (blocker + intake + transfer), right bumper = intake + transfer,
 *   left bumper = intake only, cross (A) = reverse intake + transfer, triangle (Y, hold) = open the blocker
 *
 * Standalone except for ShooterMotor (encoder sign) and WriteCache (loop time), same as ShooterGraphTest.
 * The teleop does NOT use any of this.
 */
@Configurable
@TeleOp(name = "Bang Bang Graph Test Tuner", group = "BioBuzz")
public class BangBangGraphTestTuner extends OpMode {

    // ================= COPY THESE FROM YOUR CONFIG =================
    private static final String INTAKE = "intake", TRANSFER = "transfer", BLOCKER = "blocker";
    private static final DcMotorSimple.Direction SHOOTER_DIR = DcMotorSimple.Direction.FORWARD;
    private static final DcMotorSimple.Direction INTAKE_DIR = DcMotorSimple.Direction.FORWARD;
    private static final DcMotorSimple.Direction TRANSFER_DIR = DcMotorSimple.Direction.REVERSE;
    private static final double BLOCKER_BLOCK = 0.49, BLOCKER_OPEN = 0.68;
    private static final double INTAKE_REVERSE_POWER = -0.9, TRANSFER_REVERSE_POWER = -0.9;
    /** Within this many ticks/s of the target counts as "at speed" (burst stats). */
    private static final double TOL = 25;
    // ===============================================================

    // ================= EDITABLE IN PANELS (Configurables tab) =================
    // volatile: Panels writes these from its web-server thread. They keep your edits until the robot app restarts.
    /** Target flywheel velocity (ticks/s). */
    public static volatile double TARGET = 1500;
    /** Power while the wheel is below TARGET - LOWER_BAND (0 to 1). */
    public static volatile double HIGH_POWER = 1.0;
    /** Power while the wheel is above TARGET + UPPER_BAND (0 to 1). 0 = classic bang-bang (coast). */
    public static volatile double LOW_POWER = 0.0;
    /** Hysteresis: go to HIGH only once the speed is this far BELOW the target (ticks/s, 0 = right at the target). */
    public static volatile double LOWER_BAND = 0;
    /** Hysteresis: go to LOW only once the speed is this far ABOVE the target (ticks/s, 0 = right at the target). */
    public static volatile double UPPER_BAND = 0;
    /** true = control on the encoder speed over FAST_VEL_WINDOW_MS (less lag, more noise); false = hub getVelocity(). */
    public static volatile boolean USE_FAST_VELOCITY = false;
    /** Window for "Actual (fast)" (ms). Shorter = less lag but noisier (28-tick encoder: +-1 tick / window). */
    public static volatile double FAST_VEL_WINDOW_MS = 25;
    /** Intake / transfer power while feeding, -1 to 1. */
    public static volatile double INTAKE_POWER = 1.0;
    public static volatile double TRANSFER_POWER = 1.0;
    /** Panels sends a graph point this often (ms); Panels' own default is 75. */
    public static volatile double GRAPH_SEND_MS = 10;
    public static double TARGET_STEP = 25;
    public static double LOW_STEP = 0.02;
    // ==========================================================================

    private static final double MAX_TARGET = 3000;
    private static final double VOLTAGE_UPDATE_SEC = 0.5, VOLTAGE_ALPHA = 0.2, MIN_VALID_VOLTAGE = 9.0;
    private static final double BURST_END_HOLD_SEC = 0.15, BURST_TIMEOUT_SEC = 5.0;
    /** Settled stats (avg power, ripple, avg error) start this long after a change / feeding / burst. */
    private static final double SETTLE_SEC = 2.0;
    /** Ripple and switches / s are measured over blocks of this long. */
    private static final double STATS_BLOCK_SEC = 1.0;
    private static final double LOW_WINDOW_SEC = 0.03;

    private DcMotorEx shooter;
    private DcMotor intake, transfer;
    private Servo blocker;
    private VoltageSensor battery;
    private TelemetryManager panels;
    private List<LynxModule> hubs;

    /** Power changes smaller than this are not re-sent (each write is ~1-2 ms of loop time). */
    private final WriteCache shooterCache = new WriteCache(0.002);
    private final WriteCache intakeCache = new WriteCache(0), transferCache = new WriteCache(0);
    private final WriteCache blockerCache = new WriteCache(0);
    private long lastLoopNanos = 0;
    private double loopMs = 0, loopMsAvg = 0;
    private long savedPanelsSendMs = -1, appliedSendMs = -1;

    // "Actual (low)": lowest hub speed in the last LOW_WINDOW_SEC.
    private final double[] lowT = new double[64], lowV = new double[64];
    private int lowHead = 0, lowCount = 0;
    // "Actual (fast)": sliding window of encoder positions, so it updates EVERY loop (not once per window).
    private final double[] posT = new double[256];
    private final int[] posV = new int[256];
    private int posHead = 0, posCount = 0;
    private double fastVel = 0;

    private boolean spinning = false;
    private boolean highOn = true;
    /** "HIGH", "LOW" or "OFF". */
    private String mode = "OFF";
    private double voltage = 12.0; // display only
    private double lastVoltageSec;

    // Burst stats (same as ShooterGraphTest).
    private boolean burstActive;
    private double burstStart, burstLow, belowBandSec, lastTickSec, backAtSpeedSince;
    private int bursts;
    private double lastDip, lastBelowBand, worstDip, worstBelowBand;
    private String lastBurstSettings = "";

    // Settled stats: since the last change, averaged while steady (no feeding, no burst).
    private double settleSince;
    private String lastSettings = "";
    private double powerSum, errSum;
    private int settledSamples;
    private double avgErr, avgPower;
    // Per-block stats (STATS_BLOCK_SEC): ripple peak-to-peak and HIGH/LOW switches.
    private double blockStart, blockMin = Double.MAX_VALUE, blockMax = -Double.MAX_VALUE;
    private int blockSwitches;
    private double ripple = 0, switchesPerSec = 0;
    private boolean blockValid;

    private boolean lUp, lDown, lLeft, lRight, lCross, lTriangle, lSquare2;

    @Override
    public void init() {
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        shooter = ShooterMotor.get(hardwareMap);
        intake = hardwareMap.get(DcMotor.class, INTAKE);
        transfer = hardwareMap.get(DcMotor.class, TRANSFER);
        blocker = hardwareMap.get(Servo.class, BLOCKER);
        shooter.setDirection(SHOOTER_DIR);
        intake.setDirection(INTAKE_DIR);
        transfer.setDirection(TRANSFER_DIR);
        shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // hub PIDF off: raw power, we only read the encoder
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT); // MUST coast for bang-bang
        shooter.setPower(0);
        shooterCache.changed(0);
        blocker.setPosition(BLOCKER_BLOCK);
        blockerCache.changed(BLOCKER_BLOCK);

        if (hardwareMap.voltageSensor.iterator().hasNext()) {
            battery = hardwareMap.voltageSensor.iterator().next();
            double v = battery.getVoltage();
            if (v >= MIN_VALID_VOLTAGE) voltage = v;
        }
        panels = PanelsTelemetry.INSTANCE.getTelemetry();
        savedPanelsSendMs = panels.getUpdateInterval();
        applySendInterval();

        panels.addData("Status", "Ready. Open http://192.168.43.1:8001, add a Graph, press cross (A) to spin.");
        panels.update(telemetry);
    }

    @Override
    public void loop() {
        for (LynxModule hub : hubs) hub.clearBulkCache(); // FIRST: one fresh bulk read per hub this loop
        long nowNanos = System.nanoTime();
        double t = nowNanos / 1e9;
        if (lastLoopNanos != 0) {
            loopMs = (nowNanos - lastLoopNanos) / 1e6;
            loopMsAvg = loopMsAvg == 0 ? loopMs : 0.9 * loopMsAvg + 0.1 * loopMs;
        }
        lastLoopNanos = nowNanos;

        /* ---------- INPUT ---------- */
        boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down;
        boolean left = gamepad1.dpad_left, right = gamepad1.dpad_right;
        boolean cross = gamepad1.cross, triangle = gamepad1.triangle, square2 = gamepad2.square;
        if ((cross && !lCross) || (square2 && !lSquare2)) {
            spinning = !spinning;
            highOn = true; // spin-up starts at full push
        }
        if (up && !lUp) TARGET += TARGET_STEP;
        if (down && !lDown) TARGET -= TARGET_STEP;
        if (right && !lRight) LOW_POWER += LOW_STEP;
        if (left && !lLeft) LOW_POWER -= LOW_STEP;
        if (triangle && !lTriangle) clearStats();
        lUp = up; lDown = down; lLeft = left; lRight = right; lCross = cross; lTriangle = triangle; lSquare2 = square2;

        // Read every Panels value ONCE per loop (Panels can change them mid-loop); clip only when out of range.
        if (TARGET < 0 || TARGET > MAX_TARGET) TARGET = Range.clip(TARGET, 0, MAX_TARGET);
        if (LOW_POWER < 0 || LOW_POWER > 1) LOW_POWER = Range.clip(LOW_POWER, 0, 1);
        double target = TARGET;
        double high = Range.clip(HIGH_POWER, 0, 1);
        double lowPower = Range.clip(LOW_POWER, 0, 1);
        double lowerBand = Math.max(0, LOWER_BAND), upperBand = Math.max(0, UPPER_BAND);
        boolean useFast = USE_FAST_VELOCITY;
        applySendInterval();

        /* ---------- SENSE ---------- */
        updateVoltage(t);
        double hubVel = shooter.getVelocity();
        updateFastVelocity(t, shooter.getCurrentPosition()); // free: same bulk read
        double low = recentLow(t, hubVel);
        double velocity = useFast ? fastVel : hubVel; // the speed the controller acts on

        /* ---------- BANG-BANG ---------- */
        double power = 0;
        boolean wasHigh = highOn;
        if (!spinning) {
            mode = "OFF";
        } else {
            if (velocity < target - lowerBand) highOn = true;
            else if (velocity > target + upperBand) highOn = false;
            // in between: hold the last state (hysteresis); with both bands 0 it switches right at the target
            power = highOn ? high : lowPower;
            mode = highOn ? "HIGH" : "LOW";
        }
        if (spinning && highOn != wasHigh) blockSwitches++;
        if (shooterCache.changed(power)) shooter.setPower(power);
        double command = spinning ? target : 0;

        /* ---------- FEED (same as ShooterGraphTest) ---------- */
        boolean shooting = gamepad2.right_trigger > 0.1;
        boolean blockerOpen = gamepad1.circle || shooting || gamepad2.triangle;
        double blockerPos = blockerOpen ? BLOCKER_OPEN : BLOCKER_BLOCK;
        if (blockerCache.changed(blockerPos)) blocker.setPosition(blockerPos);
        double inP = Range.clip(INTAKE_POWER, -1, 1), trP = Range.clip(TRANSFER_POWER, -1, 1);
        double intakePower = 0, transferPower = 0;
        if (gamepad2.cross) {
            intakePower = INTAKE_REVERSE_POWER;
            transferPower = TRANSFER_REVERSE_POWER;
        } else if (shooting || gamepad2.right_bumper || gamepad1.right_trigger > 0.5 || gamepad1.right_bumper) {
            intakePower = inP;
            transferPower = trP;
        } else if (gamepad2.left_bumper || gamepad1.left_bumper) {
            intakePower = inP;
        }
        if (intakeCache.changed(intakePower)) intake.setPower(intakePower);
        if (transferCache.changed(transferPower)) transfer.setPower(transferPower);

        /* ---------- STATS ---------- */
        String settings = String.format("T=%.0f HIGH=%.2f LOW=%.2f band=-%.0f/+%.0f %s",
                target, high, lowPower, lowerBand, upperBand, useFast ? "fast" : "hub");
        trackBurst(t, target, blockerOpen, hubVel, settings);
        boolean feeding = blockerOpen || intakePower != 0 || transferPower != 0;
        updateSettled(t, target, velocity, power, feeding, settings);

        /* ---------- GRAPH ---------- */
        panels.addData("Target", command);
        panels.addData("Actual", hubVel);
        panels.addData("Actual (fast)", fastVel);
        panels.addData("Actual (low)", low);
        panels.addData("Upper band", spinning ? target + upperBand : 0);
        panels.addData("Lower band", spinning ? target - lowerBand : 0);
        panels.addData("Error", command - velocity);
        panels.addData("Power", power);
        panels.addData("Shot gate", target - 300 + (blockerOpen ? 40 : 0));

        panels.addData("Loop time (ms)", loopMs);
        panels.addData("Loop time avg (ms)", loopMsAvg);
        panels.addData("Flywheel", spinning ? (Math.abs(target - hubVel) <= TOL ? "AT SPEED" : "recovering") + "  [" + mode + "]" : "OFF");
        panels.addData("Settings", settings);
        panels.addData("Controlling on", useFast ? "Actual (fast)" : "Actual (hub)");
        panels.addData("Battery (V)", String.format("%.2f", voltage));
        panels.addData("Ripple p-p (settled)", settledSamples > 0 ? String.format("%.0f ticks/s", ripple) : "settling...");
        panels.addData("Switches / s", String.format("%.1f", switchesPerSec));
        panels.addData("Avg error (settled)", settledSamples > 0 ? String.format("%.1f ticks/s (+ = below target)", avgErr) : "settling...");
        panels.addData("Avg power (settled)", settledSamples > 0 ? String.format("%.3f", avgPower) : "settling...");
        panels.addData("Bursts", bursts);
        if (bursts > 0) {
            panels.addData("Last burst dip / time below band", String.format("%.0f ticks/s / %.2f s   (%s)", lastDip, lastBelowBand, lastBurstSettings));
            panels.addData("Worst dip / time below band", String.format("%.0f ticks/s / %.2f s", worstDip, worstBelowBand));
        }
        panels.update(telemetry);
    }

    @Override
    public void stop() {
        if (savedPanelsSendMs > 0) panels.setUpdateInterval(savedPanelsSendMs);
        shooter.setPower(0);
        intake.setPower(0);
        transfer.setPower(0);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
    }

    /**
     * Averages over the time the wheel has been steady with the same settings: avg power (about what holds TARGET),
     * avg error, plus ripple and switches per block.
     */
    private void updateSettled(double t, double target, double velocity, double power, boolean feeding, String settings) {
        if (!settings.equals(lastSettings) || !spinning || feeding || burstActive) {
            lastSettings = settings;
            settleSince = t;
            powerSum = errSum = 0;
            settledSamples = 0;
            resetBlock(t, false);
            if (!spinning) { ripple = 0; switchesPerSec = 0; }
            return;
        }
        if (t - settleSince < SETTLE_SEC) { resetBlock(t, false); return; }
        if (!blockValid) resetBlock(t, true);

        powerSum += power;
        errSum += target - velocity;
        settledSamples++;
        avgPower = powerSum / settledSamples;
        avgErr = errSum / settledSamples;

        blockMin = Math.min(blockMin, velocity);
        blockMax = Math.max(blockMax, velocity);
        if (t - blockStart >= STATS_BLOCK_SEC) {
            ripple = blockMax - blockMin;
            switchesPerSec = blockSwitches / (t - blockStart);
            resetBlock(t, true);
        }
    }

    private void resetBlock(double t, boolean valid) {
        blockStart = t;
        blockMin = Double.MAX_VALUE;
        blockMax = -Double.MAX_VALUE;
        blockSwitches = 0;
        blockValid = valid;
    }

    /** Encoder speed over the last FAST_VEL_WINDOW_MS, recomputed every loop from a ring of past positions. */
    private void updateFastVelocity(double t, int pos) {
        posT[posHead] = t;
        posV[posHead] = pos;
        posHead = (posHead + 1) % posT.length;
        if (posCount < posT.length) posCount++;
        double window = Range.clip(FAST_VEL_WINDOW_MS, 5, 200) / 1000.0;
        // walk back to the newest sample that is at least `window` old (or the oldest one we have)
        int ref = -1;
        for (int k = 1; k < posCount; k++) {
            int idx = (posHead - 1 - k + posT.length) % posT.length;
            ref = idx;
            if (t - posT[idx] >= window) break;
        }
        if (ref < 0) return;
        double dt = t - posT[ref];
        if (dt > 0) fastVel = (pos - posV[ref]) / dt;
    }

    private double recentLow(double t, double velocity) {
        lowT[lowHead] = t;
        lowV[lowHead] = velocity;
        lowHead = (lowHead + 1) % lowT.length;
        if (lowCount < lowT.length) lowCount++;
        double low = velocity;
        for (int k = 1; k <= lowCount; k++) {
            int idx = (lowHead - k + lowT.length) % lowT.length;
            if (t - lowT[idx] > LOW_WINDOW_SEC) break;
            low = Math.min(low, lowV[idx]);
        }
        return low;
    }

    private void applySendInterval() {
        long ms = Math.max(1, Math.round(GRAPH_SEND_MS));
        if (ms == appliedSendMs) return;
        panels.setUpdateInterval(ms);
        appliedSendMs = ms;
    }

    /** A burst starts when the blocker opens and ends once it is closed AND the wheel is back at speed for a moment. */
    private void trackBurst(double t, double target, boolean blockerOpen, double velocity, String settings) {
        if (!spinning) { burstActive = false; return; }
        boolean atSpeed = Math.abs(target - velocity) <= TOL;
        if (!burstActive) {
            if (blockerOpen) {
                burstActive = true;
                burstStart = t;
                burstLow = velocity;
                belowBandSec = 0;
                lastTickSec = t;
                backAtSpeedSince = -1;
            }
            return;
        }
        burstLow = Math.min(burstLow, velocity);
        if (velocity < target - TOL) belowBandSec += t - lastTickSec;
        lastTickSec = t;

        if (blockerOpen || !atSpeed) {
            backAtSpeedSince = -1;
        } else if (backAtSpeedSince < 0) {
            backAtSpeedSince = t;
        } else if (t - backAtSpeedSince >= BURST_END_HOLD_SEC) {
            endBurst(target, settings);
        }
        if (burstActive && t - burstStart > BURST_TIMEOUT_SEC && !blockerOpen) endBurst(target, settings);
    }

    private void endBurst(double target, String settings) {
        bursts++;
        lastDip = target - burstLow;
        lastBelowBand = belowBandSec;
        lastBurstSettings = settings;
        worstDip = Math.max(worstDip, lastDip);
        worstBelowBand = Math.max(worstBelowBand, lastBelowBand);
        burstActive = false;
    }

    private void clearStats() {
        bursts = 0;
        lastDip = lastBelowBand = worstDip = worstBelowBand = 0;
        burstActive = false;
    }

    private void updateVoltage(double t) {
        if (battery == null || t - lastVoltageSec < VOLTAGE_UPDATE_SEC) return;
        lastVoltageSec = t;
        double v = battery.getVoltage();
        if (v >= MIN_VALID_VOLTAGE) voltage += VOLTAGE_ALPHA * (v - voltage);
    }
}
