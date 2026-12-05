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
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.biobuzz.shooter.ShooterMotor;

/**
 * Shooter graph test: shoot balls while Panels plots the wheel's ACTUAL speed against the TARGET, so you can
 * see whether P = 130 / F = 13.85 really hold 1450 and how fast the wheel recovers after each ball.
 * Standalone on purpose: copy this one file into any repo that has Panels (com.bylazar:fullpanels) and the same
 * robot config. Needs ShooterMotor (encoder sign) too; the numbers you may change are the constants below.
 *
 * VIEW IT: connect the laptop to the robot's Wi-Fi, open  http://192.168.43.1:8001  (Control Hub), add a GRAPH
 * widget and tick these keys (all numbers are plotted automatically):
 *   Graph 1 (ticks/s):  "Target", "Actual", "Shot gate"  (Shot gate is a step that goes UP while the blocker is open)
 *   Graph 2 (power):    "Power (est)" and "Power (F only)"   (the gap between them is what P is adding)
 *                       (est) is calculated from P, F and the error: the SDK can't report the hub's real output.
 *   Graph 3 (find F):   "F (now)" and "F (needed)", with P = 0 and no balls: change F until the two lines meet.
 *                       (needed) = hub power x 32767 / actual speed. It is 0 until the wheel has settled (SETTLE_SEC),
 *                       and stays 0 while P is not 0, while OFF, or if F x TARGET is already full power.
 *                       At P = 0 "Power (est)" and "Power (F only)" are always equal, so they can't show F there.
 *   "Error" is Target - Actual if you want it on its own graph.
 *
 * gamepad1 (PS names; Logitech in brackets):
 *   cross (A)          = spin up / stop
 *   circle (B, hold)   = open the blocker (balls go into the wheel)
 *   right bumper       = intake (INTAKE_POWER) + transfer (TRANSFER_POWER)
 *   right trigger      = intake (INTAKE_POWER) + transfer (TRANSFER_POWER)
 *   left bumper        = intake only (INTAKE_POWER)
 *   dpad up / down     = P + / - P_STEP (5)  (LIVE, so you can compare 120 vs 100 on the same graph)
 *   dpad right / left  = F + / - F_STEP (0.05) (LIVE)
 *
 * gamepad2 (same shooting controls as the teleop; Logitech in brackets):
 *   square (X)         = spin up / stop (the teleop flywheel is always on, so this is extra)
 *   right trigger      = SHOOT: opens the blocker + intake / transfer (INTAKE_POWER / TRANSFER_POWER)
 *   right bumper       = intake + transfer (blocker stays closed)
 *   left bumper        = intake only
 *   cross (A)          = reverse intake + transfer
 *   triangle (Y, hold) = open the blocker
 *
 * PANELS: the Configurables tab has "ShooterGraphTest" with TARGET, INTAKE_POWER, TRANSFER_POWER, P, F, P_STEP and F_STEP. Type a new value there
 * and it goes to the hub on the next loop, same as a dpad press.
 *   triangle (Y)       = clear the shot stats
 *
 * WHAT TO LOOK FOR: after each ball "Actual" drops below "Target" and should climb back quickly with no
 * wobble. Wobble that keeps going after the ball is gone = P too high. A flat line that sits below Target
 * = F too low (or too high if above). "Time below band" is how long one burst kept the wheel out of the
 * +/- TOL band; the shots that came out during that time were slower than the rest.
 */
@Configurable
@TeleOp(name = "Shooter Graph Test", group = "BioBuzz")
public class ShooterGraphTest extends OpMode {

    // ================= COPY THESE FROM YOUR CONFIG =================
    private static final String INTAKE = "intake", TRANSFER = "transfer", BLOCKER = "blocker";
    private static final DcMotorSimple.Direction SHOOTER_DIR = DcMotorSimple.Direction.FORWARD;
    private static final DcMotorSimple.Direction INTAKE_DIR = DcMotorSimple.Direction.FORWARD;
    private static final DcMotorSimple.Direction TRANSFER_DIR = DcMotorSimple.Direction.REVERSE;
    private static final double BLOCKER_BLOCK = 0.49, BLOCKER_OPEN = 0.68;
    /** gamepad2 cross (reverse), same as the teleop's INTAKE_REVERSE_POWER / TRANSFER_REVERSE_POWER. */
    private static final double INTAKE_REVERSE_POWER = -0.9, TRANSFER_REVERSE_POWER = -0.9;

    /** Within this many ticks/s of the target counts as "at speed". (The hub reads in steps of 20.) */
    private static final double TOL = 25;
    // ===============================================================

    // ================= EDITABLE IN PANELS (Configurables tab) =================
    // Change these in Panels while the OpMode runs; the new P / F go to the hub on the next loop.
    // The dpad changes them too (and Panels shows the new value). They start at SHOOTER_P / SHOOTER_F
    // from BioBuzzConfig and keep your changes until the robot app restarts. F is NOT voltage-scaled.
    /** Target flywheel velocity (ticks/s). Editable live in Panels. */
    public static double TARGET = 1500;
    /** Intake power for every intake button (right trigger, right bumper, left bumper), -1 to 1. Editable live in Panels. */
    public static double INTAKE_POWER = 1.0;
    /** Transfer power while feeding (right trigger and right bumper), -1 to 1. Editable live in Panels. */
    public static double TRANSFER_POWER = 1.0;
    public static double P = BioBuzzConfig.SHOOTER_P; // same as the teleop (was 400)
    public static double F = BioBuzzConfig.SHOOTER_F; // same as the teleop (was 12.511)
    /** How much one dpad up / down press changes P. */
    public static double P_STEP = 5;
    /** How much one dpad right / left press changes F. */
    public static double F_STEP = 0.05;
    // ==========================================================================

    private static final double MAX_P = 1000, MAX_F = 40;
    private static final double VOLTAGE_UPDATE_SEC = 0.5, VOLTAGE_ALPHA = 0.2, MIN_VALID_VOLTAGE = 9.0;
    private static final double BURST_END_HOLD_SEC = 0.15;
    /** F (needed): wait this long after F / TARGET / feeding changes, then average the speed. */
    private static final double SETTLE_SEC = 3.0, MIN_VALID_VELOCITY = 50;
    /** The hub's full-power output. */
    private static final double FULL_POWER = 32767.0;


    private DcMotorEx shooter;
    private DcMotor intake, transfer;
    private Servo blocker;
    private VoltageSensor battery;
    private TelemetryManager panels;

    /** What was last sent to the hub, so a change from Panels is noticed. */
    private double appliedP = Double.NaN, appliedF = Double.NaN;
    private boolean appliedSpinning;
    private boolean spinning = false;
    private double voltage = 12.0; // display only
    private double lastVoltageSec;

    // Burst stats: one burst = from the blocker opening until the wheel is back at speed after it closes.
    private boolean burstActive;
    private double burstStart, burstLow, belowBandSec, lastTickSec, backAtSpeedSince;
    private int bursts;
    private double lastDip, lastBelowBand, worstDip, worstBelowBand;
    private double lastBurstP, lastBurstF;

    // F (needed): average speed since the wheel settled; the last value is held while it settles again.
    private double fTarget = Double.NaN, fChangedSec, fSum, fNeeded;
    private int fSamples;

    private boolean lUp, lDown, lLeft, lRight, lCross, lTriangle, lSquare2;

    @Override
    public void init() {
        // Set the caching mode ourselves: the hubs keep whatever the last OpMode used (MANUAL from the teleop would
        // freeze every reading here, since this OpMode never clears the cache).
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        shooter = ShooterMotor.get(hardwareMap);
        intake = hardwareMap.get(DcMotor.class, INTAKE);
        transfer = hardwareMap.get(DcMotor.class, TRANSFER);
        blocker = hardwareMap.get(Servo.class, BLOCKER);
        shooter.setDirection(SHOOTER_DIR);
        intake.setDirection(INTAKE_DIR);
        transfer.setDirection(TRANSFER_DIR);
        shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        blocker.setPosition(BLOCKER_BLOCK);

        if (hardwareMap.voltageSensor.iterator().hasNext()) {
            battery = hardwareMap.voltageSensor.iterator().next();
            double v = battery.getVoltage();
            if (v >= MIN_VALID_VOLTAGE) voltage = v;
        }
        panels = PanelsTelemetry.INSTANCE.getTelemetry();
        applyCoefficients();

        panels.addData("Status", "Ready. Open http://192.168.43.1:8001, add a Graph, press cross (A) to spin.");
        panels.update(telemetry);
    }

    @Override
    public void loop() {
        double t = System.nanoTime() / 1e9;

        /* ---------- INPUT ---------- */
        boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down;
        boolean left = gamepad1.dpad_left, right = gamepad1.dpad_right;
        boolean cross = gamepad1.cross, triangle = gamepad1.triangle;
        boolean circle = gamepad1.circle;
        boolean square2 = gamepad2.square;

        if ((cross && !lCross) || (square2 && !lSquare2)) spinning = !spinning;
        lSquare2 = square2;
        if (up && !lUp) P += P_STEP;
        if (down && !lDown) P -= P_STEP;
        if (right && !lRight) F += F_STEP;
        if (left && !lLeft) F -= F_STEP;
        if (triangle && !lTriangle) clearStats();
        lUp = up; lDown = down; lLeft = left; lRight = right; lCross = cross; lTriangle = triangle;

        // Picks up dpad presses AND edits made in Panels.
        P = Range.clip(P, 0, MAX_P);
        F = Range.clip(F, 0, MAX_F);
        if (P != appliedP || F != appliedF || spinning != appliedSpinning) {
            applyCoefficients();
            restartFMeasurement(t);
        }

        /* ---------- MOTOR ---------- */
        updateVoltage(t);
        double velocity = shooter.getVelocity();
        double command = spinning ? TARGET : 0;
        shooter.setVelocity(command);
        // Not shooter.getPower(): in RUN_USING_ENCODER the SDK derives that from the target velocity, not the output.
        double power = spinning ? Range.clip((F * command + P * (command - velocity)) / 32767.0, -1, 1) : 0;
        double ffPower = spinning ? compensatedF() * TARGET / 32767.0 : 0;

        /* ---------- FEED ---------- */
        // gamepad2 = same as the teleop: right trigger shoots, triangle holds the blocker open, cross reverses.
        boolean shooting = gamepad2.right_trigger > 0.1;
        boolean blockerOpen = circle || shooting || gamepad2.triangle;
        blocker.setPosition(blockerOpen ? BLOCKER_OPEN : BLOCKER_BLOCK);
        INTAKE_POWER = Range.clip(INTAKE_POWER, -1, 1);
        TRANSFER_POWER = Range.clip(TRANSFER_POWER, -1, 1);
        double intakePower = 0, transferPower = 0;
        if (gamepad2.cross) {
            intakePower = INTAKE_REVERSE_POWER;
            transferPower = TRANSFER_REVERSE_POWER;
        } else if (shooting || gamepad2.right_bumper) {
            intakePower = INTAKE_POWER;
            transferPower = TRANSFER_POWER;
        } else if (gamepad2.left_bumper) {
            intakePower = INTAKE_POWER;
        } else if (gamepad1.right_trigger > 0.5) {
            intakePower = INTAKE_POWER;
            transferPower = TRANSFER_POWER;
        } else if (gamepad1.left_bumper) {
            intakePower = INTAKE_POWER;
        } else if (gamepad1.right_bumper) {
            intakePower = INTAKE_POWER;
            transferPower = TRANSFER_POWER;
        }
        intake.setPower(intakePower);
        transfer.setPower(transferPower);

        trackBurst(t, blockerOpen, velocity);
        updateFNeeded(t, velocity, blockerOpen || intakePower != 0 || transferPower != 0);

        /* ---------- GRAPH (every number key is plottable in Panels) ---------- */
        panels.addData("Target", command);
        panels.addData("Actual", velocity);
        panels.addData("Error", command - velocity);
        panels.addData("Power (est)", power);
        panels.addData("Power (F only)", ffPower);
        panels.addData("F (now)", F);
        panels.addData("F (needed)", fNeeded);
        // A step that sits 300 below the target and goes up 40 while shooting, so shots line up with the dips.
        panels.addData("Shot gate", TARGET - 300 + (blockerOpen ? 40 : 0));

        // TEMPORARY: raw shooter readings (Driver Station + Panels). Delete once the encoder reading is fixed.
        panels.addData("RAW_position", shooter.getCurrentPosition());
        panels.addData("RAW_velocity_tps", velocity);
        panels.addData("RAW_commandedVelocity_tps", command);
        panels.addData("RAW_commandedPower_est", power);
        panels.addData("RAW_sdkGetPower (from target, not output)", shooter.getPower());
        panels.addData("RAW_current_A", shooter.getCurrent(CurrentUnit.AMPS));
        panels.addData("RAW_runMode", shooter.getMode().toString());
        panels.addData("RAW_direction", shooter.getDirection().toString());
        panels.addData("RAW_battery_V", battery == null ? Double.NaN : battery.getVoltage());

        panels.addData("Flywheel", spinning ? (Math.abs(command - velocity) <= TOL ? "AT SPEED" : "recovering") : "OFF");
        panels.addData("P / F (live: dpad or Panels)", String.format("P=%.1f  F=%.3f  (battery %.2f V, F not scaled)", P, F, voltage));
        panels.addData("Intake / transfer power", String.format("%.2f / %.2f", INTAKE_POWER, TRANSFER_POWER));
        panels.addData("Bursts", bursts);
        if (bursts > 0) {
            panels.addData("Last burst dip / time below band", String.format("%.0f ticks/s / %.2f s   (at P=%.0f F=%.3f)", lastDip, lastBelowBand, lastBurstP, lastBurstF));
            panels.addData("Worst dip / time below band", String.format("%.0f ticks/s / %.2f s", worstDip, worstBelowBand));
        }
        panels.update(telemetry);
    }

    @Override
    public void stop() {
        shooter.setPower(0);
        intake.setPower(0);
        transfer.setPower(0);
    }

    /** A burst starts when the blocker opens and ends once it is closed AND the wheel is back at speed for a moment. */
    private void trackBurst(double t, boolean blockerOpen, double velocity) {
        if (!spinning) { burstActive = false; return; }
        boolean atSpeed = Math.abs(TARGET - velocity) <= TOL;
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
        if (velocity < TARGET - TOL) belowBandSec += t - lastTickSec;
        lastTickSec = t;

        if (blockerOpen || !atSpeed) {
            backAtSpeedSince = -1;
        } else if (backAtSpeedSince < 0) {
            backAtSpeedSince = t;
        } else if (t - backAtSpeedSince >= BURST_END_HOLD_SEC) {
            bursts++;
            lastDip = TARGET - burstLow;
            lastBelowBand = belowBandSec;
            lastBurstP = P;
            lastBurstF = F;
            worstDip = Math.max(worstDip, lastDip);
            worstBelowBand = Math.max(worstBelowBand, lastBelowBand);
            burstActive = false;
        }
        // Safety: a burst that never recovers (jam / wrong speed) is closed after 5 s so stats do not freeze.
        if (burstActive && t - burstStart > 5.0 && !blockerOpen) {
            bursts++;
            lastDip = TARGET - burstLow;
            lastBelowBand = belowBandSec;
            lastBurstP = P;
            lastBurstF = F;
            worstDip = Math.max(worstDip, lastDip);
            worstBelowBand = Math.max(worstBelowBand, lastBelowBand);
            burstActive = false;
        }
    }

    /** The F that would hold TARGET, from the power the hub is giving (F only, so P must be 0) and the actual speed. */
    private void updateFNeeded(double t, double velocity, boolean feeding) {
        if (TARGET != fTarget) {
            fTarget = TARGET;
            fNeeded = 0;
            restartFMeasurement(t);
        }
        double hubOutput = F * TARGET;
        if (!spinning || P != 0 || hubOutput <= 0 || hubOutput >= FULL_POWER) {
            fNeeded = 0;
            restartFMeasurement(t);
            return;
        }
        if (feeding) restartFMeasurement(t);
        if (t - fChangedSec < SETTLE_SEC) return;
        fSum += velocity;
        fSamples++;
        double average = fSum / fSamples;
        fNeeded = average < MIN_VALID_VELOCITY ? 0 : Range.clip(hubOutput / average, 0, MAX_F);
    }

    private void restartFMeasurement(double t) {
        fChangedSec = t;
        fSum = 0;
        fSamples = 0;
    }

    private void clearStats() {
        bursts = 0;
        lastDip = lastBelowBand = worstDip = worstBelowBand = 0;
        burstActive = false;
    }

    /** No voltage scaling (the teleops use F as-is). */
    private double compensatedF() {
        return F;
    }

    /** Battery voltage is shown only. */
    private void updateVoltage(double t) {
        if (battery == null || t - lastVoltageSec < VOLTAGE_UPDATE_SEC) return;
        lastVoltageSec = t;
        double v = battery.getVoltage();
        if (v >= MIN_VALID_VOLTAGE) voltage += VOLTAGE_ALPHA * (v - voltage);
    }

    /** P is 0 while OFF so stopping coasts instead of reverse-driving the wheel. */
    private void applyCoefficients() {
        shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(spinning ? P : 0, 0, 0, compensatedF()));
        appliedP = P;
        appliedF = F;
        appliedSpinning = spinning;
    }
}
