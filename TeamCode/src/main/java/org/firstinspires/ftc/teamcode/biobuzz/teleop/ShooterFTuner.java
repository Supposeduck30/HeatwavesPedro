package org.firstinspires.ftc.teamcode.biobuzz.teleop;

import static org.firstinspires.ftc.teamcode.biobuzz.teleop.BioBuzzConfig.*;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.biobuzz.shooter.ShooterMotor;

/**
 * Finds SHOOTER_F. P, I and D are 0 here, so the wheel speed comes from F alone. The blocker stays closed;
 * do not feed balls. Nothing spins until you press cross. F is not voltage-scaled, so use a normally charged battery.
 *
 * gamepad1:
 *   cross (A)          = spin / stop
 *   dpad up / down     = F + / - step
 *   dpad right / left  = bigger / smaller step (0.01, 0.05, 0.1, 0.5, 1.0; starts at 0.1)
 *   bumpers right/left = target + / - 50 ticks/s
 *   triangle (Y)       = use the suggested F (only once the wheel has settled)
 *
 * Spin up, wait for "Suggested F", press triangle, wait for it to settle again, repeat until the error is
 * about 0. Then copy the "Paste" value over SHOOTER_F in BioBuzzConfig.
 * Graph "Target" and "Actual" in Panels (http://192.168.43.1:8001). TARGET and F can be typed there too.
 */
@Configurable
@TeleOp(name = "Shooter F Tuner", group = "BioBuzz")
public class ShooterFTuner extends OpMode {

    /** Target flywheel velocity (ticks/s). */
    public static double TARGET = SHOOTER_FIXED_VELOCITY;
    /** Starts at SHOOTER_F; keeps your changes until the robot app restarts. */
    public static double F = SHOOTER_F;

    private static final double[] STEPS = {0.01, 0.05, 0.1, 0.5, 1.0};
    private static final double TARGET_STEP = 50, MAX_F = 40;
    /** The hub's full-power output: F * target at or above this is already 100% power. */
    private static final double FULL_POWER = 32767.0;
    /** After F / target / on-off changes, wait this long, then average the speed for AVERAGE_SEC. */
    private static final double SETTLE_SEC = 3.0, AVERAGE_SEC = 1.0;

    private DcMotorEx shooter;
    private VoltageSensor battery;
    private TelemetryManager panels;

    private int stepIndex = 2; // starts at 0.1
    private boolean spinning;
    private double appliedF = Double.NaN, appliedTarget = Double.NaN;
    private double changedSec;
    private double sum;
    private int samples;
    private boolean lUp, lDown, lLeft, lRight, lCross, lTriangle, lRb, lLb;

    @Override
    public void init() {
        shooter = ShooterMotor.get(hardwareMap);
        shooter.setDirection(SHOOTER_DIR);
        shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        hardwareMap.get(Servo.class, BLOCKER).setPosition(BLOCKER_BLOCK);
        if (hardwareMap.voltageSensor.iterator().hasNext()) battery = hardwareMap.voltageSensor.iterator().next();

        panels = PanelsTelemetry.INSTANCE.getTelemetry();
        panels.addData("Status", "Shooter F Tuner ready. Press PLAY, then cross (A) to spin.");
        panels.update(telemetry);
    }

    @Override
    public void loop() {
        double t = System.nanoTime() / 1e9;
        double velocity = shooter.getVelocity();

        /* ---------- INPUT ---------- */
        boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down;
        boolean left = gamepad1.dpad_left, right = gamepad1.dpad_right;
        boolean cross = gamepad1.cross, triangle = gamepad1.triangle;
        boolean rb = gamepad1.right_bumper, lb = gamepad1.left_bumper;

        if (cross && !lCross) { spinning = !spinning; restartMeasurement(t); }
        if (right && !lRight) stepIndex = Math.min(stepIndex + 1, STEPS.length - 1);
        if (left && !lLeft) stepIndex = Math.max(stepIndex - 1, 0);
        if (up && !lUp) F += STEPS[stepIndex];
        if (down && !lDown) F -= STEPS[stepIndex];
        if (rb && !lRb) TARGET += TARGET_STEP;
        if (lb && !lLb) TARGET -= TARGET_STEP;
        if (triangle && !lTriangle && F == appliedF && TARGET == appliedTarget) {
            double suggested = suggestedF(t);
            if (!Double.isNaN(suggested)) F = suggested;
        }
        lUp = up; lDown = down; lLeft = left; lRight = right;
        lCross = cross; lTriangle = triangle; lRb = rb; lLb = lb;

        /* ---------- MOTOR (also picks up edits made in Panels) ---------- */
        F = Range.clip(F, 0, MAX_F);
        TARGET = Range.clip(TARGET, 0, MAX_SHOOTER_VELOCITY);
        if (F != appliedF) {
            shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(0, 0, 0, F));
            restartMeasurement(t);
            appliedF = F;
        }
        if (TARGET != appliedTarget) {
            restartMeasurement(t);
            appliedTarget = TARGET;
        }
        shooter.setVelocity(spinning ? TARGET : 0);

        if (spinning && t - changedSec >= SETTLE_SEC) {
            sum += velocity;
            samples++;
        }

        /* ---------- TELEMETRY ---------- */
        double command = spinning ? TARGET : 0;
        double suggested = suggestedF(t);
        panels.addData("Target", command);
        panels.addData("Actual", velocity);
        panels.addData("Error", command - velocity);
        panels.addData("F", F);
        panels.addData("Step", STEPS[stepIndex]);
        if (battery != null) panels.addData("Battery (V)", battery.getVoltage());
        if (!spinning) {
            panels.addData("Suggested F", "flywheel OFF (cross to spin)");
        } else if (saturated()) {
            panels.addData("Suggested F", "F x target is already full power: lower F or the target");
        } else if (Double.isNaN(suggested)) {
            panels.addData("Suggested F", "measuring... (or no encoder reading)");
        } else {
            panels.addData("Average (ticks/s)", sum / samples);
            panels.addData("Suggested F", String.format("%.3f   (triangle to use it)", suggested));
        }
        panels.addData("Paste into BioBuzzConfig", String.format("SHOOTER_F = %.3f", F));
        panels.update(telemetry);
    }

    @Override
    public void stop() {
        shooter.setVelocity(0); // P is 0, so it coasts
    }

    private void restartMeasurement(double t) {
        changedSec = t;
        sum = 0;
        samples = 0;
    }

    private boolean saturated() {
        return F * TARGET >= FULL_POWER;
    }

    /** F scaled by target / measured average, or NaN until a valid measurement is ready. */
    private double suggestedF(double t) {
        if (!spinning || saturated() || samples == 0 || t - changedSec < SETTLE_SEC + AVERAGE_SEC) return Double.NaN;
        double average = sum / samples;
        if (average < 50 || F <= 0 || TARGET <= 0) return Double.NaN; // not really spinning / wrong direction
        return Range.clip(F * TARGET / average, 0, MAX_F);
    }
}
