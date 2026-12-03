package org.firstinspires.ftc.teamcode.biobuzz.teleop;

import static org.firstinspires.ftc.teamcode.biobuzz.teleop.BioBuzzConfig.*;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.ArrayList;
import java.util.List;

import org.firstinspires.ftc.teamcode.biobuzz.shooter.ShooterMotor;

/**
 * Finds the shooter P by itself. Run ShooterFAutoTuner first and paste its FINAL F into F below.
 * For each P: hold START_FRACTION of TARGET, step to TARGET, measure recovery, overshoot and wobble.
 * The wheel starts as soon as you press PLAY. No balls (the blocker stays closed).
 * Uses ShooterMotor (encoder sign corrected): a negative or missing reading stops with "check encoder".
 * Panels graph keys: "Target", "Actual".
 */
@TeleOp(name = "Shooter P Auto Tuner", group = "BioBuzz")
public class ShooterPAutoTuner extends LinearOpMode {

    private static final double F = 12.511; // from Shooter F Auto Tuner; paste a new FINAL F here
    private static final double TARGET = 1400; // ticks/s
    private static final double[] P_VALUES = {0.5, 1, 2, 3, 4, 6, 8, 10, 13, 16, 20, 25};
    private static final double START_FRACTION = 0.75;
    private static final double HOLD_SEC = 1.5;
    private static final double WATCH_SEC = 2.5;
    private static final double WOBBLE_WINDOW_SEC = 1.0;
    private static final double RECOVERED_WITHIN = 40; // ticks/s
    private static final double MAX_OVERSHOOT = 60;    // ticks/s
    private static final double MAX_WOBBLE = 30;       // ticks/s
    private static final double RECOMMENDED_FACTOR = 0.8;
    private static final double MIN_VALID_VELOCITY = 50;

    private DcMotorEx shooter;
    private TelemetryManager panels;
    private final List<String> results = new ArrayList<>();
    private String status = "Ready. Press PLAY: the wheel spins up.";

    @Override
    public void runOpMode() {
        shooter = ShooterMotor.get(hardwareMap);
        shooter.setDirection(SHOOTER_DIR);
        shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        hardwareMap.get(Servo.class, BLOCKER).setPosition(BLOCKER_BLOCK);
        panels = PanelsTelemetry.INSTANCE.getTelemetry();
        show(0);

        waitForStart();

        double bestP = Double.NaN;
        double bestRecovery = Double.POSITIVE_INFINITY;
        String finalStatus = "DONE: tested every P";

        for (double p : P_VALUES) {
            if (!opModeIsActive()) break;
            shooter.setVelocityPIDFCoefficients(p, 0, 0, F);

            /* ---------- HOLD BELOW TARGET ---------- */
            double low = TARGET * START_FRACTION;
            status = String.format("P=%.1f: holding %.0f", p, low);
            shooter.setVelocity(low);
            ElapsedTime timer = new ElapsedTime();
            double startVelocity = 0;
            while (opModeIsActive() && timer.seconds() < HOLD_SEC) {
                startVelocity = show(low);
                idle();
            }
            if (!opModeIsActive()) break;
            if (startVelocity < MIN_VALID_VELOCITY) { // backwards / missing encoder: a higher P would run away
                finalStatus = "STOPPED: check encoder (velocity " + Math.round(startVelocity) + "; negative = counting backwards)";
                break;
            }

            /* ---------- STEP TO TARGET ---------- */
            status = String.format("P=%.1f: step to target", p);
            shooter.setVelocity(TARGET);
            timer.reset();
            double recovery = Double.NaN;
            double max = Double.NEGATIVE_INFINITY;
            double lateMax = Double.NEGATIVE_INFINITY, lateMin = Double.POSITIVE_INFINITY;
            while (opModeIsActive() && timer.seconds() < WATCH_SEC) {
                double velocity = show(TARGET);
                double t = timer.seconds();
                if (Double.isNaN(recovery) && Math.abs(velocity - TARGET) <= RECOVERED_WITHIN) recovery = t;
                max = Math.max(max, velocity);
                if (t >= WATCH_SEC - WOBBLE_WINDOW_SEC) {
                    lateMax = Math.max(lateMax, velocity);
                    lateMin = Math.min(lateMin, velocity);
                }
                idle();
            }
            if (!opModeIsActive()) break;

            double overshoot = max - TARGET;
            double wobble = lateMax - lateMin;
            boolean stable = !Double.isNaN(recovery) && overshoot <= MAX_OVERSHOOT && wobble <= MAX_WOBBLE;
            results.add(String.format("P=%.1f %s  recovery=%s  overshoot=%.0f  wobble=%.0f  (started at %.0f)",
                    p, stable ? "STABLE" : "unstable",
                    Double.isNaN(recovery) ? "never" : String.format("%.2fs", recovery),
                    overshoot, wobble, startVelocity));

            if (stable) {
                if (recovery < bestRecovery) {
                    bestRecovery = recovery;
                    bestP = p;
                }
            } else if (!Double.isNaN(bestP)) {
                finalStatus = "DONE: P=" + p + " went unstable, stopped testing";
                break;
            }
        }

        shooter.setVelocityPIDFCoefficients(0, 0, 0, F); // P = 0 so it coasts instead of braking hard
        shooter.setVelocity(0);
        status = finalStatus;
        while (opModeIsActive()) {
            panels.addData("BEST P", Double.isNaN(bestP) ? "none was stable" : String.format("%.2f", bestP));
            panels.addData("RECOMMENDED P", Double.isNaN(bestP) ? "-" : String.format("%.2f", bestP * RECOMMENDED_FACTOR));
            show(0);
            idle();
        }
    }

    /** Sends everything to Panels and the Driver Station; returns the velocity it showed. */
    private double show(double target) {
        double velocity = shooter.getVelocity();
        panels.addData("Status", status);
        panels.addData("Target", target);
        panels.addData("Actual", velocity);
        for (String line : results) panels.addLine(line);
        panels.update(telemetry);
        return velocity;
    }
}
