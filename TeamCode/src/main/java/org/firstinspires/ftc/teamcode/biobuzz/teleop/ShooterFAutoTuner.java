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
 * Finds the shooter F by itself: P = I = D = 0, spin to TARGET, average the speed, scale F, repeat.
 * The wheel starts as soon as you press PLAY. No balls (the blocker stays closed). Use a charged battery.
 * Uses ShooterMotor (encoder sign corrected): a negative or missing reading stops with "check encoder".
 * Panels graph keys: "Target", "Actual". Paste FINAL F into ShooterPAutoTuner and SHOOTER_F in BioBuzzConfig.
 */
@TeleOp(name = "Shooter F Auto Tuner", group = "BioBuzz")
public class ShooterFAutoTuner extends LinearOpMode {

    private static final double START_F = 12.5;
    private static final double TARGET = 1400; // ticks/s
    private static final int MAX_ROUNDS = 10;
    private static final double SETTLE_SEC = 2.0;
    private static final double AVERAGE_SEC = 1.5;
    private static final double TOLERANCE_PERCENT = 1.0;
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
        show(0, START_F, 0);

        waitForStart();

        double f = START_F;
        double average = 0;
        String finalStatus = "NOT within " + TOLERANCE_PERCENT + "% after " + MAX_ROUNDS + " rounds (F is the last estimate)";

        for (int round = 1; round <= MAX_ROUNDS && opModeIsActive(); round++) {
            shooter.setVelocityPIDFCoefficients(0, 0, 0, f);
            shooter.setVelocity(TARGET);
            status = "Round " + round + ": settling";
            run(SETTLE_SEC, f, average);
            status = "Round " + round + ": measuring";
            average = run(AVERAGE_SEC, f, average);
            if (!opModeIsActive()) break;

            double errorPercent = (average - TARGET) / TARGET * 100;
            results.add(String.format("Round %d: F=%.3f  avg=%.0f  error=%+.1f%%", round, f, average, errorPercent));
            if (average < MIN_VALID_VELOCITY) {
                finalStatus = "STOPPED: check encoder (average " + Math.round(average) + "; negative = counting backwards)";
                break;
            }
            if (Math.abs(errorPercent) <= TOLERANCE_PERCENT) {
                finalStatus = "DONE: within " + TOLERANCE_PERCENT + "% of target";
                break;
            }
            f *= TARGET / average;
        }

        shooter.setVelocity(0); // P is 0, so it coasts
        status = finalStatus;
        while (opModeIsActive()) {
            panels.addData("FINAL F", String.format("%.3f", f));
            show(0, f, average);
            idle();
        }
    }

    /** Runs for the given time while updating telemetry; returns the average velocity. */
    private double run(double seconds, double f, double lastAverage) {
        ElapsedTime timer = new ElapsedTime();
        double sum = 0;
        int samples = 0;
        while (opModeIsActive() && timer.seconds() < seconds) {
            sum += show(TARGET, f, lastAverage);
            samples++;
            idle();
        }
        return samples > 0 ? sum / samples : 0;
    }

    /** Sends everything to Panels and the Driver Station; returns the velocity it showed. */
    private double show(double target, double f, double lastAverage) {
        double velocity = shooter.getVelocity();
        panels.addData("Status", status);
        panels.addData("Target", target);
        panels.addData("Actual", velocity);
        panels.addData("F now", f);
        panels.addData("Last average velocity", String.format("%.0f", lastAverage));
        for (String line : results) panels.addLine(line);
        panels.update(telemetry);
        return velocity;
    }
}
