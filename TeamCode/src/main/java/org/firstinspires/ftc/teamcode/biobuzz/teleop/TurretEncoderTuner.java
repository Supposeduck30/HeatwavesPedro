package org.firstinspires.ftc.teamcode.biobuzz.teleop;

import static org.firstinspires.ftc.teamcode.biobuzz.teleop.BioBuzzConfig.*;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

/**
 * Checks the turret gear ratio by hand. The motor never gets power.
 *
 *   1. Put a tape mark on the turret and one on the robot so you can line them up exactly with the turret facing
 *      straight forward (90). Line them up, THEN press init. Press start.
 *   2. Turn the turret by hand, either way, a few WHOLE turns (more = more accurate, 3-5 is good), and stop with the
 *      marks lined up exactly again.
 *   3. The screen shows the measured ticks per degree. Copy it into BioBuzzConfig.TURRET_TICKS_PER_DEGREE if it's off.
 *
 * The number of turns is worked out from the ticks (rounded to the nearest whole turn), so you don't have to count, as
 * long as the config ratio is within about 40% of the truth.
 *
 * gamepad1 triangle = the turret is lined up forward right now (re-zero, start a new measurement).
 */
@TeleOp(name = "Turret Encoder Tuner", group = "BioBuzz Tuning")
public class TurretEncoderTuner extends OpMode {

    private DcMotorEx motor;
    private int zeroTicks = 0;
    private boolean lTriangle;

    @Override
    public void init() {
        motor = hardwareMap.get(DcMotorEx.class, TURRET);
        motor.setDirection(TURRET_DIR); // same as BioBuzzTurret, so CCW reads positive
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT); // easy to turn by hand
        motor.setPower(0);
        zeroTicks = motor.getCurrentPosition();
        telemetry.addData("Status", "Ready. Turret must be lined up straight forward right now.");
        telemetry.update();
    }

    @Override
    public void loop() {
        if (gamepad1.triangle && !lTriangle) zeroTicks = motor.getCurrentPosition();
        lTriangle = gamepad1.triangle;

        int ticks = motor.getCurrentPosition() - zeroTicks;
        double expectedPerTurn = TURRET_TICKS_PER_DEGREE * 360.0;
        double angle = TURRET_START_ANGLE_DEG + ticks / TURRET_TICKS_PER_DEGREE;
        long turns = Math.round(Math.abs(ticks) / expectedPerTurn);

        telemetry.addData("Ticks since forward", ticks);
        telemetry.addData("Angle by config ratio (0-360)", "%.2f  (%s)", BioBuzzTurret.wrap360(angle),
                ticks > 0 ? "counter-clockwise" : ticks < 0 ? "clockwise" : "-");
        telemetry.addData("Config", "%.4f ticks/deg = %.1f ticks per turret turn",
                TURRET_TICKS_PER_DEGREE, expectedPerTurn);

        if (turns == 0) {
            telemetry.addData("Measured", "- (turn it whole turns and line the marks up again)");
        } else {
            double perTurn = Math.abs(ticks) / (double) turns;
            double perDeg = perTurn / 360.0;
            double errorPct = (perDeg / TURRET_TICKS_PER_DEGREE - 1.0) * 100.0;
            double degOffPerTurn = 360.0 * (perDeg / TURRET_TICKS_PER_DEGREE - 1.0);
            telemetry.addData("Whole turns (rounded)", turns);
            telemetry.addData("Measured", "%.1f ticks per turret turn", perTurn);
            telemetry.addData("PASTE THIS", "TURRET_TICKS_PER_DEGREE = %.5f;", perDeg);
            telemetry.addData("Config is off by", "%.2f%%  (= %.1f deg of error per full turret turn)",
                    errorPct, degOffPerTurn);
            telemetry.addData("Gear ratio (turret/motor)", "measured %.4f, config %.4f",
                    perTurn / TURRET_MOTOR_TICKS_PER_REV, TURRET_GEAR_TEETH_TURRET / TURRET_GEAR_TEETH_MOTOR);
        }
        telemetry.addData("", "gamepad1 triangle = lined up forward now (re-zero)");
        telemetry.update();
    }

    @Override
    public void stop() {
        motor.setPower(0);
    }
}
