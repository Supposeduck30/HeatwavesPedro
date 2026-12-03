package org.firstinspires.ftc.teamcode.biobuzz.teleop;

import static org.firstinspires.ftc.teamcode.biobuzz.teleop.BioBuzzConfig.*;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/**
 * Is the shooter encoder counting? Open loop only (RUN_WITHOUT_ENCODER): no P or F involved.
 * The blocker stays closed; do not feed balls. The wheel only spins while a button is held.
 *
 * gamepad1 (hold): A (cross) = 0.3, B (circle) = 0.6, X (square) = 1.0.  If several are held, the lowest wins.
 * gamepad1 Y (triangle) = reset the encoder and the max velocity.
 *
 * Values are shown on the Driver Station and in Panels.
 */
@TeleOp(name = "Shooter Encoder Diagnostic", group = "BioBuzz")
public class ShooterEncoderDiagnostic extends OpMode {

    private DcMotorEx shooter;
    private VoltageSensor battery;
    private TelemetryManager panels;
    private double maxAbsVelocity;
    private boolean lastY;

    @Override
    public void init() {
        shooter = hardwareMap.get(DcMotorEx.class, SHOOTER);
        shooter.setDirection(SHOOTER_DIR);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        resetEncoder();
        hardwareMap.get(Servo.class, BLOCKER).setPosition(BLOCKER_BLOCK);
        if (hardwareMap.voltageSensor.iterator().hasNext()) battery = hardwareMap.voltageSensor.iterator().next();

        panels = PanelsTelemetry.INSTANCE.getTelemetry();
        panels.addData("Status", "Ready. Hold A / B / X = 0.3 / 0.6 / 1.0 power, Y = reset encoder.");
        panels.update(telemetry);
    }

    @Override
    public void loop() {
        boolean y = gamepad1.y;
        if (y && !lastY) resetEncoder();
        lastY = y;

        double power = gamepad1.a ? 0.3 : gamepad1.b ? 0.6 : gamepad1.x ? 1.0 : 0;
        shooter.setPower(power);

        double velocity = shooter.getVelocity();
        maxAbsVelocity = Math.max(maxAbsVelocity, Math.abs(velocity));

        panels.addData("RAW_position", shooter.getCurrentPosition());
        panels.addData("RAW_velocity_tps", velocity);
        panels.addData("RAW_maxAbsVelocity_tps", maxAbsVelocity);
        panels.addData("RAW_commandedPower", power);
        panels.addData("RAW_current_A", shooter.getCurrent(CurrentUnit.AMPS));
        panels.addData("RAW_runMode", shooter.getMode().toString());
        panels.addData("RAW_direction", shooter.getDirection().toString());
        panels.addData("RAW_battery_V", battery == null ? Double.NaN : battery.getVoltage());
        panels.update(telemetry);
    }

    @Override
    public void stop() {
        shooter.setPower(0);
    }

    private void resetEncoder() {
        shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        maxAbsVelocity = 0;
    }
}
