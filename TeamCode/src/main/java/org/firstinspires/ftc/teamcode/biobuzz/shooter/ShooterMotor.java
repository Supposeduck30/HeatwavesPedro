package org.firstinspires.ftc.teamcode.biobuzz.shooter;

import static org.firstinspires.ftc.teamcode.biobuzz.teleop.BioBuzzConfig.SHOOTER;
import static org.firstinspires.ftc.teamcode.biobuzz.teleop.BioBuzzConfig.SHOOTER_ENCODER_REVERSED;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorImplEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/**
 * The shooter motor when its encoder counts backwards relative to its power (setDirection can't fix that: it flips
 * both). Velocity and position are negated, and so are the target and the PIDF gains sent to the hub, so the hub's
 * feedback is correct and the wheel keeps spinning the same way:
 * (-F)(-T) + (-P)((-T) - (-v)) = F*T + P*(T - v).
 * Use setVelocity() in RUN_USING_ENCODER and setPower() in RUN_WITHOUT_ENCODER (a non-zero setPower() in
 * RUN_USING_ENCODER is not corrected).
 */
public class ShooterMotor extends DcMotorImplEx {

    /** The shooter motor, corrected if SHOOTER_ENCODER_REVERSED is true. */
    public static DcMotorEx get(HardwareMap hardwareMap) {
        DcMotorEx motor = hardwareMap.get(DcMotorEx.class, SHOOTER);
        return SHOOTER_ENCODER_REVERSED ? new ShooterMotor(motor) : motor;
    }

    private ShooterMotor(DcMotorEx motor) {
        super(motor.getController(), motor.getPortNumber(), motor.getDirection(), motor.getMotorType());
    }

    @Override
    public synchronized void setVelocity(double angularRate) {
        super.setVelocity(-angularRate);
    }

    @Override
    public synchronized void setVelocity(double angularRate, AngleUnit unit) {
        super.setVelocity(-angularRate, unit);
    }

    @Override
    public synchronized double getVelocity() {
        return -super.getVelocity();
    }

    @Override
    public synchronized double getVelocity(AngleUnit unit) {
        return -super.getVelocity(unit);
    }

    @Override
    public synchronized int getCurrentPosition() {
        return -super.getCurrentPosition();
    }

    /** setVelocityPIDFCoefficients() comes through here too. */
    @Override
    public void setPIDFCoefficients(DcMotor.RunMode mode, PIDFCoefficients c) {
        super.setPIDFCoefficients(mode, new PIDFCoefficients(-c.p, -c.i, -c.d, -c.f, c.algorithm));
    }
}
