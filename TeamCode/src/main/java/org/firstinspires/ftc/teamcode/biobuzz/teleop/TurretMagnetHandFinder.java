package org.firstinspires.ftc.teamcode.biobuzz.teleop;

import static org.firstinspires.ftc.teamcode.biobuzz.teleop.BioBuzzConfig.*;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.TouchSensor;

/**
 * Turn the turret by hand, get the number to paste into TURRET_LIMIT_ANGLE_DEG. The motor never gets power.
 *
 *   1. Point the turret straight forward, THEN press init. Press start.
 *   2. Turn it CLOCKWISE by hand, slowly, until the screen says "MAGNET DETECTED".
 *   3. The first clockwise hit is frozen on screen as "PASTE THIS". Copy it into BioBuzzConfig.TURRET_LIMIT_ANGLE_DEG.
 *
 * That is the same thing the teleop homing does (clockwise from wherever it is, first magnet hit = home), so the
 * number matches. The angle is wrapped to one turn, so it doesn't matter how many turns you spin first.
 *
 * gamepad1 square = forget the frozen number and measure again (keeps the angle, so no need to re-point it),
 *          triangle = the turret is pointing straight forward right now (re-zero to 90).
 */
@TeleOp(name = "Turret Magnet Hand Finder", group = "BioBuzz Tuning")
public class TurretMagnetHandFinder extends OpMode {

    private DcMotorEx motor;
    private TouchSensor limit;

    private int offsetTicks = 0;
    private int prevTicks;
    private int lastDir = 0; // +1 = counter-clockwise (angle up), -1 = clockwise
    private boolean prevPressed;
    private double foundAngle = Double.NaN;
    private boolean lSquare, lTriangle;

    @Override
    public void init() {
        motor = hardwareMap.get(DcMotorEx.class, TURRET);
        motor.setDirection(TURRET_DIR); // same as BioBuzzTurret, so the angle reads the same
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT); // easy to turn by hand
        motor.setPower(0);
        limit = hardwareMap.tryGet(TouchSensor.class, TURRET_LIMIT);

        prevTicks = motor.getCurrentPosition();
        prevPressed = pressed();
        telemetry.addData("Status", limit == null
                ? "NO \"" + TURRET_LIMIT + "\" in the robot config (add it as a REV Touch Sensor)"
                : "Ready. Turret must be pointing straight forward right now.");
        telemetry.update();
    }

    @Override
    public void loop() {
        if (gamepad1.square && !lSquare) foundAngle = Double.NaN;
        if (gamepad1.triangle && !lTriangle) offsetTicks = -motor.getCurrentPosition();
        lSquare = gamepad1.square;
        lTriangle = gamepad1.triangle;

        int ticks = motor.getCurrentPosition();
        if (ticks != prevTicks) lastDir = Integer.signum(ticks - prevTicks);
        prevTicks = ticks;

        double angle = TURRET_START_ANGLE_DEG + (ticks + offsetTicks) / TURRET_TICKS_PER_DEGREE;
        boolean now = pressed();

        // First time the magnet turns on while turning clockwise = the home edge. Freeze it.
        if (now && !prevPressed && lastDir < 0 && Double.isNaN(foundAngle)) {
            foundAngle = wrap180(angle);
        }
        prevPressed = now;

        telemetry.addData("MAGNET", limit == null ? "no switch in config" : (now ? "MAGNET DETECTED" : "clear"));
        telemetry.addData("Turret angle (front = 90)", "%.2f", wrap180(angle));
        telemetry.addData("Turning", lastDir < 0 ? "clockwise" : (lastDir > 0 ? "counter-clockwise (wrong way)" : "-"));
        if (Double.isNaN(foundAngle)) {
            telemetry.addData("PASTE THIS", now
                    ? "- (already on the magnet: turn counter-clockwise off it, then clockwise back in)"
                    : "- (turn clockwise until MAGNET DETECTED)");
        } else {
            telemetry.addData("PASTE THIS", "TURRET_LIMIT_ANGLE_DEG = %.2f;", foundAngle);
            telemetry.addData("", "square = measure again");
        }
        telemetry.addData("Currently in config", "%.2f", TURRET_LIMIT_ANGLE_DEG);
        telemetry.update();
    }

    @Override
    public void stop() {
        motor.setPower(0);
    }

    private boolean pressed() {
        return limit != null && limit.isPressed();
    }

    /** Same angle, moved into -180..180 by whole turns. */
    private static double wrap180(double deg) {
        deg %= 360.0;
        if (deg > 180.0) deg -= 360.0;
        if (deg <= -180.0) deg += 360.0;
        return deg;
    }
}
