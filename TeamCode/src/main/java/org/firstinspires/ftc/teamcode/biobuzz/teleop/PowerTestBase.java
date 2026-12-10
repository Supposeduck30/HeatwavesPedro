package org.firstinspires.ftc.teamcode.biobuzz.teleop;

import static org.firstinspires.ftc.teamcode.biobuzz.teleop.BioBuzzConfig.*;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.biobuzz.shooter.ShooterMotor;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.List;

/**
 * "Power Test Red / Blue": the shooter on RAW power (no PIDF, no regression), with the teleop's turret tracking.
 * Use {@link PowerTestRed} or {@link PowerTestBlue}.
 *
 * START: the alliance's default start pose (BioBuzzAlliance.startPose), turret straight forward, then init.
 *
 * gamepad1: left stick = drive/strafe, right stick = turn, triangle = reset pose, cross = toggle flower
 * gamepad2: square = shooter ON / OFF (SHOOTER_POWER, default 0.5 raw power),
 *           right trigger (hold) = shoot (blocker open + intake + transfer), right bumper = intake + transfer,
 *           left bumper = intake only, cross = reverse both, triangle (hold) = open blocker,
 *           dpad left / right = turret trim (1 deg per tap), options = turret straight forward (re-zero)
 * Turret: the same ShotSolver + aimAtAngle as the teleop (same goal points, same gains).
 * Panels (Configurables -> "PowerTestBase"): SHOOTER_POWER.
 */
@Configurable
public abstract class PowerTestBase extends OpMode {

    /** Raw shooter power while the shooter is on (no velocity control). */
    public static double SHOOTER_POWER = 0.5;

    private final BioBuzzAlliance alliance;

    private Follower follower;
    private DcMotorEx shooter;
    private DcMotor intake, transfer;
    private Servo blocker, flower;
    // private BallIndicator ballIndicator; // distance sensor + RGB light
    private BioBuzzTurret turret;
    private ShotSolver solver;

    private List<LynxModule> hubs;
    private final WriteCache shooterCache = new WriteCache(0);
    private final WriteCache intakeCache = new WriteCache(0), transferCache = new WriteCache(0);
    private final WriteCache blockerCache = new WriteCache(0), flowerCache = new WriteCache(0);

    private boolean shooterOn = false;
    private boolean flowerActive = false;
    private boolean lSquare, lG1Cross, lLeft, lRight;
    private boolean firstLoop = true;

    protected PowerTestBase(BioBuzzAlliance alliance) {
        this.alliance = alliance;
    }

    @Override
    public void init() {
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        clearBulkCache();

        follower = Constants.create(hardwareMap);
        follower.setPose(alliance.startPose);

        shooter  = ShooterMotor.get(hardwareMap);
        intake   = hardwareMap.get(DcMotor.class, INTAKE);
        transfer = hardwareMap.get(DcMotor.class, TRANSFER);
        blocker  = hardwareMap.get(Servo.class, BLOCKER);
        flower   = hardwareMap.get(Servo.class, FLOWER);

        shooter.setDirection(SHOOTER_DIR);
        intake.setDirection(INTAKE_DIR);
        transfer.setDirection(TRANSFER_DIR);

        // Raw power: no hub velocity loop. (ShooterMotor still reports the velocity with the right sign.)
        shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        blocker.setPosition(BLOCKER_BLOCK);
        flower.setPosition(FLOWER_REST);
        blockerCache.changed(BLOCKER_BLOCK);
        flowerCache.changed(FLOWER_REST);
        // ballIndicator = new BallIndicator(hardwareMap);

        turret = new BioBuzzTurret(hardwareMap, alliance); // encoder reset here = straight forward
        solver = new ShotSolver(alliance);

        telemetry.addData("Status", "Initialized (" + alliance + " power test)");
        telemetry.addData("Start pose", "%.1f, %.1f, %.0f deg  (place the robot here, turret forward)",
                alliance.startPose.x(), alliance.startPose.y(), Math.toDegrees(alliance.startPose.heading()));
        telemetry.addData("Shooter", "gamepad2 square = on/off at %.2f power", SHOOTER_POWER);
        telemetry.update();
    }

    @Override
    public void loop() {
        clearBulkCache(); // FIRST: fresh hub readings for this loop
        follower.update();
        if (firstLoop) { // let the localizer settle
            firstLoop = false;
            return;
        }

        if (gamepad1.triangle) follower.setPose(alliance.resetPose);
        follower.manual(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);
        Pose pose = follower.pose();

        /* ---------- TURRET: the teleop's tracking ---------- */
        boolean shooting = gamepad2.right_trigger > 0.1;
        if (gamepad2.dpad_left && !lLeft) turret.adjustTrim(TURRET_TRIM_STEP_DEG, 1.0);
        if (gamepad2.dpad_right && !lRight) turret.adjustTrim(-TURRET_TRIM_STEP_DEG, 1.0);
        lLeft = gamepad2.dpad_left;
        lRight = gamepad2.dpad_right;
        if (gamepad2.options) turret.resetEncoder();
        solver.update(pose);
        turret.aimAtAngle(solver.getTurretAngleDeg());

        /* ---------- SHOOTER: raw power, square toggles ---------- */
        if (gamepad2.square && !lSquare) shooterOn = !shooterOn;
        lSquare = gamepad2.square;
        double shooterPower = shooterOn ? SHOOTER_POWER : 0.0;
        if (shooterCache.changed(shooterPower)) shooter.setPower(shooterPower);

        double blockerPos = shooting || gamepad2.triangle ? BLOCKER_OPEN : BLOCKER_BLOCK;
        if (blockerCache.changed(blockerPos)) blocker.setPosition(blockerPos);

        if (gamepad1.cross && !lG1Cross) flowerActive = !flowerActive;
        lG1Cross = gamepad1.cross;
        double flowerPos = flowerActive ? FLOWER_ACTIVE : FLOWER_REST;
        if (flowerCache.changed(flowerPos)) flower.setPosition(flowerPos);

        double intakePower = 0, transferPower = 0;
        if (gamepad2.cross) {
            intakePower = INTAKE_REVERSE_POWER;
            transferPower = TRANSFER_REVERSE_POWER;
        } else if (shooting) {
            intakePower = PIDF_INTAKE_TRANSFER_POWER;
            transferPower = PIDF_INTAKE_TRANSFER_POWER;
        } else if (gamepad2.left_bumper) {
            intakePower = INTAKE_IN_POWER;
        } else if (gamepad2.right_bumper) {
            intakePower = INTAKE_IN_POWER;
            transferPower = TRANSFER_IN_POWER;
        }
        if (intakeCache.changed(intakePower)) intake.setPower(intakePower);
        if (transferCache.changed(transferPower)) transfer.setPower(transferPower);

        /* ---------- TELEMETRY ---------- */
        telemetry.addData("Shooter", "%s  power %.2f, velocity %.0f ticks/s  (gamepad2 square)",
                shooterOn ? "ON" : "off", shooterPower, shooter.getVelocity());
        telemetry.addData("Distance (in)", "%.1f", solver.getDistance());
        telemetry.addData("Goal", "%s (%.2f, %.2f)", solver.zoneName(), solver.getGoalX(), solver.getGoalY());
        telemetry.addData("X / Y / heading", "%.1f / %.1f / %.1f deg", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Turret angle / target", "%.1f / %.1f", turret.getAngle(), turret.getTargetAngle());
        telemetry.addData("Turret error (deg)", "%.1f", turret.getError());
        telemetry.addData("Turret trim (deg)", "%.1f", turret.getTrim());
        telemetry.addData("Shooting", shooting ? "YES" : "no");
        // ballIndicator.update();
        // ballIndicator.addTelemetry(telemetry);
        telemetry.update();
    }

    /** MANUAL bulk caching: throw away last loop's readings so the next read gets one fresh bulk read per hub. */
    private void clearBulkCache() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
    }

    @Override
    public void stop() {
        turret.stop();
        shooter.setPower(0);
        intake.setPower(0);
        transfer.setPower(0);
        // The hubs keep their caching mode into the NEXT OpMode: put them back to AUTO like the teleop does.
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
    }
}
