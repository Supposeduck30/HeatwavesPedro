package org.firstinspires.ftc.teamcode.biobuzz.teleop;

import static org.firstinspires.ftc.teamcode.biobuzz.teleop.BioBuzzConfig.*;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.biobuzz.shooter.ShooterMotor;

import java.util.List;

/**
 * Shoot-on-the-move flight time data collection (distance -> ball flight time, for a fit in Desmos).
 * Use {@link ShootOnTheMoveTunerRed} or {@link ShootOnTheMoveTunerBlue}. Same setup as the Regression Test.
 *
 * START: always the teleop's default start pose for the alliance (BioBuzzAlliance.startPose), never the pose from an
 * auto. Place the robot there, turret straight forward, then press init.
 *
 * The turret aims exactly like the teleop (same ShotSolver, same aimAtAngle call, same loop speed), and the distance
 * shown is the same number the teleop feeds the regression.
 * FLYWHEEL: by default the TELEOP's velocity for this distance (regression, floor MIN_SHOOTER_VELOCITY), so the flight
 * times you measure are the ones the match shots will have. Panels USE_TELEOP_VELOCITY = false = manual TARGET_VELOCITY
 * (gamepad2 dpad), only if you're testing a different velocity.
 *
 * TELEMETRY: the distance only (driver station + Panels).
 *
 * HOW TO COLLECT (robot STILL for every shot): drive to a spot, write down the distance, film the shot from the side in
 * slow-mo (240 fps). In the video count frames from the ball leaving the flywheel to it crossing the goal:
 * flight time (s) = frames / 240. Repeat at 4-6 distances, near to far, then in Desmos:
 *     D = [ distances ]      T = [ your times ]      T ~ m D + b
 * m = seconds per inch, b = intercept (s). Those are what the new shoot on the move will use.
 *
 * gamepad1: left stick = drive/strafe, right stick = turn, triangle = reset pose, cross = toggle flower
 * gamepad2: right trigger (hold) = shoot, right bumper = intake + transfer, left bumper = intake only,
 *           cross = reverse both, triangle (hold) = open blocker, options = turret straight forward (re-zero),
 *           dpad up / down = velocity + / - BIG_STEP, right / left = + / - SMALL_STEP (only with USE_TELEOP_VELOCITY off)
 * Panels (Configurables -> "ShootOnTheMoveTunerBase"): USE_TELEOP_VELOCITY, TARGET_VELOCITY, BIG_STEP, SMALL_STEP.
 * Panels graph key: "Distance".
 */
@Configurable
public abstract class ShootOnTheMoveTunerBase extends OpMode {

    // ================= EDITABLE IN PANELS =================
    /** true = flywheel at the teleop's velocity for the current distance. false = TARGET_VELOCITY (dpad). */
    public static boolean USE_TELEOP_VELOCITY = true;
    /** Manual flywheel target (ticks/s), only used with USE_TELEOP_VELOCITY = false. */
    public static double TARGET_VELOCITY = SHOOTER_FIXED_VELOCITY + PIDF_VELOCITY_OFFSET;
    /** gamepad2 dpad up / down step (ticks/s). */
    public static double BIG_STEP = 50;
    /** gamepad2 dpad right / left step (ticks/s). */
    public static double SMALL_STEP = 10;
    // ======================================================

    /** Same as the teleop: flywheel target changes smaller than this (ticks/s) are not re-sent. */
    private static final double SHOOTER_WRITE_TOLERANCE = 2.0;

    private final BioBuzzAlliance alliance;

    private Follower follower;
    private DcMotorEx shooter;
    private DcMotor intake, transfer;
    private Servo blocker, flower;
    // private BallIndicator ballIndicator; // distance sensor + RGB light
    private BioBuzzTurret turret;
    private ShotSolver solver;
    private TelemetryManager panels;

    // Loop time, same as the teleop: one bulk read per hub per loop, and only send writes that changed.
    private List<LynxModule> hubs;
    private final WriteCache shooterCache = new WriteCache(SHOOTER_WRITE_TOLERANCE);
    private final WriteCache intakeCache = new WriteCache(0), transferCache = new WriteCache(0);
    private final WriteCache blockerCache = new WriteCache(0), flowerCache = new WriteCache(0);

    private boolean flowerActive = false;
    private boolean lastG1Cross, lUp, lDown, lLeft, lRight;
    private boolean firstLoop = true;

    protected ShootOnTheMoveTunerBase(BioBuzzAlliance alliance) {
        this.alliance = alliance;
    }

    @Override
    public void init() {
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
        clearBulkCache();

        follower = Constants.create(hardwareMap);
        follower.setPose(alliance.startPose); // always the teleop default start pose, never the auto's

        shooter  = ShooterMotor.get(hardwareMap);
        intake   = hardwareMap.get(DcMotor.class, INTAKE);
        transfer = hardwareMap.get(DcMotor.class, TRANSFER);
        blocker  = hardwareMap.get(Servo.class, BLOCKER);
        flower   = hardwareMap.get(Servo.class, FLOWER);

        shooter.setDirection(SHOOTER_DIR);
        intake.setDirection(INTAKE_DIR);
        transfer.setDirection(TRANSFER_DIR);

        shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(SHOOTER_P, SHOOTER_I, SHOOTER_D, SHOOTER_F));

        blocker.setPosition(BLOCKER_BLOCK);
        flower.setPosition(FLOWER_REST);
        blockerCache.changed(BLOCKER_BLOCK);
        flowerCache.changed(FLOWER_REST);
        // ballIndicator = new BallIndicator(hardwareMap);

        turret = new BioBuzzTurret(hardwareMap, alliance); // encoder reset here = straight forward
        solver = new ShotSolver(alliance);

        panels = PanelsTelemetry.INSTANCE.getTelemetry();
        telemetry.addData("Status", "Initialized (" + alliance + " shoot on the move tuner)");
        telemetry.addData("Start pose", "%.1f, %.1f, %.0f deg  (place the robot here, turret forward)",
                alliance.startPose.x(), alliance.startPose.y(), Math.toDegrees(alliance.startPose.heading()));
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

        if (gamepad1.triangle) {
            follower.setPose(alliance.resetPose);
        }
        follower.manual(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);
        Pose pose = follower.pose();

        /* ---------- TURRET: exactly the teleop's (same ShotSolver, same aimAtAngle call) ---------- */
        boolean shooting = gamepad2.right_trigger > 0.1;
        if (gamepad2.options) {
            turret.resetEncoder();
        }
        solver.update(pose);
        turret.aimAtAngle(solver.getTurretAngleDeg());
        double distance = solver.getDistance();

        /* ---------- FLYWHEEL TARGET: the teleop's, or manual (dpad) ---------- */
        if (!USE_TELEOP_VELOCITY) {
            if (gamepad2.dpad_up && !lUp)       TARGET_VELOCITY += BIG_STEP;
            if (gamepad2.dpad_down && !lDown)   TARGET_VELOCITY -= BIG_STEP;
            if (gamepad2.dpad_right && !lRight) TARGET_VELOCITY += SMALL_STEP;
            if (gamepad2.dpad_left && !lLeft)   TARGET_VELOCITY -= SMALL_STEP;
            TARGET_VELOCITY = Math.max(0, TARGET_VELOCITY); // no top cap
        }
        lUp = gamepad2.dpad_up; lDown = gamepad2.dpad_down;
        lRight = gamepad2.dpad_right; lLeft = gamepad2.dpad_left;
        double shooterTarget = USE_TELEOP_VELOCITY
                ? Math.max(MIN_SHOOTER_VELOCITY, alliance.shooterVelocity(distance) + PIDF_VELOCITY_OFFSET) // = teleop
                : TARGET_VELOCITY;

        /* ---------- SHOOTER (always running) + SHOOT ---------- */
        double velocity = shooter.getVelocity();
        if (shooterCache.changed(shooterTarget)) shooter.setVelocity(shooterTarget);

        double blockerPos = shooting || gamepad2.triangle ? BLOCKER_OPEN : BLOCKER_BLOCK;
        if (blockerCache.changed(blockerPos)) blocker.setPosition(blockerPos);

        if (gamepad1.cross && !lastG1Cross) flowerActive = !flowerActive;
        lastG1Cross = gamepad1.cross;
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

        /* ---------- TELEMETRY: distance only ---------- */
        telemetry.addData("Distance (in)", "%.2f", distance);
        // ballIndicator.update();
        // ballIndicator.addTelemetry(telemetry);
        telemetry.update();

        panels.addData("Distance", distance);
        panels.update();
    }

    /** MANUAL bulk caching: throw away last loop's readings so the next read gets one fresh bulk read per hub. */
    private void clearBulkCache() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
    }

    @Override
    public void stop() {
        turret.stop();
        shooter.setVelocity(0);
        shooter.setPower(0);
        intake.setPower(0);
        transfer.setPower(0);
        // The hubs keep their caching mode into the NEXT OpMode: put them back to AUTO like the teleop does.
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
    }
}
