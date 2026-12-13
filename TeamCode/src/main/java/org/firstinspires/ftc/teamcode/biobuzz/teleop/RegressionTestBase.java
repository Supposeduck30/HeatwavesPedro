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

import java.util.ArrayList;
import java.util.List;
import org.firstinspires.ftc.teamcode.biobuzz.shooter.ShooterMotor;

/**
 * Shooter regression data collection (distance -> flywheel velocity, for a fit in Desmos).
 * Use {@link RegressionTestRed} or {@link RegressionTestBlue}.
 *
 * START: always the teleop's default start pose for the alliance (BioBuzzAlliance.startPose, Red = (54.6, 7.4) facing
 * up the field), never the pose from an auto. Place the robot there, turret straight forward, then press init.
 *
 * The turret auto-aims at the same goal point the teleop uses (picked by the robot's y, split at 70), and the
 * distance shown is from the turret to that goal point, the same number the teleop will feed the regression.
 * TURRET = the teleop's exactly: the same ShotSolver (smoothed velocity, goal choice) and the same loop speed (MANUAL
 * bulk reads + only-send-when-changed writes). Without those this loop ran much slower and the turret oscillated.
 *
 * HOW TO COLLECT: drive to a spot, adjust the velocity until shots go in, press gamepad2 square to save
 * (distance, velocity). Repeat at different distances. The "DESMOS" lines at the bottom are ready to type in:
 *     D = [ ... ]      V = [ ... ]      then in Desmos:   V ~ a D^2 + b D + c
 *
 * gamepad1: left stick = drive/strafe, right stick = turn, triangle = reset pose, cross = toggle flower,
 *           circle = turret aim offset RIGHT, square = turret aim offset LEFT (TURRET_TRIM_STEP_DEG per tap)
 * gamepad2: dpad up / down    = velocity + / - BIG_STEP   (default 50)
 *           dpad right / left = velocity + / - SMALL_STEP (default 10)
 *           right trigger (hold) = shoot, right bumper = intake + transfer, left bumper = intake only,
 *           cross = reverse both, triangle (hold) = open blocker, options = turret straight forward (re-zero),
 *           square = SAVE a sample, share = clear the samples
 * Panels (Configurables -> "RegressionTestBase"): TARGET_VELOCITY, BIG_STEP, SMALL_STEP.
 * Panels graph keys: "Target", "Actual", "Error", "Distance".
 */
@Configurable
public abstract class RegressionTestBase extends OpMode {

    // ================= EDITABLE IN PANELS =================
    /** Flywheel target (ticks/s). Starts at SHOOTER_FIXED_VELOCITY + PIDF_VELOCITY_OFFSET. */
    public static double TARGET_VELOCITY = SHOOTER_FIXED_VELOCITY + PIDF_VELOCITY_OFFSET;
    /** gamepad2 dpad up / down step (ticks/s). */
    public static double BIG_STEP = 50;
    /** gamepad2 dpad right / left step (ticks/s). */
    public static double SMALL_STEP = 10;
    // ======================================================

    private static final int MAX_SAMPLES = 20;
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
    private boolean lastG1Cross, lastG1Circle, lastG1Square, lUp, lDown, lLeft, lRight, lSquare, lShare;
    private boolean firstLoop = true;

    private final List<double[]> samples = new ArrayList<>(); // {distance, velocity}

    protected RegressionTestBase(BioBuzzAlliance alliance) {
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
        telemetry.addData("Status", "Initialized (" + alliance + " regression)");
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

        /* ---------- TARGET VELOCITY: dpad up/down = big step, right/left = small step ---------- */
        if (gamepad2.dpad_up && !lUp)       TARGET_VELOCITY += BIG_STEP;
        if (gamepad2.dpad_down && !lDown)   TARGET_VELOCITY -= BIG_STEP;
        if (gamepad2.dpad_right && !lRight) TARGET_VELOCITY += SMALL_STEP;
        if (gamepad2.dpad_left && !lLeft)   TARGET_VELOCITY -= SMALL_STEP;
        lUp = gamepad2.dpad_up; lDown = gamepad2.dpad_down;
        lRight = gamepad2.dpad_right; lLeft = gamepad2.dpad_left;
        TARGET_VELOCITY = Math.max(0, TARGET_VELOCITY); // no top cap

        /* ---------- TURRET: exactly the teleop's (same ShotSolver, same aimAtAngle call) ---------- */
        boolean shooting = gamepad2.right_trigger > 0.1;
        if (gamepad2.options) {
            turret.resetEncoder();
        }
        // Aim offset (turret trim, same as the teleop's dpad trim): gamepad1 circle = right (CW), square = left (CCW).
        if (gamepad1.circle && !lastG1Circle) turret.adjustTrim(-TURRET_TRIM_STEP_DEG, 1.0);
        if (gamepad1.square && !lastG1Square) turret.adjustTrim(TURRET_TRIM_STEP_DEG, 1.0);
        lastG1Circle = gamepad1.circle;
        lastG1Square = gamepad1.square;
        solver.update(pose);
        turret.aimAtAngle(solver.getTurretAngleDeg());
        double distance = solver.getDistance();

        /* ---------- SHOOTER (always running) + SHOOT ---------- */
        double velocity = shooter.getVelocity();
        if (shooterCache.changed(TARGET_VELOCITY)) shooter.setVelocity(TARGET_VELOCITY);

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

        /* ---------- SAMPLES ---------- */
        if (gamepad2.square && !lSquare) {
            samples.add(new double[]{distance, TARGET_VELOCITY});
            if (samples.size() > MAX_SAMPLES) samples.remove(0);
        }
        if (gamepad2.share && !lShare) samples.clear();
        lSquare = gamepad2.square;
        lShare = gamepad2.share;

        /* ---------- TELEMETRY ---------- */
        boolean ready = Math.abs(TARGET_VELOCITY - velocity) < SHOOTER_READY_TOLERANCE;
        telemetry.addData("DISTANCE TO GOAL (in)", "%.2f", distance);
        telemetry.addData("VELOCITY target / actual", "%.0f / %.0f  %s", TARGET_VELOCITY, velocity,
                ready ? "READY" : "recovering");
        telemetry.addData("Steps", "dpad up/down +-%.0f, right/left +-%.0f", BIG_STEP, SMALL_STEP);
        telemetry.addData("Goal", "%s (%.2f, %.2f)", solver.zoneName(), solver.getGoalX(), solver.getGoalY());
        telemetry.addData("X / Y / heading", "%.1f / %.1f / %.1f deg", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Turret angle / target", "%.1f / %.1f", turret.getAngle(), turret.getTargetAngle());
        telemetry.addData("Turret error (deg)", "%.1f", turret.getError());
        telemetry.addData("Turret aim offset (deg, + = left)", "%.1f  (gamepad1 circle = right, square = left)",
                turret.getTrim());
        telemetry.addData("Samples (square = save, share = clear)", samples.size());
        for (int i = 0; i < samples.size(); i++) {
            telemetry.addData("  " + (i + 1), "%.1f in -> %.0f", samples.get(i)[0], samples.get(i)[1]);
        }
        if (!samples.isEmpty()) {
            telemetry.addData("DESMOS D", desmosList(0));
            telemetry.addData("DESMOS V", desmosList(1));
        }
        // ballIndicator.update();
        // ballIndicator.addTelemetry(telemetry);
        telemetry.update();

        panels.addData("Target", TARGET_VELOCITY);
        panels.addData("Actual", velocity);
        panels.addData("Error", TARGET_VELOCITY - velocity);
        panels.addData("Distance", distance);
        panels.update();
    }

    /** "[a, b, c]" of one column of the samples, for pasting into Desmos. */
    private String desmosList(int column) {
        StringBuilder sb = new StringBuilder("[");
        for (int i = 0; i < samples.size(); i++) {
            if (i > 0) sb.append(", ");
            sb.append(String.format(column == 0 ? "%.1f" : "%.0f", samples.get(i)[column]));
        }
        return sb.append("]").toString();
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
