package org.firstinspires.ftc.teamcode.biobuzz.auto;

import static org.firstinspires.ftc.teamcode.biobuzz.teleop.BioBuzzConfig.*;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.biobuzz.shooter.ShooterMotor;
import org.firstinspires.ftc.teamcode.biobuzz.teleop.BioBuzzAlliance;
import org.firstinspires.ftc.teamcode.biobuzz.teleop.BioBuzzPose;
import org.firstinspires.ftc.teamcode.biobuzz.teleop.BioBuzzTurret;
import org.firstinspires.ftc.teamcode.biobuzz.teleop.ShotSolver;
import org.firstinspires.ftc.teamcode.biobuzz.teleop.WriteCache;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.List;

/**
 * Seven Seas auto (user 2026-12-05): wait, move, wait, move, shoot. Use {@link BioBuzzRedSevenSeasAuto} or
 * {@link BioBuzzBlueSevenSeasAuto}. Drives the {@link SevenSeasPaths} route:
 *
 *   1 WAIT_START  : stand still at the start for START_WAIT_SEC (8 s)
 *   2 movetowait  : drive to the waiting spot
 *   3 WAIT_MIDDLE : stand still there for MIDDLE_WAIT_SEC (15 s), but leave no later than LEAVE_BY_SEC into the auto
 *                   so there is time to drive and shoot before 30 s. The flywheel spins up during this wait.
 *   4 movetoshoot : drive to the shooting spot
 *   5 SHOOT       : stop, wait until stopped, flywheel ready + turret aimed (or timeout), then blocker open + feed
 *                   for SHOOT_SEC. Then everything stops and the robot holds where it is.
 *
 * Intake off and flower up the whole time (the feed runs the intake only while shooting). Turret + flywheel use the
 * same code as the teleop and LM3 2 Tip (ShotSolver aim, regression velocity). Point the turret straight forward
 * before init.
 */
public abstract class BioBuzzSevenSeasAutoBase extends OpMode {

    // ================= TUNE =================
    /** Stand still at the start this long before the first path. */
    private static final double START_WAIT_SEC = 8.0;
    /** Stand still at the waiting spot this long before driving to the shooting spot... */
    private static final double MIDDLE_WAIT_SEC = 15.0;
    /** ...but leave the waiting spot no later than this many seconds into the auto, so the shot fits in 30 s. */
    private static final double LEAVE_BY_SEC = 24.0;
    /** Flywheel starts spinning up this long before leaving the waiting spot (it's off before that). */
    private static final double SPINUP_LEAD_SEC = 3.0;
    /** Give up on a path after this long (the first one is long: about 120 in). */
    private static final double MOVE_TO_WAIT_TIMEOUT_SEC = 7.0, MOVE_TO_SHOOT_TIMEOUT_SEC = 4.0;
    /** How long the blocker stays open and the feed runs. */
    private static final double SHOOT_SEC = 1.5;
    /** No shooting while moving: speed under this (in/s) and turn rate under STOPPED_TURN_RAD_PER_SEC. */
    private static final double STOPPED_SPEED_IN_PER_SEC = 2.0;
    private static final double STOPPED_TURN_RAD_PER_SEC = 0.3;
    /** Shoot anyway if the robot still reads as moving this long after the path ended. */
    private static final double SETTLE_TIMEOUT_SEC = 0.75;
    /** Flywheel + turret must stay ready this long before feeding. */
    private static final double SHOT_READY_HOLD_SEC = 0.3;
    /** Feed anyway if not ready after this long. */
    private static final double SHOT_SPINUP_TIMEOUT_SEC = 2.0;
    /** A new path can't count as finished before this long. */
    private static final double MIN_DRIVE_SEC = 0.3;
    /** Stop everything this long before the 30 s auto is over. */
    private static final double AUTO_SEC = 30.0, END_MARGIN_SEC = 0.5;
    // =======================================

    private enum State { WAIT_START, MOVE_TO_WAIT, WAIT_MIDDLE, MOVE_TO_SHOOT, SETTLE, SHOT_SPINUP, SHOOT, DONE }

    private final boolean blue;
    private final BioBuzzAlliance alliance;

    private Follower follower;
    private SevenSeasPaths paths;
    private DcMotorEx shooter;
    private DcMotor intake, transfer;
    private Servo blocker, flower;
    private BioBuzzTurret turret;
    private ShotSolver solver;

    private List<LynxModule> hubs;
    private final WriteCache shooterCache = new WriteCache(2.0);
    private final WriteCache intakeCache = new WriteCache(0), transferCache = new WriteCache(0);
    private final WriteCache blockerCache = new WriteCache(0), flowerCache = new WriteCache(0);

    private State state = State.DONE;
    private long stateStartNs, autoStartNs, readySinceNs = -1;
    private boolean feeding = false, shot = false, started = false;
    private String forced = "none";

    protected BioBuzzSevenSeasAutoBase(boolean blue) {
        this.blue = blue;
        this.alliance = blue ? BioBuzzAlliance.BLUE : BioBuzzAlliance.RED;
    }

    @Override
    public void init() {
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        follower = Constants.create(hardwareMap);
        paths = new SevenSeasPaths(blue);
        follower.setPose(paths.start);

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

        writeBlocker(BLOCKER_BLOCK);
        writeFlower(FLOWER_REST);

        turret = new BioBuzzTurret(hardwareMap, alliance); // assumes it points straight forward now
        solver = new ShotSolver(alliance);

        telemetry.addData("Status", "Seven Seas Auto ready (" + alliance + "). Turret straight forward!");
        telemetry.addData("Place robot at", "(%.1f, %.1f) heading %.0f", paths.start.x(), paths.start.y(),
                Math.toDegrees(paths.start.heading()));
        telemetry.update();
    }

    @Override
    public void start() {
        clearBulkCache();
        follower.setPose(paths.start);
        follower.update();
        started = true;
        autoStartNs = System.nanoTime();
        follower.hold(paths.start);
        setState(State.WAIT_START);
    }

    @Override
    public void loop() {
        clearBulkCache();
        follower.update();

        long now = System.nanoTime();
        double t = (now - stateStartNs) / 1e9;
        double autoT = (now - autoStartNs) / 1e9;
        Pose pose = follower.pose();
        Velocity vel = follower.velocity();
        double speed = Math.hypot(vel.vx, vel.vy);
        boolean stopped = speed <= STOPPED_SPEED_IN_PER_SEC && Math.abs(vel.omega) <= STOPPED_TURN_RAD_PER_SEC;

        // When the middle wait will end (auto time), for the flywheel spin-up lead.
        double leaveAt = state == State.WAIT_MIDDLE
                ? Math.min(autoT - t + MIDDLE_WAIT_SEC, LEAVE_BY_SEC) : Double.NaN;
        boolean flywheelOn = state == State.MOVE_TO_SHOOT || state == State.SETTLE || state == State.SHOT_SPINUP
                || state == State.SHOOT || (state == State.WAIT_MIDDLE && autoT >= leaveAt - SPINUP_LEAD_SEC);

        // Turret aims the whole auto (same as the teleop); flywheel only from just before the last drive.
        double target = 0, velocity = shooter.getVelocity(), distance = 0;
        boolean ready = false;
        if (state != State.DONE) {
            solver.update(pose, vel.vx, vel.vy, vel.omega, feeding);
            turret.aimAtAngle(solver.getTurretAngleDeg(), solver.getTurretRateDegPerSec());
            distance = solver.getDistance();
            if (flywheelOn) {
                target = Math.max(MIN_SHOOTER_VELOCITY, alliance.shooterVelocity(distance) + PIDF_VELOCITY_OFFSET);
            }
            writeShooter(target);
            boolean flywheelReady = flywheelOn && Math.abs(target - velocity) <= SHOOTER_READY_TOLERANCE;
            boolean aimed = Math.abs(turret.getError()) <= SHOT_GATE_TURRET_OPEN_DEG;
            ready = flywheelReady && aimed;
        }

        if (state != State.DONE && autoT >= AUTO_SEC - END_MARGIN_SEC) finish(pose);

        switch (state) {
            case WAIT_START:
                if (t >= START_WAIT_SEC) drive(paths.movetowait, State.MOVE_TO_WAIT);
                break;

            case MOVE_TO_WAIT:
                if (pathDone(t, MOVE_TO_WAIT_TIMEOUT_SEC, "movetowait")) {
                    follower.hold(pose);
                    setState(State.WAIT_MIDDLE);
                }
                break;

            case WAIT_MIDDLE:
                if (t >= MIDDLE_WAIT_SEC || autoT >= LEAVE_BY_SEC) drive(paths.movetoshoot, State.MOVE_TO_SHOOT);
                break;

            case MOVE_TO_SHOOT:
                if (pathDone(t, MOVE_TO_SHOOT_TIMEOUT_SEC, "movetoshoot")) {
                    follower.hold(follower.isBusy() ? pose : paths.movetoshoot.endPose());
                    setState(State.SETTLE);
                }
                break;

            case SETTLE:
                if (stopped || t >= SETTLE_TIMEOUT_SEC) setState(State.SHOT_SPINUP);
                break;

            case SHOT_SPINUP:
                if (ready) {
                    if (readySinceNs < 0) readySinceNs = now;
                } else {
                    readySinceNs = -1;
                }
                if ((readySinceNs >= 0 && (now - readySinceNs) / 1e9 >= SHOT_READY_HOLD_SEC)
                        || t >= SHOT_SPINUP_TIMEOUT_SEC) {
                    startFeed();
                    setState(State.SHOOT);
                }
                break;

            case SHOOT:
                if (t >= SHOOT_SEC) {
                    shot = true;
                    finish(pose);
                }
                break;

            case DONE:
                break;
        }

        telemetry.addData("State", "%s  (%.1f s)", state, t);
        telemetry.addData("Auto time", "%.1f / %.0f s", autoT, AUTO_SEC);
        if (state == State.WAIT_MIDDLE) telemetry.addData("Leaving at", "%.1f s", leaveAt);
        telemetry.addData("Shot", shot ? "DONE" : "not yet");
        telemetry.addData("Forced to end (timeout)", forced);
        telemetry.addData("X / Y / heading", "%.1f / %.1f / %.0f", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Speed", "%.1f in/s %s", speed, stopped ? "STOPPED" : "");
        telemetry.addData("Goal / distance", "%s / %.1f in", solver.zoneName(), distance);
        telemetry.addData("Turret angle / target / error", "%.1f / %.1f / %.1f", turret.getAngle(),
                turret.getTargetAngle(), turret.getError());
        telemetry.addData("Flywheel", "%.0f / %.0f", velocity, target);
        telemetry.update();
    }

    @Override
    public void stop() {
        if (shooter != null) shooter.setVelocity(0);
        if (intake != null) intake.setPower(0);
        if (transfer != null) transfer.setPower(0);
        if (turret != null) turret.stop();
        if (started) BioBuzzPose.save(follower.pose(), turret.getRawTicks());
        if (hubs != null) for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
    }

    // ================= HELPERS =================
    private void drive(Path path, State next) {
        follower.follow(path);
        setState(next);
    }

    /** Path finished driving, or timed out (noted in telemetry). */
    private boolean pathDone(double t, double timeoutSec, String name) {
        if (t < MIN_DRIVE_SEC) return false;
        if (!follower.isBusy()) return true;
        if (t >= timeoutSec) {
            forced = forced.equals("none") ? name : forced + ", " + name;
            return true;
        }
        return false;
    }

    private void finish(Pose pose) {
        follower.hold(pose);
        feeding = false;
        writeBlocker(BLOCKER_BLOCK);
        writeIntake(0);
        writeTransfer(0);
        writeShooter(0);
        turret.stop();
        setState(State.DONE);
    }

    private void setState(State s) {
        state = s;
        stateStartNs = System.nanoTime();
        readySinceNs = -1;
    }

    /** Shoot: blocker open, intake + transfer feed. */
    private void startFeed() {
        feeding = true;
        writeBlocker(BLOCKER_OPEN);
        writeIntake(PIDF_AUTO_FEED_POWER);
        writeTransfer(PIDF_AUTO_FEED_POWER);
    }

    private void writeShooter(double v)  { if (shooterCache.changed(v)) shooter.setVelocity(v); }
    private void writeIntake(double p)   { if (intakeCache.changed(p)) intake.setPower(p); }
    private void writeTransfer(double p) { if (transferCache.changed(p)) transfer.setPower(p); }
    private void writeBlocker(double p)  { if (blockerCache.changed(p)) blocker.setPosition(p); }
    private void writeFlower(double p)   { if (flowerCache.changed(p)) flower.setPosition(p); }

    private void clearBulkCache() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
    }
}
