package org.firstinspires.ftc.teamcode.biobuzz.auto;

import static org.firstinspires.ftc.teamcode.biobuzz.teleop.BioBuzzConfig.*;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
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
import java.util.Map;

/**
 * LM3 2 Tip auto. Drives the {@link LM32TipPaths} route; use {@link BioBuzzRedLM32TipAuto} or
 * {@link BioBuzzBlueLM32TipAuto}. Same order as the Solo2 (2 tip) autos: side balls first, then the top-wall flower,
 * then the left-wall flower. NO shooting while moving: every volley is fired standing still.
 *
 *   PRELOAD : stand still, spin the flywheel up (at least PRELOAD_MIN_SPINUP_SEC, then READY for
 *             PIDF_AUTO_READY_HOLD_SEC, or PIDF_AUTO_SPIN_UP_TIMEOUT_SEC max) and dump the preload.
 *   1 intakepreset          : intake on, flower up, slow (0.25) into the side balls, 0.3 s dwell
 *   2 movetoflower1         : intake OFF, flower DOWN (on the way to flower 1)
 *   3 shootpreset           : intake OFF while driving, flower DOWN (still on the way to flower 1), stop -> SHOOT
 *                             (the side balls; the volley runs the intake)
 *   4 intakeandshootflower1 : flower DOWN, intake on, creep into the top-wall flower, 0.5 s dwell, then SHOOT while
 *                             still intaking (flower stays down, standing still) for FLOWER1_SHOOT_SEC
 *   5 movetoflower2         : flower UP the whole drive to flower 2, intake OFF; at the end point: stop, flower DOWN,
 *                             wait 0.5 s (so it's all the way down), then go in
 *   6 intakeflower2         : flower DOWN (put down before it moves), intake on, 1 s dwell (left-wall flower)
 *   7 shootflower2          : flower UP 1 s after it starts (FLOWER_UP_DELAY_SEC, so it clears flower 2), intake OFF
 *                             while driving, stop -> SHOOT (the volley runs the intake)
 *   8 park                  : flower up, intake off
 *
 * Shooting: the robot holds the path's end point, waits until it has stopped (STOPPED_SPEED_IN_PER_SEC, or
 * SETTLE_TIMEOUT_SEC), then waits for flywheel within SHOOTER_READY_TOLERANCE + turret error within
 * SHOT_GATE_TURRET_OPEN_DEG (the teleop's shot gate) for SHOT_READY_HOLD_SEC (or SHOT_SPINUP_TIMEOUT_SEC), then opens
 * the blocker and feeds. Point the turret straight forward before init.
 *
 * TURRET + FLYWHEEL = EXACTLY THE TELEOP (BioBuzzTeleOpV2Base): every loop {@link ShotSolver}.update(pose, Pinpoint
 * velocity, feeding) picks the goal (y split + x zones, latched while feeding) and the turret runs
 * aimAtAngle(solver angle, solver rate) (KS/KV/KP/KD + the rate feedforward so it stays on target while driving);
 * flywheel = regression of solver.getDistance(), floor MIN_SHOOTER_VELOCITY.
 * LOOP TIME = THE TELEOP's: MANUAL bulk caching (one bulk read per hub per loop, cleared first thing in loop()), and
 * every motor / servo write goes through a {@link WriteCache} (only sent when the value changes). stop() puts the hubs
 * back in AUTO caching for the next OpMode.
 *
 * Every path is forced to end if the robot stops getting closer to its end point for STALL_SEC, or after its drive
 * timeout. Everything stops END_MARGIN_SEC before the 30 s are up.
 */
public abstract class BioBuzzLM32TipAutoBase extends OpMode {

    // ================= TUNE =================
    // Per path, same order as LM32TipPaths.route:
    //   1 intakepreset, 2 movetoflower1, 3 shootpreset, 4 intakeandshootflower1,
    //   5 movetoflower2, 6 intakeflower2, 7 shootflower2, 8 park
    /**
     * Flower down while driving it (and during its dwell / shot)? User rule 2026-12-04: DOWN the whole way TO each
     * flower intake (movetoflower1 + shootpreset to flower 1, movetoflower2 to flower 2) and during the intake path,
     * then UP after the intake path (it changes when the next path starts). Exception: movetoflower2 drives with it UP.
     */
    // movetoflower2 UP (user 2026-12-05): lifted for the whole drive to flower 2, back DOWN when intakeflower2 starts.
    private static final boolean[] FLOWER_DOWN  = {false, true, true, true, false, true, false, false};
    /**
     * When a path wants the flower UP but it is down, wait this long (s, from the path's start) before lifting it.
     * shootflower2: 3 s (user 2026-12-04: lifting right after flower 2 nearly hit the flower). The wait keeps
     * running into the next path if this one ends first.
     */
    // shootflower2 3.0 -> 1.0 (user 2026-12-05): lift about 1 s into the path, then it stays up (park is up too).
    private static final double[] FLOWER_UP_DELAY_SEC = {0, 0, 0, 0, 0, 0, 1.0, 0};
    /**
     * Put the flower DOWN when this path ends (robot holding its end point), before the dwell. movetoflower2
     * (user 2026-12-05): drive up with the flower UP, stop, flower down, wait DWELL_SEC (0.5 s) so it is all the way
     * down, THEN intakeflower2 goes in under the flower.
     */
    private static final boolean[] FLOWER_DOWN_AT_END = {false, false, false, false, true, false, false, false};
    /**
     * Extra flywheel velocity (ticks/s) on top of the teleop regression while on this path (driving, settling and
     * shooting at its end). shootpreset +30 (user 2026-12-04). Not used for the preload.
     */
    private static final double[] VELOCITY_BOOST = {0, 0, 30, 0, 0, 0, 0, 0};
    /**
     * Run the intake while driving it? User 2026-12-05: ONLY on the intake paths (intakepreset, intakeandshootflower1,
     * intakeflower2). Move-only paths drive with it off; a volley still runs it (startFeed) while shooting.
     */
    private static final boolean[] INTAKE_ON    = {true, false, false, true, false, true, false, false};
    /** Stop and shoot when it arrives? 2 tip = preload + shootpreset + intakeandshootflower1 + shootflower2. */
    private static final boolean[] SHOOT_AT_END = {false, false, true, true, false, false, true, false};
    /** Stay still (intake running) this long after arriving, before shooting / the next path. */
    // movetoflower2 0.5 (user 2026-12-05): wait there for the flower to get all the way down (FLOWER_DOWN_AT_END).
    private static final double[] DWELL_SEC     = {0.3, 0.0, 0.0, 0.5, 0.5, 1.0, 0.0, 0.0};
    /** Intake paths must actually finish driving (!isBusy, like Solo2) so the robot gets all the way in. */
    // movetoflower2 true (user 2026-12-05): really get to the end point before the flower goes down.
    private static final boolean[] DRIVE_ALL_THE_WAY = {true, false, false, true, true, true, false, false};
    /** Drive power for the whole path (Solo2 PRESET_MAX_POWER 0.3: slow so the side balls don't scatter). */
    // intakepreset 0.3 -> 0.25 (user 2026-12-04: a little slower)
    private static final double[] MAX_POWER     = {0.25, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0};
    /** Give up on a path after this long (Solo2: 6 s, intake flowers 2 s). intakepreset is slow, so it gets more. */
    private static final double[] DRIVE_TIMEOUT_SEC = {7.0, 3.0, 5.0, 2.0, 5.0, 2.0, 5.0, 4.0};

    /** Preload: always spin up at least this long before the first shot, even if the flywheel reads ready. */
    private static final double PRELOAD_MIN_SPINUP_SEC = 1.0;
    /** How long the blocker stays open and the feed runs (Solo2 SHOOT_SEC). Preload, shootpreset, shootflower2. */
    private static final double SHOOT_SEC = 1.5;
    /** intakeandshootflower1: shoot while still intaking from the flower, so balls keep coming in: a bit longer. */
    private static final double FLOWER1_SHOOT_SEC = 2.0;

    /** No shooting while moving: robot speed must be under this (in/s) and turn rate under STOPPED_TURN_RAD_PER_SEC. */
    private static final double STOPPED_SPEED_IN_PER_SEC = 2.0;
    private static final double STOPPED_TURN_RAD_PER_SEC = 0.3;
    /** Shoot anyway if the robot still reads as moving this long after the path ended (it is holding the point). */
    private static final double SETTLE_TIMEOUT_SEC = 0.75;
    /** After stopping: flywheel + turret must stay ready this long before feeding (Solo2 READY_HOLD_SEC). */
    private static final double SHOT_READY_HOLD_SEC = 0.3;
    /** After stopping: feed anyway if not ready after this long. */
    private static final double SHOT_SPINUP_TIMEOUT_SEC = 2.0;
    // Turret "aimed" = |turret error| <= SHOT_GATE_TURRET_OPEN_DEG (BioBuzzConfig), same as the teleop's shot gate.

    /** Stuck = this long without getting at least STALL_PROGRESS_IN closer to the path's end point: then the path is
     *  ended right there and the auto moves on to the next step (user: 2 s). */
    private static final double STALL_SEC = 2.0;
    private static final double STALL_PROGRESS_IN = 1.0;
    /** A new path can't count as finished before this long (the follower can still report the previous path's end). */
    private static final double MIN_DRIVE_SEC = 0.3;
    /** Stop everything this long before the 30 s auto is over. */
    private static final double AUTO_SEC = 30.0, END_MARGIN_SEC = 0.5;
    // =======================================

    private enum State { PRELOAD_SPINUP, PRELOAD_SHOOT, DRIVE, DWELL, SETTLE, SHOT_SPINUP, SHOOT, DONE }

    private final boolean blue;
    private final BioBuzzAlliance alliance;

    private Follower follower;
    private PowerLimiter powerLimiter;
    private LM32TipPaths paths;
    private DcMotorEx shooter;
    private DcMotor intake, transfer;
    private Servo blocker, flower;
    private BioBuzzTurret turret;
    private ShotSolver solver;

    // Loop time (same as the teleop): hubs for the MANUAL bulk read, and "only send when changed" caches for every
    // motor / servo write.
    private List<LynxModule> hubs;
    /** Shooter target changes smaller than this (ticks/s) are not re-sent; the hub only uses whole ticks/s anyway. */
    private static final double SHOOTER_WRITE_TOLERANCE = 2.0;
    private final WriteCache shooterCache = new WriteCache(SHOOTER_WRITE_TOLERANCE);
    private final WriteCache intakeCache = new WriteCache(0), transferCache = new WriteCache(0);
    private final WriteCache blockerCache = new WriteCache(0), flowerCache = new WriteCache(0);
    private long lastLoopNanos = 0;
    private double loopMs = 0, loopMsAvg = 0;

    private State state = State.DONE;
    private int index = 0;
    private long stateStartNs, autoStartNs, readySinceNs = -1;
    private long progressNs;          // last time the robot got closer to the end point
    private double closestIn;         // closest it has been to this path's end point
    private boolean feeding = false;
    private boolean intakeOn = false, flowerDown = false;
    private long flowerUpAtNs = -1;   // delayed flower lift: lift at this time (-1 = none pending)
    private int volleys = 0;
    private String forced = "none";   // paths that had to be forced to end (telemetry)
    private boolean started = false;

    protected BioBuzzLM32TipAutoBase(boolean blue) {
        this.blue = blue;
        this.alliance = blue ? BioBuzzAlliance.BLUE : BioBuzzAlliance.RED;
    }

    @Override
    public void init() {
        // Bulk reads, MANUAL (same as the teleop): each hub is read ONCE per loop (clearBulkCache at the top of
        // loop()), then every motor / encoder read that loop is free (the turret angle is read several times a loop).
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
        // Same follower as Constants.create(), but the drivetrain goes through a power limiter (Pedro 3 has no
        // setMaxPower), like Solo2, so intakepreset can be driven slowly.
        powerLimiter = new PowerLimiter(new Mecanum(hardwareMap, Constants.drivetrainConfig));
        follower = new Follower(new PinpointLocalizer(hardwareMap, Constants.localizerConfig),
                powerLimiter, new Foresight(Constants.foresightConfig));
        paths = new LM32TipPaths(blue);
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

        String bad = checkTables();
        telemetry.addData("Status", bad == null ? "LM3 2 Tip ready (" + alliance + "). Turret straight forward!" : "!!! " + bad);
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
        follower.hold(paths.start); // don't move until the preload is out
        setState(State.PRELOAD_SPINUP);
    }

    @Override
    public void loop() {
        clearBulkCache(); // FIRST: fresh hub readings for this loop
        follower.update();

        long now = System.nanoTime();
        double t = (now - stateStartNs) / 1e9;
        double autoT = (now - autoStartNs) / 1e9;
        Pose pose = follower.pose();
        Velocity vel = follower.velocity();
        double speed = Math.hypot(vel.vx, vel.vy);
        boolean stopped = speed <= STOPPED_SPEED_IN_PER_SEC && Math.abs(vel.omega) <= STOPPED_TURN_RAD_PER_SEC;

        // Turret + flywheel: EXACTLY the teleop's code path, every loop until the end. "feeding" plays the role of
        // the teleop's trigger (the goal zone is latched during a volley).
        double target = 0, velocity = shooter.getVelocity(), distance = 0;
        boolean flywheelReady = false, aimed = false;
        if (state != State.DONE) {
            solver.update(pose, vel.vx, vel.vy, vel.omega, feeding);
            turret.aimAtAngle(solver.getTurretAngleDeg(), solver.getTurretRateDegPerSec());
            distance = solver.getDistance();
            boolean onPath = state != State.PRELOAD_SPINUP && state != State.PRELOAD_SHOOT;
            double boost = onPath ? VELOCITY_BOOST[index] : 0;
            target = Math.max(MIN_SHOOTER_VELOCITY,
                    alliance.shooterVelocity(distance) + PIDF_VELOCITY_OFFSET) + boost; // floor only, no top cap
            writeShooter(target);
            flywheelReady = Math.abs(target - velocity) <= SHOOTER_READY_TOLERANCE;
            aimed = Math.abs(turret.getError()) <= SHOT_GATE_TURRET_OPEN_DEG;
        }
        boolean ready = flywheelReady && aimed;

        // Delayed flower lift (FLOWER_UP_DELAY_SEC).
        if (flowerUpAtNs >= 0 && now >= flowerUpAtNs) setFlower(false);

        if (state != State.DONE && autoT >= AUTO_SEC - END_MARGIN_SEC) {
            finish(pose);
        }

        switch (state) {
            case PRELOAD_SPINUP:
                // Standing still at the start: give the flywheel time to get up to speed, then wait until it has
                // been ready (and aimed) for a moment.
                trackReady(ready, now);
                if ((t >= PRELOAD_MIN_SPINUP_SEC && readyFor(now) >= PIDF_AUTO_READY_HOLD_SEC)
                        || t >= PIDF_AUTO_SPIN_UP_TIMEOUT_SEC) {
                    startFeed();
                    setState(State.PRELOAD_SHOOT);
                }
                break;

            case PRELOAD_SHOOT:
                if (t >= SHOOT_SEC) {
                    stopFeed();
                    volleys++;
                    startPath(0);
                }
                break;

            case DRIVE:
                driveStep(pose, now);
                break;

            case DWELL:
                if (t >= DWELL_SEC[index]) afterDwell();
                break;

            case SETTLE:
                // No shooting while moving: wait until the robot has actually stopped on the point.
                if (stopped || t >= SETTLE_TIMEOUT_SEC) setState(State.SHOT_SPINUP);
                break;

            case SHOT_SPINUP:
                trackReady(ready, now);
                if (readyFor(now) >= SHOT_READY_HOLD_SEC || t >= SHOT_SPINUP_TIMEOUT_SEC) {
                    startFeed();
                    setState(State.SHOOT);
                }
                break;

            case SHOOT:
                if (t >= shootSec()) {
                    stopFeed();
                    volleys++;
                    nextPath(pose);
                }
                break;

            case DONE:
                break;
        }

        // Loop time: time since the last loop started (ms), plus a smoothed average (same as the teleop).
        if (lastLoopNanos != 0) {
            loopMs = (now - lastLoopNanos) / 1e6;
            loopMsAvg = loopMsAvg == 0 ? loopMs : 0.9 * loopMsAvg + 0.1 * loopMs;
        }
        lastLoopNanos = now;
        telemetry.addData("Loop time (ms)", "%.1f  (avg %.1f, %.0f Hz)", loopMs, loopMsAvg,
                loopMsAvg > 0 ? 1000.0 / loopMsAvg : 0);
        telemetry.addData("State", "%s  (%.1f s)", state, t);
        telemetry.addData("Path", state == State.DONE ? "DONE"
                : state == State.PRELOAD_SPINUP || state == State.PRELOAD_SHOOT ? "preload"
                : (index + 1) + "/" + paths.route.length + " " + paths.names[index]);
        telemetry.addData("Auto time", "%.1f / %.0f s", autoT, AUTO_SEC);
        telemetry.addData("Volleys", volleys);
        telemetry.addData("Forced to end (stuck)", forced);
        telemetry.addData("X / Y / heading", "%.1f / %.1f / %.0f", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Speed", "%.1f in/s %s", speed, stopped ? "STOPPED" : "");
        telemetry.addData("Intake / flower / feed", "%s / %s / %s", intakeOn ? "ON" : "off",
                flowerDown ? (flowerUpAtNs >= 0 ? String.format("DOWN (up in %.1f s)", (flowerUpAtNs - now) / 1e9) : "DOWN") : "UP",
                feeding ? "SHOOTING" : "-");
        telemetry.addData("Goal / distance", "%s (%.1f, %.1f) / %.1f in", solver.zoneName(), solver.getGoalX(),
                solver.getGoalY(), distance);
        telemetry.addData("Turret angle / target / error", "%.1f / %.1f / %.1f %s", turret.getAngle(),
                turret.getTargetAngle(), turret.getError(), aimed ? "AIMED" : "");
        telemetry.addData("Flywheel", "%.0f / %.0f %s", velocity, target, flywheelReady ? "READY" : "");
        telemetry.update();
    }

    /** One loop of driving path {@code index}: end-of-path check (arrived, stuck or timed out). */
    private void driveStep(Pose pose, long now) {
        double t = (now - stateStartNs) / 1e9;
        double toEnd = distanceToEnd(pose);
        if (toEnd <= closestIn - STALL_PROGRESS_IN) {
            closestIn = toEnd;
            progressNs = now;
        }
        boolean arrived = DRIVE_ALL_THE_WAY[index] ? !follower.isBusy() : follower.atParametricEnd();
        boolean stuck = (now - progressNs) / 1e9 >= STALL_SEC || t >= DRIVE_TIMEOUT_SEC[index];
        if (t < MIN_DRIVE_SEC || !(arrived || stuck)) return;

        if (!arrived) {
            String note = (index + 1) + " " + paths.names[index];
            forced = forced.equals("none") ? note : forced + ", " + note;
        }
        powerLimiter.scale = 1.0;
        boolean stopHere = SHOOT_AT_END[index] || DWELL_SEC[index] > 0;
        if (stopHere) {
            // Hold the end point; if stuck, hold right here instead of pushing into the wall.
            follower.hold(arrived ? paths.route[index].endPose() : pose);
        }
        if (FLOWER_DOWN_AT_END[index]) setFlower(true); // standing still now: lower it, the dwell lets it get there
        if (DWELL_SEC[index] > 0) setState(State.DWELL);
        else afterDwell();
    }

    /** After the dwell (or straight after arriving): shoot here, or go on. */
    private void afterDwell() {
        if (SHOOT_AT_END[index]) {
            setState(State.SETTLE);
        } else {
            nextPath(follower.pose());
        }
    }

    private double shootSec() {
        return paths.names[index].equals("intakeandshootflower1") ? FLOWER1_SHOOT_SEC : SHOOT_SEC;
    }

    @Override
    public void stop() {
        if (shooter != null) shooter.setVelocity(0);
        if (intake != null) intake.setPower(0);
        if (transfer != null) transfer.setPower(0);
        if (turret != null) turret.stop();
        // Hand the final pose and turret position to the teleop even if the auto ended early.
        if (started) BioBuzzPose.save(follower.pose(), turret.getRawTicks());
        // The hubs keep their bulk caching mode into the NEXT OpMode. Leave them in AUTO (same as the teleop) so an
        // OpMode that never clears the cache doesn't read frozen values forever.
        if (hubs != null) for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
    }

    // ================= PATHS =================
    /** Start driving path i: flower and intake are set before it moves. */
    private void startPath(int i) {
        index = i;
        setState(State.DRIVE);
        progressNs = stateStartNs;
        closestIn = distanceToEnd(follower.pose());
        powerLimiter.scale = MAX_POWER[i];
        if (FLOWER_DOWN[i]) {
            setFlower(true);
        } else if (flowerDown && FLOWER_UP_DELAY_SEC[i] > 0 && flowerUpAtNs < 0) {
            flowerUpAtNs = System.nanoTime() + (long) (FLOWER_UP_DELAY_SEC[i] * 1e9); // lift it later
        } else if (flowerUpAtNs < 0) {
            setFlower(false);
        } // else: a delayed lift is already pending, let it finish
        setIntake(INTAKE_ON[i]);
        follower.follow(paths.route[i]);
    }

    private void nextPath(Pose pose) {
        if (index + 1 < paths.route.length) startPath(index + 1);
        else finish(pose);
    }

    private void finish(Pose pose) {
        if (state == State.DRIVE) follower.hold(pose); // out of time mid-path: stop where we are
        powerLimiter.scale = 1.0;
        stopFeed();
        setIntake(false);
        setFlower(false);
        turret.stop();
        writeShooter(0);
        setState(State.DONE);
    }

    private double distanceToEnd(Pose pose) {
        Pose end = paths.route[index].endPose();
        return Math.hypot(end.x() - pose.x(), end.y() - pose.y());
    }

    /** null = the per-path tables match the route length. */
    private String checkTables() {
        int n = paths.route.length;
        if (FLOWER_DOWN.length != n || INTAKE_ON.length != n || SHOOT_AT_END.length != n || DWELL_SEC.length != n
                || DRIVE_ALL_THE_WAY.length != n || MAX_POWER.length != n || DRIVE_TIMEOUT_SEC.length != n
                || FLOWER_UP_DELAY_SEC.length != n || VELOCITY_BOOST.length != n || FLOWER_DOWN_AT_END.length != n
                || paths.names.length != n) {
            return "LM3 2 Tip tables don't match the " + n + " paths (check the per-path tables at the top)";
        }
        return null;
    }

    // ================= HELPERS =================
    private void setState(State s) {
        state = s;
        stateStartNs = System.nanoTime();
        readySinceNs = -1;
    }

    private void trackReady(boolean ready, long now) {
        if (ready) {
            if (readySinceNs < 0) readySinceNs = now;
        } else {
            readySinceNs = -1;
        }
    }

    /** Seconds the flywheel + turret have been continuously ready (0 if not ready). */
    private double readyFor(long now) {
        return readySinceNs < 0 ? 0 : (now - readySinceNs) / 1e9;
    }

    private void setIntake(boolean on) {
        intakeOn = on;
        if (!feeding) writeIntake(on ? INTAKE_IN_POWER : 0);
    }

    private void setFlower(boolean down) {
        flowerDown = down;
        flowerUpAtNs = -1;
        writeFlower(down ? FLOWER_ACTIVE : FLOWER_REST);
    }

    /** Shoot: blocker open, intake + transfer feed. */
    private void startFeed() {
        feeding = true;
        writeBlocker(BLOCKER_OPEN);
        writeIntake(PIDF_AUTO_FEED_POWER);
        writeTransfer(PIDF_AUTO_FEED_POWER);
    }

    /** Close the blocker and stop the transfer; the intake goes back to whatever the path wants. */
    private void stopFeed() {
        feeding = false;
        writeBlocker(BLOCKER_BLOCK);
        writeTransfer(0);
        writeIntake(intakeOn ? INTAKE_IN_POWER : 0);
    }

    // Every hardware write goes through its WriteCache: only sent to the hub when the value changed (teleop trick).
    private void writeShooter(double v)  { if (shooterCache.changed(v)) shooter.setVelocity(v); }
    private void writeIntake(double p)   { if (intakeCache.changed(p)) intake.setPower(p); }
    private void writeTransfer(double p) { if (transferCache.changed(p)) transfer.setPower(p); }
    private void writeBlocker(double p)  { if (blockerCache.changed(p)) blocker.setPosition(p); }
    private void writeFlower(double p)   { if (flowerCache.changed(p)) flower.setPosition(p); }

    /** MANUAL bulk caching: throw away last loop's readings so the next read gets one fresh bulk read per hub. */
    private void clearBulkCache() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
    }

    /** Wraps the drivetrain and scales the follower's drive powers (not manual) by {@link #scale} (same as Solo2). */
    private static final class PowerLimiter implements Drivetrain {
        private final Drivetrain base;
        volatile double scale = 1.0;

        PowerLimiter(Drivetrain base) { this.base = base; }

        @Override public void drive(DrivePowers p, boolean manual) {
            base.drive(manual ? p : new DrivePowers(p.forward() * scale, p.strafe() * scale, p.turn() * scale), manual);
        }
        @Override public double maxScaling(DrivePowers current, DrivePowers delta) { return base.maxScaling(current, delta); }
        @Override public void stop() { base.stop(); }
        @Override public void stop(boolean brake) { base.stop(brake); }
        @Override public Map<String, Object> debug() { return base.debug(); }
        @Override public double interpolateVelocity(double xRadius, double yRadius, double theta) {
            return base.interpolateVelocity(xRadius, yRadius, theta);
        }
    }
}
