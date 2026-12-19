package org.firstinspires.ftc.teamcode.biobuzz.auto;

import static org.firstinspires.ftc.teamcode.biobuzz.teleop.BioBuzzConfig.*;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.Path;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.biobuzz.auto.HiveTipDetector.Verdict;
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
 * 3 Tip auto with HIVE tip detection. Drives the {@link ThreeTipDetectPaths} routes; use
 * {@link BioBuzzRed3TipDetectAuto} or {@link BioBuzzBlue3TipDetectAuto}. Shooting, turret, flywheel, intake and
 * flower work like BioBuzz3TipV2AutoBase. NO shooting while moving.
 *
 *   PRELOAD (tip 1) -> intakepreset -> checktip1
 *     tipped     -> shootpreset (tip 2) -> intakeandshootflower1 -> movetopartnerpreset -> intakepartnerpreset
 *                   -> checktip2
 *                        tipped     -> shootpartnerpreset (tip 3) -> intakeflower2 -> shootflower2 -> park
 *                        NOT tipped -> shoot the partner balls here -> movetoflower2 -> intakeflower2
 *                                      -> shootflower2 -> park
 *     NOT tipped -> shoot the side balls here -> intakeflower1andshoot -> movetopartnerpreset -> intakepartnerpreset
 *                   -> checktipandshootpartnerpreset
 *                        tipped     -> (keep the balls) movetoflower2 -> intakeflower2 -> shootflower2 (bottom) -> park
 *                        NOT tipped -> shoot the partner balls here -> moveflower2 -> intakeflower2
 *                                      -> shootflower2 (back at the TOP) -> park        ("both tips failed")
 *
 * A failed check shoots from the check spot because the CELL next to the robot is the one still facing up.
 *
 * The goal is always the teleop's choice (y split: the CELL on the robot's half of the field), so every volley is
 * aimed at the CELL on that side. (The V2 auto's "primary goal only" lock is NOT used: this route shoots top CELL
 * volleys late in the auto.)
 *
 * UNKNOWN (no Limelight, no data from it, or only a sighting or two): checktip1 / checktip2 carry on with the good
 * route, and checktipandshootpartnerpreset shoots and stays on the first-failed route. See {@link HiveTipDetector} for how a tip is told apart.
 */
public abstract class BioBuzz3TipDetectAutoBase extends OpMode {

    // ================= TUNE =================
    /** Testing without the camera: set to force an answer at checktip1 / checktip2. null = ask the Limelight. */
    private static final Verdict FORCE_TIP1 = null, FORCE_TIP2 = null;
    /** Longest wait for the camera at a check spot; after this the frames seen so far decide. */
    private static final double CHECK_TIMEOUT_SEC = 0.8;

    /** Preload: always spin up at least this long before the first shot, even if the flywheel reads ready. */
    private static final double PRELOAD_MIN_SPINUP_SEC = 1.0;
    /** Preload: shoot after this long even if the flywheel never reads ready (was the shared 4.0 s). */
    private static final double PRELOAD_SPINUP_TIMEOUT_SEC = 2.0;
    /** How long the blocker stays open and the feed runs. */
    private static final double SHOOT_SEC = 1.5;
    /** Flower 1: shoot while still intaking from the flower, so balls keep coming in: a bit longer. */
    private static final double FLOWER1_SHOOT_SEC = 2.0;
    /** movetoflower2: lower the flower once the robot is this close to the path's end. TUNE */
    private static final double FLOWER2_LOWER_AT_IN = 20.0;
    /** Time the flower servo needs to get all the way down (no sensor, so a timer). TUNE */
    private static final double FLOWER_DOWN_SEC = 0.3;
    /** Flower servo UP position (this auto only; teleop still uses BioBuzzConfig.FLOWER_REST = 0.0). Down = FLOWER_ACTIVE. */
    private static final double AUTO_FLOWER_REST = 0.2;

    private static final double STOPPED_SPEED_IN_PER_SEC = 2.0;
    private static final double STOPPED_TURN_RAD_PER_SEC = 0.3;
    private static final double SETTLE_TIMEOUT_SEC = 0.75;
    private static final double SHOT_READY_HOLD_SEC = 0.3;
    private static final double SHOT_SPINUP_TIMEOUT_SEC = 2.0;

    private static final double STALL_SEC = 2.0;
    private static final double STALL_PROGRESS_IN = 1.0;
    private static final double MIN_DRIVE_SEC = 0.3;
    private static final double AUTO_SEC = 30.0, END_MARGIN_SEC = 0.5;
    // =======================================

    /** What to do with the camera when a path ends. */
    private enum Check { NONE, TIP1, TIP2, SHOOT_IF_NOT_TIPPED }

    /** One path and everything that happens on it. */
    private static final class Leg {
        final String name;
        final Path path;
        final double timeoutSec;
        boolean flowerDown, flowerDownAtEnd, intake, shoot, driveAllTheWay, noSpinupWait;
        double flowerUpDelaySec, intakeStartSec, dwellSec, velocityBoost, maxPower = 1.0, shootSec = SHOOT_SEC;
        double flowerDownNearIn;   // > 0: lower the flower this close to the end, and don't move on until it's down
        double stuckSec;           // > 0: if the robot stands still this long on the path, go on to the next one
        Check check = Check.NONE;

        Leg(String name, Path path, double timeoutSec) {
            this.name = name;
            this.path = path;
            this.timeoutSec = timeoutSec;
        }

        Leg flowerDown()                 { flowerDown = true; return this; }
        Leg flowerDownAtEnd()            { flowerDownAtEnd = true; return this; }
        /** Lower the flower near the end of the path; the next path waits until it has had time to get down. */
        Leg flowerDownNear(double in)    { flowerDownNearIn = in; return this; }
        Leg flowerUpAfter(double sec)    { flowerUpDelaySec = sec; return this; }
        /** Intake on for the whole path, and drive all the way in. */
        Leg intake()                     { intake = true; driveAllTheWay = true; return this; }
        /** Intake on for the first part of the path only. */
        Leg intakeStart(double sec)      { intakeStartSec = sec; return this; }
        Leg dwell(double sec)            { dwellSec = sec; return this; }
        Leg shoot()                      { shoot = true; return this; }
        /** Shoot as soon as the robot has stopped: skip the wait for flywheel at speed + turret aimed. */
        Leg noSpinupWait()               { noSpinupWait = true; return this; }
        Leg shootFor(double sec)         { shoot = true; shootSec = sec; return this; }
        Leg boost(double ticksPerSec)    { velocityBoost = ticksPerSec; return this; }
        Leg maxPower(double p)           { maxPower = p; return this; }
        Leg continueIfStuck(double sec)  { stuckSec = sec; return this; }
        Leg check(Check c)               { check = c; return this; }
    }

    private enum State { PRELOAD_SPINUP, PRELOAD_SHOOT, DRIVE, DWELL, FLOWER_WAIT, SETTLE, CHECK, SHOT_SPINUP, SHOOT, DONE }

    private final boolean blue;
    private final BioBuzzAlliance alliance;

    private Follower follower;
    private PowerLimiter powerLimiter;
    private ThreeTipDetectPaths paths;
    private HiveTipDetector detector;
    private DcMotorEx shooter;
    private DcMotor intake, transfer;
    private Servo blocker, flower;
    private BioBuzzTurret turret;
    private ShotSolver solver;

    private Leg[] goodRoute, firstTipFailedRoute, secondTipFailedRoute, bothTipsFailedRoute;
    private Leg[] route;          // the one being driven
    private String routeName = "good";
    private Leg[] recoveryRoute;  // set by a failed check: starts once the volley at the check spot is done
    private String checks = "";   // every check's answer (telemetry)

    private List<LynxModule> hubs;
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
    private boolean pathArrived = false;
    private boolean intakeOn = false, flowerDown = false;
    private long flowerUpAtNs = -1;   // delayed flower lift (-1 = none pending)
    private long flowerDownSinceNs = -1; // when the flower was last sent down (-1 = it's up)
    private long intakeOffAtNs = -1;  // intakeStart: turn the intake off at this time (-1 = none pending)
    private long stoppedSinceNs = -1; // continueIfStuck: when the robot last came to a stop on this path (-1 = moving)
    private int volleys = 0;
    private String forced = "none";
    private boolean started = false;

    protected BioBuzz3TipDetectAutoBase(boolean blue) {
        this.blue = blue;
        this.alliance = blue ? BioBuzzAlliance.BLUE : BioBuzzAlliance.RED;
    }

    @Override
    public void init() {
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
        powerLimiter = new PowerLimiter(new Mecanum(hardwareMap, Constants.drivetrainConfig));
        follower = new Follower(new PinpointLocalizer(hardwareMap, Constants.localizerConfig),
                powerLimiter, new Foresight(Constants.foresightConfig));
        paths = new ThreeTipDetectPaths(blue);
        buildRoutes();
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
        writeFlower(AUTO_FLOWER_REST);

        turret = new BioBuzzTurret(hardwareMap, alliance); // assumes it points straight forward now
        solver = new ShotSolver(alliance);
        detector = new HiveTipDetector(hardwareMap, blue);
    }

    @Override
    public void init_loop() {
        clearBulkCache();
        follower.update();
        boolean highY = follower.pose().y() > 72;
        telemetry.addData("Status", "3 Tip Detect ready (" + alliance + "). Turret straight forward!");
        telemetry.addData("Place robot at", "(%.1f, %.1f) heading %.0f", paths.start.x(), paths.start.y(),
                Math.toDegrees(paths.start.heading()));
        // To test the camera, see HiveTipDetector. Follows the odometry, so it shows the CELL on the robot's half.
        telemetry.addData("Limelight", detector.describe(highY));
        telemetry.update();
    }

    @Override
    public void start() {
        clearBulkCache();
        follower.setPose(paths.start);
        follower.update();
        started = true;
        autoStartNs = System.nanoTime();
        route = goodRoute;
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

        // Turret + flywheel: the teleop's code path, every loop until the end.
        double target = 0, velocity = shooter.getVelocity(), distance = 0;
        boolean flywheelReady = false, aimed = false;
        if (state != State.DONE) {
            boolean onPath = state != State.PRELOAD_SPINUP && state != State.PRELOAD_SHOOT;
            solver.update(pose);
            turret.aimAtAngle(solver.getTurretAngleDeg());
            distance = solver.getDistance();
            double boost = onPath ? route[index].velocityBoost : 0;
            target = Math.max(MIN_SHOOTER_VELOCITY,
                    alliance.shooterVelocity(distance) + PIDF_VELOCITY_OFFSET) + boost;
            writeShooter(target);
            flywheelReady = Math.abs(target - velocity) <= SHOOTER_READY_TOLERANCE;
            aimed = Math.abs(turret.getError()) <= TURRET_AIMED_TOLERANCE_DEG;
        }
        boolean ready = flywheelReady && aimed;

        if (flowerUpAtNs >= 0 && now >= flowerUpAtNs) setFlower(false);
        if (intakeOffAtNs >= 0 && now >= intakeOffAtNs) {
            intakeOffAtNs = -1;
            setIntake(false);
        }

        if (state != State.DONE && autoT >= AUTO_SEC - END_MARGIN_SEC) {
            finish(false);
        }

        switch (state) {
            case PRELOAD_SPINUP:
                trackReady(ready, now);
                if ((t >= PRELOAD_MIN_SPINUP_SEC && readyFor(now) >= PIDF_AUTO_READY_HOLD_SEC)
                        || t >= PRELOAD_SPINUP_TIMEOUT_SEC) {
                    startFeed();
                    setState(State.PRELOAD_SHOOT);
                }
                break;

            case PRELOAD_SHOOT:
                if (t >= SHOOT_SEC) {
                    stopFeed();
                    volleys++;
                    startLeg(0);
                }
                break;

            case DRIVE:
                driveStep(pose, now, stopped);
                break;

            case DWELL:
                if (t >= route[index].dwellSec) afterDwell();
                break;

            case FLOWER_WAIT:
                // Holding the end point until the flower has had time to get all the way down.
                if ((now - flowerDownSinceNs) / 1e9 >= FLOWER_DOWN_SEC) nextLeg();
                break;

            case SETTLE:
                // No shooting (or looking) while moving: wait until the robot has actually stopped on the point.
                if (stopped || t >= SETTLE_TIMEOUT_SEC) {
                    if (route[index].check == Check.NONE && route[index].noSpinupWait) {
                        startFeed(); // shoot as soon as it has stopped, don't wait for flywheel/turret "ready"
                        setState(State.SHOOT);
                    } else if (route[index].check == Check.NONE) {
                        setState(State.SHOT_SPINUP);
                    } else {
                        detector.reset();
                        setState(State.CHECK);
                    }
                }
                break;

            case CHECK:
                checkStep(pose, t);
                break;

            case SHOT_SPINUP:
                trackReady(ready, now);
                if (readyFor(now) >= SHOT_READY_HOLD_SEC || t >= SHOT_SPINUP_TIMEOUT_SEC) {
                    startFeed();
                    setState(State.SHOOT);
                }
                break;

            case SHOOT:
                if (t >= route[index].shootSec) {
                    stopFeed();
                    volleys++;
                    if (recoveryRoute != null) {
                        route = recoveryRoute;
                        recoveryRoute = null;
                        startLeg(0);
                    } else {
                        nextLeg();
                    }
                }
                break;

            case DONE:
                break;
        }

        if (lastLoopNanos != 0) {
            loopMs = (now - lastLoopNanos) / 1e6;
            loopMsAvg = loopMsAvg == 0 ? loopMs : 0.9 * loopMsAvg + 0.1 * loopMs;
        }
        lastLoopNanos = now;
        telemetry.addData("Loop time (ms)", "%.1f  (avg %.1f, %.0f Hz)", loopMs, loopMsAvg,
                loopMsAvg > 0 ? 1000.0 / loopMsAvg : 0);
        telemetry.addData("State", "%s  (%.1f s)", state, t);
        telemetry.addData("Route", routeName);
        telemetry.addData("Path", state == State.DONE ? "DONE"
                : state == State.PRELOAD_SPINUP || state == State.PRELOAD_SHOOT ? "preload"
                : (index + 1) + "/" + route.length + " " + route[index].name);
        telemetry.addData("Tip checks", checks);
        telemetry.addData("Limelight", detector.describe(pose.y() > 72));
        telemetry.addData("Auto time", "%.1f / %.0f s", autoT, AUTO_SEC);
        telemetry.addData("Volleys", volleys);
        telemetry.addData("Forced to end (stuck)", forced);
        telemetry.addData("X / Y / heading", "%.1f / %.1f / %.0f", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Speed", "%.1f in/s %s", speed, stopped ? "STOPPED" : "");
        telemetry.addData("Intake / flower / feed", "%s / %s / %s", intakeOn ? "ON" : "off",
                flowerDown ? "DOWN" : "UP", feeding ? "SHOOTING" : "-");
        telemetry.addData("Goal / distance", "%s (%.1f, %.1f) / %.1f in", solver.zoneName(), solver.getGoalX(),
                solver.getGoalY(), distance);
        telemetry.addData("Turret angle / target / error", "%.1f / %.1f / %.1f %s", turret.getAngle(),
                turret.getTargetAngle(), turret.getError(), aimed ? "AIMED" : "");
        telemetry.addData("Flywheel", "%.0f / %.0f %s", velocity, target, flywheelReady ? "READY" : "");
        telemetry.update();
    }

    /** Standing on a check spot: wait for the camera, then pick what happens next. */
    private void checkStep(Pose pose, double t) {
        Check check = route[index].check;
        Verdict verdict = check == Check.TIP1 ? FORCE_TIP1 : FORCE_TIP2;
        if (verdict == null) verdict = detector.sample(pose.y() > 72);
        if (verdict == null) {
            if (t < CHECK_TIMEOUT_SEC) return;
            verdict = detector.majority();
        }
        checks += (checks.isEmpty() ? "" : ", ") + route[index].name + " = " + verdict;

        if (check == Check.SHOOT_IF_NOT_TIPPED) {
            // That CELL already went down: keep the balls for the next volley.
            if (verdict == Verdict.TIPPED) {
                nextLeg();
            } else {
                if (verdict == Verdict.NOT_TIPPED) { // second failure: after this volley, the both-failed route
                    recoveryRoute = bothTipsFailedRoute;
                    routeName = "both tips failed";
                }
                setState(State.SHOT_SPINUP);
            }
        } else if (verdict == Verdict.NOT_TIPPED) {
            // The CELL next to us is still up: shoot what we carry from here, then take the recovery route.
            boolean first = check == Check.TIP1;
            recoveryRoute = first ? firstTipFailedRoute : secondTipFailedRoute;
            routeName = first ? "first tip failed" : "second tip failed";
            setState(State.SHOT_SPINUP);
        } else {
            nextLeg();
        }
    }

    private void driveStep(Pose pose, long now, boolean stopped) {
        Leg leg = route[index];
        double t = (now - stateStartNs) / 1e9;
        double toEnd = distanceToEnd(pose);
        if (leg.flowerDownNearIn > 0 && !flowerDown && toEnd <= leg.flowerDownNearIn) setFlower(true);
        if (toEnd <= closestIn - STALL_PROGRESS_IN) {
            closestIn = toEnd;
            progressNs = now;
        }
        boolean arrived = leg.driveAllTheWay ? !follower.isBusy() : follower.atParametricEnd();
        boolean stuck = (now - progressNs) / 1e9 >= STALL_SEC || t >= leg.timeoutSec;
        if (leg.stuckSec > 0) {
            // Standing still this long (e.g. pushed up against the wall / balls): give up and go on.
            if (!stopped) stoppedSinceNs = -1;
            else if (stoppedSinceNs < 0) stoppedSinceNs = now;
            if (stoppedSinceNs >= 0 && (now - stoppedSinceNs) / 1e9 >= leg.stuckSec) stuck = true;
        }
        if (t < MIN_DRIVE_SEC || !(arrived || stuck)) return;

        if (!arrived) {
            forced = forced.equals("none") ? leg.name : forced + ", " + leg.name;
        }
        powerLimiter.scale = 1.0;
        pathArrived = arrived;
        if (leg.shoot || leg.dwellSec > 0 || leg.check != Check.NONE) {
            // Hold the end point; if stuck, hold right here instead of pushing into the wall.
            follower.hold(arrived ? leg.path.endPose() : pose);
        }
        if (leg.flowerDownAtEnd) setFlower(true);
        if (leg.flowerDownNearIn > 0) {
            // Flower must be down before the next path: lower it now if it never got close enough, then wait.
            if (!flowerDown) setFlower(true);
            follower.hold(arrived ? leg.path.endPose() : pose);
            setState(State.FLOWER_WAIT);
            return;
        }
        if (leg.dwellSec > 0) setState(State.DWELL);
        else afterDwell();
    }

    private void afterDwell() {
        if (route[index].shoot || route[index].check != Check.NONE) {
            setState(State.SETTLE);
        } else {
            nextLeg();
        }
    }

    @Override
    public void stop() {
        if (shooter != null) shooter.setVelocity(0);
        if (intake != null) intake.setPower(0);
        if (transfer != null) transfer.setPower(0);
        if (turret != null) turret.stop();
        if (detector != null) detector.stop();
        if (started) BioBuzzPose.save(follower.pose(), turret.getRawTicks());
        if (hubs != null) for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
    }

    // ================= ROUTES =================
    private void buildRoutes() {
        goodRoute = new Leg[]{
                new Leg("intakepreset", paths.intakepreset, 7.0).intake().dwell(0.3).maxPower(0.25)
                        .continueIfStuck(2.0),
                new Leg("checktip1", paths.checktip1, 5.0).intakeStart(1.5).check(Check.TIP1),
                // noSpinupWait 2026-12-17: it sat ~3 s at the spot waiting for "ready" (spin-up timeout) before shooting.
                new Leg("shootpreset", paths.shootpreset, 5.0).flowerDownAtEnd().boost(30).shoot().noSpinupWait(),
                // 2026-12-18: flowerDown keeps the flower down from shootpreset (a leg without it lifts the flower).
                new Leg("movetoflower1", paths.movetoflower1, 3.0).flowerDown(),
                new Leg("intakeandshootflower1", paths.intakeandshootflower1, 2.5)
                        .flowerDown().intake().dwell(0.5).shootFor(FLOWER1_SHOOT_SEC),
                new Leg("movetopartnerpreset", paths.movetopartnerpreset, 2.0),
                new Leg("intakepartnerpreset", paths.intakepartnerpreset, 4.0).intake().dwell(0.3),
                new Leg("checktip2", paths.checktip2, 4.0).intakeStart(1.5).check(Check.TIP2),
                new Leg("shootpartnerpreset", paths.shootpartnerpreset, 5.0).shoot(),
                new Leg("intakeflower2", paths.intakeflower2, 4.0).flowerDown().intake().dwell(1.0),
                new Leg("shootflower2", paths.shootflower2, 5.0).flowerUpAfter(1.0).intakeStart(1.5).shoot(),
                new Leg("park", paths.park, 4.0)
        };
        firstTipFailedRoute = new Leg[]{
                new Leg("intakeflower1andshoot", paths.fail1Intakeflower1andshoot, 6.0)
                        .flowerDown().intake().dwell(0.5).shootFor(FLOWER1_SHOOT_SEC),
                new Leg("movetopartnerpreset", paths.fail1Movetopartnerpreset, 2.0),
                new Leg("intakepartnerpreset", paths.fail1Intakepartnerpreset, 4.0).intake().dwell(0.3),
                new Leg("checktipandshootpartnerpreset", paths.fail1Checktipandshootpartnerpreset, 4.0)
                        .intakeStart(1.5).shoot().check(Check.SHOOT_IF_NOT_TIPPED),
                new Leg("movetoflower2", paths.fail1Movetoflower2, 5.0).flowerDownNear(FLOWER2_LOWER_AT_IN),
                new Leg("intakeflower2", paths.fail1Intakeflower2, 2.5).flowerDown().intake().dwell(1.0),
                new Leg("shootflower2", paths.fail1Shootflower2, 5.0).flowerUpAfter(1.0).intakeStart(1.5).shoot(),
                new Leg("park", paths.fail1Park, 4.0)
        };
        bothTipsFailedRoute = new Leg[]{
                new Leg("moveflower2", paths.bothMoveflower2, 5.0).flowerDownNear(FLOWER2_LOWER_AT_IN),
                new Leg("intakeflower2", paths.bothIntakeflower2, 2.5).flowerDown().intake().dwell(1.0),
                new Leg("shootflower2", paths.bothShootflower2, 6.0).flowerUpAfter(1.0).intakeStart(1.5).shoot(),
                new Leg("park", paths.bothPark, 4.0)
        };
        secondTipFailedRoute = new Leg[]{
                new Leg("movetoflower2", paths.fail2Movetoflower2, 5.0).flowerDownNear(FLOWER2_LOWER_AT_IN),
                new Leg("intakeflower2", paths.fail2Intakeflower2, 2.5).flowerDown().intake().dwell(1.0),
                new Leg("shootflower2", paths.fail2Shootflower2, 5.0).flowerUpAfter(1.0).intakeStart(1.5).shoot(),
                new Leg("park", paths.fail2Park, 4.0)
        };
    }

    /** Start driving leg i of the current route: flower and intake are set before it moves. */
    private void startLeg(int i) {
        index = i;
        Leg leg = route[i];
        setState(State.DRIVE);
        progressNs = stateStartNs;
        closestIn = distanceToEnd(follower.pose());
        stoppedSinceNs = -1;
        powerLimiter.scale = leg.maxPower;
        if (leg.flowerDown) {
            setFlower(true);
        } else if (flowerDown && leg.flowerUpDelaySec > 0 && flowerUpAtNs < 0) {
            flowerUpAtNs = System.nanoTime() + (long) (leg.flowerUpDelaySec * 1e9);
        } else if (flowerUpAtNs < 0) {
            setFlower(false);
        } // else: a delayed lift is already pending, let it finish
        intakeOffAtNs = -1;
        if (!leg.intake && leg.intakeStartSec > 0) {
            setIntake(true);
            intakeOffAtNs = System.nanoTime() + (long) (leg.intakeStartSec * 1e9);
        } else {
            setIntake(leg.intake);
        }
        follower.follow(leg.path);
    }

    private void nextLeg() {
        if (index + 1 < route.length) startLeg(index + 1);
        else finish(true);
    }

    /**
     * End of the auto. routeDone = park finished; false = out of time. Park really arrived: hold its end point.
     * Otherwise, if still driving: zero drive power (brake) where it is.
     */
    private void finish(boolean routeDone) {
        if (routeDone && pathArrived) {
            follower.hold(route[index].path.endPose());
        } else if (state == State.DRIVE) {
            follower.manual(0, 0, 0);
        } // else: standing still holding a point already
        powerLimiter.scale = 1.0;
        stopFeed();
        intakeOffAtNs = -1;
        setIntake(false);
        setFlower(false);
        turret.stop();
        writeShooter(0);
        setState(State.DONE);
    }

    private double distanceToEnd(Pose pose) {
        Pose end = route[index].path.endPose();
        return Math.hypot(end.x() - pose.x(), end.y() - pose.y());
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

    private double readyFor(long now) {
        return readySinceNs < 0 ? 0 : (now - readySinceNs) / 1e9;
    }

    private void setIntake(boolean on) {
        intakeOn = on;
        if (!feeding) writeIntake(on ? INTAKE_IN_POWER : 0);
    }

    private void setFlower(boolean down) {
        if (down && !flowerDown) flowerDownSinceNs = System.nanoTime();
        if (!down) flowerDownSinceNs = -1;
        flowerDown = down;
        flowerUpAtNs = -1;
        writeFlower(down ? FLOWER_ACTIVE : AUTO_FLOWER_REST);
    }

    /** Shoot: blocker open, intake + transfer feed. */
    private void startFeed() {
        feeding = true;
        writeBlocker(BLOCKER_OPEN);
        writeIntake(PIDF_AUTO_FEED_POWER);
        writeTransfer(PIDF_AUTO_FEED_POWER);
    }

    private void stopFeed() {
        feeding = false;
        writeBlocker(BLOCKER_BLOCK);
        writeTransfer(0);
        writeIntake(intakeOn ? INTAKE_IN_POWER : 0);
    }

    private void writeShooter(double v)  { if (shooterCache.changed(v)) shooter.setVelocity(v); }
    private void writeIntake(double p)   { if (intakeCache.changed(p)) intake.setPower(p); }
    private void writeTransfer(double p) { if (transferCache.changed(p)) transfer.setPower(p); }
    private void writeBlocker(double p)  { if (blockerCache.changed(p)) blocker.setPosition(p); }
    private void writeFlower(double p)   { if (flowerCache.changed(p)) flower.setPosition(p); }

    private void clearBulkCache() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
    }

    /** Scales the follower's drive powers (not manual) by {@link #scale} (same as the other autos). */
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
