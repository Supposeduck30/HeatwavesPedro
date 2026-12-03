package org.firstinspires.ftc.teamcode.biobuzz.auto;

import static org.firstinspires.ftc.teamcode.biobuzz.teleop.BioBuzzConfig.*;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.biobuzz.teleop.BioBuzzAlliance;
import org.firstinspires.ftc.teamcode.biobuzz.teleop.BioBuzzPose;
import org.firstinspires.ftc.teamcode.biobuzz.teleop.BioBuzzTurret;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.Map;
import org.firstinspires.ftc.teamcode.biobuzz.shooter.ShooterMotor;

/**
 * 3 Tip auto (one HIVE TIP per volley: preload, path4, flowerToShootPosition). Drives the {@link ThreeTipPaths} route.
 * Use {@link BioBuzzRed3TipAuto} or {@link BioBuzzBlue3TipAuto}. Same pieces as the Solo2 (2 tip) autos, but where
 * Solo2 grabs the side balls first (intakepreset), the 3 tip goes straight to the flower and gets the side balls late.
 *
 *   PRELOAD : stand still, spin the flywheel up and aim; once it has been READY for PIDF_AUTO_READY_HOLD_SEC (or
 *             PIDF_AUTO_SPIN_UP_TIMEOUT_SEC passed) dump the preload for PRELOAD_SHOOT_SEC.
 *   1 shootOnMoveToIntakeFlower : FULL SPEED to the top-wall flower, flower DOWN, intake on, 1 s dwell
 *   2 moveToNextIntakePosition  : flower UP, intake on
 *   3 intakeFromRobot           : flower up, intake on, 0.5 s dwell
 *   4 path4                     : flower up, intake on, SHOOT AS IT ARRIVES (top wall, like Solo2's shoot spots)
 *   5 intakeFromGardenShoot     : flower up, intake on, slow (0.3) for the last 24 in into the side balls, 0.3 s dwell
 *   6 intakeFromFlower          : flower DOWN, intake on, 1 s dwell (left-wall flower, Solo2 intakeflower2)
 *   7 flowerToShootPosition     : flower UP, intake on, SHOOT AS IT ARRIVES
 *   8 park                      : flower up, intake off
 *
 * The flywheel runs the whole auto at the same distance regression as the teleop, and the turret aims every loop with
 * the teleop's goal choice (y split + x zones), so it is already at speed and aimed when a shooting path arrives: no
 * ready-hold, it feeds as soon as it is close, aimed and the flywheel is within SHOOTER_READY_TOLERANCE (or after
 * SHOOT_MAX_WAIT_SEC regardless). Point the turret straight forward before init.
 *
 * Every path is forced to end if the robot stops getting closer to its end point for STALL_SEC, or after
 * DRIVE_TIMEOUT_SEC. Everything stops END_MARGIN_SEC before the 30 s are up.
 */
public abstract class BioBuzz3TipAutoBase extends OpMode {

    // ================= TUNE =================
    // Per path, same order as ThreeTipPaths.route:
    //   1 shootOnMoveToIntakeFlower, 2 moveToNextIntakePosition, 3 intakeFromRobot, 4 path4,
    //   5 intakeFromGardenShoot (the side balls Solo2 grabs FIRST with intakepreset), 6 intakeFromFlower,
    //   7 flowerToShootPosition, 8 park
    /**
     * Flower down while driving it (and during its dwell)? Down ONLY for the two flower intakes (path 1 and
     * intakeFromFlower); it goes back up as soon as each one is done.
     */
    private static final boolean[] FLOWER_DOWN = {true, false, false, false, false, true, false, false};
    /** Run the intake while driving it? (Solo2: on for everything but the last path.) */
    private static final boolean[] INTAKE_ON   = {true, true, true, true, true, true, true, false};
    /**
     * Shoot when it arrives (a HIVE TIP volley)? path4 drives back to the top wall, like Solo2's shoot spots
     * (~(62, 126)), to empty the robot before it picks up the side balls and the second flower. 3 tips =
     * preload + path4 + flowerToShootPosition.
     */
    private static final boolean[] SHOOT_AT_END = {false, false, false, true, false, false, true, false};
    /** Stay still (intake running) this long after arriving. Solo2: flower intakes 1.0 s, side balls 0.3 s. */
    private static final double[] DWELL_SEC     = {1.0, 0.0, 0.5, 0.0, 0.3, 1.0, 0.0, 0.0};
    /** Intake paths must actually finish driving (!isBusy, like Solo2) so the robot gets all the way in. */
    private static final boolean[] DRIVE_ALL_THE_WAY = {true, false, true, false, true, true, false, false};
    /** Slow down for the last this-many inches (0 = full speed the whole way). Solo2 drives the side balls at 0.3. */
    private static final double[] SLOW_LAST_IN = {0, 0, 0, 0, 24, 0, 0, 0};
    /** Drive power while in the slow part (Solo2 PRESET_MAX_POWER: slow so the side balls don't scatter). */
    private static final double SLOW_MAX_POWER = 0.3;

    /** Preload: how long the blocker stays open and the feed runs. */
    private static final double PRELOAD_SHOOT_SEC = 1.5;
    /** Later volleys: how long the blocker stays open and the feed runs (Solo2 SHOOT_SEC). */
    private static final double SHOOT_SEC = 1.5;
    /** Later volleys: start feeding once this close (in) to the path's end point, while still rolling in. */
    private static final double SHOOT_EARLY_IN = 4.0;
    /** Later volleys: feed anyway this long after getting in range, even if not aimed / at speed. */
    private static final double SHOOT_MAX_WAIT_SEC = 0.5;
    /** Turret must be within this many degrees of its target before feeding. */
    private static final double AIM_TOLERANCE_DEG = 3.0;

    /** Give up on a path after this long and start the next one, no matter what. */
    private static final double DRIVE_TIMEOUT_SEC = 5.0;
    /** Stuck = this long without getting at least STALL_PROGRESS_IN closer to the path's end point. */
    private static final double STALL_SEC = 1.0;
    private static final double STALL_PROGRESS_IN = 1.0;
    /** A new path can't count as finished before this long (the follower can still report the previous path's end). */
    private static final double MIN_DRIVE_SEC = 0.3;
    /** Stop everything this long before the 30 s auto is over. */
    private static final double AUTO_SEC = 30.0, END_MARGIN_SEC = 0.5;
    // =======================================

    private enum State { PRELOAD_SPINUP, PRELOAD_SHOOT, DRIVE, DWELL, DONE }

    private final boolean blue;
    private final BioBuzzAlliance alliance;

    private Follower follower;
    private PowerLimiter powerLimiter;
    private ThreeTipPaths paths;
    private DcMotorEx shooter;
    private DcMotor intake, transfer;
    private Servo blocker, flower;
    private BioBuzzTurret turret;

    private State state = State.DONE;
    private int index = 0;
    private long stateStartNs, autoStartNs, readySinceNs = -1;
    private long pathStartNs, progressNs; // progressNs = last time the robot got closer to the end point
    private double closestIn;             // closest it has been to this path's end point
    private boolean pathEnded;            // this path is finished driving (arrived / forced) and the robot is holding
    private long inRangeNs = -1;          // shooting path: when it first got within SHOOT_EARLY_IN (or ended)
    private long feedStartNs = -1;        // shooting path: when the feed started (-1 = not yet)
    private boolean feeding = false;
    private boolean intakeOn = false, flowerDown = false;
    private int volleys = 0;
    private String forced = "none";       // paths that had to be forced to end (telemetry)
    private boolean started = false;

    protected BioBuzz3TipAutoBase(boolean blue) {
        this.blue = blue;
        this.alliance = blue ? BioBuzzAlliance.BLUE : BioBuzzAlliance.RED;
    }

    @Override
    public void init() {
        // Same follower as Constants.create(), but the drivetrain goes through a power limiter (Pedro 3 has no
        // setMaxPower), like Solo2, so the side-ball approach can be slowed down.
        powerLimiter = new PowerLimiter(new Mecanum(hardwareMap, Constants.drivetrainConfig));
        follower = new Follower(new PinpointLocalizer(hardwareMap, Constants.localizerConfig),
                powerLimiter, new Foresight(Constants.foresightConfig));
        paths = new ThreeTipPaths(blue);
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

        blocker.setPosition(BLOCKER_BLOCK);
        flower.setPosition(FLOWER_REST);

        turret = new BioBuzzTurret(hardwareMap, alliance); // assumes it points straight forward now

        String bad = checkTables();
        telemetry.addData("Status", bad == null ? "Ready (" + alliance + "). Turret straight forward!" : "!!! " + bad);
        telemetry.addData("Place robot at", "(%.1f, %.1f) heading %.0f", paths.start.x(), paths.start.y(),
                Math.toDegrees(paths.start.heading()));
        telemetry.update();
    }

    @Override
    public void start() {
        follower.setPose(paths.start);
        follower.update();
        started = true;
        autoStartNs = System.nanoTime();
        follower.hold(paths.start); // don't move until the preload is out
        setState(State.PRELOAD_SPINUP);
    }

    @Override
    public void loop() {
        follower.update();

        long now = System.nanoTime();
        double t = (now - stateStartNs) / 1e9;
        double autoT = (now - autoStartNs) / 1e9;
        Pose pose = follower.pose();

        // Turret + flywheel: same goal choice and regression as the teleop, every loop until the end.
        double target = 0, velocity = shooter.getVelocity(), distance = 0;
        boolean flywheelReady = false, aimed = false;
        if (state != State.DONE) {
            turret.setSecondaryGoal(alliance.useSecondaryGoalAt(pose.y()));
            turret.applyXZoneGoal(pose.x(), pose.y());
            turret.aimAtGoal(pose, 0, 0);
            distance = turret.getDistanceToGoal(pose);
            target = Math.max(MIN_SHOOTER_VELOCITY, Math.min(MAX_SHOOTER_VELOCITY,
                    alliance.shooterVelocity(distance) + PIDF_VELOCITY_OFFSET));
            shooter.setVelocity(target);
            flywheelReady = Math.abs(target - velocity) <= SHOOTER_READY_TOLERANCE;
            aimed = Math.abs(wrap180(turret.getTargetAngle() - turret.getAngle())) <= AIM_TOLERANCE_DEG;
        }

        if (state != State.DONE && autoT >= AUTO_SEC - END_MARGIN_SEC) {
            finish(pose);
        }

        switch (state) {
            case PRELOAD_SPINUP:
                // Standing still: wait until the flywheel has been at speed (and aimed) for a moment.
                if (flywheelReady && aimed) {
                    if (readySinceNs < 0) readySinceNs = now;
                } else {
                    readySinceNs = -1;
                }
                if ((readySinceNs >= 0 && (now - readySinceNs) / 1e9 >= PIDF_AUTO_READY_HOLD_SEC)
                        || t >= PIDF_AUTO_SPIN_UP_TIMEOUT_SEC) {
                    startFeed();
                    setState(State.PRELOAD_SHOOT);
                }
                break;

            case PRELOAD_SHOOT:
                if (t >= PRELOAD_SHOOT_SEC) {
                    stopFeed();
                    volleys++;
                    startPath(0); // now full speed to the other side
                }
                break;

            case DRIVE:
                driveStep(pose, now, flywheelReady && aimed);
                break;

            case DWELL:
                if (t >= DWELL_SEC[index]) nextPath(pose);
                break;

            case DONE:
                break;
        }

        telemetry.addData("State", "%s  (%.1f s)", state, t);
        telemetry.addData("Path", state == State.DONE ? "DONE"
                : state == State.PRELOAD_SPINUP || state == State.PRELOAD_SHOOT ? "preload"
                : (index + 1) + "/" + paths.route.length + " " + paths.names[index]);
        telemetry.addData("Auto time", "%.1f / %.0f s", autoT, AUTO_SEC);
        telemetry.addData("Volleys (tips)", volleys);
        telemetry.addData("Forced to end (stuck)", forced);
        telemetry.addData("X / Y / heading", "%.1f / %.1f / %.0f", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Intake / flower / feed", "%s / %s / %s", intakeOn ? "ON" : "off", flowerDown ? "DOWN" : "UP",
                feeding ? "SHOOTING" : "-");
        telemetry.addData("Goal / distance", "(%.1f, %.1f) / %.1f in", turret.getGoalX(), turret.getGoalY(), distance);
        telemetry.addData("Turret angle / target", "%.1f / %.1f %s", turret.getAngle(), turret.getTargetAngle(),
                aimed ? "AIMED" : "");
        telemetry.addData("Flywheel", "%.0f / %.0f %s", velocity, target, flywheelReady ? "READY" : "");
        telemetry.update();
    }

    /** One loop of driving path {@code index}: end-of-path check, plus shooting as it arrives on shooting paths. */
    private void driveStep(Pose pose, long now, boolean readyToShoot) {
        double t = (now - pathStartNs) / 1e9;
        double toEnd = distanceToEnd(pose);

        if (!pathEnded) {
            if (toEnd <= closestIn - STALL_PROGRESS_IN) {
                closestIn = toEnd;
                progressNs = now;
            }
            powerLimiter.scale = toEnd <= SLOW_LAST_IN[index] ? SLOW_MAX_POWER : 1.0;
            boolean arrived = DRIVE_ALL_THE_WAY[index] ? !follower.isBusy() : follower.atParametricEnd();
            boolean stuck = (now - progressNs) / 1e9 >= STALL_SEC || t >= DRIVE_TIMEOUT_SEC;
            if (t >= MIN_DRIVE_SEC && (arrived || stuck)) {
                if (!arrived) {
                    String note = (index + 1) + " " + paths.names[index];
                    forced = forced.equals("none") ? note : forced + ", " + note;
                }
                pathEnded = true;
                powerLimiter.scale = 1.0;
                // Hold the end point; if stuck, hold right here instead of pushing into the wall.
                follower.hold(arrived ? paths.route[index].endPose() : pose);
            }
        }

        if (!SHOOT_AT_END[index]) {
            if (pathEnded) {
                if (DWELL_SEC[index] > 0) setState(State.DWELL);
                else nextPath(pose);
            }
            return;
        }

        // Shooting path: feed as soon as it's close (still rolling in) and aimed + at speed, or after a short wait.
        if (feedStartNs < 0) {
            if (inRangeNs < 0 && (pathEnded || toEnd <= SHOOT_EARLY_IN)) inRangeNs = now;
            if (inRangeNs >= 0 && (readyToShoot || (now - inRangeNs) / 1e9 >= SHOOT_MAX_WAIT_SEC)) {
                startFeed();
                feedStartNs = now;
            }
        } else if ((now - feedStartNs) / 1e9 >= SHOOT_SEC && pathEnded) {
            stopFeed();
            volleys++;
            nextPath(pose);
        }
    }

    @Override
    public void stop() {
        if (shooter != null) shooter.setVelocity(0);
        if (intake != null) intake.setPower(0);
        if (transfer != null) transfer.setPower(0);
        if (turret != null) turret.stop();
        // Hand the final pose and turret position to the teleop even if the auto ended early.
        if (started) BioBuzzPose.save(follower.pose(), turret.getRawTicks());
    }

    // ================= PATHS =================
    /** Start driving path i: flower and intake are set before it moves. */
    private void startPath(int i) {
        index = i;
        pathStartNs = System.nanoTime();
        progressNs = pathStartNs;
        closestIn = distanceToEnd(follower.pose());
        pathEnded = false;
        inRangeNs = -1;
        feedStartNs = -1;
        powerLimiter.scale = 1.0;
        setFlower(FLOWER_DOWN[i]);
        setIntake(INTAKE_ON[i]);
        follower.follow(paths.route[i]);
        setState(State.DRIVE);
    }

    private void nextPath(Pose pose) {
        if (index + 1 < paths.route.length) startPath(index + 1);
        else finish(pose);
    }

    private void finish(Pose pose) {
        if (state == State.DRIVE && !pathEnded) follower.hold(pose); // out of time mid-path: stop where we are
        powerLimiter.scale = 1.0;
        stopFeed();
        setIntake(false);
        turret.stop();
        shooter.setVelocity(0);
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
                || DRIVE_ALL_THE_WAY.length != n || SLOW_LAST_IN.length != n || paths.names.length != n) {
            return "3 Tip tables don't match the " + n + " paths (check the per-path tables at the top)";
        }
        return null;
    }

    // ================= HELPERS =================
    private void setState(State s) {
        state = s;
        stateStartNs = System.nanoTime();
        readySinceNs = -1;
    }

    private void setIntake(boolean on) {
        intakeOn = on;
        if (!feeding) intake.setPower(on ? INTAKE_IN_POWER : 0);
    }

    private void setFlower(boolean down) {
        flowerDown = down;
        flower.setPosition(down ? FLOWER_ACTIVE : FLOWER_REST);
    }

    /** Shoot: blocker open, intake + transfer feed. */
    private void startFeed() {
        feeding = true;
        blocker.setPosition(BLOCKER_OPEN);
        intake.setPower(PIDF_AUTO_FEED_POWER);
        transfer.setPower(PIDF_AUTO_FEED_POWER);
    }

    /** Close the blocker and stop the transfer; the intake goes back to whatever the path wants. */
    private void stopFeed() {
        feeding = false;
        blocker.setPosition(BLOCKER_BLOCK);
        transfer.setPower(0);
        intake.setPower(intakeOn ? INTAKE_IN_POWER : 0);
    }

    private static double wrap180(double a) {
        a = a % 360.0;
        if (a > 180) a -= 360;
        if (a <= -180) a += 360;
        return a;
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
