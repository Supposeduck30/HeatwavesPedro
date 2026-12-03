package org.firstinspires.ftc.teamcode.biobuzz.auto;

import static org.firstinspires.ftc.teamcode.biobuzz.teleop.BioBuzzConfig.*;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.biobuzz.shooter.ShooterControl;
import org.firstinspires.ftc.teamcode.biobuzz.teleop.BioBuzzPose;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.biobuzz.shooter.ShooterMotor;

/**
 * BioBuzz route autonomous: start -> shoot the preload -> park (see {@link BioBuzzAutoRoute}).
 * Use one of the OpModes in {@link BioBuzzAutos} (PIDF Red 1 / Blue 1); they only pick the route and the
 * shooter control.
 *
 * Sequence:
 *   1. Drive to the shoot pose while the flywheel spins up to SHOOTER_FIXED_VELOCITY (+ the route's boost).
 *   2. Hold the shoot pose until the flywheel is READY for the mode's ready-hold time (or its spin-up timeout).
 *   3. Stop the intake, open the blocker, wait BLOCKER_OPEN_SEC, then run intake + transfer for FEED_SECONDS
 *      (every ball takes about SECONDS_PER_BALL).
 *   4. Close the blocker, stop the flywheel, drive to the park pose and hold it.
 * The final pose is saved in {@link BioBuzzPose} (also in stop()) so the teleop can start from it.
 *
 * Per-mode values (feed power, ready-hold time, spin-up timeout) come from the shooter control, i.e. from the
 * PIDF block of BioBuzzConfig.
 */
public abstract class BioBuzzAutoBase extends OpMode {

    // ================= SHOOTING (TUNE) =================
    /** Pollen preloaded on the robot. */
    public static final int    PRELOAD_BALLS = 4;
    /** Each ball leaves in about this long once the blocker is open and the feed is running. */
    public static final double SECONDS_PER_BALL = 0.2;
    /** Extra feed time so the last ball has fully left before the blocker closes. */
    public static final double FEED_MARGIN_SEC = 0.7;
    public static final double FEED_SECONDS = PRELOAD_BALLS * SECONDS_PER_BALL + FEED_MARGIN_SEC;
    /** Time for the blocker servo to get out of the way before the intake restarts. */
    public static final double BLOCKER_OPEN_SEC = 1.0;

    // ================= DRIVING (TUNE) =================
    /** A segment counts as arrived when it is this close to the end pose... */
    public static final double POSITION_TOLERANCE_IN = 1.5;
    /** ...and within this many degrees of the end heading. */
    public static final double HEADING_TOLERANCE_DEG = 4.0;
    /** Move on after this long even if the tolerances were never met (the follower keeps holding the pose). */
    public static final double DRIVE_TIMEOUT_SEC = 5.0;

    /** After reaching the park pose, creep this far forward (along the park heading) to be sure it is inside the zone. */
    public static final double PARK_NUDGE_IN = 4.0;

    private enum State { DRIVE_TO_SHOOT, SPIN_UP, OPEN_BLOCKER, FEED, DRIVE_TO_PARK, NUDGE_FORWARD, DONE }

    private final BioBuzzAutoRoute route;
    private final ShooterControl shooterControl;
    /** Shoot and park poses (default to the route's; a subclass can override the shoot pose). */
    private final Pose shoot, park;
    /** If non-null, the shoot -> park leg is a Bezier curve through this control point instead of a line. */
    private final Pose parkControl;

    private Follower follower;
    private DcMotorEx shooter;
    private DcMotor intake, transfer;
    private Servo blocker;

    private Path toShoot, toPark, toNudge;
    private Pose nudge;

    private State state = State.DRIVE_TO_SHOOT;
    private final ElapsedTime stateTimer = new ElapsedTime();
    private final ElapsedTime readyTimer = new ElapsedTime();
    private boolean wasReady = false;
    /** The flywheel is being held at shooterTarget(); otherwise it is off. */
    private boolean shooterEnabled = false;

    protected BioBuzzAutoBase(BioBuzzAutoRoute route, ShooterControl shooterControl) {
        this(route, shooterControl, null, null);
    }

    /**
     * @param shootOverride shoot pose to use instead of route.shoot (null = route's)
     * @param parkControl   Bezier control point for the shoot -> park curve (null = straight line)
     */
    protected BioBuzzAutoBase(BioBuzzAutoRoute route, ShooterControl shooterControl, Pose shootOverride, Pose parkControl) {
        this.route = route;
        this.shooterControl = shooterControl;
        this.shoot = shootOverride != null ? shootOverride : route.shoot;
        this.park = route.park;
        this.parkControl = parkControl;
    }

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);

        shooter  = ShooterMotor.get(hardwareMap);
        intake   = hardwareMap.get(DcMotor.class, INTAKE);
        transfer = hardwareMap.get(DcMotor.class, TRANSFER);
        blocker  = hardwareMap.get(Servo.class, BLOCKER);

        shooter.setDirection(SHOOTER_DIR);
        intake.setDirection(INTAKE_DIR);
        transfer.setDirection(TRANSFER_DIR);

        shooterControl.init(shooter, hardwareMap);

        blocker.setPosition(BLOCKER_BLOCK);

        toShoot = Paths.line(route.start, shoot).linear(route.start.heading(), shoot.heading());
        toPark  = parkControl != null
                ? Paths.curve(shoot, parkControl, park).linear(shoot.heading(), park.heading())
                : Paths.line(shoot, park).linear(shoot.heading(), park.heading());

        // Short straight line forward from the park pose, same heading, so the robot ends up inside the zone.
        double parkHeading = park.heading();
        nudge = new Pose(park.x() + PARK_NUDGE_IN * Math.cos(parkHeading),
                park.y() + PARK_NUDGE_IN * Math.sin(parkHeading), parkHeading);
        toNudge = Paths.line(park, nudge).linear(parkHeading, parkHeading);

        follower.setPose(route.start);

        telemetry.addData("Route / shooter", "%s / %s", route, shooterControl.name());
        telemetry.addData("Start (x, y, deg)", "%.1f, %.1f, %.1f",
                route.start.x(), route.start.y(), Math.toDegrees(route.start.heading()));
        telemetry.addLine("Place the robot on the start pose, then press play.");
        telemetry.update();
    }

    @Override
    public void start() {
        follower.setPose(route.start);
        follower.update();
        follower.follow(toShoot);
        shooterEnabled = true;
        intake.setPower(shooterControl.autoFeedPower());   // intake spins up with the flywheel, transfer waits for FEED
        setState(State.DRIVE_TO_SHOOT);
    }

    @Override
    public void loop() {
        follower.update();

        double shooterVelocity = shooterControl.velocity();
        boolean ready = Math.abs(shooterTarget() - shooterVelocity) < SHOOTER_READY_TOLERANCE;

        shooterControl.update(shooterEnabled ? shooterTarget() : 0);

        switch (state) {
            case DRIVE_TO_SHOOT:
                if (arrived(shoot) || stateTimer.seconds() > DRIVE_TIMEOUT_SEC) {
                    follower.hold(shoot);
                    setState(State.SPIN_UP);
                }
                break;

            case SPIN_UP:
                // READY has to hold for a moment so one lucky reading on the way up does not count.
                if (ready && !wasReady) readyTimer.reset();
                wasReady = ready;
                if ((ready && readyTimer.seconds() >= shooterControl.autoReadyHoldSec())
                        || stateTimer.seconds() > shooterControl.autoSpinUpTimeoutSec()) {
                    // Intake must be stopped before the blocker opens.
                    intake.setPower(0);
                    transfer.setPower(0);
                    blocker.setPosition(BLOCKER_OPEN);
                    setState(State.OPEN_BLOCKER);
                }
                break;

            case OPEN_BLOCKER:
                // Blocker is open: now restart the intake and feed.
                if (stateTimer.seconds() >= BLOCKER_OPEN_SEC) {
                    intake.setPower(shooterControl.autoFeedPower());
                    transfer.setPower(shooterControl.autoFeedPower());
                    setState(State.FEED);
                }
                break;

            case FEED:
                if (stateTimer.seconds() >= FEED_SECONDS) {
                    blocker.setPosition(BLOCKER_BLOCK);
                    intake.setPower(0);
                    transfer.setPower(0);
                    shooterEnabled = false;
                    shooterControl.stop();
                    follower.follow(toPark);
                    setState(State.DRIVE_TO_PARK);
                }
                break;

            case DRIVE_TO_PARK:
                if (arrived(park) || stateTimer.seconds() > DRIVE_TIMEOUT_SEC) {
                    follower.follow(toNudge);
                    setState(State.NUDGE_FORWARD);
                }
                break;

            case NUDGE_FORWARD:
                if (arrived(nudge) || stateTimer.seconds() > DRIVE_TIMEOUT_SEC) {
                    follower.hold(nudge);
                    BioBuzzPose.savePose(follower.pose());
                    setState(State.DONE);
                }
                break;

            case DONE:
                break;
        }

        Pose pose = follower.pose();
        telemetry.addData("Route / shooter", "%s / %s", route, shooterControl.name());
        telemetry.addData("State", "%s  (%.1f s)", state, stateTimer.seconds());
        telemetry.addData("X / Y (in)", "%.2f / %.2f", pose.x(), pose.y());
        telemetry.addData("Heading (deg)", "%.2f", Math.toDegrees(pose.heading()));
        telemetry.addData("Shooter target / actual", "%.0f / %.0f  (%s)",
                shooterEnabled ? shooterTarget() : 0, shooterVelocity, ready ? "READY" : "not ready");
        shooterControl.addTelemetry(telemetry);
        telemetry.update();
    }

    @Override
    public void stop() {
        shooterControl.stop();
        intake.setPower(0);
        transfer.setPower(0);
        // Hand the final pose to the teleop even if the auto ended before it finished.
        BioBuzzPose.savePose(follower.pose());
    }

    /** Flywheel target for this route: the shared fixed velocity plus the route's boost. */
    private double shooterTarget() {
        return SHOOTER_FIXED_VELOCITY + shooterControl.velocityOffset() + route.velocityBoost;
    }

    private void setState(State next) {
        state = next;
        stateTimer.reset();
    }

    /** Close enough to the end pose of the current segment, in position and heading. */
    private boolean arrived(Pose target) {
        Pose pose = follower.pose();
        double distance = Math.hypot(target.x() - pose.x(), target.y() - pose.y());
        double headingError = target.heading() - pose.heading();
        headingError = Math.atan2(Math.sin(headingError), Math.cos(headingError));
        return follower.atParametricEnd()
                && distance < POSITION_TOLERANCE_IN
                && Math.abs(Math.toDegrees(headingError)) < HEADING_TOLERANCE_DEG;
    }
}
