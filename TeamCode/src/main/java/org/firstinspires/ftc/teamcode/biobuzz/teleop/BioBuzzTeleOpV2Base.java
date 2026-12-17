package org.firstinspires.ftc.teamcode.biobuzz.teleop;

import static org.firstinspires.ftc.teamcode.biobuzz.teleop.BioBuzzConfig.*;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.TouchSensor;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.biobuzz.shooter.ShooterMotor;

import java.util.ArrayList;
import java.util.List;

/**
 * The main BioBuzz TeleOp ("BioBuzz TeleOp Blue" / "BioBuzz TeleOp Red"). Use {@link BioBuzzTeleOpV2Blue} or
 * {@link BioBuzzTeleOpV2Red}.
 *
 * gamepad1: left stick = drive/strafe, right stick = turn, triangle = reset pose, cross = toggle flower,
 *           share DURING INIT = start from the default start pose instead of where the last auto ended
 *           (the auto pose is only used once: a second teleop in a row always starts from the default)
 * gamepad2: the flywheel ALWAYS runs (hub PIDF at the distance regression target) from the moment the OpMode starts,
 *           right trigger (hold) = SHOOT: opens the blocker and runs intake + transfer at PIDF_INTAKE_TRANSFER_POWER,
 *           right bumper = intake + transfer (blocker stays closed),
 *           left bumper = intake only, cross = reverse both, triangle (hold) = open blocker,
 *           circle = RE-HOME the turret on the magnet switch (see HOMING below; circle again = cancel),
 *           options = toggle primary/secondary goal (ignored when the alliance auto-picks by y),
 *           dpad left/right = turret trim (tap = one step, hold = continuous),
 *           dpad down = zero turret (current position = straight forward)
 * The turret auto-aims at the goal every loop (unless homing).
 *
 * HOMING (gamepad2 circle): goal tracking is paused and the turret runs on raw power. It NEVER gives up: it keeps going
 * until it has found the magnet (gamepad2 circle = stop it by hand).
 *   0) SIDE (TURRET_HOME_CLOSEST_SIDE, 2026-12-15): starts from whichever side of the magnet is closer. The steps below
 *      describe the clockwise-first routine; counter-clockwise-first is its exact mirror image (onto the RIGHT edge
 *      first, then back clockwise onto the left edge), so swap clockwise / counter-clockwise and left / right.
 *   1) STAGING: drives quickly (by encoder, shortest way) to TURRET_HOME_STAGE_DEG counter-clockwise of where the
 *      magnet should be. Stuck or not settling (TURRET_HOME_STAGE_MAX_MS) = just moves on from wherever it is.
 *   2) SEEKING: goes CLOCKWISE, fast until TURRET_HOME_SLOW_ZONE_DEG before the expected edge, then creeps
 *      (TURRET_HOME_CREEP_SPEED_DEG_PER_SEC) until the magnet switch (REV Touch Sensor TURRET_LIMIT) reads pressed, so
 *      it always hits the same (left) edge. There it is told it is at TURRET_LIMIT_ANGLE_DEG (removes belt/gear drift).
 *   3) The encoder is way off (no magnet TURRET_HOME_MISS_DEG past where it should be): FAST_SEEK sweeps clockwise
 *      until it finds it, never faster than TURRET_HOME_SEEK_STEP_DEG per loop so it can't skip the magnet, and slower
 *      after every empty full turn. Then it backs off TURRET_HOME_BACKOFF_DEG and creeps in for the exact edge.
 *   Speeds are held by a speed loop, so friction / cable drag can't stall it (the power rises until it moves).
 *   4) TWO-EDGE (TURRET_HOME_TWO_EDGE, pulled 2026-12-08): after the clockwise hit it CROSSES the magnet, goes
 *      TURRET_HOME_BACKOFF_DEG past it, then creeps back COUNTER-clockwise onto the right edge (RETURN_SEEK). The middle of
 *      the two hits cancels gear slop and switch delay. Homes on that middle (TURRET_MAGNET_CENTER_DEG) once it is
 *      measured, else on the left edge.
 *   Done: the angle is shifted to the nearest equivalent (+-360, turn count kept) and the trim goes back to the start trim
 *   (the drift the driver was trimming out is now gone).
 * PASS RE-HOME (TURRET_REHOME_ON_PASS): while aiming, every slow clockwise pass over the magnet fixes TURRET_PASS_GAIN of
 * its error. Every pass's error is on telemetry: it is the live "is the belt slipping" check.
 * If the switch is missing from the robot config, circle does nothing.
 *
 * Shooter uses the hub velocity PIDF (SHOOTER_P / I / D / F). The target comes from the distance-to-goal regression
 * (velA / velB / velC in {@link BioBuzzAlliance}), never below MIN_SHOOTER_VELOCITY (no top cap). Tunables: {@link BioBuzzConfig}.
 *
 * Aiming: {@link ShotSolver} points the turret straight at the zone's goal point. No shoot on the move (removed
 * 2026-12-09, to be redone).
 */
public abstract class BioBuzzTeleOpV2Base extends OpMode {

    // ================= MAGNET SWITCH HOMING =================
    // Switch name, home angle (TURRET_LIMIT_ANGLE_DEG), and powers live in BioBuzzConfig.
    /** true = also home once automatically when the OpMode starts. false = only when gamepad2 circle is pressed. */
    public static final boolean HOME_ON_START = false;
    /** After this long the screen warns that homing is still searching (it never gives up on its own). */
    public static final long HOMING_WARN_MS = 8000;

    private enum Homing { NO_SWITCH, IDLE, STAGING, FAST_SEEK, BACKING_OFF, SEEKING, CROSSING, RETURN_SEEK, HOMED }

    private TouchSensor magSwitch; // configured as "REV Touch Sensor"; isPressed() = magnet detected
    private DcMotorEx turretMotor;
    private Homing homing = Homing.NO_SWITCH;
    private long homingStartMs;
    private long stageStartMs;
    private int backoffRefTicks; // back off TURRET_HOME_BACKOFF_DEG from here (Integer.MIN_VALUE = not set yet)
    private double lastHomeCorrectionDeg = Double.NaN;
    /** Encoder angle (front = 90 at init, wrapped) where the last homing hit the magnet, and how fast it was going (deg/s). */
    private double lastHomeEdgeEncoderDeg = Double.NaN;
    private double lastHomeHitSpeedDegPerSec = Double.NaN;
    private int homesSinceInit = 0;
    private double stageTargetDeg; // STAGING drives here
    /** Direction of the first approach: -1 = clockwise onto the LEFT edge, +1 = counter-clockwise onto the RIGHT edge. */
    private int homeDir = -1;
    private double fastUntilDeg = Double.NaN; // seek goes fast until it gets this far (in homeDir) (NaN = creep only)
    private double missPastDeg;               // seeking past this (in homeDir) with no magnet = FAST_SEEK
    private double lapStartDeg;               // FAST_SEEK: angle where the current full turn started
    private double seekStepDeg = TURRET_HOME_SEEK_STEP_DEG; // max deg per loop while sweeping (shrinks each empty turn)
    private double seekPower;                 // speed-loop output for the clockwise seeks (always >= 0)
    private double creepBoost;                // creep stall escape (TURRET_HOME_CREEP_BOOST_PER_SEC)
    private boolean seekWasFast;
    private int prevSeekTicks;                // SEEKING: motor ticks last loop (magnet still clear), for the midpoint edge
    private double backoffPower = TURRET_HOME_BACKOFF_POWER;
    private double loopDtAvg = 0.02;          // smoothed loop time (s), sets the safe sweep speed
    private long stageStallSinceMs = -1;      // when staging got stuck (-1 = moving)
    private long lastHomingNanos;
    // Two-edge homing (raw motor ticks)
    private double firstEdgeTicks = Double.NaN; // first hit, in homeDir (CW = left edge, CCW = right edge)
    private double crossExitTicks = Double.NaN; // CROSSING: where it came off the far side of the magnet
    private int crossStartTicks, returnStartTicks;
    // Results / diagnostics (angles in the frame right after the last home, wrapped to -180..180)
    private double homedLeftEdgeDeg = Double.NaN; // left edge: reference for pass re-homes
    private double homedCenterDeg = Double.NaN;   // band middle (two-edge homes only)
    private double lastBandWidthDeg = Double.NaN;
    private String homedOn = "-";
    private final List<Double> homeCorrections = new ArrayList<>();
    private final List<Double> bandWidths = new ArrayList<>();
    // Pass re-homing (runs every loop, applies only while not homing)
    private int passPrevTicks;
    private boolean passPrevPressed;
    private int passClearLoops = 0;
    private int passLastDir = 0;              // +1 = CCW, -1 = CW (sticky)
    private boolean passEdgePending = false;
    private double passEdgeTicks;
    private int passesApplied = 0, passesRejected = 0;
    private final List<Double> passErrors = new ArrayList<>();
    private boolean lastGamepad2Options = false;
    // ========================================================

    private final BioBuzzAlliance alliance;

    private Pose savedAutoPose;          // null = no auto ran since the last teleop
    private Integer savedAutoTurretTicks;
    private boolean useAutoPose;
    private boolean lastGamepad1Share = false;

    private Follower follower;
    private DcMotorEx shooter;
    private DcMotor intake, transfer;
    private Servo blocker, flower;
    private BallIndicator ballIndicator; // distance sensor + RGB light (flashes green when 4 balls are in)

    private boolean flowerActive = false;
    private boolean lastGamepad1Cross = false;
    private boolean lastGamepad2Circle = false;
    private boolean lastGamepad2DpadLeft = false, lastGamepad2DpadRight = false;
    private long dpadLeftPressNanos = 0, dpadRightPressNanos = 0, lastTrimNanos = 0;
    private boolean firstLoop = true;
    private long lastLoopNanos = 0;
    /** Telemetry is built and sent at most this often (ms). The loop itself runs as fast as it can. */
    private static final long TELEMETRY_INTERVAL_MS = 100;
    private long lastTelemetryNanos = 0;
    private double loopMs = 0, loopMsAvg = 0;

    // Loop time: hubs for the MANUAL bulk read, and "only send when changed" caches for every motor / servo write.
    private List<LynxModule> hubs;
    /** Shooter target changes smaller than this (ticks/s) are not re-sent; the hub only uses whole ticks/s anyway. */
    private static final double SHOOTER_WRITE_TOLERANCE = 2.0;
    private final WriteCache shooterCache = new WriteCache(SHOOTER_WRITE_TOLERANCE);
    private final WriteCache intakeCache = new WriteCache(0), transferCache = new WriteCache(0);
    private final WriteCache blockerCache = new WriteCache(0), flowerCache = new WriteCache(0);

    private BioBuzzTurret turret;
    private ShotSolver solver;

    /** true = field-centric driving (stick up = away from the driver, whatever way the robot faces). */
    private final boolean fieldCentric;
    /** Drive stick multiplier (forward, strafe and turn): 1 = full speed, 0.5 = half (the Half Speed teleops). */
    private final double driveScale;
    /**
     * Field-centric (Emmanuel Bum Red / Blue): the field heading "stick up" drives toward = the way the driver LOOKS
     * at the field (Pedro frame: 0 = +x, 90 = +y). 2026-12-04: Emmanuel stands on the left wall of the Pedro field
     * view (x = 0 side, the red side) looking toward +x, so Red = 0. Blue = the same view turned 180 deg (field is
     * rotationally symmetric, blue poses = 144 - x, 144 - y), i.e. standing on the right wall looking toward -x.
     * If Blue's driver actually stands on the SAME wall as Red, set Blue to 0 too.
     * (Before 2026-12-04: the start heading, Red 90 / Blue 270 = driver at the bottom / top wall.)
     */
    private static final double FIELD_CENTRIC_DRIVER_HEADING_RED_DEG  = 0.0;
    private static final double FIELD_CENTRIC_DRIVER_HEADING_BLUE_DEG = 180.0;

    protected BioBuzzTeleOpV2Base(BioBuzzAlliance alliance) {
        this(alliance, false);
    }

    protected BioBuzzTeleOpV2Base(BioBuzzAlliance alliance, boolean fieldCentric) {
        this(alliance, fieldCentric, 1.0);
    }

    /** driveScale multiplies the drive sticks (forward, strafe, turn): 0.5 = the robot drives at half speed. */
    protected BioBuzzTeleOpV2Base(BioBuzzAlliance alliance, boolean fieldCentric, double driveScale) {
        this.alliance = alliance;
        this.fieldCentric = fieldCentric;
        this.driveScale = driveScale;
    }

    @Override
    public void init() {
        // Bulk reads, MANUAL: each hub is read ONCE per loop (clearBulkCache at the top of loop()), then every motor /
        // sensor read that loop is free. (AUTO did a whole new bulk read every time the same encoder was read twice in
        // one loop, and the turret angle is read ~6-8 times per loop.)
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
        follower = Constants.create(hardwareMap);
        // Where auto ended (if an auto ran since the last teleop). Used by default; gamepad1 share during init
        // switches to the alliance's default start pose for testing. Applied by applyStartChoice().
        savedAutoPose = BioBuzzPose.getPose();
        savedAutoTurretTicks = BioBuzzPose.getTurretTicks();
        useAutoPose = savedAutoPose != null;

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
        ballIndicator = new BallIndicator(hardwareMap);

        turret = new BioBuzzTurret(hardwareMap, alliance);
        solver = new ShotSolver(alliance);
        applyStartChoice();

        // Magnet switch (REV Touch Sensor). Missing from the config = no homing, no crash.
        try {
            magSwitch = hardwareMap.tryGet(TouchSensor.class, TURRET_LIMIT);
        } catch (Exception e) {
            magSwitch = null;
        }
        if (magSwitch != null) {
            turretMotor = hardwareMap.get(DcMotorEx.class, TURRET); // the same motor BioBuzzTurret drives
            homing = Homing.IDLE;
            passPrevTicks = turretMotor.getCurrentPosition();
            passPrevPressed = magnetDetected();
        }

    }

    @Override
    public void init_loop() {
        clearBulkCache();
        // gamepad1 share = switch between "where auto ended" and the default start pose (only if an auto saved one)
        if (gamepad1.share && !lastGamepad1Share && savedAutoPose != null) {
            useAutoPose = !useAutoPose;
            applyStartChoice();
        }
        lastGamepad1Share = gamepad1.share;

        telemetry.addData("Status", "Initialized (" + alliance + ")");
        ballIndicator.update(); // the light works during init too (before start), not only after start
        ballIndicator.addTelemetry(telemetry); // shows right away if the sensor / light is missing from the config
        if (savedAutoPose == null) {
            telemetry.addData("Start pose", "DEFAULT start pose (no auto ran since the last teleop)");
        } else {
            telemetry.addData("Start pose", useAutoPose
                    ? String.format("WHERE AUTO ENDED (%.1f, %.1f)  - gamepad1 share = use default instead",
                            savedAutoPose.x(), savedAutoPose.y())
                    : "DEFAULT start pose  - gamepad1 share = use where auto ended instead");
        }
        telemetry.addData("Mag switch", magSwitch != null ? "found \"" + TURRET_LIMIT + "\" (gamepad2 circle = home)"
                : "NOT FOUND \"" + TURRET_LIMIT + "\" (add it as a REV Touch Sensor) - homing off");
        telemetry.update();
    }

    @Override
    public void start() {
        // The auto pose is used once: the next teleop starts from the default unless another auto runs first.
        BioBuzzPose.clear();
        // Telemetry is only rebuilt every TELEMETRY_INTERVAL_MS, but the SDK calls telemetry.update() after EVERY loop():
        // keep the lines between rebuilds (no blank screens); the rebuild clears them itself.
        telemetry.setAutoClear(false);
        // Motors can't move during init, so start-homing (if on) begins as soon as the OpMode starts.
        if (HOME_ON_START) beginHoming();
    }

    /** MANUAL bulk caching: throw away last loop's readings so the next read gets one fresh bulk read per hub. */
    private void clearBulkCache() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
    }

    /**
     * Sets the robot pose and turret angle from the init choice. Default = alliance start pose with the turret
     * straight forward; auto = the pose and turret ticks the last auto saved.
     */
    private void applyStartChoice() {
        if (useAutoPose && savedAutoPose != null) {
            follower.setPose(savedAutoPose);
            turret.setEncoderOffset(savedAutoTurretTicks != null ? savedAutoTurretTicks : 0);
        } else {
            follower.setPose(alliance.startPose);
            turret.setEncoderOffset(0); // straight forward (encoder was just reset)
        }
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

        boolean shooting = gamepad2.right_trigger > 0.1;
        double driveForward = -gamepad1.left_stick_y;
        double driveStrafe  = -gamepad1.left_stick_x;
        if (fieldCentric) {
            // "Stick up" = the way the driver looks at the field. Rotate the stick from that frame into the robot's
            // frame using the odometry heading (so the robot must start in its start pose, or come from auto).
            double driverHeading = Math.toRadians(alliance == BioBuzzAlliance.RED
                    ? FIELD_CENTRIC_DRIVER_HEADING_RED_DEG : FIELD_CENTRIC_DRIVER_HEADING_BLUE_DEG);
            double theta = follower.pose().heading() - driverHeading;
            double cos = Math.cos(theta), sin = Math.sin(theta);
            double f = driveForward * cos + driveStrafe * sin;
            double s = -driveForward * sin + driveStrafe * cos;
            driveForward = f;
            driveStrafe = s;
        }
        follower.manual(driveForward * driveScale, driveStrafe * driveScale, -gamepad1.right_stick_x * driveScale);

        long nowNanos = System.nanoTime();
        Pose pose = follower.pose();

        // Goal + aim. Goal: automatic by the robot's y when the alliance has a split, else gamepad2 options toggles it.
        if (Double.isNaN(alliance.autoGoalSplitY) && gamepad2.options && !lastGamepad2Options) {
            solver.toggleManualGoal();
        }
        lastGamepad2Options = gamepad2.options;
        solver.update(pose);

        // Turret: auto-aim at the goal (A/B picked by the robot's side of the halfway mark). dpad left/right = trim
        // Drift correction (left = CCW, right = CW):
        //   each TAP nudges the aim TURRET_TRIM_STEP_DEG instantly (spam-tap to move fast),
        //   HOLDING past TURRET_TRIM_HOLD_DELAY_SEC keeps moving it at TURRET_TRIM_HOLD_RATE_DEG_PER_SEC.
        double loopDt = lastTrimNanos == 0 ? 0 : Math.min((nowNanos - lastTrimNanos) / 1e9, 0.1);
        lastTrimNanos = nowNanos;
        if (gamepad2.dpad_left && !lastGamepad2DpadLeft) {
            turret.adjustTrim(TURRET_TRIM_STEP_DEG, 1.0);
            dpadLeftPressNanos = nowNanos;
        } else if (gamepad2.dpad_left && (nowNanos - dpadLeftPressNanos) / 1e9 >= TURRET_TRIM_HOLD_DELAY_SEC) {
            turret.adjustTrim(TURRET_TRIM_HOLD_RATE_DEG_PER_SEC, loopDt);
        }
        if (gamepad2.dpad_right && !lastGamepad2DpadRight) {
            turret.adjustTrim(-TURRET_TRIM_STEP_DEG, 1.0);
            dpadRightPressNanos = nowNanos;
        } else if (gamepad2.dpad_right && (nowNanos - dpadRightPressNanos) / 1e9 >= TURRET_TRIM_HOLD_DELAY_SEC) {
            turret.adjustTrim(-TURRET_TRIM_HOLD_RATE_DEG_PER_SEC, loopDt);
        }
        lastGamepad2DpadLeft = gamepad2.dpad_left;
        lastGamepad2DpadRight = gamepad2.dpad_right;
        if (gamepad2.dpad_down) {
            turret.resetEncoder(); // current physical position = straight forward
        }

        // Re-home button (gamepad2 circle): start homing, or cancel it if it's already running
        if (gamepad2.circle && !lastGamepad2Circle && magSwitch != null) {
            if (isHoming()) {
                rawTurretPower(0);
                homing = Homing.IDLE;
            } else {
                beginHoming();
            }
        }
        lastGamepad2Circle = gamepad2.circle;

        // Slow clockwise passes over the magnet while aiming: measure (and partly fix) the drift.
        if (magSwitch != null) trackPass();
        // While homing, the turret ignores goal tracking and runs on raw power.
        if (updateHoming()) {
            turret.aimAtAngle(solver.getTurretAngleDeg()); // plain PD (teammate tuning)
        }

        // Shooter: the flywheel always runs at the PIDF target (distance = turret pivot -> goal point).
        double velocity = shooter.getVelocity();
        double distance = solver.getDistance();
        double shooterTarget = Math.max(MIN_SHOOTER_VELOCITY,
                alliance.shooterVelocity(distance) + PIDF_VELOCITY_OFFSET); // floor only, no top cap
        if (shooterCache.changed(shooterTarget)) shooter.setVelocity(shooterTarget);

        // Right trigger (hold) = shoot: open the blocker and feed at the shooter feed power (same as Shooter Graph Test).
        boolean blockerOpen = shooting || gamepad2.triangle;
        double blockerPos = blockerOpen ? BLOCKER_OPEN : BLOCKER_BLOCK;
        if (blockerCache.changed(blockerPos)) blocker.setPosition(blockerPos);

        // Flower: gamepad1 cross toggles
        if (gamepad1.cross && !lastGamepad1Cross) {
            flowerActive = !flowerActive;
        }
        lastGamepad1Cross = gamepad1.cross;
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
            intakePower = INTAKE_IN_POWER; // intake only, transfer off
        } else if (gamepad2.right_bumper) {
            intakePower = INTAKE_IN_POWER;
            transferPower = TRANSFER_IN_POWER;
        }
        if (intakeCache.changed(intakePower)) intake.setPower(intakePower);
        if (transferCache.changed(transferPower)) transfer.setPower(transferPower);

        // Loop time: time since the last loop started (ms), plus a smoothed average.
        if (lastLoopNanos != 0) {
            loopMs = (nowNanos - lastLoopNanos) / 1e6;
            loopMsAvg = loopMsAvg == 0 ? loopMs : 0.9 * loopMsAvg + 0.1 * loopMs;
        }
        lastLoopNanos = nowNanos;
        ballIndicator.update(); // the light runs every loop

        // Telemetry: ~30 formatted lines cost loop time, and the Driver Station only refreshes ~4 times a second
        // anyway, so build + send it every TELEMETRY_INTERVAL_MS instead of every loop.
        if (nowNanos - lastTelemetryNanos < TELEMETRY_INTERVAL_MS * 1_000_000L) return;
        lastTelemetryNanos = nowNanos;
        telemetry.clearAll();
        // Ball light FIRST so its lines are always on screen (the Driver Station cuts off the bottom ones).
        ballIndicator.addTelemetry(telemetry);
        telemetry.addData("Loop time (ms)", "%.1f  (avg %.1f, %.0f Hz)", loopMs, loopMsAvg,
                loopMsAvg > 0 ? 1000.0 / loopMsAvg : 0);
        telemetry.addData("Alliance", alliance);
        telemetry.addData("Turret", isHoming() ? "HOMING (gamepad2 circle = cancel)" : "auto-aim");
        telemetry.addData("Homing state", homing);
        if (isHoming()) {
            long homingMs = System.currentTimeMillis() - homingStartMs;
            telemetry.addData("Homing", "%.1f s, %s first, seek power %.2f, max %.1f deg/loop (loop %.0f ms)",
                    homingMs / 1000.0, homeDir < 0 ? "CW" : "CCW", seekPower, seekStepDeg, loopDtAvg * 1000);
            if (homingMs > HOMING_WARN_MS) {
                telemetry.addData("!!!", "Still homing after " + homingMs / 1000 + " s - it keeps going until it finds the"
                        + " magnet. Never finds it = check the switch / magnet wiring. gamepad2 circle = stop");
            }
        }
        telemetry.addData("Mag switch", magSwitch == null ? "-" : (magnetDetected() ? "MAGNET" : "clear"));
        telemetry.addData("Last home correction (deg)", Double.isNaN(lastHomeCorrectionDeg) ? "-"
                : String.format("%.2f (drift that was removed; homed on %s, %s first)", lastHomeCorrectionDeg, homedOn,
                        homeDir < 0 ? "CW" : "CCW"));
        // DIAGNOSIS. Press circle twice in a row without driving: the 2nd correction should be ~0 (< ~0.5). Bigger =
        // the homing / switch / magnet mount isn't repeatable. Band width should stay the same every home (+-0.5).
        // Pass errors growing as you play = the belt / gears are skipping (each pass shows the drift since the last).
        telemetry.addData("Home corrections (last 5)", fmtList(homeCorrections));
        telemetry.addData("Magnet band width (last 5)", fmtList(bandWidths));
        telemetry.addData("Pass errors (last 5)", "%s  (%d applied, %d ignored)", fmtList(passErrors),
                passesApplied, passesRejected);
        // Calibration by aim: right after a rehome, robot still at a known pose, trim (dpad L/R) until the turret really
        // points at the goal. The trim it needed (the rehome reset it to the start trim) is the home constant's error.
        if (homing == Homing.HOMED) {
            double addedTrim = turret.getTrim() - alliance.startTrimDeg;
            if (!Double.isNaN(homedCenterDeg)) {
                telemetry.addData("Paste as TURRET_MAGNET_CENTER_DEG", "%.2f  (only right after a rehome + trim onto the goal)",
                        homedCenterDeg - addedTrim);
            }
            telemetry.addData("Paste as TURRET_LIMIT_ANGLE_DEG", "%.2f  (only right after a rehome + trim onto the goal)",
                    homedLeftEdgeDeg - addedTrim);
        }
        // Calibration: on the FIRST home after an init with the turret exactly forward (and before spinning it much),
        // the encoder angle at the hit is where the magnet edge really is, measured with the same motion homing uses.
        if (!Double.isNaN(lastHomeEdgeEncoderDeg)) {
            telemetry.addData("Edge by encoder", "%.2f  (left edge, home #%d, first hit at %.0f deg/s; config %.2f)",
                    lastHomeEdgeEncoderDeg, homesSinceInit, lastHomeHitSpeedDegPerSec, TURRET_LIMIT_ANGLE_DEG);
        }
        telemetry.addData("Turret angle / target", "%.1f / %.1f", turret.getAngle(), turret.getTargetAngle());
        telemetry.addData("Turret error (deg)", "%.1f", turret.getError());
        telemetry.addData("Turret POINTING vs goal (deg)", "%.1f  (trim %.1f; ~0 when aimed)",
                ShotSolver.pointingErrorDeg(pose, turret.getAngle() - turret.getTrim(), solver.getGoalX(), solver.getGoalY()),
                turret.getTrim());
        telemetry.addData("Turret ticks", turret.getRawTicks());
        telemetry.addData("Turret trim (deg)", "%.1f", turret.getTrim());
        telemetry.addData("Goal", "%s (%.2f, %.2f)", solver.zoneName(), solver.getGoalX(), solver.getGoalY());
        Velocity vel = follower.velocity();
        telemetry.addData("Robot vel x / y / turn", "%.1f / %.1f in/s, %.0f deg/s", vel.vx, vel.vy,
                Math.toDegrees(vel.omega));
        telemetry.addData("Distance (in)", "%.1f (real %.1f)", distance,
                Math.hypot(solver.getGoalX() - pose.x(), solver.getGoalY() - pose.y()));
        telemetry.addData("X / Y (in)", "%.2f / %.2f", pose.x(), pose.y());
        telemetry.addData("Heading (deg)", "%.2f", Math.toDegrees(pose.heading()));
        telemetry.addData("Shooter target / actual", "%.0f / %.0f", shooterTarget, velocity);
        telemetry.addData("Blocker", blockerOpen ? "OPEN" : "BLOCKING");
        telemetry.addData("Shooting", shooting ? "YES" : "no");
        telemetry.update();
    }

    // ================= MAGNET HOMING =================
    /** Same angle, moved into -180..180 by whole turns. */
    private static double wrap180(double deg) {
        deg %= 360.0;
        if (deg > 180.0) deg -= 360.0;
        if (deg <= -180.0) deg += 360.0;
        return deg;
    }

    private boolean magnetDetected() {
        return magSwitch != null && magSwitch.isPressed();
    }

    private boolean isHoming() {
        return homing == Homing.STAGING || homing == Homing.FAST_SEEK || homing == Homing.BACKING_OFF
                || homing == Homing.SEEKING || homing == Homing.CROSSING || homing == Homing.RETURN_SEEK;
    }

    private void beginHoming() {
        if (magSwitch == null) return;
        homingStartMs = System.currentTimeMillis();
        stageStartMs = homingStartMs;
        lastHomingNanos = System.nanoTime();
        loopDtAvg = 0.02;
        seekStepDeg = TURRET_HOME_SEEK_STEP_DEG;
        stageStallSinceMs = -1;
        backoffRefTicks = Integer.MIN_VALUE;
        backoffPower = TURRET_HOME_BACKOFF_POWER;
        seekPower = 0;
        creepBoost = 0;
        double angle = turret.getAngle();
        // Clockwise-first: stage counter-clockwise of the LEFT edge, creep clockwise onto it (original routine).
        // Counter-clockwise-first: stage clockwise of the RIGHT edge, creep counter-clockwise onto it (mirror image).
        // Both hit the same two edges the same ways, so the band middle comes out the same. Pick the closer staging
        // spot. Needs the band middle (TURRET_MAGNET_CENTER_DEG) to know where the right edge is; else clockwise only.
        double toCw = shortestTurn(leftEdgeRefDeg() + TURRET_HOME_STAGE_DEG - angle);
        homeDir = -1;
        if (TURRET_HOME_CLOSEST_SIDE && !Double.isNaN(TURRET_MAGNET_CENTER_DEG)) {
            double toCcw = shortestTurn(rightEdgeRefDeg() - TURRET_HOME_STAGE_DEG - angle);
            if (Math.abs(toCcw) < Math.abs(toCw)) homeDir = +1;
        }
        double toStage = homeDir < 0 ? toCw : shortestTurn(rightEdgeRefDeg() - TURRET_HOME_STAGE_DEG - angle);
        stageTargetDeg = angle + toStage;
        firstEdgeTicks = Double.NaN;
        homing = magnetDetected() ? Homing.BACKING_OFF : Homing.STAGING;
    }

    /** Same turn moved into -180..180 (the shortest way). */
    private static double shortestTurn(double deg) {
        deg %= 360.0;
        if (deg > 180) deg -= 360;
        if (deg < -180) deg += 360;
        return deg;
    }

    /** Right edge (counter-clockwise entry) = left edge minus the band width from the config (left - center) x 2. */
    private double rightEdgeRefDeg() {
        return leftEdgeRefDeg() - 2.0 * (TURRET_LIMIT_ANGLE_DEG - TURRET_MAGNET_CENTER_DEG);
    }

    /** Power in the angle frame (+ = counter-clockwise, - = clockwise); applies the turret's power sign. */
    private void turretAnglePower(double p) {
        rawTurretPower(TURRET_POWER_SIGN * p);
    }

    private void rawTurretPower(double motorPower) {
        turret.writeMotorPower(motorPower); // shared write cache with the aiming loop
    }

    /** Fastest safe sweep speed (deg/s): never more than seekStepDeg per loop, so the magnet can't be skipped. */
    private double sweepSpeed() {
        return Math.min(TURRET_HOME_SEEK_MAX_SPEED_DEG_PER_SEC, seekStepDeg / loopDtAvg);
    }

    /**
     * Turn in homeDir at targetDegPerSec. Speed loop: the power goes up while it's too slow (so friction can't stall
     * it) and down while it's too fast. ccwSpeed in deg/s.
     */
    private void driveSeekDir(double targetDegPerSec, double ccwSpeed, double dt) {
        seekPower += TURRET_HOME_SPEED_GAIN * (targetDegPerSec - homeDir * ccwSpeed) * dt;
        seekPower = Math.max(0, Math.min(1.0, seekPower));
        turretAnglePower(homeDir * seekPower);
    }

    /** Runs one step of homing. Returns true when the turret may track the goal (not homing). Never gives up. */
    private boolean updateHoming() {
        if (!isHoming()) return true; // NO_SWITCH / IDLE / HOMED: normal tracking

        long nowMs = System.currentTimeMillis();
        long nowNanos = System.nanoTime();
        double dt = Math.min((nowNanos - lastHomingNanos) / 1e9, 0.1);
        lastHomingNanos = nowNanos;
        if (dt > 0) loopDtAvg = 0.8 * loopDtAvg + 0.2 * dt;
        double speed = turretMotor.getVelocity() / TURRET_TICKS_PER_DEGREE; // deg/s, + = CCW
        double seekSpeed = homeDir * speed; // deg/s in the seek direction (+ = the right way)
        boolean stuck = Math.abs(speed) < TURRET_HOME_STALL_SPEED_DEG_PER_SEC;
        double angle = turret.getAngle();
        // Everything below is written for "along" = homeDir (clockwise-first: -1, like the original routine).

        if (homing == Homing.CROSSING) {
            // Two-edge, part 1: keep creeping (homeDir) through the magnet and TURRET_HOME_BACKOFF_DEG past its far side.
            int ticks = turretMotor.getCurrentPosition();
            if (magnetDetected()) {
                if (homeDir * (ticks - crossStartTicks) / TURRET_TICKS_PER_DEGREE > TURRET_HOME_CROSS_MAX_DEG) {
                    finishHoming(Double.NaN); // never came off the magnet: home on the first edge only
                    return true;
                }
                prevSeekTicks = ticks;
                creep(homeDir, speed);
                return false;
            }
            if (Double.isNaN(crossExitTicks)) crossExitTicks = (prevSeekTicks + ticks) / 2.0;
            if (homeDir * (ticks - crossExitTicks) / TURRET_TICKS_PER_DEGREE < TURRET_HOME_BACKOFF_DEG) {
                creep(homeDir, speed);
                return false;
            }
            returnStartTicks = ticks;
            prevSeekTicks = ticks;
            homing = Homing.RETURN_SEEK;
        }
        if (homing == Homing.RETURN_SEEK) {
            // Two-edge, part 2: creep back the OTHER way until the magnet = the second edge.
            int ticks = turretMotor.getCurrentPosition();
            if (magnetDetected()) {
                finishHoming((prevSeekTicks + ticks) / 2.0);
                return true;
            }
            if (-homeDir * (ticks - returnStartTicks) / TURRET_TICKS_PER_DEGREE > TURRET_HOME_BACKOFF_DEG + TURRET_HOME_MISS_DEG) {
                finishHoming(Double.NaN); // missed it on the way back: home on the first edge only
                return true;
            }
            prevSeekTicks = ticks;
            creep(-homeDir, speed);
            return false;
        }

        if (homing == Homing.STAGING) {
            // 1) Drive by encoder to TURRET_HOME_STAGE_DEG before the first edge (seen from homeDir).
            double error = stageTargetDeg - angle;
            boolean outside = Math.abs(error) > TURRET_HOME_STAGE_TOLERANCE_DEG;
            boolean slow = Math.abs(speed) < TURRET_STALL_SPEED_DEG_PER_SEC;
            if (outside && stuck) {
                if (stageStallSinceMs < 0) stageStallSinceMs = nowMs;
            } else {
                stageStallSinceMs = -1;
            }
            boolean stalled = stageStallSinceMs >= 0 && nowMs - stageStallSinceMs >= TURRET_HOME_STAGE_STALL_MS;
            boolean tooLong = nowMs - stageStartMs >= TURRET_HOME_STAGE_MAX_MS;
            if ((outside || !slow) && !stalled && !tooLong) {
                if (outside) {
                    // Same push as the aiming loop (friction + P), so the last few degrees don't fade below friction.
                    double power = Math.signum(error) * TURRET_HOME_KS + TURRET_KP * error - TURRET_KD * speed;
                    turretAnglePower(Math.max(-TURRET_HOME_STAGE_POWER, Math.min(TURRET_HOME_STAGE_POWER, power)));
                } else {
                    rawTurretPower(0); // there but still moving fast: brake before seeking
                }
                return false;
            }
            // Settled, stuck, or taking too long: seek from wherever it is (the seek doesn't need an exact start).
            stageStallSinceMs = -1;
            if (magnetDetected()) {
                backoffRefTicks = Integer.MIN_VALUE;
                backoffPower = TURRET_HOME_BACKOFF_POWER;
                homing = Homing.BACKING_OFF;
            } else {
                startSeek(true, angle);
            }
        }
        if (homing == Homing.FAST_SEEK) {
            // The encoder was way off: sweep (homeDir) until the magnet shows up (rough position only).
            if (!magnetDetected()) {
                if (homeDir * (angle - lapStartDeg) >= 360.0 + 2 * TURRET_HOME_SEEK_STEP_DEG) {
                    // A whole turn and no magnet: it may have been skipped, so sweep slower from now on.
                    seekStepDeg = Math.max(0.5, seekStepDeg * 0.6);
                    lapStartDeg = angle;
                }
                driveSeekDir(sweepSpeed(), speed, dt);
                return false;
            }
            backoffRefTicks = turretMotor.getCurrentPosition();
            backoffPower = TURRET_HOME_BACKOFF_POWER;
            homing = Homing.BACKING_OFF;
        }
        if (homing == Homing.BACKING_OFF) {
            // Go the OTHER way (against homeDir) off the magnet and TURRET_HOME_BACKOFF_DEG past where it was found (or
            // past where it cleared, if homing started on it), so the slow creep always comes into the same edge.
            int ticks = turretMotor.getCurrentPosition();
            if (backoffRefTicks == Integer.MIN_VALUE && !magnetDetected()) backoffRefTicks = ticks;
            boolean farEnough = backoffRefTicks != Integer.MIN_VALUE && !magnetDetected()
                    && -homeDir * (ticks - backoffRefTicks) >= TURRET_HOME_BACKOFF_DEG * TURRET_TICKS_PER_DEGREE;
            if (!farEnough) {
                if (stuck) backoffPower = Math.min(1.0, backoffPower + 0.5 * dt); // push through friction
                turretAnglePower(-homeDir * Math.abs(backoffPower));
                return false;
            }
            startSeek(false, angle);
        }
        // 2) SEEKING: in homeDir until the magnet is detected = the exact home edge.
        boolean fast = !Double.isNaN(fastUntilDeg) && homeDir * (fastUntilDeg - angle) > 0;
        if (magnetDetected()) {
            if (fast) {
                // Magnet came early (drift) while still going fast: the edge would be sloppy, so back off and creep in.
                rawTurretPower(0);
                backoffRefTicks = Integer.MIN_VALUE;
                backoffPower = TURRET_HOME_BACKOFF_POWER;
                homing = Homing.BACKING_OFF;
                return false;
            }
            // The edge is somewhere between last loop (clear) and this loop (magnet): use the middle.
            int nowTicks = turretMotor.getCurrentPosition();
            firstEdgeTicks = (prevSeekTicks + nowTicks) / 2.0;
            lastHomeHitSpeedDegPerSec = seekSpeed;
            if (TURRET_HOME_TWO_EDGE) {
                crossStartTicks = nowTicks;
                crossExitTicks = Double.NaN;
                prevSeekTicks = nowTicks;
                homing = Homing.CROSSING;
                creep(homeDir, speed);
                return false;
            }
            finishHoming(Double.NaN);
            return true;
        }
        if (homeDir * (angle - missPastDeg) > 0) {
            // Not where the encoder said: sweep until found.
            lapStartDeg = angle;
            seekPower = Math.max(seekPower, TURRET_HOME_FAST_POWER);
            homing = Homing.FAST_SEEK;
            return false;
        }
        prevSeekTicks = turretMotor.getCurrentPosition();
        seekWasFast = fast;
        if (fast) {
            driveSeekDir(sweepSpeed(), speed, dt);
        } else {
            // Smooth creep: friction + a proportional speed correction (coming in too fast = less than
            // TURRET_HOME_KS, so friction slows it; stuck = more). No integrating / braking, so it doesn't jitter onto the switch.
            creep(homeDir, speed);
        }
        return false;
    }

    /** Creep at TURRET_HOME_CREEP_SPEED_DEG_PER_SEC. dir -1 = clockwise, +1 = counter-clockwise; ccwSpeed in deg/s. */
    private void creep(int dir, double ccwSpeed) {
        double target = Math.min(TURRET_HOME_CREEP_SPEED_DEG_PER_SEC, sweepSpeed());
        // Stall escape: stuck = push harder a little at a time; moving again = fade the extra push back out.
        boolean stalled = Math.abs(ccwSpeed) < TURRET_HOME_STALL_SPEED_DEG_PER_SEC;
        creepBoost += (stalled ? 1 : -2) * TURRET_HOME_CREEP_BOOST_PER_SEC * loopDtAvg;
        creepBoost = Math.max(0, Math.min(TURRET_HOME_CREEP_MAX_BOOST, creepBoost));
        seekPower = TURRET_HOME_KS + TURRET_HOME_CREEP_KP * (target - dir * ccwSpeed) + creepBoost;
        seekPower = Math.max(0, Math.min(TURRET_HOME_STAGE_POWER + creepBoost, seekPower));
        turretAnglePower(dir * seekPower);
    }

    /** Left-edge angle that pass re-homes and single-edge fallbacks use: the last home's frame, else the config. */
    private double leftEdgeRefDeg() {
        return Double.isNaN(homedLeftEdgeDeg) ? TURRET_LIMIT_ANGLE_DEG : homedLeftEdgeDeg;
    }

    /**
     * Ends button homing. secondEdgeTicks = the hit on the way back (NaN = single edge). Clockwise-first: first = left
     * edge, second = right edge; counter-clockwise-first: the other way round. Shifts the angle to the nearest
     * equivalent (+-360) of the reference so the turn count is kept, and resets the trim.
     */
    private void finishHoming(double secondEdgeTicks) {
        rawTurretPower(0);
        double leftTicks = homeDir < 0 ? firstEdgeTicks : secondEdgeTicks;
        double rightTicks = homeDir < 0 ? secondEdgeTicks : firstEdgeTicks;
        boolean haveLeft = !Double.isNaN(leftTicks);
        boolean twoEdges = haveLeft && !Double.isNaN(rightTicks);
        double centerTicks = twoEdges ? (leftTicks + rightTicks) / 2.0 : Double.NaN;
        lastBandWidthDeg = twoEdges ? (leftTicks - rightTicks) / TURRET_TICKS_PER_DEGREE : Double.NaN;
        double configBandDeg = 2.0 * (TURRET_LIMIT_ANGLE_DEG - TURRET_MAGNET_CENTER_DEG); // NaN if center not set

        double refTicks, refDeg;
        if (twoEdges && !Double.isNaN(TURRET_MAGNET_CENTER_DEG)) {
            refTicks = centerTicks;
            refDeg = TURRET_MAGNET_CENTER_DEG;
            homedOn = "band middle";
        } else if (haveLeft) {
            refTicks = leftTicks;
            refDeg = Double.isNaN(TURRET_MAGNET_CENTER_DEG) ? TURRET_LIMIT_ANGLE_DEG : leftEdgeRefDeg();
            homedOn = twoEdges ? "left edge (center not set)" : "left edge only";
        } else {
            // Counter-clockwise-first and only the right edge was found (only happens with the center set).
            refTicks = rightTicks;
            refDeg = rightEdgeRefDeg();
            homedOn = "right edge only";
        }
        double before = turret.angleAtMotorTicks(refTicks);
        lastHomeEdgeEncoderDeg = haveLeft ? wrap180(turret.angleAtMotorTicks(leftTicks)) : Double.NaN;
        double target = refDeg + 360.0 * Math.round((before - refDeg) / 360.0);
        lastHomeCorrectionDeg = turret.setAngleAtMotorTicks(refTicks, target);

        homedLeftEdgeDeg = haveLeft ? wrap180(turret.angleAtMotorTicks(leftTicks))
                : wrap180(turret.angleAtMotorTicks(rightTicks) + configBandDeg);
        homedCenterDeg = twoEdges ? wrap180(turret.angleAtMotorTicks(centerTicks)) : Double.NaN;
        turret.resetTrim();
        pushLast5(homeCorrections, lastHomeCorrectionDeg);
        if (twoEdges) pushLast5(bandWidths, lastBandWidthDeg);
        homesSinceInit++;
        homing = Homing.HOMED;
    }

    /**
     * Every loop: watch for the turret entering the magnet CLOCKWISE (left edge) while aiming. The edge is the middle of
     * this loop and the last, and must still read "magnet" next loop. Its error vs the left-edge reference is logged, and
     * TURRET_PASS_GAIN of it is fixed if it is under TURRET_PASS_MAX_CORRECTION_DEG.
     */
    private void trackPass() {
        int ticks = turretMotor.getCurrentPosition();
        boolean pressed = magnetDetected();
        int step = ticks - passPrevTicks;
        if (step != 0) passLastDir = Integer.signum(step);

        if (passEdgePending) {
            passEdgePending = false;
            double ref = leftEdgeRefDeg();
            if (pressed && !isHoming() && !Double.isNaN(ref)) {
                double before = turret.angleAtMotorTicks(passEdgeTicks);
                double error = wrap180(ref - before);
                pushLast5(passErrors, error);
                if (Math.abs(error) <= TURRET_PASS_MAX_CORRECTION_DEG) {
                    turret.shiftAngle(TURRET_PASS_GAIN * error);
                    passesApplied++;
                } else {
                    passesRejected++;
                }
            }
        }
        boolean entered = pressed && !passPrevPressed && passClearLoops >= 2;
        boolean slow = Math.abs(step) / TURRET_TICKS_PER_DEGREE <= TURRET_REHOME_MAX_STEP_DEG;
        if (TURRET_REHOME_ON_PASS && !isHoming() && entered && passLastDir < 0 && slow) {
            passEdgePending = true;
            passEdgeTicks = (passPrevTicks + ticks) / 2.0;
        }
        passClearLoops = pressed ? 0 : passClearLoops + 1;
        passPrevPressed = pressed;
        passPrevTicks = ticks;
    }

    private static void pushLast5(List<Double> list, double v) {
        list.add(v);
        if (list.size() > 5) list.remove(0);
    }

    private static String fmtList(List<Double> list) {
        if (list.isEmpty()) return "-";
        StringBuilder sb = new StringBuilder();
        for (double v : list) sb.append(String.format("%.2f  ", v));
        return sb.toString().trim();
    }

    /**
     * Start the seek (homeDir). staged (right after STAGING, the edge should be TURRET_HOME_STAGE_DEG further on from the
     * staging spot) = fast until TURRET_HOME_SLOW_ZONE_DEG before it, then creep. Not staged (after a back-off) = creep.
     */
    private void startSeek(boolean staged, double angle) {
        if (staged) {
            double expectedEdge = stageTargetDeg + homeDir * TURRET_HOME_STAGE_DEG; // same unwrapped turn as the turret
            fastUntilDeg = expectedEdge - homeDir * TURRET_HOME_SLOW_ZONE_DEG;
            // Whichever of (expected edge, here) is further along, plus the miss margin.
            missPastDeg = homeDir * Math.max(homeDir * expectedEdge, homeDir * angle) + homeDir * TURRET_HOME_MISS_DEG;
        } else {
            fastUntilDeg = Double.NaN;
            missPastDeg = angle + homeDir * (TURRET_HOME_BACKOFF_DEG + TURRET_HOME_MISS_DEG);
        }
        seekWasFast = !Double.isNaN(fastUntilDeg) && homeDir * (fastUntilDeg - angle) > 0;
        seekPower = seekWasFast ? TURRET_HOME_FAST_POWER : TURRET_HOME_POWER;
        prevSeekTicks = turretMotor.getCurrentPosition();
        homing = Homing.SEEKING;
    }

    @Override
    public void stop() {
        if (ballIndicator != null) ballIndicator.stop();
        turret.stop();
        shooter.setPower(0);
        intake.setPower(0);
        transfer.setPower(0);
        // The hubs keep their bulk caching mode into the NEXT OpMode. Leave them in AUTO so an OpMode that never
        // clears the cache (e.g. Shooter Graph Test) doesn't read frozen values forever.
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
    }
}
