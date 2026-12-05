package org.firstinspires.ftc.teamcode.biobuzz.teleop;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.List;

/**
 * TURRET GAIN TUNER (2026-12-04): the one turret tuner. Use {@link TurretGainTunerRed} or {@link TurretGainTunerBlue}.
 * Replaces "Turret Tuner (KS)", "Turret Tuner (KP KD)", "Turret Panels Test" and "Turret Limit Panels" (disabled).
 *
 * START: put the robot at the alliance's teleop start pose (BioBuzzAlliance.startPose), turret pointing straight forward.
 * The turret can spin all the way around (infinite turret): KS / KV modes spin it continuously.
 *
 * PANELS: Configurables -> "TurretGainTunerBase": MODE (0 KS, 1 KV, 2 AIM), KS, KS_TRACK, KV, KP, KD, DEADBAND_DEG, KS_RAMP_DEG, KS_CUTOFF_SPEED, KV_TEST_SPEED, STEP_DEG.
 *   Copied into the turret every loop (they stay in effect for later OpModes until the robot restarts).
 *   Copy the final numbers into BioBuzzConfig (TURRET_KS / KV / KP / KD / DEADBAND_AIM_DEG / KS_RAMP_DEG) to keep them.
 *   Graph keys: "Target", "Angle", "Error", "Power", "Speed / 100", "Target speed / 100"
 *
 * gamepad1 (bumpers switch mode: KS -> KV -> AIM):
 *   KS mode  : turret gets exactly KS power (no feedback). Robot doesn't drive.
 *              dpad up/down = KS +/- 0.01, right/left = +/- 0.002, square = flip direction (starts clockwise)
 *   KV mode  : turret gets KS + KV x KV_TEST_SPEED power (feedforward only, no feedback). Robot doesn't drive.
 *              Shows the measured speed and "KV fit" (the KV that would give exactly KV_TEST_SPEED).
 *              dpad up/down = KV +/- 0.0001, right/left = +/- 0.00002, square = flip direction
 *   AIM mode : turret locks on a FIXED goal point (no zone switching) with the full control (KS KV KP KD deadband),
 *              exactly like the teleop. Sticks drive (robot-centric, like the teleop) so you can test tracking.
 *              cross = back on the goal, dpad left/right = step STEP_DEG off the goal (CCW / CW),
 *              triangle = primary / secondary goal, square = turret zero (turret straight forward NOW),
 *              circle = reset pose to the start pose (put the robot back on it first)
 */
@Configurable
public abstract class TurretGainTunerBase extends OpMode {

    // ================= EDITABLE IN PANELS =================
    /** Mode: 0 = KS, 1 = KV, 2 = AIM (the gamepad1 bumpers change it too). */
    public static int MODE = 0;
    /** Friction power (keeps the turret turning). */
    public static double KS = BioBuzzConfig.TURRET_KS;
    /** Friction while already spinning (KS along the target's motion when the robot turns). */
    public static double KS_TRACK = BioBuzzConfig.TURRET_KS_TRACK;
    /** Feedforward: power per deg/s of target speed. */
    public static double KV = BioBuzzConfig.TURRET_KV;
    /** Power per degree of error (outside the deadband). */
    public static double KP = BioBuzzConfig.TURRET_KP;
    /** Damping: power per deg/s of (target speed - turret speed). */
    public static double KD = BioBuzzConfig.TURRET_KD;
    /** No KP / no KS toward the target within this many degrees. */
    public static double DEADBAND_DEG = BioBuzzConfig.TURRET_DEADBAND_AIM_DEG;
    /** KS toward the target fades in over this many degrees outside the deadband. */
    public static double KS_RAMP_DEG = BioBuzzConfig.TURRET_KS_RAMP_DEG;
    /** KS toward the target fades out once the turret closes in this fast (deg/s). Lower = calmer, higher = snappier. */
    public static double KS_CUTOFF_SPEED = BioBuzzConfig.TURRET_KS_CUTOFF_SPEED_DEG_PER_SEC;
    /** KV mode: the speed the feedforward asks for (deg/s). Try 180 and 540. */
    public static double KV_TEST_SPEED = 180;
    /** AIM mode: how far dpad left / right steps off the goal (deg). */
    public static double STEP_DEG = 30;
    // ======================================================

    private enum Mode { KS, KV, AIM }

    private static final double KS_BIG = 0.01, KS_SMALL = 0.002;
    private static final double KV_BIG = 0.0001, KV_SMALL = 0.00002;
    /** Slower than this = "not moving". */
    private static final double MOVING_DEG_PER_SEC = 5.0;
    /** AIM: within this many degrees for SETTLE_HOLD_SEC = settled. */
    private static final double SETTLE_TOL_DEG = 1.0, SETTLE_HOLD_SEC = 0.3;
    /** AIM: tracking stats only count while the target moves faster than this (deg/s). */
    private static final double TRACK_STATS_MIN_RATE = 30.0;
    /** Weight of the newest speed reading in the KV-mode average. */
    private static final double SPEED_SMOOTHING = 0.1;

    private final BioBuzzAlliance alliance;

    private List<LynxModule> hubs;
    private Follower follower;
    private BioBuzzTurret turret;
    private TelemetryManager panels;

    private Mode mode = Mode.KS;
    /** KS / KV modes: +1 = counter-clockwise, -1 = clockwise (default). */
    private int direction = -1;
    private double avgSpeed = 0;
    private boolean secondaryGoal = false;
    private double offsetDeg = 0;
    private boolean firstLoop = true;

    private boolean lRB, lLB, lUp, lDown, lLeft, lRight, lCross, lSquare, lTriangle, lCircle;

    // AIM step stats: one move = from a target change until it settles.
    private double moveStartSec, moveStartErrSign, overshoot, inBandSince = -1, settleTime = Double.NaN;
    private boolean moveActive;
    // AIM tracking stats (while the target moves): + lag = turret BEHIND the target (KV too low).
    private double trackLagSum = 0, trackAbsMax = 0;
    private int trackCount = 0;

    protected TurretGainTunerBase(BioBuzzAlliance alliance) {
        this.alliance = alliance;
    }

    @Override
    public void init() {
        MODE = 0; // always start in KS mode
        // MANUAL bulk reads: each hub read once per loop (cleared at the top of loop()), same as the teleop.
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        follower = Constants.create(hardwareMap);
        follower.setPose(alliance.startPose);
        turret = new BioBuzzTurret(hardwareMap, alliance); // encoder reset here = straight forward
        turret.setEncoderOffset(0);
        panels = PanelsTelemetry.INSTANCE.getTelemetry();

        telemetry.addData("Status", "Initialized (" + alliance + " turret gain tuner)");
        telemetry.addData("Start pose", "%.1f, %.1f, %.0f deg  (place the robot here, turret forward)",
                alliance.startPose.x(), alliance.startPose.y(), Math.toDegrees(alliance.startPose.heading()));
        telemetry.addData("Panels", "Configurables -> TurretGainTunerBase");
        telemetry.addData("WARNING", "On START (KS mode) the turret turns clockwise with KS power");
        telemetry.update();
    }

    @Override
    public void loop() {
        for (LynxModule hub : hubs) hub.clearBulkCache(); // FIRST: fresh readings for this loop
        follower.update();
        double t = System.nanoTime() / 1e9;
        if (firstLoop) { // let the localizer settle
            firstLoop = false;
            startMove(t);
            return;
        }

        // ---------- mode switch (Panels MODE or bumpers) ----------
        MODE = Math.max(0, Math.min(2, MODE));
        if (MODE != mode.ordinal()) setMode(Mode.values()[MODE], t);
        if (gamepad1.right_bumper && !lRB) setMode(Mode.values()[(mode.ordinal() + 1) % 3], t);
        if (gamepad1.left_bumper && !lLB)  setMode(Mode.values()[(mode.ordinal() + 2) % 3], t);

        // ---------- dpad / buttons per mode ----------
        boolean up = gamepad1.dpad_up && !lUp, down = gamepad1.dpad_down && !lDown;
        boolean right = gamepad1.dpad_right && !lRight, left = gamepad1.dpad_left && !lLeft;
        boolean square = gamepad1.square && !lSquare;
        if (mode == Mode.KS) {
            if (up) KS += KS_BIG;
            if (down) KS -= KS_BIG;
            if (right) KS += KS_SMALL;
            if (left) KS -= KS_SMALL;
            if (square) direction = -direction;
        } else if (mode == Mode.KV) {
            if (up) KV += KV_BIG;
            if (down) KV -= KV_BIG;
            if (right) KV += KV_SMALL;
            if (left) KV -= KV_SMALL;
            if (square) direction = -direction;
        } else {
            if (gamepad1.cross && !lCross) { offsetDeg = 0; startMove(t); }
            if (left)  { offsetDeg = STEP_DEG;  startMove(t); }
            if (right) { offsetDeg = -STEP_DEG; startMove(t); }
            if (square) { turret.resetEncoder(); startMove(t); }
            if (gamepad1.triangle && !lTriangle) { secondaryGoal = !secondaryGoal; startMove(t); }
            if (gamepad1.circle && !lCircle) follower.setPose(alliance.startPose);
        }
        lRB = gamepad1.right_bumper; lLB = gamepad1.left_bumper;
        lUp = gamepad1.dpad_up; lDown = gamepad1.dpad_down; lLeft = gamepad1.dpad_left; lRight = gamepad1.dpad_right;
        lCross = gamepad1.cross; lSquare = gamepad1.square; lTriangle = gamepad1.triangle; lCircle = gamepad1.circle;

        // ---------- Panels gains -> the turret (live) ----------
        KS = clamp(KS, 0, 1);
        KV = Math.max(0, KV);
        KP = Math.max(0, KP);
        KD = Math.max(0, KD);
        DEADBAND_DEG = Math.max(0, DEADBAND_DEG);
        KS_RAMP_DEG = Math.max(0, KS_RAMP_DEG);
        KS_CUTOFF_SPEED = Math.max(0, KS_CUTOFF_SPEED);
        BioBuzzTurret.KS_CUTOFF_SPEED = KS_CUTOFF_SPEED;
        BioBuzzTurret.KS = KS;
        KS_TRACK = clamp(KS_TRACK, 0, 1);
        BioBuzzTurret.KS_TRACK = KS_TRACK;
        BioBuzzTurret.KV = KV;
        BioBuzzTurret.KP = KP;
        BioBuzzTurret.KD = KD;
        BioBuzzTurret.DEADBAND_DEG = DEADBAND_DEG;
        BioBuzzTurret.KS_RAMP_DEG = KS_RAMP_DEG;

        // ---------- drive (AIM only) ----------
        if (mode == Mode.AIM) {
            follower.manual(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);
        } else {
            follower.manual(0, 0, 0);
        }
        Pose pose = follower.pose();
        Velocity vel = follower.velocity();

        // ---------- turret ----------
        double goalX = secondaryGoal ? alliance.secondaryGoalX : alliance.primaryGoalX;
        double goalY = secondaryGoal ? alliance.secondaryGoalY : alliance.primaryGoalY;
        if (mode == Mode.KS) {
            turret.setRawPower(direction * KS);
        } else if (mode == Mode.KV) {
            turret.setRawPower(direction * (KS + KV * Math.abs(KV_TEST_SPEED)));
        } else {
            double angle = ShotSolver.turretAngleToPoint(pose, goalX, goalY);
            double rate = ShotSolver.turretRateDegPerSec(pose, vel.vx, vel.vy, vel.omega, goalX, goalY);
            turret.aimAtAngle(angle + offsetDeg, rate);
        }
        double angle = turret.getAngle();
        double speed = turret.getVelocity();
        double error = mode == Mode.AIM ? turret.getError() : 0;
        double targetRate = mode == Mode.AIM ? turret.getTargetRate() : 0;
        avgSpeed += SPEED_SMOOTHING * (speed - avgSpeed);
        if (mode == Mode.AIM) {
            trackMove(t, error);
            trackFollow(error, targetRate);
        }

        // ---------- telemetry ----------
        telemetry.addData("MODE", mode + "   (bumpers, or Panels MODE: 0 KS, 1 KV, 2 AIM)");
        telemetry.addData("Gains", "KS %.3f  KV %.5f  KP %.4f  KD %.4f", KS, KV, KP, KD);
        telemetry.addData("Deadband / KS ramp / KS cutoff", "%.2f / %.2f deg / %.0f deg/s", DEADBAND_DEG, KS_RAMP_DEG, KS_CUTOFF_SPEED);
        telemetry.addData("Power / speed", "%.3f / %.0f deg/s  (avg %.0f)", turret.getLastPower(), speed, avgSpeed);
        if (mode == Mode.KS) {
            telemetry.addData("Direction", direction < 0 ? "CLOCKWISE (square = flip)" : "COUNTER-CLOCKWISE (square = flip)");
            telemetry.addData("Turning?", Math.abs(avgSpeed) > MOVING_DEG_PER_SEC ? "YES" : "no");
            telemetry.addData("Controls", "dpad up/down KS +/-0.01, right/left +/-0.002");
        } else if (mode == Mode.KV) {
            double fit = Math.abs(avgSpeed) > 20 ? (Math.abs(turret.getLastPower()) - KS) / Math.abs(avgSpeed) : Double.NaN;
            telemetry.addData("Direction", direction < 0 ? "CLOCKWISE (square = flip)" : "COUNTER-CLOCKWISE (square = flip)");
            telemetry.addData("Asked / measured speed", "%.0f / %.0f deg/s  (%.0f%%)", Math.abs(KV_TEST_SPEED),
                    Math.abs(avgSpeed), 100.0 * Math.abs(avgSpeed) / Math.max(1, Math.abs(KV_TEST_SPEED)));
            telemetry.addData("KV fit", Double.isNaN(fit) ? "- (not turning fast enough)" : String.format("%.5f", fit));
            telemetry.addData("Controls", "dpad up/down KV +/-0.0001, right/left +/-0.00002");
        } else {
            telemetry.addData("Goal (locked)", "%s (%.1f, %.1f)  triangle = switch",
                    secondaryGoal ? "SECONDARY" : "PRIMARY", goalX, goalY);
            telemetry.addData("Target", offsetDeg == 0 ? "GOAL" : String.format("goal %+.0f deg", offsetDeg));
            telemetry.addData("Angle / target", "%.1f / %.1f", angle, turret.getTargetAngle());
            telemetry.addData("Error (deg)", "%.2f", error);
            telemetry.addData("Target speed", "%.0f deg/s", targetRate);
            telemetry.addData("Step overshoot (deg)", "%.2f", overshoot);
            telemetry.addData("Step settle time (s)", moveActive ? "moving..."
                    : Double.isNaN(settleTime) ? "-" : String.format("%.2f", settleTime));
            telemetry.addData("Tracking lag avg / max", trackCount == 0 ? "- (turn the robot)"
                    : String.format("%+.2f / %.2f deg  (+ = behind)", trackLagSum / trackCount, trackAbsMax));
            telemetry.addData("X / Y / heading", "%.1f / %.1f / %.1f deg", pose.x(), pose.y(),
                    Math.toDegrees(pose.heading()));
            telemetry.addData("Controls", "sticks drive, cross goal, dpad L/R step, square turret zero, circle reset pose");
        }
        telemetry.update();

        panels.addData("Target", turret.getTargetAngle());
        panels.addData("Angle", angle);
        panels.addData("Error", error);
        panels.addData("Power", turret.getLastPower());
        panels.addData("Speed / 100", speed / 100.0);
        panels.addData("Target speed / 100", targetRate / 100.0);
        panels.update();
    }

    @Override
    public void stop() {
        turret.stop();
        // Hubs keep their caching mode into the next OpMode: leave them in AUTO (see BioBuzzTeleOpV2Base.stop).
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
    }

    private void setMode(Mode m, double t) {
        mode = m;
        MODE = m.ordinal();
        offsetDeg = 0;
        avgSpeed = 0;
        startMove(t);
    }

    private void startMove(double t) {
        moveActive = true;
        moveStartSec = t;
        moveStartErrSign = 0; // set on the first loop of the move
        overshoot = 0;
        inBandSince = -1;
        settleTime = Double.NaN;
        trackLagSum = 0;
        trackAbsMax = 0;
        trackCount = 0;
    }

    /** Overshoot = furthest past the target (opposite sign of the starting error); settled = in band for a while. */
    private void trackMove(double t, double error) {
        if (!moveActive) return;
        if (moveStartErrSign == 0) moveStartErrSign = Math.signum(error);
        if (moveStartErrSign != 0 && Math.signum(error) == -moveStartErrSign) {
            overshoot = Math.max(overshoot, Math.abs(error));
        }
        if (Math.abs(error) <= SETTLE_TOL_DEG) {
            if (inBandSince < 0) inBandSince = t;
            if (t - inBandSince >= SETTLE_HOLD_SEC) {
                settleTime = inBandSince - moveStartSec;
                moveActive = false;
            }
        } else {
            inBandSince = -1;
        }
    }

    /** While the target moves: signed lag (+ = turret behind the target) and the worst error. */
    private void trackFollow(double error, double targetRate) {
        if (moveActive || Math.abs(targetRate) < TRACK_STATS_MIN_RATE) return; // only after the step settled
        trackLagSum += error * Math.signum(targetRate);
        trackAbsMax = Math.max(trackAbsMax, Math.abs(error));
        trackCount++;
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
