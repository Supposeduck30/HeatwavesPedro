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
 * TURRET TUNER (KP KD): on START the turret drives to the goal and holds it, with KS / KP / KD only (same control
 * as the teleop). gamepad1 sticks drive like the teleop (robot-centric) and the turret keeps tracking the goal.
 * Use {@link TurretTunerKPKDRed} or {@link TurretTunerKPKDBlue}.
 * (Find KS first with "Turret Tuner Red / Blue (KS)".)
 *
 * START: the teleop's default start pose (BioBuzzAlliance.startPose), turret pointing straight forward. The goal
 * angle comes from ShotSolver with the robot still, so it is the exact angle the teleop would aim at from there.
 *
 * PANELS:
 *   Configurables -> "TurretTunerKPKDBase": KP, KD, KS, KS_RAMP_DEG (start at BioBuzzConfig), STEP_DEG
 *   They are copied into the turret every loop and stay in effect for later OpModes (e.g. the teleop) until the
 *   robot restarts. Copy the final numbers into BioBuzzConfig (TURRET_KP / KD / KS) to keep them.
 *   Graph keys: "Target", "Angle", "Error", "Power", "Speed / 100"
 *
 * gamepad1:
 *   left stick = drive / strafe, right stick = turn (same as the teleop)
 *   step tests, so you can watch the same move again after changing a gain:
 *   cross             = aim at the goal again
 *   dpad left / right = aim STEP_DEG counter-clockwise / clockwise of the goal
 *   square            = turret zero (current position = straight forward)
 *
 * WHAT TO LOOK FOR: after every move, "Overshoot" = how far it went past the target, "Settle time" = how long until it
 * stayed within SETTLE_TOL_DEG.
 * ORDER: KD = 0 first. Raise KP until it gets there fast with a little overshoot (if it oscillates, back KP off ~30%).
 * Then add KD in small steps until the overshoot is gone; if more KD makes it buzz, KD is too high (go back).
 * Shaking right AT the target (not overshoot) = KS too high or KS_RAMP_DEG too small.
 */
//@Configurable // off 2026-12-04 (OpMode disabled; use TurretGainTunerBase in Panels)
public abstract class TurretTunerKPKDBase extends OpMode {

    // ================= EDITABLE IN PANELS =================
    /** Push per degree of error. */
    public static double KP = BioBuzzConfig.TURRET_KP;
    /** Braking: power per deg/s of turret speed. */
    public static double KD = BioBuzzConfig.TURRET_KD;
    /** Static friction: added toward the target, fading out within KS_RAMP_DEG of it. */
    public static double KS = BioBuzzConfig.TURRET_KS;
    /** KS fades to 0 inside this many degrees of the target (stops the shake around the target). */
    public static double KS_RAMP_DEG = BioBuzzConfig.TURRET_KS_RAMP_DEG;
    /** How far dpad left / right moves the target away from the goal (deg). */
    public static double STEP_DEG = 30;
    // ======================================================

    /** Within this many degrees for SETTLE_HOLD_SEC = settled. */
    private static final double SETTLE_TOL_DEG = 1.0, SETTLE_HOLD_SEC = 0.3;

    private final BioBuzzAlliance alliance;

    private List<LynxModule> hubs;
    private Follower follower;
    private BioBuzzTurret turret;
    private ShotSolver solver;
    private TelemetryManager panels;

    /** Target = goal angle + this (deg). 0 = the goal. */
    private double offsetDeg = 0;
    private boolean lCross, lLeft, lRight, lSquare;
    private boolean firstLoop = true;

    // Step stats: one move = from a target change until it settles.
    private double moveStartSec, moveStartErrSign, overshoot, inBandSince = -1, settleTime = Double.NaN;
    private boolean moveActive;

    protected TurretTunerKPKDBase(BioBuzzAlliance alliance) {
        this.alliance = alliance;
    }

    @Override
    public void init() {
        // MANUAL bulk reads: each hub read once per loop (cleared at the top of loop()), same as the teleop.
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        follower = Constants.create(hardwareMap);
        follower.setPose(alliance.startPose);
        turret = new BioBuzzTurret(hardwareMap, alliance); // encoder reset here = straight forward
        turret.setEncoderOffset(0);
        solver = new ShotSolver(alliance);
        panels = PanelsTelemetry.INSTANCE.getTelemetry();

        telemetry.addData("Status", "Initialized (" + alliance + " turret tuner KP KD)");
        telemetry.addData("Start pose", "%.1f, %.1f, %.0f deg  (place the robot here, turret forward)",
                alliance.startPose.x(), alliance.startPose.y(), Math.toDegrees(alliance.startPose.heading()));
        telemetry.addData("Panels", "Configurables -> TurretTunerKPKDBase: KP, KD, KS, KS_RAMP_DEG, STEP_DEG");
        telemetry.addData("WARNING", "On START the turret turns to the goal");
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

        // Panels gains -> the turret (live)
        KS = Math.max(0, Math.min(1, KS));
        BioBuzzTurret.KP = KP;
        BioBuzzTurret.KD = KD;
        BioBuzzTurret.KS = KS;
        KS_RAMP_DEG = Math.max(0, KS_RAMP_DEG);
        BioBuzzTurret.KS_RAMP_DEG = KS_RAMP_DEG;

        // Drive like the teleop (robot-centric): left stick = drive / strafe, right stick = turn.
        follower.manual(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);
        Pose pose = follower.pose();
        Velocity vel = follower.velocity();

        // ---------- buttons ----------
        if (gamepad1.cross && !lCross)      { offsetDeg = 0;         startMove(t); }
        if (gamepad1.dpad_left && !lLeft)   { offsetDeg = STEP_DEG;  startMove(t); }
        if (gamepad1.dpad_right && !lRight) { offsetDeg = -STEP_DEG; startMove(t); }
        if (gamepad1.square && !lSquare)    { turret.resetEncoder(); startMove(t); }
        lCross = gamepad1.cross; lLeft = gamepad1.dpad_left; lRight = gamepad1.dpad_right; lSquare = gamepad1.square;

        // ---------- turret: goal angle (same as the teleop, incl. its lead while driving) + step offset ----------
        solver.update(pose, vel.vx, vel.vy, vel.omega, false);
        turret.aimAtAngle(solver.getTurretAngleDeg() + offsetDeg);
        double angle = turret.getAngle();
        double error = turret.getError();
        double speed = turret.getVelocity();
        trackMove(t, error);

        // ---------- telemetry ----------
        telemetry.addData("Target", offsetDeg == 0 ? "GOAL" : String.format("goal %+.0f deg", offsetDeg));
        telemetry.addData("Gains (Panels: TurretTunerKPKDBase)", "KP %.4f  KD %.4f  KS %.3f  ramp %.1f deg", KP, KD, KS, KS_RAMP_DEG);
        telemetry.addData("Angle / target", "%.1f / %.1f", angle, turret.getTargetAngle());
        telemetry.addData("Error (deg)", "%.2f", error);
        telemetry.addData("Power / speed", "%.3f / %.0f deg/s", turret.getLastPower(), speed);
        telemetry.addData("Overshoot (deg)", "%.2f", overshoot);
        telemetry.addData("Settle time (s)", moveActive ? "moving..."
                : Double.isNaN(settleTime) ? "-" : String.format("%.2f", settleTime));
        telemetry.addData("Goal", "%s (%.1f, %.1f)", solver.zoneName(), solver.getGoalX(), solver.getGoalY());
        telemetry.addData("X / Y / heading", "%.1f / %.1f / %.1f deg", pose.x(), pose.y(),
                Math.toDegrees(pose.heading()));
        telemetry.addData("Controls", "sticks = drive, cross = goal, dpad L/R = goal +/- STEP_DEG, square = turret zero");
        telemetry.update();

        panels.addData("Target", turret.getTargetAngle());
        panels.addData("Angle", angle);
        panels.addData("Error", error);
        panels.addData("Power", turret.getLastPower());
        panels.addData("Speed / 100", speed / 100.0);
        panels.update();
    }

    @Override
    public void stop() {
        turret.stop();
        // Hubs keep their caching mode into the next OpMode: leave them in AUTO (see BioBuzzTeleOpV2Base.stop).
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
    }

    private void startMove(double t) {
        moveActive = true;
        moveStartSec = t;
        moveStartErrSign = 0; // set on the first loop of the move
        overshoot = 0;
        inBandSince = -1;
        settleTime = Double.NaN;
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
}
