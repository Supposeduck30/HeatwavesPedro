package org.firstinspires.ftc.teamcode.biobuzz.teleop;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.List;

/**
 * TURRET TUNER: find KS, then tune KP / KD live in Panels. The robot does NOT drive. No joystick.
 * Use {@link TurretTunerRed} or {@link TurretTunerBlue}.
 *
 * START: the alliance's default start pose (BioBuzzAlliance.startPose), turret pointing straight forward.
 *
 * PANELS:
 *   Configurables -> "TurretTunerBase": KP, KD, KS  (the ONLY turret aiming values)
 *   They are copied into the turret every loop, and stay in effect for later OpModes (e.g. the teleop) until the
 *   robot restarts. Copy the final numbers into BioBuzzConfig (TURRET_KP / KD / KS) to keep them.
 *   Graph keys: "Target", "Angle", "Error", "Power", "Speed / 100"
 *
 * gamepad1:
 *   KS mode (the default): the turret motor ALWAYS gets exactly KS power, CLOCKWISE. KS starts at BioBuzzConfig.TURRET_KS (0.35).
 *     dpad up / down    = KS +/- 0.01
 *     dpad right / left = KS +/- 0.002
 *   cross = switch KS / GOAL (GOAL = tracks the goal point from where the robot sits with KS / KP / KD,
 *           same goal choice as teleop)
 *   square = turret zero (current position = straight forward), triangle = reset pose (alliance reset pose)
 *
 * FIND KS: raise KS with the dpad (or Panels) until the turret just starts turning clockwise slowly and keeps
 * turning. That KS beats friction. Then tune KP / KD in Panels in GOAL mode.
 */
//@Configurable // off 2026-12-04 (OpMode disabled; use TurretGainTunerBase in Panels)
public abstract class TurretTunerBase extends OpMode {

    // ================= EDITABLE IN PANELS =================
    /** Push per degree of error. */
    public static double KP = BioBuzzConfig.TURRET_KP;
    /** Braking: power per deg/s of turret speed. */
    public static double KD = BioBuzzConfig.TURRET_KD;
    /** Static friction: the clockwise power in KS mode; in GOAL mode always added toward the target.
     *  Starts at BioBuzzConfig.TURRET_KS (0.35), so KS mode turns the turret clockwise as soon as START is pressed. */
    public static double KS = BioBuzzConfig.TURRET_KS;
    // ======================================================

    private static final double KS_BIG_STEP = 0.01;
    private static final double KS_SMALL_STEP = 0.002;
    /** Slower than this while powered = "not moving" on the screen. */
    private static final double MOVING_DEG_PER_SEC = 5.0;

    private final BioBuzzAlliance alliance;

    private List<LynxModule> hubs;
    private Follower follower;
    private BioBuzzTurret turret;
    private TelemetryManager panels;

    private boolean ksMode = true; // true = KS (always clockwise at KS), false = GOAL
    private boolean lCross, lLeft, lRight, lUp, lDown, lSquare;
    private boolean firstLoop = true;

    protected TurretTunerBase(BioBuzzAlliance alliance) {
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
        panels = PanelsTelemetry.INSTANCE.getTelemetry();

        telemetry.addData("Status", "Initialized (" + alliance + " turret tuner)");
        telemetry.addData("Start pose", "%.1f, %.1f, %.0f deg  (place the robot here, turret forward)",
                alliance.startPose.x(), alliance.startPose.y(), Math.toDegrees(alliance.startPose.heading()));
        telemetry.addData("Panels", "Configurables -> TurretTunerBase: KP, KD, KS");
        telemetry.addData("WARNING", "On START the turret gets KS power clockwise (KS = %.3f)", KS);
        telemetry.update();
    }

    @Override
    public void loop() {
        for (LynxModule hub : hubs) hub.clearBulkCache(); // FIRST: fresh readings for this loop
        follower.update();
        if (firstLoop) { // let the localizer settle
            firstLoop = false;
            return;
        }

        // ---------- KS on the dpad (KS mode) ----------
        if (ksMode) {
            if (gamepad1.dpad_up && !lUp)       KS += KS_BIG_STEP;
            if (gamepad1.dpad_down && !lDown)   KS -= KS_BIG_STEP;
            if (gamepad1.dpad_right && !lRight) KS += KS_SMALL_STEP;
            if (gamepad1.dpad_left && !lLeft)   KS -= KS_SMALL_STEP;
        }
        KS = Math.max(0, Math.min(1, KS));

        // Panels / dpad gains -> the turret (live)
        BioBuzzTurret.KP = KP;
        BioBuzzTurret.KD = KD;
        BioBuzzTurret.KS = KS;

        if (gamepad1.triangle) follower.setPose(alliance.resetPose);
        follower.manual(0, 0, 0); // no driving in the tuner
        Pose pose = follower.pose();

        // ---------- mode buttons ----------
        if (gamepad1.cross && !lCross) ksMode = !ksMode;
        if (gamepad1.square && !lSquare) turret.resetEncoder();
        lCross = gamepad1.cross; lSquare = gamepad1.square;
        lRight = gamepad1.dpad_right; lLeft = gamepad1.dpad_left;
        lUp = gamepad1.dpad_up; lDown = gamepad1.dpad_down;

        // ---------- turret ----------
        if (ksMode) {
            turret.setRawPower(-KS); // exactly KS, always clockwise (clockwise = angle down). KS 0 = no movement.
        } else {
            if (!Double.isNaN(alliance.autoGoalSplitY)) {
                turret.setSecondaryGoal(alliance.useSecondaryGoalAt(pose.y()));
            }
            turret.applyXZoneGoal(pose.x(), pose.y());
            turret.aimAtGoal(pose, 0, 0); // straight at the goal point, no lead
        }
        double angle = turret.getAngle();
        double error = turret.getError();
        double speed = turret.getVelocity();

        // ---------- telemetry ----------
        telemetry.addData("MODE", ksMode
                ? "KS (always clockwise at KS, dpad U/D = KS +/-0.01, R/L = +/-0.002, cross = GOAL)"
                : "GOAL (cross = KS mode)");
        telemetry.addData("KS", "%.3f", KS);
        if (ksMode) {
            telemetry.addData("Turret", KS <= 0 ? "KS = 0, no power"
                    : Math.abs(speed) < MOVING_DEG_PER_SEC ? "NOT MOVING at KS %.3f (raise KS)"
                    : "MOVING at KS %.3f", KS);
        }
        telemetry.addData("Gains (Panels: TurretTunerBase)", "KP %.4f  KD %.4f  KS %.3f", KP, KD, KS);
        telemetry.addData("Angle / target", "%.1f / %.1f", angle, turret.getTargetAngle());
        telemetry.addData("Error (deg)", "%.2f", error);
        telemetry.addData("Power / speed", "%.3f / %.0f deg/s", turret.getLastPower(), speed);
        if (!ksMode) {
            telemetry.addData("Goal", "%s (%.1f, %.1f)", turret.isTargetingSecondaryGoal() ? "SECONDARY" : "PRIMARY",
                    turret.getGoalX(), turret.getGoalY());
            telemetry.addData("Distance to goal (in)", "%.1f", turret.getDistanceToGoal(pose));
        }
        telemetry.addData("X / Y / heading", "%.1f / %.1f / %.1f deg", pose.x(), pose.y(),
                Math.toDegrees(pose.heading()));
        telemetry.addData("Controls", "cross = mode, square = turret zero, triangle = reset pose");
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
}
