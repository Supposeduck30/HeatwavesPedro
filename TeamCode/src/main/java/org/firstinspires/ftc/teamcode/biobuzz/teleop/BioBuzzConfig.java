package org.firstinspires.ftc.teamcode.biobuzz.teleop;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

/**
 * Every number you will touch while tuning the BioBuzz robot lives here.
 * Values marked TUNE were carried over from the Decode robot and are only a starting point
 * (the new robot is smaller, so expect all of them to move).
 */
public final class BioBuzzConfig {
    private BioBuzzConfig() {}

    // ================= HARDWARE NAMES =================
    public static final String SHOOTER      = "shooter";
    public static final String INTAKE       = "intake";
    public static final String TRANSFER     = "transfer";
    public static final String BLOCKER   = "blocker";
    public static final String TURRET    = "turret";

    public static final DcMotorSimple.Direction SHOOTER_DIR   = DcMotorSimple.Direction.FORWARD; // flipped from REVERSE 2026-12-02 (the old scrimmage teleop ran it at setPower(-0.5) = REVERSE)
    /** The shooter encoder counts backwards relative to its power; ShooterMotor corrects it. Set to false if the motor
     *  power leads are swapped. "Shooter Encoder Diagnostic" always shows the uncorrected sign. */
    public static final boolean SHOOTER_ENCODER_REVERSED = true;
    public static final DcMotorSimple.Direction INTAKE_DIR    = DcMotorSimple.Direction.FORWARD; // TUNE
    public static final DcMotorSimple.Direction TRANSFER_DIR  = DcMotorSimple.Direction.REVERSE; // from the scrimmage teleop
    /** Rotate the turret by hand counter-clockwise (seen from above): the angle telemetry must INCREASE. If not, flip this. */
    public static final DcMotorSimple.Direction TURRET_DIR    = DcMotorSimple.Direction.REVERSE; // TUNE

    // ================= FIELD / ROBOT GEOMETRY =================
    // Alliance-specific values (start pose, goals, park pose, shooter regression, trim) are in BioBuzzAlliance.

    // ================= HOLD-TO-POINT (gamepad1, hold the button) =================
    // The shoot poses (left / right bumper) differ per alliance, see BioBuzzAlliance.
    // TODO: the gate pose is a Decode field position. Replace with BioBuzz-season positions.
    public static final Pose EMPTY_GATE_POSE  = new Pose(132.5, 68.5, Math.toRadians(180)); // square
    // Park pose (circle) differs per alliance, see BioBuzzAlliance.

    /** Turret pivot relative to the robot center: forward (+) / left (+) in inches. TUNE for the smaller robot. */
    public static final double TURRET_OFFSET_FORWARD = -2.3; // measured 2026-12-03: turret is 2.3 in BEHIND the robot center (was 0.0)
    public static final double TURRET_OFFSET_LEFT    = 0.0;

    // ================= TURRET =================
    /** Turret motor: goBILDA 1150 rpm Yellow Jacket, 145.1 encoder ticks per motor-shaft revolution. */
    public static final double TURRET_MOTOR_TICKS_PER_REV = 145.1;
    /** Infinite turret gearing: 30 tooth motor gear drives the 116 tooth turret gear (turret turns 30/116 rev per motor rev). */
    public static final double TURRET_GEAR_TEETH_MOTOR  = 30;
    public static final double TURRET_GEAR_TEETH_TURRET = 116;
    /** Encoder ticks per degree of TURRET rotation = 145.1 * 116/30 / 360 = ~1.5585 (561 ticks per full turret turn). */
    public static final double TURRET_TICKS_PER_DEGREE =
            TURRET_MOTOR_TICKS_PER_REV * (TURRET_GEAR_TEETH_TURRET / TURRET_GEAR_TEETH_MOTOR) / 360.0;
    /** Turret angle convention: 0 = robot RIGHT, 90 = robot FRONT, 180 = left, 270 = back, positive = counter-clockwise (infinite, no wrap). */
    public static final double TURRET_FRONT_ANGLE_DEG = 90.0;
    /** The turret is started pointing straight out the front, so it begins at the front angle. */
    public static final double TURRET_START_ANGLE_DEG = TURRET_FRONT_ANGLE_DEG;

    // ================= TURRET HOMING (magnet limit switch) =================
    // The belt/gears skip, so the encoder angle drifts. The magnet fixes it: the switch reads "detected" over a band
    // of ~4 deg, so we only ever use ONE edge of it: the LEFT (CCW-side, higher-angle) edge, which is the edge the
    // turret hits when it is spinning CLOCKWISE. Every clockwise entry into the magnet re-homes the angle, and the
    // start / button homing always finishes by spinning clockwise into it. Counter-clockwise entries are ignored.
    /** Magnetic limit switch, configured as a "REV Touch Sensor" in the robot config. */
    public static final String TURRET_LIMIT = "turretLimit";
    /**
     * Turret angle at the LEFT edge of the magnet band (where it triggers while spinning CLOCKWISE).
     * "Turret Limit Finder" 2026-11-20: CW leading edge 33.12 (band ~29.8..33.1, center 31.5).
     * "Turret Magnet Angle Test" 2026-11-21: CW ENTER at 42.52 (this frame, front = 90; = -47.48 when front = 0). NaN = homing off. TUNE
     * "Turret Magnet Angle Test" 2026-11-24 (clockwise): -410 in the test's frame = -50 after one full turn = 40 here.
     * "Turret Magnet Hand Finder" 2026-11-24: first clockwise hit at 35.46, rounded to 35.
     * "Turret Magnet Hand Finder" 2026-12-02: first clockwise hit at 38.06.
     * 2026-12-03: set back to 35 by the user.
     * 2026-12-04: user measured the switch at -7.4 with the Hand Finder (front = 90 frame).
     * 2026-12-04: teleop "Edge by encoder" home #1 = -5.61 (hit at 103 deg/s CW, lurching creep).
     * 2026-12-04: after the creep fix (30 deg/s, midpoint edge): -9.13, -8.49, -9.13 -> average -8.92 (CURRENT VALUE).
     * Used by the teleop's gamepad2 circle homing. Any +-360 equivalent works (the turret is infinite).
     */
    public static final double TURRET_LIMIT_ANGLE_DEG = -8.92;
    /** Re-home on every clockwise pass over the magnet while aiming (false = only on start / button homing). */
    public static final boolean TURRET_REHOME_ON_PASS = true;
    /**
     * Ignore a pass if the turret moved more than this in one loop: the edge is placed halfway between two loops, so a
     * fast pass is less exact. Max error is about half of this.
     */
    public static final double TURRET_REHOME_MAX_STEP_DEG = 4.0;
    // ---- Teleop button homing (gamepad2 circle). Reworked 2026-12-03: never gives up, speed-controlled seeks. ----
    /**
     * Starting power of the slow clockwise creep onto the magnet edge (the speed loop adjusts it from there).
     * 2026-12-04: 0.34 = TURRET_KS (was 0.2, below friction: it sat still, built up, then lurched into the magnet at 103 deg/s).
     */
    public static final double TURRET_HOME_POWER = 0.34;
    /** Teleop homing first drives (by encoder, shortest way) to this far counter-clockwise of the magnet edge... */
    public static final double TURRET_HOME_STAGE_DEG = 12.0;
    /** ...at up to this power... */
    public static final double TURRET_HOME_STAGE_POWER = 0.5; // 2026-12-04 slower (was 0.8)
    /** ...and starts the clockwise seek once within this many degrees of it. */
    public static final double TURRET_HOME_STAGE_TOLERANCE_DEG = 5.0;
    /** Staging that hasn't settled after this long (stuck / bouncing) starts the seek from wherever it is. */
    public static final long TURRET_HOME_STAGE_MAX_MS = 1200;
    /** Seeking this far past the expected edge with no magnet = the angle is off, so sweep clockwise until found. */
    public static final double TURRET_HOME_MISS_DEG = 15.0;
    /** Starting power of the fast clockwise sweeps (the speed loop adjusts it from there). */
    public static final double TURRET_HOME_FAST_POWER = 0.3;
    /**
     * Fast sweeps never move more than this per loop, so the magnet can't be skipped between two readings (the
     * band is ~3.3 deg wide, "Turret Limit Finder" 2026-11-20). The sweep speed is this / the measured loop time.
     * After every full turn with no magnet this shrinks (x0.6, down to 0.5), so it WILL be found eventually. TUNE
     */
    public static final double TURRET_HOME_SEEK_STEP_DEG = 2.0;
    /** Fast sweeps never go faster than this, even with very quick loops (deg/s). */
    public static final double TURRET_HOME_SEEK_MAX_SPEED_DEG_PER_SEC = 300.0; // 2026-12-04 slower (was 600)
    /** Slow creep speed onto the exact edge (deg/s). Lower if "Last home correction" jumps around. TUNE */
    public static final double TURRET_HOME_CREEP_SPEED_DEG_PER_SEC = 20.0; // 2026-12-04 slower (was 30, before 40)
    /**
     * Creep power = TURRET_KS + TURRET_KV x creep speed + this x (creep speed - actual speed). Smooth, no brake/go
     * switching (that was the jitter at the switch, 2026-12-04). Too far past 30 deg/s = raise; buzzes = lower. TUNE
     */
    public static final double TURRET_HOME_CREEP_KP = 0.004;
    /** Speed loop: power change per second per deg/s of speed error. Also pushes through friction stalls. TUNE */
    public static final double TURRET_HOME_SPEED_GAIN = 0.005;
    /** Clockwise seeks start slowing to the creep this many degrees before where the edge should be. */
    public static final double TURRET_HOME_SLOW_ZONE_DEG = 12.0; // 2026-12-04 = TURRET_HOME_STAGE_DEG: creep the whole way in (was 6, too short to slow down)
    /** Counter-clockwise back-off starting power (raised automatically if the turret is stuck). */
    public static final double TURRET_HOME_BACKOFF_POWER = 0.4; // 2026-12-04 slower (was 0.45; keep above TURRET_KS 0.34)
    /** How far past the magnet to back off (CCW) before seeking clockwise. */
    public static final double TURRET_HOME_BACKOFF_DEG = 8.0;
    /** Homing treats the turret as stuck (friction / cable drag) while it turns slower than this (deg/s). */
    public static final double TURRET_HOME_STALL_SPEED_DEG_PER_SEC = 5.0;
    /** Stuck this long short of the staging spot = close enough: start the seek from there. */
    public static final long TURRET_HOME_STAGE_STALL_MS = 300;
    /** Used by Turret Limit Panels only (teleop homing never gives up). */
    public static final double TURRET_HOME_MAX_SEEK_DEG = 400.0;
    /** Used by Turret Limit Panels only (teleop homing never gives up). */
    public static final double TURRET_HOME_MAX_BACKOFF_DEG = 90.0;

    // KP / KD are the Decode values (that turret was ~2.6x more ticks per degree and a slower motor). The 1150 rpm
    // motor on 30:116 is much faster (~1800 deg/s free), so if it overshoots / buzzes lower KP, or raise KD. TUNE
    /**
     * +1 or -1. Positive power must make the turret ANGLE (encoder) go up. 2026-11-20 test: angle ran away to 180 deg
     * off (positive feedback), so this is -1. (Flipping TURRET_DIR does NOT fix that: it flips power and encoder together.)
     */
    public static final double TURRET_POWER_SIGN = -1.0;
    // Softened 2026-11-20 (was KP 0.065, KD 0.004, max 1.0, min 0.08, deadband 0.10, which buzzed: one encoder tick is ~0.64 deg).
    // FASTER 2026-12-03 (was KP 0.04, KD 0.001, max 0.8). The D term now uses the hub's measured turret velocity instead
    // of the angle change per loop (that one jumped ~30 deg/s per encoder tick), so it can take more D without buzzing.
    // Overshoots / buzzes = lower KP or raise KD. Still sluggish = raise KP in 0.005 steps. Old values = revert.
    // 2026-12-04: aiming = KS + KV feedforward + KP + KD on (target speed - speed), with a deadband (see BioBuzzTurret).
    // These are the STARTING values: tune live with "Turret Gain Tuner Red / Blue" in Panels (Configurables -> "TurretGainTunerBase"), then
    // copy the numbers here.
    public static final double TURRET_KP        = 0.035; // 2026-12-04 a bit less oscillation (was 0.04; before 0.05): loop speed KP/(KV+KD) ~ 15/s
    public static final double TURRET_KD        = 0.0025; // 2026-12-04 a bit less oscillation (was 0.002, before 0.0015; now on target speed - speed)
    public static final double TURRET_MAX_POWER = 1.0;  // was 0.8
    /** NOT used for aiming any more (KS does that job). Only the old "Turret Panels Test" / "Turret Limit Panels". */
    public static final double TURRET_MIN_POWER = 0.16;
    /**
     * Static friction: always added toward the target, so the final few degrees don't slowly creep in. TUNE: raise if
     * it still creeps / stops short at the end, lower if it overshoots / buzzes around the target.
     * 2026-12-03: 0.10 -> 0.16 when MIN_POWER (0.16) was removed, so it still pushes at least as hard as before.
     */
    public static final double TURRET_KS = 0.34; // 2026-12-04 MEASURED: keeps turning after a push (was 0.35)
    /**
     * KS (toward the target) fades in over this many degrees OUTSIDE the deadband: 0 at the deadband edge, full KS at
     * deadband + this. Stops KS from kicking the turret back across the deadband (that was the shake around the target).
     */
    public static final double TURRET_KS_RAMP_DEG = 1.0; // 2026-12-04 still shaky at 0.5: 2 ticks off gave full KS (was 0.5, before 1.0): from the deadband edge, 0 = full KS right at the edge
    /**
     * 2026-12-04 velocity FEEDFORWARD: power per deg/s the target angle is moving (robot turning / driving past the goal).
     * Full speed is ~1800 deg/s, so ~1/1800 = 0.00055 is the physics guess. 0 = off. TUNE with "Turret Gain Tuner" KV mode.
     */
    // 2026-12-04 MEASURED with "Turret KV Auto Tuner": 0.00057. (Before: 0.0004 / 0.0005 were estimates from the motor's
    // free speed; 0.0004 was too low = the turret lagged up to ~8 deg while the robot spun.)
    public static final double TURRET_KV = 0.00057;
    /**
     * 2026-12-04 MEASURED ("Turret KV Auto Tuner" line fit, CCW + CW: 0.42 -> ~455, 0.50 -> ~567, 0.58 -> ~729,
     * 0.66 -> ~858 deg/s): friction while the turret is already SPINNING = 0.162. That is about half of TURRET_KS (0.34,
     * what it takes to keep it going from slow / a stop). Used for the KS ALONG the target's motion while the robot turns:
     * with 0.34 there, KS + KV x speed over-fed the turret by ~0.18 power (~300 deg/s too fast) and KP / KD had to fight it
     * (the jump / overshoot when rotating). KS (0.34) still gets it unstuck when correcting toward the target.
     */
    public static final double TURRET_KS_TRACK = 0.162;
    /**
     * 2026-12-04 DEADBAND: within this many degrees of the target, KP and the KS push toward the target stop (only the
     * feedforward and KD damping stay), so it doesn't hunt between encoder ticks (1 tick = ~0.64 deg). Keep it well under
     * SHOT_GATE_TURRET_OPEN_DEG (2.5). TUNE with "Turret Gain Tuner" AIM mode.
     */
    public static final double TURRET_DEADBAND_AIM_DEG = 1.0; // 2026-12-04 still shaky at 0.7: now 1 tick (0.64) is inside, 2 ticks outside
    /** KS along the target's motion: 0 below TRACK_MIN (heading / velocity noise while the robot sits still), fading
     *  in to full at TRACK_FULL target speed (deg/s). */
    // 2026-12-04: back to 5 / 15 (8 / 30 was tried): with a wide ramp, slow robot turns (~10-30 deg/s) only got part of
    // KS, below friction, so the turret stuck, built up error, then jumped (stick-slip).
    public static final double TURRET_KS_TRACK_MIN_DEG_PER_SEC = 5.0;
    public static final double TURRET_KS_TRACK_FULL_DEG_PER_SEC = 15.0;
    /**
     * 2026-12-04 fix for "oscillates around the target, then locks": KS toward the target fades OUT as the turret
     * moves toward the target faster than this (deg/s, relative to the target's own motion). Full KS when stuck /
     * slow (to break friction), none when already coasting in, so friction brakes it instead of KS pushing it past.
     * Lower = calmer (slower final approach), higher = snappier (more overshoot). TUNE in Turret Gain Tuner AIM mode.
     */
    public static final double TURRET_KS_CUTOFF_SPEED_DEG_PER_SEC = 40.0; // 2026-12-04 a bit less oscillation (was 50)
    /** HOMING ONLY now (teleop circle staging, "is it slow"). Aiming no longer uses it. */
    public static final double TURRET_STALL_SPEED_DEG_PER_SEC = 80.0;
    /** Old turret test OpModes only (Turret Panels Test / Limit Panels). Aiming uses TURRET_DEADBAND_AIM_DEG. */
    public static final double TURRET_DEADBAND_DEG = 1.0;

    /** How fast gamepad2 dpad left/right moves the trim. */
    public static final double TURRET_TRIM_RATE_DEG_PER_SEC = 10.0;

    /** V2 / V3 teleop: each TAP of gamepad2 dpad left/right shifts the turret aim this many degrees (drift correction). */
    public static final double TURRET_TRIM_STEP_DEG = 1.0;
    /** V2 teleop: after holding dpad left/right this long, the trim starts moving continuously... */
    public static final double TURRET_TRIM_HOLD_DELAY_SEC = 0.25;
    /** ...at this rate (deg/s) for as long as the button stays held. */
    public static final double TURRET_TRIM_HOLD_RATE_DEG_PER_SEC = 30.0;

    // ================= OLD PREDICTIVE AIMING =================
    // Only BioBuzzTurret.aimAtGoal(pose, velX, velY) uses these (Turret Drive Test). The teleop uses ShotSolver below.
    public static final double PROJECTILE_SPEED_IN_PER_SEC = 193.75; // Decode value
    public static final double SYSTEM_DELAY_SECONDS        = 0.0;
    public static final double MIN_SPEED_FOR_PREDICTION    = 2.0;    // in/s

    // ================= SHOOT ON THE MOVE (teleop, ShotSolver) =================
    /**
     * true = lead the shot for the robot's motion: turret aims at a virtual goal (goal - velocity x flight time) and the
     * flywheel uses the distance to it. Also turns on the goal hysteresis / latch and the shot gate below.
     * false = the same aim point and distance as before (the turret speed-ups and feedforward stay on either way).
     */
    public static final boolean SHOOT_ON_MOVE = false; // 2026-12-04 off by default for the turret drift test (was true)
    /**
     * Flight time (s) = SOTM_TOF_SCALE * (SOTM_TOF_INTERCEPT_SEC + SOTM_TOF_SEC_PER_INCH * distance).
     * PLACEHOLDER = Decode's 193.75 in/s. MEASURE IT: 240 fps slow-mo from the side, count frames from the ball leaving
     * the wheel to it crossing the goal, at 4-6 distances (distance = the "Distance" telemetry), fit a line. TUNE
     */
    public static final double SOTM_TOF_INTERCEPT_SEC = 0.0;
    public static final double SOTM_TOF_SEC_PER_INCH  = 1.0 / 193.75;
    /** Quick field knob: multiplies the flight time. Shots land BEHIND the way you're driving = raise, AHEAD = lower. */
    public static final double SOTM_TOF_SCALE = 1.0;
    /** Delay from reading the pose to the ball leaving (s): the robot is this far ahead when it fires. TUNE 0.05-0.12 */
    public static final double SOTM_LATENCY_SEC = 0.08;
    /** Velocity smoothing: weight of the newest Pinpoint reading (1 = no smoothing, lower = smoother but laggier). */
    public static final double SOTM_VEL_SMOOTHING = 0.5;
    /** The robot must cross a goal-zone line (y split, x limits) by this much before the aim point switches (inches). */
    public static final double SOTM_GOAL_HYSTERESIS_IN = 3.0;
    /** true = while the shoot trigger is held the aim point zone is frozen, so a volley never switches goals. */
    public static final boolean SOTM_LATCH_GOAL_WHILE_SHOOTING = true;
    /** Drive speed multiplier while the shoot trigger is held (1 = no limit). Lower it if moving shots are wild. */
    public static final double SOTM_DRIVE_SCALE_WHILE_SHOOTING = 1.0;

    // ---- Shot gate (only with SHOOT_ON_MOVE): the trigger only opens the blocker when the shot will be good ----
    public static final boolean SHOT_GATE_ENABLED = true;
    /** Opens when the turret is within this of its target (deg)... */
    public static final double SHOT_GATE_TURRET_OPEN_DEG = 2.5;
    /** ...and the flywheel is within this of its target (ticks/s). */
    public static final double SHOT_GATE_VELOCITY_TOL = 100;
    /** Once open it only closes again if the turret gets this far off (deg) or the trigger is let go. */
    public static final double SHOT_GATE_TURRET_CLOSE_DEG = 5.0;

    // ================= SHOOTER =================
    // velocity (ticks/s) = A*d^2 + B*d + C per alliance, see BioBuzzAlliance. Re-run your regression. TUNE
    /** true = the shooter always runs at SHOOTER_FIXED_VELOCITY; false = use the distance regression below. */
    public static final boolean USE_FIXED_SHOOTER_VELOCITY = true;
    /** Shooter target (ticks/s) while USE_FIXED_SHOOTER_VELOCITY is on. */
    public static final double SHOOTER_FIXED_VELOCITY = 1500;
    /** Multiplies the regression output. 1.0 = the regression as-is; 1.5 = 50% faster. TUNE */
    public static final double SHOOTER_VELOCITY_SCALE = 3.0;
    /**
     * Floor on the regression target (ticks/s): close to the goal the regression drops toward its C term, so the
     * flywheel never targets less than this. Teleop + 3 Tip auto.
     */
    public static final double MIN_SHOOTER_VELOCITY = 1800;
    /**
     * The regression never sees a distance closer than this (inches): closer in, the quadratic turns back UP (its
     * bottom is ~40.9 in), so the target is held at the value for this distance. No clamp on the far side.
     * = the closest regression sample (2026-12-02: 42.9 in -> 2070). Lower it after taking closer samples.
     */
    public static final double MIN_REGRESSION_DISTANCE = 42.9;
    /** Telemetry says READY when the flywheel is within this many ticks/s of the target. */
    public static final double SHOOTER_READY_TOLERANCE = 50;

    // ================= PIDF =================
    // The hub's velocity PIDF holds the shooter at the target (PIDFShooter). F is used as-is, no voltage scaling.
    // Tune with "Shooter Graph Test".
    public static final double SHOOTER_P = 120, SHOOTER_I = 0, SHOOTER_D = 0, SHOOTER_F = 11.6; // 2026-12-04 Shooter Graph Test (was P 180, F 13; before P 150, F 12.3)

    /** Added to SHOOTER_FIXED_VELOCITY in every teleop / auto (0 = target stays SHOOTER_FIXED_VELOCITY). */
    public static final double PIDF_VELOCITY_OFFSET = 0;
    /** Teleop: intake AND transfer power when both run together (gamepad2 right bumper). */
    public static final double PIDF_INTAKE_TRANSFER_POWER = 1.0;
    /** Autos: intake AND transfer power while spinning up / feeding. */
    public static final double PIDF_AUTO_FEED_POWER = 1.0;
    /** Autos: the flywheel must stay READY this long before the first ball (longer so the wheel is fully at speed). */
    public static final double PIDF_AUTO_READY_HOLD_SEC = 0.5;
    /** Autos: shoot anyway after this long so a slow flywheel cannot eat the whole auto. */
    public static final double PIDF_AUTO_SPIN_UP_TIMEOUT_SEC = 4.0;

    // ================= BLOCKER =================
    public static final double BLOCKER_BLOCK = 0.49;
    public static final double BLOCKER_OPEN  = 0.68;

    // ================= FLOWER =================l
    public static final String FLOWER = "Flower1";
    /** Raised (default, set on init). */
    public static final double FLOWER_REST   = 0.0;
    /** Down. */
    public static final double FLOWER_ACTIVE = 0.644;
    /** Second flower servo. Name must match the robot config; positions are placeholders until tuned. */
    public static final String FLOWER2 = "Flower2";
    public static final double FLOWER2_REST   = 0.32;
    public static final double FLOWER2_ACTIVE = 0.59;

    // ================= INTAKE =================
    public static final double INTAKE_IN_POWER      = 1.0;
    public static final double INTAKE_REVERSE_POWER = -0.9;
    // (Intake + transfer power while shooting: PIDF_INTAKE_TRANSFER_POWER / PIDF_AUTO_FEED_POWER above.)

    // ================= TRANSFER =================
    public static final double TRANSFER_IN_POWER      = 1.0;  // TUNE
    public static final double TRANSFER_REVERSE_POWER = -0.9; // TUNE
}
