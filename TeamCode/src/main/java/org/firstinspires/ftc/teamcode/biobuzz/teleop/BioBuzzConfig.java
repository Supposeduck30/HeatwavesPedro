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
    /**
     * Encoder ticks per degree of TURRET rotation = 145.1 * 116/30 / 360 = ~1.5585 (561 ticks per full turret turn).
     * TURRET_LIMIT_ANGLE_DEG (-8.92) was measured with this value.
     * 2026-12-07: "Turret Encoder Tuner" (hand-turned whole turns) measured 1.53056 (~551 ticks/turn), 1.8% lower. Gear
     * ratios can't drift, so either that measurement slipped or a gear isn't the tooth count above (114 teeth would
     * give 1.5316). Count the teeth before switching to 1.53056 (and re-measure TURRET_LIMIT_ANGLE_DEG if you do).
     */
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
     * 2026-12-04: after the creep fix (30 deg/s, midpoint edge): -9.13, -8.49, -9.13 -> average -8.92 (OLD turret).
     * 2026-12-13: turret SWAPPED (new hardware): Hand Finder "PASTE THIS" = 172. Hand-turned, so expect
     *             ~1 deg vs the motor-driven homing: refine with "Turret Magnet Auto Finder" HOMES.
     * 2026-12-15: "Turret Magnet Auto Finder" HOMES x5 (motor-driven, same as teleop homing): left edge 171.17..171.49,
     *             avg 171.36, spread 0.32 deg (repeatable). Band ~9 deg wide. (CURRENT VALUE)
     * Used by the teleop's gamepad2 circle homing. Any +-360 equivalent works (the turret is infinite).
     */
    // Measured with TURRET_TICKS_PER_DEGREE = 1.5585 (gear math). If ticks/deg ever changes, this must be re-measured.
    public static final double TURRET_LIMIT_ANGLE_DEG = 171.36;
    /**
     * 2026-12-07 two-edge homing: after the clockwise hit on the left edge, the button homing crosses the magnet, comes
     * back COUNTER-clockwise onto the right edge, and uses the middle of the two hits. Gear slop and switch delay push the
     * two hits opposite ways, so the middle cancels both. false = old single-edge homing.
     */
    public static final boolean TURRET_HOME_TWO_EDGE = true;
    /**
     * 2026-12-15: button homing starts from whichever side of the magnet is closer: clockwise onto the LEFT edge (the
     * original routine) or counter-clockwise onto the RIGHT edge (its mirror image). Two-edge homing hits both edges the
     * same ways either way, so the band middle is the same; only the path is shorter (from straight forward = 90 it goes
     * counter-clockwise: ~60 deg of driving and 1 reversal instead of ~93 deg through the magnet and 2 reversals).
     * Only used when TURRET_MAGNET_CENTER_DEG is set (needed to know where the right edge is). false = always clockwise.
     */
    public static final boolean TURRET_HOME_CLOSEST_SIDE = true;
    /**
     * Turret angle of the MIDDLE of the magnet band (front = 90 frame). NaN = not measured yet: two-edge homing still runs
     * and measures it, but homes on TURRET_LIMIT_ANGLE_DEG (left edge) and shows "Paste as TURRET_MAGNET_CENTER_DEG".
     * HOW TO MEASURE: home (circle), drive to a known spot, trim (dpad L/R) until the turret really points at the goal,
     * then paste the number the telemetry shows (it already subtracts the trim). Do it from 2-3 spots and average.
     */
    public static final double TURRET_MAGNET_CENTER_DEG = 166.87; // 2026-12-15 Auto Finder HOMES x5: 166.68..167.00 (spread 0.32)
    /** Two-edge homing: crossing the magnet clockwise for more than this and still on it = give up on the 2nd edge. */
    public static final double TURRET_HOME_CROSS_MAX_DEG = 30.0;
    /**
     * Re-home a little on every slow CLOCKWISE pass over the magnet while aiming (false = only the circle button).
     * Every pass's error is shown on telemetry either way, which is the live "is the belt slipping" check.
     */
    public static final boolean TURRET_REHOME_ON_PASS = true;
    /**
     * Ignore a pass if the turret moved more than this in one loop: the edge is placed halfway between two loops, so a
     * fast pass is less exact. Max error is about half of this.
     */
    public static final double TURRET_REHOME_MAX_STEP_DEG = 4.0;
    /** Each accepted pass fixes this fraction of its error (passes are less exact than the button homing). */
    public static final double TURRET_PASS_GAIN = 0.5;
    /** A pass that disagrees by more than this (deg) is ignored (noise / a bounce); press circle for a real home. */
    public static final double TURRET_PASS_MAX_CORRECTION_DEG = 10.0;
    // ---- Teleop button homing (gamepad2 circle). Reworked 2026-12-03: never gives up, speed-controlled seeks. ----
    /**
     * Starting power of the slow clockwise creep onto the magnet edge (the speed loop adjusts it from there).
     * 2026-12-04: 0.34 = TURRET_HOME_KS (was 0.2, below friction: it sat still, built up, then lurched into the magnet at 103 deg/s).
     */
    public static final double TURRET_HOME_POWER = 0.34;
    /** Teleop homing first drives (by encoder, shortest way) to this far counter-clockwise of the magnet edge... */
    public static final double TURRET_HOME_STAGE_DEG = 12.0;
    /** ...at up to this power... */
    public static final double TURRET_HOME_STAGE_POWER = 0.5; // 2026-12-14 more power, it was stopping short (was 0.4, before 0.8)
    /** ...and starts the clockwise seek once within this many degrees of it. */
    public static final double TURRET_HOME_STAGE_TOLERANCE_DEG = 5.0;
    /** Staging that hasn't settled after this long (stuck / bouncing) starts the seek from wherever it is. */
    public static final long TURRET_HOME_STAGE_MAX_MS = 3000; // 2026-12-08 slower staging needs longer (teammate 1200)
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
    public static final double TURRET_HOME_SEEK_MAX_SPEED_DEG_PER_SEC = 150.0; // 2026-12-08 slower (teammate 300, before 600)
    /** Slow creep speed onto the exact edge (deg/s). Lower if "Last home correction" jumps around. TUNE */
    public static final double TURRET_HOME_CREEP_SPEED_DEG_PER_SEC = 12.0; // 2026-12-08 slower (teammate 20, before 30, 40)
    /** Friction power used by homing (measured: what keeps the turret turning). */
    public static final double TURRET_HOME_KS = 0.34;
    /** Creep power = TURRET_HOME_KS + this x (creep speed - actual speed). TUNE */
    public static final double TURRET_HOME_CREEP_KP = 0.004;
    /**
     * Creep stall escape (2026-12-13, "homing sometimes gets stuck at the magnet"): the creep tops out at ~0.39 power, which
     * can't break static friction at a tight spot / right after the CROSSING -> RETURN reversal, and homing never gives
     * up, so it sat there forever. While the turret is stalled (slower than TURRET_HOME_STALL_SPEED_DEG_PER_SEC) the creep
     * adds a push that grows this much per second, up to TURRET_HOME_CREEP_MAX_BOOST; once moving it fades out (2x as fast).
     */
    public static final double TURRET_HOME_CREEP_BOOST_PER_SEC = 0.5;
    public static final double TURRET_HOME_CREEP_MAX_BOOST = 0.3;
    /** Speed loop: power change per second per deg/s of speed error. Also pushes through friction stalls. TUNE */
    public static final double TURRET_HOME_SPEED_GAIN = 0.005;
    /** Clockwise seeks start slowing to the creep this many degrees before where the edge should be. */
    public static final double TURRET_HOME_SLOW_ZONE_DEG = 12.0; // 2026-12-04 = TURRET_HOME_STAGE_DEG: creep the whole way in (was 6, too short to slow down)
    /** Counter-clockwise back-off starting power (raised automatically if the turret is stuck). */
    public static final double TURRET_HOME_BACKOFF_POWER = 0.37; // 2026-12-08 slower (teammate 0.4, before 0.45; keep above TURRET_HOME_KS 0.34)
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
    // 2026-12-08: teammate's turret tuning (pulled 53fd112): plain PD aiming, the 2026-12-02 values.
    // (Before: KS/KV feedforward aiming, KP 0.035, KD 0.0025, KS 0.34, KV 0.00057, max 1.0: see snapshot 2026-12-08.)
    public static final double TURRET_KP        = 0.04; // TUNE
    public static final double TURRET_KD        = 0.001; // TUNE (higher = less overshoot)
    public static final double TURRET_MAX_POWER = 0.8;
    /** Minimum power to overcome friction while still outside the deadband. TUNE */
    public static final double TURRET_MIN_POWER = 0.16;
    /** TURRET_MIN_POWER only applies below this turret speed, so it doesn't cancel the braking. Also used by homing. */
    public static final double TURRET_STALL_SPEED_DEG_PER_SEC = 80.0;
    public static final double TURRET_DEADBAND_DEG = 1.0; // ~1.5 encoder ticks
    /** Static-friction push toward the target outside the deadband. TUNE: raise if it stops short of the target. */
    public static final double TURRET_KS = 0.10;

    /** How fast gamepad2 dpad left/right moves the trim. */
    public static final double TURRET_TRIM_RATE_DEG_PER_SEC = 10.0;

    /** V2 / V3 teleop: each TAP of gamepad2 dpad left/right shifts the turret aim this many degrees (drift correction). */
    public static final double TURRET_TRIM_STEP_DEG = 1.0;
    /** V2 teleop: after holding dpad left/right this long, the trim starts moving continuously... */
    public static final double TURRET_TRIM_HOLD_DELAY_SEC = 0.25;
    /** ...at this rate (deg/s) for as long as the button stays held. */
    public static final double TURRET_TRIM_HOLD_RATE_DEG_PER_SEC = 30.0;

    /** Autos (LM3 2 Tip, Seven Seas): the turret counts as aimed when its error is within this (deg). */
    public static final double TURRET_AIMED_TOLERANCE_DEG = 2.5;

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
     * The regression never sees a distance closer than this (inches): the target is held at the value for this
     * distance instead of extrapolating below the data. No clamp on the far side.
     * = the closest regression sample (2026-12-14: 27.48 in -> 2020). Lower it after taking closer samples.
     */
    public static final double MIN_REGRESSION_DISTANCE = 27.48;
    /** Telemetry says READY when the flywheel is within this many ticks/s of the target. */
    public static final double SHOOTER_READY_TOLERANCE = 50;

    // ================= PIDF =================
    // The hub's velocity PIDF holds the shooter at the target (PIDFShooter). F is used as-is, no voltage scaling.
    // Tune with "Shooter Graph Test".
    public static final double SHOOTER_P = 150, SHOOTER_I = 0, SHOOTER_D = 0, SHOOTER_F = 12; // 2026-12-13 P 150 (user; 150-260 gave the same dip). Was P 260 (2026-12-12), P 120 / F 11.6, P 180 / F 13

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

    // ================= DISTANCE SENSOR + RGB LIGHT (BallIndicator, BioBuzz teleop) =================
    // The distance sensor sits where the LAST (4th) ball ends up: something there = the robot is full.
    // Sensor = goBILDA Laser Distance Sensor (NOT I2C). Plug it into a hub DIGITAL port and configure it there as a
    // "Digital Device" named DISTANCE_SENSOR; its potentiometer sets how close counts as "ball" (see BallIndicator).
    public static final String DISTANCE_SENSOR = "distance";
    /** goBILDA RGB Indicator Light, configured as a Servo. */
    public static final String RGB_LIGHT = "RGB";
    /**
     * ANALOG mode only (sensor on an analog port as "Analog Input"): closer than this (cm) = ball. In DIGITAL mode the
     * sensor's own potentiometer sets the distance and this is not used.
     */
    public static final double DISTANCE_DETECT_CM = 5.0; // TUNE (was 10, user 2026-12-10)
    /** Must stay detected this long before the light starts flashing green. */
    public static final double DISTANCE_HOLD_SEC = 0.5;
    /** "No ball" shorter than this (s) doesn't count as "the ball left" (a ball wobbling at the edge of the beam). */
    public static final double DISTANCE_DROPOUT_SEC = 0.25;
    /** Light servo positions, from goBILDA Product Insight #4: 0.0 off, 0.277 red, 0.333 orange, 0.388 yellow,
     *  0.444 sage, 0.500 green, 0.555 azure, 0.611 blue, 0.666 indigo, 0.722 violet, 1.0 white. */
    public static final double RGB_GREEN = 0.5;
    public static final double RGB_OFF   = 0.0;
    /** Color when nothing is detected. Red (0.30, a bit above the 0.277 edge so it can never round down to off).
     *  Set to RGB_OFF to have the light off instead. */
    public static final double RGB_IDLE  = 0.30;
    /** "Full" (4 balls) flashes green / off this many times a second. 0 = solid green instead. */
    public static final double RGB_FLASH_HZ = 0; // solid green (user 2026-12-10, was 4 flashes/s)
}
