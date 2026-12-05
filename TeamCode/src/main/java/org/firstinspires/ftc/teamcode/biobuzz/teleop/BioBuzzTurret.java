package org.firstinspires.ftc.teamcode.biobuzz.teleop;

import static org.firstinspires.ftc.teamcode.biobuzz.teleop.BioBuzzConfig.*;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
//import com.qualcomm.robotcore.hardware.TouchSensor;
import com.qualcomm.robotcore.util.Range;

/**
 * Field-aware turret for the BioBuzz robot.
 *
 * Unlike the Decode turret (0..180 deg, clamped) this one is continuous: there are no angle limits
 * and no wrap-around handling. The angle is a running total from the encoder, and every update the
 * turret takes the shortest way to the target (so the error is always within +-180 deg).
 * Make sure the wiring is on a slip ring or otherwise able to spin freely.
 *
 * Turret angle convention: 0 = robot RIGHT, 90 = robot FRONT, 180 = left, 270 = back, positive = counter-clockwise.
 *
 * HOMING: the belt/gears skip, so  encoder angle drifts. A magnet on the turret passes a REV magnetic switch
 * (configured as a REV Touch Sensor). The switch reads over a ~4 deg band, so only its LEFT edge is used: the edge
 * the turret hits while spinning CLOCKWISE. Every clockwise entry re-homes the angle to TURRET_LIMIT_ANGLE_DEG
 * (counter-clockwise entries are ignored). startHoming() makes it go find the magnet, always finishing clockwise.
 *
 * LIMIT SWITCH DISABLED (commented out): the angle comes from the encoder only, no re-homing.
 *
 * AIMING CONTROL (2026-12-04): feedforward + feedback, with a deadband.
 *   targetRate = how fast the target angle moves (deg/s, from ShotSolver: robot turning / driving past the goal)
 *   power = KS x direction            (friction: along the target's motion, plus toward the target outside the deadband
 *                                      while the turret is NOT already closing in faster than KS_CUTOFF_SPEED)
 *         + KV x targetRate           (feedforward: turns with the target instead of waiting for an error)
 *         + KP x error                (only OUTSIDE the deadband)
 *         + KD x (targetRate - speed) (damping: only brakes the DIFFERENCE, so it doesn't fight tracking a moving goal)
 *   Inside DEADBAND_DEG only the feedforward and KD stay, so it doesn't hunt between encoder ticks (~0.64 deg each).
 * The gains below start at BioBuzzConfig. "Turret Gain Tuner Red / Blue" sets them live from Panels (Configurables ->
 * "TurretGainTunerBase"); they keep the tuned values in later OpModes until the robot restarts. Copy the values you like
 * into BioBuzzConfig (TURRET_KS / KV / KP / KD / DEADBAND_AIM_DEG / KS_RAMP_DEG) to keep them.
 */
public class BioBuzzTurret {

    // ================= AIMING GAINS (set live by Turret Tuner) =================
    /** Push per degree of error. */
    public static double KP = TURRET_KP;
    /** Damping: power per deg/s of (target speed - turret speed). */
    public static double KD = TURRET_KD;
    /** Friction: power that keeps the turret turning. */
    public static double KS = TURRET_KS;
    /** Friction while already spinning: KS along the target's motion (robot turning) uses this instead of KS. */
    public static double KS_TRACK = TURRET_KS_TRACK;
    /** Feedforward: power per deg/s the target angle is moving. */
    public static double KV = TURRET_KV;
    /** Within this many degrees of the target: no KP and no KS toward the target (stops the hunting). */
    public static double DEADBAND_DEG = TURRET_DEADBAND_AIM_DEG;
    /** KS toward the target fades in over this many degrees outside the deadband (0 = full KS right at the edge). */
    public static double KS_RAMP_DEG = TURRET_KS_RAMP_DEG;
    /** KS toward the target fades out once the turret moves toward the target this fast (deg/s): no push past it. */
    public static double KS_CUTOFF_SPEED = TURRET_KS_CUTOFF_SPEED_DEG_PER_SEC;
    // ======================================================

    private double lastPower = 0;
    private double lastVelocity = 0;
    /** Loop time: only send the turret power when it changed by at least this much. */
    private static final double POWER_WRITE_TOLERANCE = 0.005;
    private final WriteCache powerCache = new WriteCache(POWER_WRITE_TOLERANCE);

    private final DcMotorEx motor;
    private final BioBuzzAlliance alliance;

    private int encoderOffsetTicks = 0;
    private double trimDeg;
    private double targetAngleDeg = TURRET_START_ANGLE_DEG;
    /** How fast the target angle is moving (deg/s, + = CCW). 0 unless the caller passes one (aimAtAngle with a rate). */
    private double targetRateDegPerSec = 0;

    private double goalX, goalY;
    private boolean targetingSecondaryGoal = false;

    private double previousAngleDeg;
    private long lastNanos;

    // LIMIT SWITCH DISABLED: everything for the magnet switch / re-homing is commented out below. Uncomment to bring it back.
//    // ================= LIMIT SWITCH / HOMING STATE =================
//    /** Magnet limit switch (REV Touch Sensor). Null if it isn't in the robot config. */
//    private final TouchSensor limit;

//    // Edge detection (motor ticks, without the offset, so re-homing doesn't disturb it)
//    private int prevMotorTicks;
//    private boolean prevPressed;
//    private int clearSamples = 0;     // consecutive "not detected" reads before the current one
//    private int lastMoveDir = 0;      // +1 = CCW (angle up), -1 = CW (angle down), sticky across still loops
//    private boolean edgePending = false;
//    private double pendingEdgeMotorTicks;

//    private int rehomeCount = 0;
//    private double lastRehomeCorrectionDeg = 0;

//    public enum HomeState { IDLE, BACKING_OFF, SEEKING, DONE, FAILED }

//    private HomeState homeState = HomeState.IDLE;
//    private String homeMessage = "not homed";
//    private double homeLegStartAngle;
//    private double backoffClearedAngle = Double.NaN;

    public BioBuzzTurret(HardwareMap hardwareMap, BioBuzzAlliance alliance) {
        this.alliance = alliance;
        this.trimDeg = alliance.startTrimDeg;
        this.goalX = alliance.primaryGoalX;
        this.goalY = alliance.primaryGoalY;

        motor = hardwareMap.get(DcMotorEx.class, TURRET);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setDirection(TURRET_DIR);

//        TouchSensor found;
//        try {
//            found = hardwareMap.get(TouchSensor.class, TURRET_LIMIT);
//        } catch (RuntimeException e) {
//            found = null; // not in this config: no homing, everything else still works
//        }
//        limit = found;

//        prevMotorTicks = motor.getCurrentPosition();
//        prevPressed = isLimitPressed();
        previousAngleDeg = getAngle();
        lastNanos = System.nanoTime();
    }

    // ================= GOAL TOGGLING =================
    public void toggleGoal() {
        targetingSecondaryGoal = !targetingSecondaryGoal;
        goalX = targetingSecondaryGoal ? alliance.secondaryGoalX : alliance.primaryGoalX;
        goalY = targetingSecondaryGoal ? alliance.secondaryGoalY : alliance.primaryGoalY;
    }

    /** Pick the goal directly (used by the teleop's automatic goal choice). */
    public void setSecondaryGoal(boolean secondary) {
        if (secondary != targetingSecondaryGoal) toggleGoal();
    }

    public boolean isTargetingSecondaryGoal() {
        return targetingSecondaryGoal;
    }

    /**
     * Teleop only: past the alliance's x limits, aim at that zone's goal (its own one on each side of the y split);
     * in between, aim at the primary/secondary goal.
     * Call every loop, after setSecondaryGoal / toggleGoal (which would otherwise replace the zone goal).
     */
    public void applyXZoneGoal(double robotX, double robotY) {
        boolean above = robotY > alliance.autoGoalSplitY;
        if (robotX < alliance.lowXLimit) {
            goalX = above ? alliance.lowXAboveGoalX : alliance.lowXBelowGoalX;
            goalY = above ? alliance.lowXAboveGoalY : alliance.lowXBelowGoalY;
        } else if (robotX > alliance.highXLimit) {
            goalX = above ? alliance.highXAboveGoalX : alliance.highXBelowGoalX;
            goalY = above ? alliance.highXAboveGoalY : alliance.highXBelowGoalY;
        } else {
            goalX = targetingSecondaryGoal ? alliance.secondaryGoalX : alliance.primaryGoalX;
            goalY = targetingSecondaryGoal ? alliance.secondaryGoalY : alliance.primaryGoalY;
        }
    }

    public double getGoalX() {
        return goalX;
    }

    public double getGoalY() {
        return goalY;
    }

    // ================= STATE =================
    /** Continuous turret angle in degrees (can go past +-360). */
    public double getAngle() {
        return TURRET_START_ANGLE_DEG + getRawTicks() / TURRET_TICKS_PER_DEGREE;
    }

    /** Encoder ticks relative to the start position (includes any offset carried over from auto). */
    public int getRawTicks() {
        return motor.getCurrentPosition() + encoderOffsetTicks;
    }

    /** Carry the turret position over from auto: pass the ticks auto saved with BioBuzzPose. */
    public void setEncoderOffset(int ticks) {
        encoderOffsetTicks = ticks;
        previousAngleDeg = getAngle();
    }

    /** Declares the turret's current physical position to be {@code TURRET_START_ANGLE_DEG}. */
    public void resetEncoder() {
//        cancelHoming();
        encoderOffsetTicks = -motor.getCurrentPosition();
        targetAngleDeg = TURRET_START_ANGLE_DEG;
        previousAngleDeg = getAngle();
        writePower(0);
    }

    /** Sends the power (angle frame, before TURRET_POWER_SIGN) only if it changed. */
    private void writePower(double power) {
        double motorPower = TURRET_POWER_SIGN * power;
        if (powerCache.changed(motorPower)) motor.setPower(motorPower);
    }

    /**
     * Call after something else set this motor's power directly (e.g. the teleop's homing), so the next turret power
     * is sent for sure instead of being skipped as "unchanged".
     */
    public void forgetLastPower() {
        powerCache.reset();
    }

//    // ================= LIMIT SWITCH / HOMING =================
//    public boolean hasLimitSwitch() {
//        return limit != null;
//    }

//    /** True while the magnet is detected. A REV Touch Sensor's isPressed() already means "line LOW" = magnet there. */
//    public boolean isLimitPressed() {
//        return limit != null && limit.isPressed();
//    }

//    /** Homing / re-homing needs the switch and a measured TURRET_LIMIT_ANGLE_DEG. */
//    public boolean canHome() {
//        return limit != null && !Double.isNaN(TURRET_LIMIT_ANGLE_DEG);
//    }

//    /**
//     * Start homing: if already on the magnet, back off counter-clockwise until clear by TURRET_HOME_BACKOFF_DEG, then
//     * spin CLOCKWISE until it enters the magnet, which re-homes on the band's left edge. While homing, aimAtGoal
//     * drives the homing instead of aiming, so callers just keep calling aimAtGoal every loop.
//     */
//    public void startHoming() {
//        if (!canHome()) {
//            homeState = HomeState.FAILED;
//            homeMessage = limit == null ? "no limit switch \"" + TURRET_LIMIT + "\" in config" : "TURRET_LIMIT_ANGLE_DEG not set";
//            return;
//        }
//        homeLegStartAngle = getAngle();
//        if (isLimitPressed()) {
//            homeState = HomeState.BACKING_OFF;
//            backoffClearedAngle = Double.NaN;
//            homeMessage = "on the magnet: backing off CCW";
//        } else {
//            homeState = HomeState.SEEKING;
//            homeMessage = "seeking CW";
//        }
//    }

//    public boolean isHoming() {
//        return homeState == HomeState.BACKING_OFF || homeState == HomeState.SEEKING;
//    }

//    public void cancelHoming() {
//        if (isHoming()) {
//            homeState = HomeState.IDLE;
//            homeMessage = "cancelled";
//            motor.setPower(0);
//        }
//    }

//    public HomeState getHomeState() {
//        return homeState;
//    }

//    public String getHomeMessage() {
//        return homeMessage;
//    }

//    /** How many times the angle has been re-homed on the magnet. */
//    public int getRehomeCount() {
//        return rehomeCount;
//    }

//    /** How far the last re-home moved the angle (deg). This is roughly how much the belt/gears skipped since the one before. */
//    public double getLastRehomeCorrection() {
//        return lastRehomeCorrectionDeg;
//    }

//    /**
//     * Read the encoder and the switch once each, every loop. Re-homes when the turret enters the magnet while moving
//     * CLOCKWISE (that's the band's left edge). The edge is placed halfway between this read and the last one, and must
//     * still read "detected" on the next loop (so one noisy read can't re-home it). Returns true if it re-homed.
//     */
//    private boolean senseLimit() {
//        int ticks = motor.getCurrentPosition();
//        boolean pressed = isLimitPressed();
//        int step = ticks - prevMotorTicks;
//        if (step != 0) lastMoveDir = Integer.signum(step);

//        boolean rehomed = false;
//        boolean seeking = homeState == HomeState.SEEKING;
//        boolean enabled = canHome() && (TURRET_REHOME_ON_PASS || seeking);

//        if (edgePending) {
//            edgePending = false;
//            if (pressed && enabled) {
//                rehome(pendingEdgeMotorTicks);
//                rehomed = true;
//            }
//        }

//        boolean risingEdge = pressed && !prevPressed && clearSamples >= 2;
//        boolean clockwise = lastMoveDir < 0;
//        boolean slowEnough = seeking || Math.abs(step) / TURRET_TICKS_PER_DEGREE <= TURRET_REHOME_MAX_STEP_DEG;
//        if (enabled && risingEdge && clockwise && slowEnough) {
//            edgePending = true;
//            pendingEdgeMotorTicks = (prevMotorTicks + ticks) / 2.0;
//        }

//        clearSamples = pressed ? 0 : clearSamples + 1;
//        prevPressed = pressed;
//        prevMotorTicks = ticks;
//        return rehomed;
//    }

//    /** Shift the encoder offset so the given motor-tick position reads as the left edge (nearest equivalent angle). */
//    private void rehome(double edgeMotorTicks) {
//        double before = TURRET_START_ANGLE_DEG + (edgeMotorTicks + encoderOffsetTicks) / TURRET_TICKS_PER_DEGREE;
//        // Keep the same number of full turns, so an infinite turret's angle doesn't jump by 360.
//        double edgeAngle = TURRET_LIMIT_ANGLE_DEG + 360.0 * Math.round((before - TURRET_LIMIT_ANGLE_DEG) / 360.0);
//        encoderOffsetTicks = (int) Math.round((edgeAngle - TURRET_START_ANGLE_DEG) * TURRET_TICKS_PER_DEGREE - edgeMotorTicks);
//        double after = TURRET_START_ANGLE_DEG + (edgeMotorTicks + encoderOffsetTicks) / TURRET_TICKS_PER_DEGREE;

//        lastRehomeCorrectionDeg = after - before;
//        rehomeCount++;
//        previousAngleDeg += lastRehomeCorrectionDeg; // keep the D term's velocity continuous
//        targetAngleDeg += lastRehomeCorrectionDeg;
//    }

//    /** One step of start / button homing. */
//    private void runHoming(boolean rehomedThisLoop) {
//        double angle = getAngle();
//        if (homeState == HomeState.SEEKING) {
//            if (rehomedThisLoop) {
//                motor.setPower(0);
//                homeState = HomeState.DONE;
//                homeMessage = String.format("homed (moved %.1f deg)", lastRehomeCorrectionDeg);
//                targetAngleDeg = getAngle();
//                previousAngleDeg = getAngle();
//                lastNanos = System.nanoTime();
//                return;
//            }
//            if (homeLegStartAngle - angle > TURRET_HOME_MAX_SEEK_DEG) {
//                failHoming(String.format("no magnet after %.0f deg clockwise", TURRET_HOME_MAX_SEEK_DEG));
//                return;
//            }
//            setAnglePower(-TURRET_HOME_POWER); // CW = angle down
//            return;
//        }

//        // BACKING_OFF (counter-clockwise, off the magnet)
//        if (isLimitPressed()) {
//            backoffClearedAngle = Double.NaN;
//            if (angle - homeLegStartAngle > TURRET_HOME_MAX_BACKOFF_DEG) {
//                failHoming(String.format("still on the magnet after %.0f deg CCW", TURRET_HOME_MAX_BACKOFF_DEG));
//                return;
//            }
//        } else {
//            if (Double.isNaN(backoffClearedAngle)) backoffClearedAngle = angle;
//            if (angle - backoffClearedAngle >= TURRET_HOME_BACKOFF_DEG) {
//                homeState = HomeState.SEEKING;
//                homeLegStartAngle = angle;
//                homeMessage = "seeking CW";
//                setAnglePower(-TURRET_HOME_POWER);
//                return;
//            }
//        }
//        setAnglePower(TURRET_HOME_BACKOFF_POWER); // CCW = angle up
//    }

//    private void failHoming(String why) {
//        motor.setPower(0);
//        homeState = HomeState.FAILED;
//        homeMessage = "FAILED: " + why;
//    }

//    /** Power in the angle frame: positive = CCW (angle up). Applies TURRET_POWER_SIGN. */
//    private void setAnglePower(double power) {
//        motor.setPower(TURRET_POWER_SIGN * Range.clip(power, -1.0, 1.0));
//    }

    public double getTrim() {
        return trimDeg;
    }

    /** Nudge the aim trim. Call every loop with a signed rate (deg/s) and the loop's dt. */
    public void adjustTrim(double rateDegPerSec, double dtSeconds) {
        trimDeg += rateDegPerSec * dtSeconds;
    }

    // ================= GEOMETRY =================
    /** Turret pivot in field coordinates, accounting for robot heading. */
    private double[] turretWorldPosition(Pose robot) {
        double h = robot.heading();
        double cos = Math.cos(h), sin = Math.sin(h);
        return new double[]{
                robot.x() + TURRET_OFFSET_FORWARD * cos - TURRET_OFFSET_LEFT * sin,
                robot.y() + TURRET_OFFSET_FORWARD * sin + TURRET_OFFSET_LEFT * cos
        };
    }

    public double getDistanceToGoal(Pose robot) {
        double[] t = turretWorldPosition(robot);
        return Math.hypot(goalX - t[0], goalY - t[1]);
    }

    /**
     * Desired turret angle in degrees in the turret convention (0 = robot right, 90 = robot front, CCW positive),
     * plus trim. Trig: the turret's field direction is (heading - 90 + angle), so angle = fieldAngle - heading + 90.
     * The result is not wrapped; aimAtGoal unwraps it to the nearest equivalent of the current angle.
     */
    public double calculateTargetAngle(Pose robot) {
        double[] t = turretWorldPosition(robot);
        double fieldAngle = Math.toDegrees(Math.atan2(goalY - t[1], goalX - t[0]));
        double frontRelative = normalize180(fieldAngle - Math.toDegrees(robot.heading())); // 0 = front
        return frontRelative + TURRET_FRONT_ANGLE_DEG + trimDeg;
    }

    /**
     * Same as {@link #calculateTargetAngle} but aims from where the robot will be when the ball
     * lands, so the shot leads a moving robot. Velocity is in field frame, inches per second.
     */
    public double calculateTargetAngleWithPrediction(Pose robot, double velX, double velY) {
        if (Math.hypot(velX, velY) < MIN_SPEED_FOR_PREDICTION) {
            return calculateTargetAngle(robot);
        }
        double lead = getDistanceToGoal(robot) / PROJECTILE_SPEED_IN_PER_SEC + SYSTEM_DELAY_SECONDS;
        Pose predicted = new Pose(robot.x() + velX * lead, robot.y() + velY * lead, robot.heading());
        return calculateTargetAngle(predicted);
    }

    // ================= CONTROL =================
    /**
     * Call every loop. Checks the magnet first (re-homes on a clockwise pass), then either runs start / button
     * homing if it's active, or aims at the goal.
     */
    public void aimAtGoal(Pose robot, double velX, double velY) {
//        boolean rehomed = senseLimit();
//        if (isHoming()) {
//            runHoming(rehomed);
//            return;
//        }

        double desired = calculateTargetAngleWithPrediction(robot, velX, velY);
        double current = getAngle();

        // Unwrap the desired angle to the nearest equivalent of where the turret already is.
        // This is the whole "infinite turret" trick: never take the long way around.
        targetAngleDeg = current + normalize180(desired - current);
        targetRateDegPerSec = 0;
        update();
    }

    /** Aim at this turret angle (deg, 90 = front, trim is added here), the shortest way. No feedforward. */
    public void aimAtAngle(double desiredDeg) {
        aimAtAngle(desiredDeg, 0);
    }

    /**
     * Teleop (ShotSolver): aim at this turret angle (deg, 90 = front, trim is added here), the shortest way, with the
     * target's speed (deg/s, + = CCW, ShotSolver.getTurretRateDegPerSec()) for the KV feedforward / KD.
     */
    public void aimAtAngle(double desiredDeg, double targetRateDegPerSec) {
        double desired = desiredDeg + trimDeg;
        double current = getAngle();
        targetAngleDeg = current + normalize180(desired - current); // shortest way (infinite turret)
        this.targetRateDegPerSec = targetRateDegPerSec;
        update();
    }

    /** Target minus actual angle (deg). */
    public double getError() {
        return targetAngleDeg - getAngle();
    }

    /** KS + KV + KP + KD loop toward {@code targetAngleDeg} (see the class comment). */
    private void update() {
        double current = getAngle();
        double error = targetAngleDeg - current;
        double rate = targetRateDegPerSec;
        lastNanos = System.nanoTime();

        // Hub-measured velocity (deg/s, + = CCW, same sign as the angle). Much smoother than the angle change per loop.
        double velocity = motor.getVelocity() / TURRET_TICKS_PER_DEGREE;
        double absError = Math.abs(error);
        boolean outside = absError > DEADBAND_DEG;

        // KS direction: along the target's motion (fading in with the target speed), plus toward the target outside the
        // deadband. The toward-target part fades in over KS_RAMP_DEG past the deadband edge, and fades OUT while the
        // turret is already heading in faster than KS_CUTOFF_SPEED, so friction brakes it instead of KS pushing it past
        // the target (that was the oscillate-then-lock).
        double ksTrack = Math.signum(rate) * Range.clip((Math.abs(rate) - TURRET_KS_TRACK_MIN_DEG_PER_SEC)
                / (TURRET_KS_TRACK_FULL_DEG_PER_SEC - TURRET_KS_TRACK_MIN_DEG_PER_SEC), 0.0, 1.0);
        double ksToward = 0.0;
        if (outside) {
            double fade = KS_RAMP_DEG > 0 ? Range.clip((absError - DEADBAND_DEG) / KS_RAMP_DEG, 0.0, 1.0) : 1.0;
            double speedIn = (velocity - rate) * Math.signum(error); // + = closing in on the target
            double cutoff = KS_CUTOFF_SPEED > 0 ? Range.clip(1.0 - speedIn / KS_CUTOFF_SPEED, 0.0, 1.0) : 1.0;
            ksToward = Math.signum(error) * fade * cutoff;
        }
        // 2026-12-04: while the target is moving (robot turning), KS stays ALONG the motion and the toward-target part only
        // fills what's left (1 - |ksTrack|). Before, a turret 1-2 deg AHEAD of a moving target got ksTrack + ksToward = 0:
        // KS (0.34!) switched off, friction braked it, it fell behind, KS came back = a relay oscillation while rotating.
        // Now KP / KD correct the small lead/lag while tracking. Target still: ksTrack = 0, so the same as before.
        // 2026-12-04: the along-the-motion part uses KS_TRACK (measured friction while spinning, 0.162), the toward-target
        // part keeps KS (0.34, breaking it loose). Same split as before, just the right size for each.
        double power = KS_TRACK * ksTrack + KS * (1.0 - Math.abs(ksTrack)) * ksToward
                + KV * rate                                 // feedforward: move with the target
                + (outside ? KP * error : 0.0)              // feedback: close the error (not inside the deadband)
                + KD * (rate - velocity);                   // damping: only the speed DIFFERENCE

        power = Range.clip(power, -TURRET_MAX_POWER, TURRET_MAX_POWER);
        writePower(power);
        lastPower = power;
        lastVelocity = velocity;
        previousAngleDeg = current;
    }

    /**
     * Turret Gain Tuner only (KS / KV modes): this power straight to the motor (angle frame: + = counter-clockwise). The
     * target follows the turret, so the error reads 0 and switching back to aiming doesn't jump.
     */
    public void setRawPower(double power) {
        power = Range.clip(power, -1.0, 1.0);
        writePower(power);
        lastPower = power;
        lastVelocity = motor.getVelocity() / TURRET_TICKS_PER_DEGREE;
        targetAngleDeg = getAngle();
        targetRateDegPerSec = 0;
        previousAngleDeg = targetAngleDeg;
        lastNanos = System.nanoTime();
    }

    /**
     * Tuning: drive to this exact turret angle (deg, 90 = front, NO trim), the nearest equivalent of it (shortest way).
     */
    public void aimAtTurretAngle(double angleDeg) {
        double current = getAngle();
        targetAngleDeg = current + normalize180(angleDeg - current);
        targetRateDegPerSec = 0;
        update();
    }

    /** Last power sent (angle frame: + = counter-clockwise), before the motor sign. */
    public double getLastPower() {
        return lastPower;
    }

    /** Turret speed from the last update (deg/s, + = counter-clockwise). */
    public double getVelocity() {
        return lastVelocity;
    }

    // ================= LOCK (manual fallback) =================
    /** Freeze the turret at the angle it is at right now. Then call {@link #hold()} every loop instead of aimAtGoal. */
    public void lockHere() {
//        cancelHoming();
        targetAngleDeg = getAngle();
        targetRateDegPerSec = 0;
        previousAngleDeg = targetAngleDeg;
        lastNanos = System.nanoTime();
    }

    /** Hold the angle saved by {@link #lockHere()} (stops aiming at the goal). Call every loop while locked. */
    public void hold() {
//        senseLimit(); // keep the edge detection's state current so re-homing still works after unlocking
        targetRateDegPerSec = 0;
        update();
    }

    public double getTargetAngle() {
        return targetAngleDeg;
    }

    /** Target speed used by the last update (deg/s, + = CCW). */
    public double getTargetRate() {
        return targetRateDegPerSec;
    }

    public void stop() {
//        cancelHoming();
        motor.setPower(0); // always sent
        powerCache.reset();
    }

    private static double normalize180(double deg) {
        deg %= 360.0;
        if (deg > 180.0) deg -= 360.0;
        if (deg <= -180.0) deg += 360.0;
        return deg;
    }
}
