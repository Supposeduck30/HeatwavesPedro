package org.firstinspires.ftc.teamcode.biobuzz.teleop;

import static org.firstinspires.ftc.teamcode.biobuzz.teleop.BioBuzzConfig.*;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;

/**
 * Shoot-on-the-move solver (teleop). Every loop it works out where to point the turret, how fast the turret has to be
 * turning to stay on target, and which distance to feed the flywheel regression.
 *
 * The ball keeps the robot's velocity when it leaves the shooter, so while moving we aim at a VIRTUAL goal: the real
 * aim point shifted back by (robot velocity x flight time). Steps:
 *   1) Release position P_r = pose + velocity * SOTM_LATENCY_SEC (where the robot is when the ball actually leaves),
 *      release heading = heading + rawOmega * HEADING_LEAD_SEC, applied even with SOTM off (latency of the heading ->
 *      turret chain; without it the turret is dragged along with the robot while it rotates).
 *   2) Pick the aim point (primary / secondary / x zone) from P_r, the REAL position, never the virtual one.
 *      With hysteresis (SOTM_GOAL_HYSTERESIS_IN) and frozen while shooting (SOTM_LATCH_GOAL_WHILE_SHOOTING), so a
 *      volley never swaps aim points halfway.
 *   3) Virtual goal G' = G - v * t, where t = flight time to G' (iterated 3x, it converges fast).
 *   4) Turret angle = direction from the turret pivot (at P_r) to G', relative to the release heading.
 *      Flywheel distance = |G' - pivot|, so driving at the goal shoots softer and driving away shoots harder.
 *
 * SOTM_ON (Panels, starts at BioBuzzConfig.SHOOT_ON_MOVE) = false: no latency, no lead, no hysteresis, no latch: the same aim point and distance as before.
 * The turret feedforward rate (how fast the target angle is moving, getTurretRateDegPerSec) is computed either way, from
 * the RAW (unsmoothed) velocity: the turret's KV / KD use it (BioBuzzTurret.aimAtAngle(angle, rate)).
 *
 * PANELS (Configurables -> "ShotSolver"): SOTM_ON and HEADING_LEAD_SEC can be changed live while the teleop runs
 * (the turret's gains are tuned in "Turret Gain Tuner"). Panels changes are lost when the robot
 * restarts: copy the values you like into BioBuzzConfig.
 */
@Configurable
public class ShotSolver {

    // ================= EDITABLE IN PANELS =================
    /** Shoot on the move on / off, live. Off = the turret points straight at the goal point (use it to check aiming). */
    public static boolean SOTM_ON = BioBuzzConfig.SHOOT_ON_MOVE;
    /**
     * Robot TURNING lead (s): aim for the heading this far ahead, ALWAYS (SOTM on or off), from the RAW turn rate.
     * Covers the delay between reading the heading and the turret actually being there (loop time + Pinpoint read + motor
     * response). 2026-12-04: tried 0.03 -> the turret overshot the hive OPPOSITE to the robot's spin (worse), so back to 0.
     * TUNE live: spin in place, watch the barrel vs the hive: ends up past it the SAME way the robot spins = raise;
     * past it the OPPOSITE way = lower (0 = no lead).
     */
    public static double HEADING_LEAD_SEC = 0.0;
    // ======================================================

    private final BioBuzzAlliance alliance;

    // ---- zone state ----
    private boolean zoneInit = false;
    private boolean above;      // robot y above the alliance split
    private int xZone;          // -1 = low x zone, 0 = middle, +1 = high x zone
    private boolean manualSecondary = false; // only used when the alliance has no automatic split (NaN)

    // ---- smoothed velocity (field frame, in/s and rad/s) ----
    private double vx, vy, omega;
    private boolean velInit = false;

    // ---- outputs (read after update) ----
    private double goalX, goalY;           // real aim point of the current zone
    private double aimX, aimY;             // virtual aim point (= goal when not leading)
    private double pivotX, pivotY;         // turret pivot at release
    private double releaseHeading;         // radians
    private double distance;               // pivot -> virtual aim point (feeds the regression)
    private double flightTime;             // s
    private double turretAngleDeg;         // turret convention (90 = front), WITHOUT trim
    private double turretRateDegPerSec;    // how fast turretAngleDeg is moving (deg/s, + = CCW)

    public ShotSolver(BioBuzzAlliance alliance) {
        this.alliance = alliance;
    }

    /** gamepad2 options when the alliance has no automatic goal split. */
    public void toggleManualGoal() {
        manualSecondary = !manualSecondary;
    }

    /**
     * Call every loop.
     * @param pose      robot pose (inches, radians)
     * @param rawVx     field-frame velocity x (in/s), from follower.velocity()
     * @param rawVy     field-frame velocity y (in/s)
     * @param rawOmega  heading rate (rad/s, CCW +)
     * @param shooting  true while the shoot trigger is held (freezes the zone if SOTM_LATCH_GOAL_WHILE_SHOOTING)
     */
    public void update(Pose pose, double rawVx, double rawVy, double rawOmega, boolean shooting) {
        // Light smoothing of the Pinpoint velocity (SOTM_VEL_SMOOTHING = weight of the newest reading).
        if (!velInit) {
            vx = rawVx; vy = rawVy; omega = rawOmega;
            velInit = true;
        } else {
            double a = SOTM_VEL_SMOOTHING;
            vx += a * (rawVx - vx);
            vy += a * (rawVy - vy);
            omega += a * (rawOmega - omega);
        }

        boolean sotm = SOTM_ON;
        double latency = sotm ? SOTM_LATENCY_SEC : 0.0;

        // 1) Release position / heading
        double rx = pose.x() + vx * latency;
        double ry = pose.y() + vy * latency;
        releaseHeading = pose.heading() + rawOmega * HEADING_LEAD_SEC; // always (rotation-only error), raw = no extra lag
        double cos = Math.cos(releaseHeading), sin = Math.sin(releaseHeading);
        pivotX = rx + TURRET_OFFSET_FORWARD * cos - TURRET_OFFSET_LEFT * sin;
        pivotY = ry + TURRET_OFFSET_FORWARD * sin + TURRET_OFFSET_LEFT * cos;

        // 2) Zone / aim point from the REAL release position
        boolean latched = sotm && SOTM_LATCH_GOAL_WHILE_SHOOTING && shooting && zoneInit;
        if (!latched) updateZone(rx, ry, sotm ? SOTM_GOAL_HYSTERESIS_IN : 0.0);
        pickGoal();

        // 3) Virtual goal: G' = G - v * t(|G' - pivot|)
        aimX = goalX;
        aimY = goalY;
        flightTime = 0;
        if (sotm) {
            for (int i = 0; i < 3; i++) {
                double d = Math.hypot(aimX - pivotX, aimY - pivotY);
                flightTime = flightTime(d);
                aimX = goalX - vx * flightTime;
                aimY = goalY - vy * flightTime;
            }
        }

        // 4) Turret angle, distance, feedforward rate
        double dx = aimX - pivotX, dy = aimY - pivotY;
        distance = Math.hypot(dx, dy);
        double fieldAngleDeg = Math.toDegrees(Math.atan2(dy, dx));
        turretAngleDeg = normalize180(fieldAngleDeg - Math.toDegrees(releaseHeading)) + TURRET_FRONT_ANGLE_DEG;
        // 2026-12-04: the turret feedforward uses the RAW Pinpoint velocity, NOT the smoothed one. The smoothing (which ran
        // even with SOTM off) kept the target speed alive for ~4-5 loops after the robot stopped turning, so the turret
        // coasted past the goal. The smoothed velocity is still used for the SOTM lead above.
        turretRateDegPerSec = turretRateDegPerSec(releaseHeading, pivotX, pivotY, rawVx, rawVy, rawOmega, aimX, aimY);
    }

    /**
     * Turret angle (deg, 90 = front, no trim) that points the turret pivot at the field point (x, y).
     */
    public static double turretAngleToPoint(Pose pose, double x, double y) {
        double h = pose.heading();
        double px = pose.x() + TURRET_OFFSET_FORWARD * Math.cos(h) - TURRET_OFFSET_LEFT * Math.sin(h);
        double py = pose.y() + TURRET_OFFSET_FORWARD * Math.sin(h) + TURRET_OFFSET_LEFT * Math.cos(h);
        double fieldAngleDeg = Math.toDegrees(Math.atan2(y - py, x - px));
        return normalize180(fieldAngleDeg - Math.toDegrees(h)) + TURRET_FRONT_ANGLE_DEG;
    }

    /** {@link #turretRateDegPerSec(double, double, double, double, double, double, double, double)} from a robot pose. */
    public static double turretRateDegPerSec(Pose pose, double vx, double vy, double omega, double aimX, double aimY) {
        double h = pose.heading();
        double px = pose.x() + TURRET_OFFSET_FORWARD * Math.cos(h) - TURRET_OFFSET_LEFT * Math.sin(h);
        double py = pose.y() + TURRET_OFFSET_FORWARD * Math.sin(h) + TURRET_OFFSET_LEFT * Math.cos(h);
        return turretRateDegPerSec(h, px, py, vx, vy, omega, aimX, aimY);
    }

    /**
     * How fast the turret angle has to change (deg/s, + = CCW) to stay on a FIXED aim point while the robot moves:
     * the direction to the aim point turns as the pivot moves past it, minus the robot's own turning.
     * @param heading robot heading (rad), (pivotX, pivotY) turret pivot (in), (vx, vy) robot velocity (in/s, field),
     *                omega robot turn rate (rad/s, CCW +), (aimX, aimY) aim point (in)
     */
    public static double turretRateDegPerSec(double heading, double pivotX, double pivotY, double vx, double vy,
                                             double omega, double aimX, double aimY) {
        double cos = Math.cos(heading), sin = Math.sin(heading);
        // Pivot velocity = robot velocity + omega x (pivot offset rotated into the field)
        double vpx = vx - omega * (TURRET_OFFSET_FORWARD * sin + TURRET_OFFSET_LEFT * cos);
        double vpy = vy + omega * (TURRET_OFFSET_FORWARD * cos - TURRET_OFFSET_LEFT * sin);
        double dx = aimX - pivotX, dy = aimY - pivotY;
        double r2 = dx * dx + dy * dy;
        double fieldRate = r2 > 1.0 ? (dy * vpx - dx * vpy) / r2 : 0.0; // d/dt atan2(dy, dx), rad/s
        return Math.toDegrees(fieldRate - omega);
    }

    /** Flight time (s) for a shot of this distance (inches). Placeholder line until measured. */
    public static double flightTime(double distanceInches) {
        return SOTM_TOF_SCALE * (SOTM_TOF_INTERCEPT_SEC + SOTM_TOF_SEC_PER_INCH * distanceInches);
    }

    /** Hysteresis: each boundary is moved h inches AWAY from the robot's current side, so it has to cross further. */
    private void updateZone(double x, double y, double h) {
        if (!zoneInit) {
            above = y > alliance.autoGoalSplitY;  // NaN split = false, same as before
            xZone = x < alliance.lowXLimit ? -1 : x > alliance.highXLimit ? 1 : 0;
            zoneInit = true;
            return;
        }
        double splitT = alliance.autoGoalSplitY + (above ? -h : h);
        above = y > splitT;
        double lowT = alliance.lowXLimit + (xZone == -1 ? h : -h);
        double highT = alliance.highXLimit + (xZone == 1 ? -h : h);
        xZone = x < lowT ? -1 : x > highT ? 1 : 0;
    }

    /** Same rules as BioBuzzTurret.setSecondaryGoal + applyXZoneGoal. */
    private void pickGoal() {
        if (xZone == -1) {
            goalX = above ? alliance.lowXAboveGoalX : alliance.lowXBelowGoalX;
            goalY = above ? alliance.lowXAboveGoalY : alliance.lowXBelowGoalY;
        } else if (xZone == 1) {
            goalX = above ? alliance.highXAboveGoalX : alliance.highXBelowGoalX;
            goalY = above ? alliance.highXAboveGoalY : alliance.highXBelowGoalY;
        } else {
            boolean secondary = isSecondary();
            goalX = secondary ? alliance.secondaryGoalX : alliance.primaryGoalX;
            goalY = secondary ? alliance.secondaryGoalY : alliance.primaryGoalY;
        }
    }

    /** true = the secondary goal (middle x zone). */
    public boolean isSecondary() {
        if (Double.isNaN(alliance.autoGoalSplitY)) return manualSecondary;
        return above == alliance.secondaryAboveSplit;
    }

    /** "LOW X ZONE" / "HIGH X ZONE" / "SECONDARY" / "PRIMARY". */
    public String zoneName() {
        return xZone == -1 ? "LOW X ZONE" : xZone == 1 ? "HIGH X ZONE" : isSecondary() ? "SECONDARY" : "PRIMARY";
    }

    public double getGoalX() { return goalX; }
    public double getGoalY() { return goalY; }
    public double getAimX() { return aimX; }
    public double getAimY() { return aimY; }
    /** Pivot -> virtual aim point (inches). Feed this to the shooter regression. */
    public double getDistance() { return distance; }
    public double getFlightTime() { return flightTime; }
    /** How far the aim point was shifted for the robot's motion (inches). */
    public double getLeadInches() { return Math.hypot(aimX - goalX, aimY - goalY); }
    /** Desired turret angle (deg, 90 = front), trim NOT included (the turret adds it). */
    public double getTurretAngleDeg() { return turretAngleDeg; }
    /** How fast getTurretAngleDeg() is moving (deg/s, + = CCW): pass it to BioBuzzTurret.aimAtAngle(angle, rate). */
    public double getTurretRateDegPerSec() { return turretRateDegPerSec; }
    /**
     * Where the turret ACTUALLY points vs the straight line to the real goal point (deg, + = turret is CCW of it),
     * trim not included. With SOTM off and the robot still this should be ~0; while moving with SOTM on it is the lead.
     */
    public static double pointingErrorDeg(Pose pose, double turretAngleDeg, double goalX, double goalY) {
        double h = pose.heading();
        double px = pose.x() + TURRET_OFFSET_FORWARD * Math.cos(h) - TURRET_OFFSET_LEFT * Math.sin(h); // turret pivot
        double py = pose.y() + TURRET_OFFSET_FORWARD * Math.sin(h) + TURRET_OFFSET_LEFT * Math.cos(h);
        double turretField = Math.toDegrees(h) + turretAngleDeg - TURRET_FRONT_ANGLE_DEG;
        double toGoal = Math.toDegrees(Math.atan2(goalY - py, goalX - px));
        return normalize180(turretField - toGoal);
    }
    public double getVx() { return vx; }
    public double getVy() { return vy; }
    public double getOmega() { return omega; }

    private static double normalize180(double deg) {
        deg %= 360.0;
        if (deg > 180.0) deg -= 360.0;
        if (deg <= -180.0) deg += 360.0;
        return deg;
    }
}
