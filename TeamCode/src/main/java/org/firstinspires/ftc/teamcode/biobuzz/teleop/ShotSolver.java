package org.firstinspires.ftc.teamcode.biobuzz.teleop;

import static org.firstinspires.ftc.teamcode.biobuzz.teleop.BioBuzzConfig.*;

import com.pedropathing.math.Pose;

/**
 * Aim solver (teleop, autos, tests). Every loop it picks the aim point for the robot's zone and works out the turret
 * angle that points the turret pivot straight at it, plus the pivot -> aim point distance for the flywheel regression.
 *
 * No shoot on the move: no velocity lead, no latency, no goal hysteresis / latch (removed 2026-12-09, to be redone).
 *   1) Turret pivot from the pose (TURRET_OFFSET_FORWARD / LEFT).
 *   2) Pick the aim point (primary / secondary / x zone) from the robot position.
 *   3) Turret angle = direction from the pivot to the aim point, relative to the heading. Distance = |aim - pivot|.
 */
public class ShotSolver {

    private final BioBuzzAlliance alliance;

    // ---- zone state ----
    private boolean above;      // robot y above the alliance split
    private int xZone;          // -1 = low x zone, 0 = middle, +1 = high x zone
    private boolean manualSecondary = false; // only used when the alliance has no automatic split (NaN)

    // ---- outputs (read after update) ----
    private double goalX, goalY;           // aim point of the current zone
    private double distance;               // pivot -> aim point (feeds the regression)
    private double turretAngleDeg;         // turret convention (90 = front), WITHOUT trim

    public ShotSolver(BioBuzzAlliance alliance) {
        this.alliance = alliance;
    }

    /** gamepad2 options when the alliance has no automatic goal split. */
    public void toggleManualGoal() {
        manualSecondary = !manualSecondary;
    }

    /**
     * Call every loop.
     * @param pose robot pose (inches, radians)
     */
    public void update(Pose pose) {
        double heading = pose.heading();
        double cos = Math.cos(heading), sin = Math.sin(heading);
        double pivotX = pose.x() + TURRET_OFFSET_FORWARD * cos - TURRET_OFFSET_LEFT * sin;
        double pivotY = pose.y() + TURRET_OFFSET_FORWARD * sin + TURRET_OFFSET_LEFT * cos;

        updateZone(pose.x(), pose.y());
        pickGoal();

        double dx = goalX - pivotX, dy = goalY - pivotY;
        distance = Math.hypot(dx, dy);
        double fieldAngleDeg = Math.toDegrees(Math.atan2(dy, dx));
        turretAngleDeg = normalize180(fieldAngleDeg - Math.toDegrees(heading)) + TURRET_FRONT_ANGLE_DEG;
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

    private void updateZone(double x, double y) {
        above = y > alliance.autoGoalSplitY;  // NaN split = false
        xZone = x < alliance.lowXLimit ? -1 : x > alliance.highXLimit ? 1 : 0;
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
    /** Pivot -> aim point (inches). Feed this to the shooter regression. */
    public double getDistance() { return distance; }
    /** Desired turret angle (deg, 90 = front), trim NOT included (the turret adds it). */
    public double getTurretAngleDeg() { return turretAngleDeg; }
    /**
     * Where the turret ACTUALLY points vs the straight line to the goal point (deg, + = turret is CCW of it),
     * trim not included. Should be ~0 when aimed.
     */
    public static double pointingErrorDeg(Pose pose, double turretAngleDeg, double goalX, double goalY) {
        double h = pose.heading();
        double px = pose.x() + TURRET_OFFSET_FORWARD * Math.cos(h) - TURRET_OFFSET_LEFT * Math.sin(h); // turret pivot
        double py = pose.y() + TURRET_OFFSET_FORWARD * Math.sin(h) + TURRET_OFFSET_LEFT * Math.cos(h);
        double turretField = Math.toDegrees(h) + turretAngleDeg - TURRET_FRONT_ANGLE_DEG;
        double toGoal = Math.toDegrees(Math.atan2(goalY - py, goalX - px));
        return normalize180(turretField - toGoal);
    }

    private static double normalize180(double deg) {
        deg %= 360.0;
        if (deg > 180.0) deg -= 360.0;
        if (deg <= -180.0) deg += 360.0;
        return deg;
    }
}
