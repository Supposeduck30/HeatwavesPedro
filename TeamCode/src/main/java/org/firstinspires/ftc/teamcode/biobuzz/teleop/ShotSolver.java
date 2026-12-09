package org.firstinspires.ftc.teamcode.biobuzz.teleop;

import static org.firstinspires.ftc.teamcode.biobuzz.teleop.BioBuzzConfig.*;

import com.pedropathing.math.Pose;

/**
 * Every loop: picks the goal point for where the robot is, then works out the turret angle that points at it and the
 * distance to feed the flywheel regression.
 */
public class ShotSolver {

    private final BioBuzzAlliance alliance;

    private boolean above;      // robot y above the alliance split
    private int xZone;          // -1 = low x zone, 0 = middle, +1 = high x zone
    private boolean manualSecondary = false; // only used when the alliance has no automatic split (NaN)

    private double goalX, goalY;
    private double distance;
    private double turretAngleDeg;

    public ShotSolver(BioBuzzAlliance alliance) {
        this.alliance = alliance;
    }

    /** gamepad2 options when the alliance has no automatic goal split. */
    public void toggleManualGoal() {
        manualSecondary = !manualSecondary;
    }

    /** Call every loop with the robot pose (inches, radians). */
    public void update(Pose pose) {
        above = pose.y() > alliance.autoGoalSplitY;
        xZone = pose.x() < alliance.lowXLimit ? -1 : pose.x() > alliance.highXLimit ? 1 : 0;
        pickGoal();

        double h = pose.heading();
        double px = pose.x() + TURRET_OFFSET_FORWARD * Math.cos(h) - TURRET_OFFSET_LEFT * Math.sin(h); // turret pivot
        double py = pose.y() + TURRET_OFFSET_FORWARD * Math.sin(h) + TURRET_OFFSET_LEFT * Math.cos(h);
        distance = Math.hypot(goalX - px, goalY - py);
        double fieldAngleDeg = Math.toDegrees(Math.atan2(goalY - py, goalX - px));
        turretAngleDeg = normalize180(fieldAngleDeg - Math.toDegrees(h)) + TURRET_FRONT_ANGLE_DEG;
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
    /** Turret pivot -> goal (inches). Feed this to the shooter regression. */
    public double getDistance() { return distance; }
    /** Desired turret angle (deg, 90 = front), trim NOT included (the turret adds it). */
    public double getTurretAngleDeg() { return turretAngleDeg; }

    private static double normalize180(double deg) {
        deg %= 360.0;
        if (deg > 180.0) deg -= 360.0;
        if (deg <= -180.0) deg += 360.0;
        return deg;
    }
}
