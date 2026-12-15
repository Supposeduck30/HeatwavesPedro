package org.firstinspires.ftc.teamcode.biobuzz.teleop;

import com.pedropathing.math.Pose;

/**
 * Everything that differs between the red and blue teleops (Decode had a separate teleop and
 * turret class for each). The poses are BioBuzz field positions.
 *
 * The BioBuzz field is symmetric by a 180 deg rotation about the center (loading zones A5 / F2,
 * gardens on opposite walls), not a mirror. RED is the tuned side; every BLUE pose is the RED one
 * with x -> 144-x, y -> 144-y, heading + 180, same as the blue autos in BioBuzzAutoRoute.
 * Change a RED pose and update its BLUE line to match.
 */
public enum BioBuzzAlliance {

    // GOALS 2026-12-04: one goal point per side of the y = 70 split, switched by the robot's y (autoGoalSplitY = 70),
    // PLUS x zones (re-added later 2026-12-04, see the last lines of each alliance): far left / far right of the field use
    // their own goal points. These apply to everything that aims through ShotSolver (teleop, regression). The field is rotated 180 deg, not mirrored:
    //   RED primary   (y <= 70) = (57.7, 51.9)                      <- measured, the one tuned point
    //   RED secondary (y >  70) = (57.73, 94.3)                     <- measured (was the primary reflected: 57.7, 88.1)
    //   BLUE primary  (y >  70) = RED primary rotated 180 deg (x -> 144 - x, y -> 144 - y)   = (86.3, 92.1)
    //   BLUE secondary(y <= 70) = RED secondary rotated 180 deg                               = (86.27, 49.7)
    // Old (before 2026-12-04): RED 59.47, 65.3 / 59.47, 79.7, BLUE 83.78, 77.494 / 83.78, 62.506, plus x-zone goals:
    //   BLUE x < 54: 93.83, 53.7 / 93.83, 86.3; x > 110: 76.88, 53.7 / 76.88, 86.3
    //   RED  x < 34: 67.12, 57.7 / 67.12, 87.3; x > 90: 50.17, 57.7 / 50.17, 87.3
    //          primary goal    secondary goal   start pose (x, y, heading deg)   park pose (x, y, heading deg)   vel regression A, B, C         start trim   reset pose (gamepad1 triangle)   relocalize pose (gamepad1 dpad up)   shoot far pose (left bumper)   shoot close pose (right bumper)
    // vel regression 2026-12-14 (Regression Test, 4 balls per shot): 0.0274973 d^2 + 4.148464 d + 1889.38257
    //   samples (distance in : velocity ticks/s), keep for future fits:
    //     27.48:2020   33.49:2060   37.8:2100   46.5:2120   53.1:2200   57.97:2220
    //   Desmos:  D = [27.48, 33.49, 37.8, 46.5, 53.1, 57.97]   V = [2020, 2060, 2100, 2120, 2200, 2220]
    //   Old: 2026-12-04 (RegressionTest, x-zone goals) 0.0679384, 0.533787, 1984.46931,
    //   distance clamped below at MIN_REGRESSION_DISTANCE (BioBuzzConfig).
    //   Old: 2026-12-02 0.367879, -30.09651, 2679.07159; before that -0.251195, 36.6639, 177.5342.
    // Start pose = the Solo2 auto start SPOT (BioBuzzAutoSolo2Blue/Red START_X/Y), used by teleop when no auto ran first.
    // Heading = the robot facing UP the field toward its goal (Red 90, Blue 270), NOT the auto's 180 / 0 (that is the
    // robot placed sideways). The heading must match how the robot is set down, or the turret aims off by the difference.
    // (x/y were swapped before 2026-11-24: Red teleop thought it was at the blue start spot.)
    // 2026-12-04 (later): RED's y > 70 points MEASURED separately (no longer reflections of the y <= 70 ones):
    //   middle secondary (57.73, 94.3), x > 83.3 -> (51.93, 93.14), x < 34.3 -> (63.34, 93.34).
    //   BLUE's y <= 70 points = those rotated 180 deg (x -> 144 - x, y -> 144 - y); Red x > 83.3 -> Blue x < 60.7,
    //   Red x < 34.3 -> Blue x > 109.7. BLUE's y > 70 points are unchanged (= RED's y <= 70 points rotated).
    //   Before: every y > 70 / BLUE y <= 70 point was its partner reflected across y = 70 (y -> 140 - y).
    // 2026-12-08: RED y <= 70 points re-measured (middle 57.7, 51.68 / x < 35: 63.31, 51.68 / x > 82.76: 52.47, 51.87),
    //   x bounds 35 / 82.76, and every y > 70 point = its y <= 70 partner flipped across y = 70 (y -> 140 - y, same x).
    //   BLUE = all of those rotated 180 deg (x -> 144 - x, y -> 144 - y): x bounds 144 - 82.76 = 61.24 / 144 - 35 = 109.
    //   Before 2026-12-08: RED primary 57.7, 51.9 / secondary 57.73, 94.3, x < 34.3: 59.5, 51.5 / 63.34, 93.34,
    //   x > 83.3: 56.47, 52.15 / 51.93, 93.14 (BLUE = rotated).
    // 2026-12-09: RED secondary (y > 70) points x + 5 (middle 62.7, x < 35: 68.31, x > 82.76: 57.47). BLUE NOT changed.
    // 2026-12-11: BLUE secondary (y <= 70) points x - 5: middle 81.3, x < 61.24: 86.53, x > 109: 75.69 (= RED secondary rotated). RED NOT changed.
    //   (The 3 Tip v2 auto uses the same points: ShotSolver.AUTO_BLUE_BELOW_SPLIT_X_SHIFT = 0.)
    BLUE(  144 - 57.7, 144 - 51.68,    144 - 57.7 - 5, 144 - (140 - 51.68),    86.7161, 133.9505, 270,     38.8, 31.5, 0,     0.0274973, 4.148464, 1889.38257,   0.0,
            new Pose(144 - 7.49, 144 - 58.16, Math.toRadians(180)),
            new Pose(144 - 7.49, 144 - 58.16, Math.toRadians(180)),
            new Pose(60.35, 7, Math.toRadians(90)),  new Pose(60.35, 137, Math.toRadians(270)),
            70.0, false,
            // x zones: each BLUE point = the RED point of the rotated zone rotated 180 deg (x -> 144 - x, y -> 144 - y).
            // Below y = 70 comes from RED's above-70 point, above y = 70 from RED's below-70 point.
            // Red x > 83.3 -> Blue x < 60.7, Red x < 34.3 -> Blue x > 109.7.
            //    limit        below y=70 goal (x, y)        above y=70 goal (x, y)
            144 - 82.76,  144 - 52.47 - 5, 144 - (140 - 51.87),   144 - 52.47, 144 - 51.87,
            144 - 35.0,   144 - 63.31 - 5, 144 - (140 - 51.68),   144 - 63.31, 144 - 51.68),
    RED( 57.7, 51.68,   57.7 + 5, 140 - 51.68,  54.6158, 7.3815, 90,   144 - 38.8, 144 - 31.5, 180,   0.0274973, 4.148464, 1889.38257,   0.0,
            new Pose(7.49, 58.16, Math.toRadians(0)),
            new Pose(7.49, 58.16, Math.toRadians(0)),
            new Pose(144 - 60.35, 144 - 7, Math.toRadians(270)),  new Pose(144 - 60.35, 144 - 137, Math.toRadians(90)),
            70.0, true,   // same x, each 7 in from its wall (was 59.09, 7 and 61.60, 119.46)
            // x zones 2026-12-04 (measured on RED, below y = 70): x < 34.3 -> (59.5, 51.5), x > 83.3 -> (56.47, 52.15).
            // (measured 62.5 / 53.47, then 62.5 - 3 and 53.47 + 3, 2026-12-04)
            // Above y = 70: MEASURED 2026-12-04 (later): x < 34.3 -> (63.34, 93.34), x > 83.3 -> (51.93, 93.14).
            //    limit   below y=70 goal (x, y)   above y=70 goal (x, y)
            35.0,         63.31, 51.68,            63.31 + 5, 140 - 51.68,
            82.76,        52.47, 51.87,            52.47 + 5, 140 - 51.87);
    public final double primaryGoalX, primaryGoalY;
    public final double secondaryGoalX, secondaryGoalY;
    public final Pose startPose;
    public final Pose parkPose;
    /** gamepad1 triangle snaps the robot to this pose (use against a wall to fix drift). */
    public final Pose resetPose;
    /** gamepad1 dpad up relocalizes the Pedro follower to this pose (drive to this spot, press, and odometry restarts from here). */
    public final Pose relocalizePose;
    /** gamepad1 left bumper (hold) drives to and holds this pose. */
    public final Pose shootFarPose;
    /** gamepad1 right bumper (hold) drives to and holds this pose. */
    public final Pose shootClosePose;
    /** Shooter velocity (ticks/s) = A*d^2 + B*d + C, d = distance to goal in inches. */
    public final double velA, velB, velC;
    /**
     * Teleop picks the goal by the robot's y: above this = secondary goal, at or below = primary goal (gamepad2 circle is
     * ignored). NaN = no automatic choice, circle toggles the goal by hand.
     */
    public final double autoGoalSplitY;
    /** true = the secondary goal is used ABOVE the split y (Red); false = at or BELOW it (Blue). */
    public final boolean secondaryAboveSplit;
    /** Starting turret aim trim in degrees. */
    public final double startTrimDeg;
    /**
     * Teleop: while the robot's x is below lowXLimit, aim at the low x goal instead of the primary/secondary goal.
     * "Below" = used at y <= autoGoalSplitY, "Above" = used at y > autoGoalSplitY.
     */
    public final double lowXLimit, lowXBelowGoalX, lowXBelowGoalY, lowXAboveGoalX, lowXAboveGoalY;
    /** Same, while the robot's x is above highXLimit. */
    public final double highXLimit, highXBelowGoalX, highXBelowGoalY, highXAboveGoalX, highXAboveGoalY;

    BioBuzzAlliance(double primaryGoalX, double primaryGoalY,
                    double secondaryGoalX, double secondaryGoalY,
                    double startX, double startY, double startHeadingDeg,
                    double parkX, double parkY, double parkHeadingDeg,
                    double velA, double velB, double velC,
                    double startTrimDeg,
                    Pose resetPose, Pose relocalizePose, Pose shootFarPose, Pose shootClosePose,
                    double autoGoalSplitY, boolean secondaryAboveSplit,
                    double lowXLimit, double lowXBelowGoalX, double lowXBelowGoalY,
                    double lowXAboveGoalX, double lowXAboveGoalY,
                    double highXLimit, double highXBelowGoalX, double highXBelowGoalY,
                    double highXAboveGoalX, double highXAboveGoalY) {
        this.lowXLimit = lowXLimit;
        this.lowXBelowGoalX = lowXBelowGoalX;
        this.lowXBelowGoalY = lowXBelowGoalY;
        this.lowXAboveGoalX = lowXAboveGoalX;
        this.lowXAboveGoalY = lowXAboveGoalY;
        this.highXLimit = highXLimit;
        this.highXBelowGoalX = highXBelowGoalX;
        this.highXBelowGoalY = highXBelowGoalY;
        this.highXAboveGoalX = highXAboveGoalX;
        this.highXAboveGoalY = highXAboveGoalY;
        this.autoGoalSplitY = autoGoalSplitY;
        this.secondaryAboveSplit = secondaryAboveSplit;
        this.resetPose = resetPose;
        this.relocalizePose = relocalizePose;
        this.shootFarPose = shootFarPose;
        this.shootClosePose = shootClosePose;
        this.primaryGoalX = primaryGoalX;
        this.primaryGoalY = primaryGoalY;
        this.secondaryGoalX = secondaryGoalX;
        this.secondaryGoalY = secondaryGoalY;
        this.startPose = new Pose(startX, startY, Math.toRadians(startHeadingDeg));
        this.parkPose = new Pose(parkX, parkY, Math.toRadians(parkHeadingDeg));
        this.velA = velA;
        this.velB = velB;
        this.velC = velC;
        this.startTrimDeg = startTrimDeg;
    }

    /** Which goal to aim at for a robot at this y: true = secondary. Only meaningful when autoGoalSplitY is not NaN. */
    public boolean useSecondaryGoalAt(double robotY) {
        return secondaryAboveSplit ? robotY > autoGoalSplitY : robotY <= autoGoalSplitY;
    }

    public double shooterVelocity(double distanceInches) {
        double d = Math.max(BioBuzzConfig.MIN_REGRESSION_DISTANCE, distanceInches); // min clamp only, no max
        return velA * d * d + velB * d + velC;
    }
}
