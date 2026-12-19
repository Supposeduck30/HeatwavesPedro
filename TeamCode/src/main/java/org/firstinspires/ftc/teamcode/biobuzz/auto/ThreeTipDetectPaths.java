package org.firstinspires.ftc.teamcode.biobuzz.auto;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

/**
 * Paths for the 3 Tip Detect autos, one section per branch, from the LL_*.pp.json files (2026-12-16). The numbers are
 * the RED side; BLUE is every point rotated 180 deg about the field center (x -> 144-x, y -> 144-y, heading + 180),
 * same as ThreeTipV2Paths. Edit RED only.
 *
 * Each path starts where the previous one ends, at the same heading. The recovery branches start where a check ends:
 *   first tip failed  : at checktip1's end
 *   second tip failed : at checktip2's end
 *   both tips failed  : at the end of the first-failed branch's checktipandshootpartnerpreset
 *
 * shootpreset passes the HIVE WALL (x = 45, along about y 53-92; the robot hit it), 2026-12-17: it turns 180 deg, and
 * used to turn over the whole path, so it went past the wall at a diagonal, about 3-4 in wider. Now it turns in the
 * first / last 20% of the path (before / after the wall) and passes the wall square to the field, about 1 in further
 * right than before. Simulated (robot 16.4 x 16 in incl. intake): about 4 in further from the wall than the old path
 * AND about 1 in further from the middle line (x = 72). Only shootpreset is changed.
 */
class ThreeTipDetectPaths {

    /** Crossings: the 180 deg turn is done in the first TURN_END and after TURN_RESUME of the path (path fraction). */
    private static final double TURN_END = 0.2, TURN_RESUME = 0.8;
    /** driveThenTurn: drive straight until DRIVE_END, first 90 deg of the turn until TURN_HALF, the rest by the end. */
    private static final double DRIVE_END = 0.5, TURN_HALF = 0.75;

    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final boolean blue;

    final Pose start;

    // ---- both tips detected (LL_Tip1_OK_Tip2_OK) ----
    final Path intakepreset, checktip1, shootpreset, movetoflower1, intakeandshootflower1, movetopartnerpreset, intakepartnerpreset,
            checktip2, shootpartnerpreset, intakeflower2, shootflower2, park;

    // ---- first tip failed (LL_Tip1_FAIL) ----
    final Path fail1Intakeflower1andshoot, fail1Movetopartnerpreset, fail1Intakepartnerpreset,
            fail1Checktipandshootpartnerpreset, fail1Movetoflower2, fail1Intakeflower2, fail1Shootflower2, fail1Park;

    // ---- second tip failed (LL_Tip1_OK_Tip2_FAIL) ----
    final Path fail2Movetoflower2, fail2Intakeflower2, fail2Shootflower2, fail2Park;

    // ---- both tips failed (LL_Tip1_FAIL_Tip2_FAIL) ----
    final Path bothMoveflower2, bothIntakeflower2, bothShootflower2, bothPark;

    ThreeTipDetectPaths(boolean blue) {
        this.blue = blue;

        // ================= BOTH TIPS DETECTED =================
        start = pose(56, 8, 180);
        Pose intakepresetEnd          = pose(11.5074, 7.5956, 180);     // 2026-12-17: x +1.5, then +1 (was 9.0074)
        Pose checktip1End             = pose(58.8866, 16.3187, 90);
        Pose shootpresetEnd           = pose(58.423, 125.2546, 270);
        double flower1X               = 53.7136;
        // BLUE ONLY 2026-12-18: these raw numbers are changed for blue (flower1 y +1.5 +1.5, movetoflower1 y -1.5), then rotated as usual.
        Pose flower1End               = pose(flower1X, blue ? 134.1833 : 131.1833, 90); // 2026-12-17: x +7, y +4.5; 2026-12-18: y +2, -3, +2 (was 46.7136, 125.6833)
        Pose movetoflower1End         = pose(flower1X, blue ? 115.5 : 117, 90);         // 2026-12-18: same x as flower1End
        Pose movetopartnerEnd         = pose(46.8874, 117.5651, 180);
        Pose intakepartnerEnd         = pose(14.4966, 132.0473, 180);   // 2026-12-17: x +1.5, then +3; 2026-12-18: +2, -1.5 (was 9.4966)
        Pose checktip2End             = pose(58.2626, 125.1049, 270);
        Pose shootpartnerEnd          = pose(58.89, 16.32, 90);
        Pose intakeflower2End         = pose(13.645, 45.7965, 180);
        Pose shootflower2End          = pose(58.89, 16.32, 90);
        Pose parkEnd                  = pose(12.6845, 94.0221, 90);

        intakepreset          = line(start, intakepresetEnd);
        checktip1             = line(intakepresetEnd, checktip1End);
        // Past the hive wall facing 0 deg (turns 90 -> 0 first, 0 -> 270 last). Was curve(.., point(68, 45), point(68, 98), ..)
        shootpreset           = crossing(checktip1End, 0, shootpresetEnd,
                point(68, 42), point(67, 72), point(68, 102));
        // 2026-12-18: drive forward (facing 270) to y = 117 under flower 1, then turn around to 90 (via 180),
        // then a straight line up into flower 1. Was curve(shootpresetEnd, point(49, 112), flower1End).
        movetoflower1         = driveThenTurn(shootpresetEnd, movetoflower1End, 180);
        intakeandshootflower1 = line(movetoflower1End, flower1End);
        movetopartnerpreset   = line(flower1End, movetopartnerEnd);
        intakepartnerpreset   = curve(movetopartnerEnd, point(39.7245, 130.6843), intakepartnerEnd);
        checktip2             = line(intakepartnerEnd, checktip2End);
        shootpartnerpreset    = curve(checktip2End, point(68, 98), point(68, 45), shootpartnerEnd);
        intakeflower2         = line(shootpartnerEnd, intakeflower2End);
        shootflower2          = line(intakeflower2End, shootflower2End);
        park                  = curve(shootflower2End, point(24, 38), parkEnd);

        // ================= FIRST TIP FAILED =================
        Pose fail1Start               = pose(58.9, 16.32, 90);
        Pose fail1Flower1End          = pose(54.4184, 132.6783, 90);    // 2026-12-17: x +7, y +4.5; 2026-12-18: y +2 (was 47.4184, 126.1783)
        Pose fail1MovetopartnerEnd    = pose(47.8377, 117.8236, 180);
        Pose fail1PartnerEnd          = pose(14.5, 132.05, 180);        // 2026-12-17: x +1.5, then +3; 2026-12-18: +2, -1.5 (was 9.5)
        Pose fail1CheckEnd            = pose(58.26, 125.1, 270);
        Pose fail1MovetoflowerEnd     = pose(23.5149, 46.8742, 180);    // 2026-12-17: x +3 (was 20.5149)
        Pose fail1IntakeflowerEnd     = pose(13.64, 45.8, 180);
        Pose fail1ShootflowerEnd      = pose(58.89, 16.32, 90);
        Pose fail1ParkEnd             = pose(12.68, 94.02, 90);

        fail1Intakeflower1andshoot        = curve(fail1Start, point(68, 45), point(70, 100), fail1Flower1End);
        fail1Movetopartnerpreset          = line(fail1Flower1End, fail1MovetopartnerEnd);
        fail1Intakepartnerpreset          = curve(fail1MovetopartnerEnd, point(39.72, 130.68), fail1PartnerEnd);
        fail1Checktipandshootpartnerpreset = line(fail1PartnerEnd, fail1CheckEnd);
        fail1Movetoflower2                = curve(fail1CheckEnd, point(22, 108), fail1MovetoflowerEnd);
        fail1Intakeflower2                = line(fail1MovetoflowerEnd, fail1IntakeflowerEnd);
        fail1Shootflower2                 = line(fail1IntakeflowerEnd, fail1ShootflowerEnd);
        fail1Park                         = curve(fail1ShootflowerEnd, point(24, 38), fail1ParkEnd);

        // ================= SECOND TIP FAILED =================
        Pose fail2Start               = pose(58.26, 125.1, 270);
        Pose fail2MovetoflowerEnd     = pose(23.51, 46.87, 180);        // 2026-12-17: x +3 (was 20.51)
        Pose fail2IntakeflowerEnd     = pose(13.64, 45.8, 180);
        Pose fail2ShootflowerEnd      = pose(58.89, 16.32, 90);
        Pose fail2ParkEnd             = pose(12.68, 94.02, 90);

        fail2Movetoflower2    = curve(fail2Start, point(22, 108), fail2MovetoflowerEnd);
        fail2Intakeflower2    = line(fail2MovetoflowerEnd, fail2IntakeflowerEnd);
        fail2Shootflower2     = line(fail2IntakeflowerEnd, fail2ShootflowerEnd);
        fail2Park             = curve(fail2ShootflowerEnd, point(24, 38), fail2ParkEnd);

        // ================= BOTH TIPS FAILED =================
        Pose bothStart                = pose(58.26, 125.1, 270);
        Pose bothMoveflowerEnd        = pose(23.51, 46.87, 180);        // 2026-12-17: x +3 (was 20.51)
        Pose bothIntakeflowerEnd      = pose(13.64, 45.8, 180);
        Pose bothShootflowerEnd       = pose(58.26, 125.1, 0);
        Pose bothParkEnd              = pose(12.8019, 91.8504, 180);

        bothMoveflower2       = curve(bothStart, point(22, 108), bothMoveflowerEnd);
        bothIntakeflower2     = line(bothMoveflowerEnd, bothIntakeflowerEnd);
        bothShootflower2      = curve(bothIntakeflowerEnd, point(22, 108), bothShootflowerEnd);
        bothPark              = line(bothShootflowerEnd, bothParkEnd);
    }

    /** Heading goes linearly from the start pose's to the end pose's. */
    private static Path line(Pose from, Pose to) {
        return Paths.line(from, to).linear(from, to);
    }

    private static Path curve(Pose from, Pose control, Pose to) {
        return Paths.curve(from, control, to).linear(from, to);
    }

    private static Path curve(Pose from, Pose control1, Pose control2, Pose to) {
        return Paths.curve(from, control1, control2, to).linear(from, to);
    }

    /**
     * A crossing under the hive: turn from the start heading to midHeadingDeg (RED) in the first TURN_END of the path,
     * drive straight at that heading, then turn to the end heading after TURN_RESUME. Each turn is 90 deg, so the
     * direction is never ambiguous.
     */
    private Path crossing(Pose from, double midHeadingDeg, Pose to, Pose c1, Pose c2, Pose c3) {
        double mid = Math.toRadians(blue ? (midHeadingDeg + 180) % 360 : midHeadingDeg);
        return Paths.curve(from, c1, c2, c3, to).heading(Interpolator.piecewise()
                .until(TURN_END, Interpolator.linear(from.heading(), mid))
                .until(TURN_RESUME, Interpolator.constant(mid))
                .until(1.0, Interpolator.linear(mid, to.heading())));
    }

    /**
     * Straight line: hold the start heading while driving (first DRIVE_END of the path), then turn to the end heading
     * through viaHeadingDeg (RED). Two 90 deg turns, so a 180 deg turn-around always goes the same way.
     */
    private Path driveThenTurn(Pose from, Pose to, double viaHeadingDeg) {
        double via = Math.toRadians(blue ? (viaHeadingDeg + 180) % 360 : viaHeadingDeg);
        return Paths.line(from, to).heading(Interpolator.piecewise()
                .until(DRIVE_END, Interpolator.constant(from.heading()))
                .until(TURN_HALF, Interpolator.linear(from.heading(), via))
                .until(1.0, Interpolator.linear(via, to.heading())));
    }

    /** A control point (its heading is not used). */
    private Pose point(double x, double y) {
        return pose(x, y, 0);
    }

    /** A RED pose, rotated 180 deg for blue. */
    private Pose pose(double x, double y, double headingDeg) {
        return blue ? poseFactory.of(144 - x, 144 - y, (headingDeg + 180) % 360)
                : poseFactory.of(x, y, headingDeg);
    }
}
