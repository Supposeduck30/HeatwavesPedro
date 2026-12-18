package org.firstinspires.ftc.teamcode.biobuzz.auto;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

/**
 * Paths for the 3 Tip Detect autos, one section per branch, from the LL_*.pp.json files (2026-12-16). The numbers are
 * the RED side; BLUE is every point rotated 180 deg about the field center (x -> 144-x, y -> 144-y, heading + 180),
 * same as ThreeTipV2Paths. Edit RED only.
 *
 * Each path starts where the previous one ends, at the same heading. The recovery branches start where a check ends:
 *   first tip failed  : at checktip1's end
 *   second tip failed : at checktip2's end
 *   both tips failed  : at the end of the first-failed branch's checktipandshootpartnerpreset
 */
class ThreeTipDetectPaths {

    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final boolean blue;

    final Pose start;

    // ---- both tips detected (LL_Tip1_OK_Tip2_OK) ----
    final Path intakepreset, checktip1, shootpreset, intakeandshootflower1, movetopartnerpreset, intakepartnerpreset,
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
        Pose intakepresetEnd          = pose(9.0074, 7.5956, 180);
        Pose checktip1End             = pose(58.8866, 16.3187, 90);
        Pose shootpresetEnd           = pose(58.423, 125.2546, 270);
        Pose flower1End               = pose(46.7136, 125.6833, 90);
        Pose movetopartnerEnd         = pose(46.8874, 117.5651, 180);
        Pose intakepartnerEnd         = pose(9.4966, 132.0473, 180);
        Pose checktip2End             = pose(58.2626, 125.1049, 270);
        Pose shootpartnerEnd          = pose(58.89, 16.32, 90);
        Pose intakeflower2End         = pose(13.645, 45.7965, 180);
        Pose shootflower2End          = pose(58.89, 16.32, 90);
        Pose parkEnd                  = pose(12.6845, 94.0221, 90);

        intakepreset          = line(start, intakepresetEnd);
        checktip1             = line(intakepresetEnd, checktip1End);
        shootpreset           = curve(checktip1End, point(68, 45), point(68, 98), shootpresetEnd);
        intakeandshootflower1 = curve(shootpresetEnd, point(49, 112), flower1End);
        movetopartnerpreset   = line(flower1End, movetopartnerEnd);
        intakepartnerpreset   = curve(movetopartnerEnd, point(39.7245, 130.6843), intakepartnerEnd);
        checktip2             = line(intakepartnerEnd, checktip2End);
        shootpartnerpreset    = curve(checktip2End, point(68, 98), point(68, 45), shootpartnerEnd);
        intakeflower2         = line(shootpartnerEnd, intakeflower2End);
        shootflower2          = line(intakeflower2End, shootflower2End);
        park                  = curve(shootflower2End, point(24, 38), parkEnd);

        // ================= FIRST TIP FAILED =================
        Pose fail1Start               = pose(58.9, 16.32, 90);
        Pose fail1Flower1End          = pose(47.4184, 126.1783, 90);
        Pose fail1MovetopartnerEnd    = pose(47.8377, 117.8236, 180);
        Pose fail1PartnerEnd          = pose(9.5, 132.05, 180);
        Pose fail1CheckEnd            = pose(58.26, 125.1, 270);
        Pose fail1MovetoflowerEnd     = pose(20.5149, 46.8742, 180);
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
        Pose fail2MovetoflowerEnd     = pose(20.51, 46.87, 180);
        Pose fail2IntakeflowerEnd     = pose(13.64, 45.8, 180);
        Pose fail2ShootflowerEnd      = pose(58.89, 16.32, 90);
        Pose fail2ParkEnd             = pose(12.68, 94.02, 90);

        fail2Movetoflower2    = curve(fail2Start, point(22, 108), fail2MovetoflowerEnd);
        fail2Intakeflower2    = line(fail2MovetoflowerEnd, fail2IntakeflowerEnd);
        fail2Shootflower2     = line(fail2IntakeflowerEnd, fail2ShootflowerEnd);
        fail2Park             = curve(fail2ShootflowerEnd, point(24, 38), fail2ParkEnd);

        // ================= BOTH TIPS FAILED =================
        Pose bothStart                = pose(58.26, 125.1, 270);
        Pose bothMoveflowerEnd        = pose(20.51, 46.87, 180);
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
