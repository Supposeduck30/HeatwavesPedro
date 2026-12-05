package org.firstinspires.ftc.teamcode.biobuzz.auto;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

/**
 * Pedro Pathing visualizer export for the LM3 2 Tip autos (2026-12-04). The numbers are the RED side, exactly as
 * exported; BLUE is every point (start included) rotated 180 deg about the field center (x -> 144-x, y -> 144-y,
 * heading + 180), same as ThreeTipPaths. Edit RED only. Called LM32TipPaths (not Paths) so it doesn't clash with
 * com.pedropathing.api.Paths.
 *
 * Every path's start heading = the previous path's end heading (user rule 2026-12-04), so the robot never snaps to a
 * new heading at a path change; it turns gradually along the path instead (linear heading). Keep it that way when
 * pasting a new export.
 */
class LM32TipPaths {

    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final boolean blue;

    final Pose start;
    /** The route, in driving order, and a name for each path (telemetry). */
    final Path[] route;
    final String[] names = {
            "intakepreset", "movetoflower1", "shootpreset", "intakeandshootflower1",
            "movetoflower2", "intakeflower2", "shootflower2", "park"
    };

    LM32TipPaths(boolean blue) {
        this.blue = blue;

        // Start: the export's own start pose (NOT BioBuzzAlliance.startPose like the other autos; user 2026-12-04).
        start = pose(55.5095, 7.5095, 180);
        Pose intakepreset                 = pose(9.1963, 7.0624, 180);
        Pose movetoflower1Start           = pose(9.1963, 7.0624, 180);
        Pose movetoflower1                = pose(24.0401, 21.8626, 180);
        Pose shootpresetStart             = pose(24.0401, 21.8626, 180); // was 90: now = movetoflower1's end heading
        Pose shootpreset                  = pose(46.3601, 122.9562, 90);
        Pose shootpresetControl1          = pose(12.912, 80.5056, 0);
        Pose intakeandshootflower1Start   = pose(46.3601, 122.9562, 90);
        // intakeandshootflower1 end y +1.5 (user 2026-12-04, was 127.4793): a little further into flower 1.
        Pose intakeandshootflower1        = pose(46.5858, 128.9793, 90);
        Pose movetoflower2Start           = pose(46.5858, 128.9793, 90);
        // movetoflower2 end x pushed +6 (user 2026-12-04, was 19.7437), so it stops further out before going into
        // flower 2; intakeflower2 starts from the same point.
        // End heading 180 (user 2026-12-04, was 90): it turns during the long drive down and is already facing the
        // flower, so intakeflower2 goes straight in without turning.
        Pose movetoflower2                = pose(25.7437, 47.3721, 180);
        Pose movetoflower2Control1        = pose(25.4392, 99.2978, 0);
        Pose intakeflower2Start           = pose(25.7437, 47.3721, 180); // = movetoflower2's end heading
        Pose intakeflower2                = pose(12.9188, 47.1102, 180);
        Pose shootflower2Start            = pose(12.9188, 47.1102, 180);
        // shootflower2 end x +6 then +2 more (user 2026-12-04, export 32.7695); park starts from the same point.
        Pose shootflower2                 = pose(40.7695, 128.8165, 270);
        Pose parkStart                    = pose(40.7695, 128.8165, 270);
        Pose park                         = pose(13.8323, 123.0143, 270);

        route = new Path[]{
                Paths.line(start, intakepreset).linear(start, intakepreset),
                Paths.line(movetoflower1Start, movetoflower1).linear(movetoflower1Start, movetoflower1),
                Paths.curve(shootpresetStart, shootpresetControl1, shootpreset).linear(shootpresetStart, shootpreset),
                Paths.line(intakeandshootflower1Start, intakeandshootflower1)
                        .linear(intakeandshootflower1Start, intakeandshootflower1),
                Paths.curve(movetoflower2Start, movetoflower2Control1, movetoflower2)
                        .linear(movetoflower2Start, movetoflower2),
                Paths.line(intakeflower2Start, intakeflower2).linear(intakeflower2Start, intakeflower2),
                Paths.line(shootflower2Start, shootflower2).linear(shootflower2Start, shootflower2),
                Paths.line(parkStart, park).linear(parkStart, park)
        };
    }

    /** A RED pose, rotated 180 deg for blue. */
    private Pose pose(double x, double y, double headingDeg) {
        return blue ? poseFactory.of(144 - x, 144 - y, (headingDeg + 180) % 360)
                : poseFactory.of(x, y, headingDeg);
    }
}
