package org.firstinspires.ftc.teamcode.biobuzz.auto;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

/**
 * Pedro Pathing visualizer export for the 3 Tip v2 autos (2026-12-10). The numbers are the RED side, exactly as
 * exported; BLUE is every point (start included) rotated 180 deg about the field center (x -> 144-x, y -> 144-y,
 * heading + 180), same as LM32TipPaths. Edit RED only.
 *
 * Every path's start heading = the previous path's end heading, so the robot never snaps to a new heading at a path
 * change. Keep it that way when pasting a new export.
 */
class ThreeTipV2Paths {

    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final boolean blue;

    final Pose start;
    /** The route, in driving order, and a name for each path (telemetry). */
    final Path[] route;
    final String[] names = {
            "intakepreset", "shootpreset", "intakeandshootflower1", "intakepartnerpreload",
            "shootpartnerpreload", "intakeflower2", "shootflower2", "park"
    };

    ThreeTipV2Paths(boolean blue) {
        this.blue = blue;

        // Start: the export's own start pose (like LM32TipPaths, NOT BioBuzzAlliance.startPose).
        start = pose(54.6512, 6.9, 180);
        Pose intakepreset                         = pose(9.1963, 7.0624, 180);
        Pose shootpresetStart                     = pose(9.1963, 7.0624, 180);
        // shootpreset + intakeandshootflower1 x +6 (user 2026-12-10, export 46.3601 / 46.5858); the next path starts
        // from the same points. intakeandshootflower1 y = 128.4793 (user 2026-12-11, was 127.4793).
        Pose shootpreset                          = pose(52.3601, 122.9562, 90);
        Pose shootpresetControl1                  = pose(23.86, 71.966, 0);
        Pose intakeandshootflower1Start           = pose(52.3601, 122.9562, 90);
        Pose intakeandshootflower1                = pose(52.5858, 128.4793, 90);
        Pose intakepartnerpreload                 = pose(9.8857, 71.7538, 180);
        Pose intakepartnerpreloadControl1         = pose(46.586, 78.195, 0);
        Pose intakepartnerpreloadControl2         = pose(16.091, 134.902, 0);
        Pose intakepartnerpreloadControl3         = pose(36.195, 71.754, 0);
        Pose intakepartnerpreloadControl4         = pose(31.743, 71.754, 0);
        Pose intakepartnerpreloadSegment1Heading  = pose(9.8857, 71.7538, 90);
        Pose intakepartnerpreloadSegment2Start    = pose(9.8857, 71.7538, 90);
        Pose intakepartnerpreloadSegment2End      = pose(9.8857, 71.7538, 180);
        Pose intakepartnerpreloadSegment3Heading  = pose(9.8857, 71.7538, 180);
        Pose shootpartnerpreloadStart             = pose(9.8857, 71.7538, 180);
        Pose shootpartnerpreload                  = pose(33.7259, 10.547, 90);
        Pose shootpartnerpreloadControl1          = pose(22.378, 39.681, 0);
        // intakeflower2 x -1 (user 2026-12-10, export 15.3533), then x = 13.3533 (user 2026-12-11). shootflower2 starts here.
        Pose intakeflower2                        = pose(13.3533, 46.9443, 180);
        Pose intakeflower2Control1                = pose(33.713, 51.382, 0);
        Pose intakeflower2Control2                = pose(21.325, 46.944, 0);
        Pose intakeflower2Segment1Start           = pose(13.3533, 46.9443, 90);
        Pose intakeflower2Segment1End             = pose(13.3533, 46.9443, 180);
        Pose intakeflower2Segment2Heading         = pose(13.3533, 46.9443, 180);
        Pose shootflower2                         = pose(33.73, 10.55, 90);
        Pose shootflower2Control1                 = pose(21.325, 46.944, 0);
        Pose shootflower2Control2                 = pose(33.713, 51.382, 0);
        Pose shootflower2Segment1Heading          = pose(33.73, 10.55, 180);
        Pose shootflower2Segment2Start            = pose(33.73, 10.55, 180);
        Pose shootflower2Segment2End              = pose(33.73, 10.55, 90);
        Pose parkStart                            = pose(33.73, 10.55, 90);
        Pose park                                 = pose(11.8343, 99.5226, 90);
        Pose parkControl1                         = pose(24.501, 50.885, 0);

        route = new Path[]{
                Paths.line(start, intakepreset).linear(start, intakepreset),
                Paths.curve(shootpresetStart, shootpresetControl1, shootpreset).linear(shootpresetStart, shootpreset),
                Paths.line(intakeandshootflower1Start, intakeandshootflower1)
                        .linear(intakeandshootflower1Start, intakeandshootflower1),
                Paths.curve(intakeandshootflower1, intakepartnerpreloadControl1, intakepartnerpreloadControl2,
                        intakepartnerpreloadControl3, intakepartnerpreloadControl4, intakepartnerpreload)
                        .heading(Interpolator.piecewise()
                                .until(0.0797, Interpolator.constant(intakepartnerpreloadSegment1Heading))
                                .until(0.8937, Interpolator.linear(intakepartnerpreloadSegment2Start,
                                        intakepartnerpreloadSegment2End))
                                .until(1, Interpolator.constant(intakepartnerpreloadSegment3Heading))),
                Paths.curve(shootpartnerpreloadStart, shootpartnerpreloadControl1, shootpartnerpreload)
                        .linear(shootpartnerpreloadStart, shootpartnerpreload),
                Paths.curve(shootpartnerpreload, intakeflower2Control1, intakeflower2Control2, intakeflower2)
                        .heading(Interpolator.piecewise()
                                .until(0.8727, Interpolator.linear(intakeflower2Segment1Start, intakeflower2Segment1End))
                                .until(1, Interpolator.constant(intakeflower2Segment2Heading))),
                Paths.curve(intakeflower2, shootflower2Control1, shootflower2Control2, shootflower2)
                        .heading(Interpolator.piecewise()
                                .until(0.1273, Interpolator.constant(shootflower2Segment1Heading))
                                .until(1, Interpolator.linear(shootflower2Segment2Start, shootflower2Segment2End))),
                Paths.curve(parkStart, parkControl1, park).linear(parkStart, park)
        };
    }

    /** A RED pose, rotated 180 deg for blue. */
    private Pose pose(double x, double y, double headingDeg) {
        return blue ? poseFactory.of(144 - x, 144 - y, (headingDeg + 180) % 360)
                : poseFactory.of(x, y, headingDeg);
    }
}
