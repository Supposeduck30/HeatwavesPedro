package org.firstinspires.ftc.teamcode.biobuzz.auto;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

/**
 * Pedro Pathing visualizer export for the Seven Seas autos (2026-12-05). The numbers are the RED side, exactly
 * as exported; BLUE is every point (start included) rotated 180 deg about the field center (x -> 144-x, y -> 144-y,
 * heading + 180), same as LM32TipPaths. Edit RED only.
 */
class SevenSeasPaths {

    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final boolean blue;

    final Pose start;
    final Path movetowait;
    final Path movetoshoot;

    SevenSeasPaths(boolean blue) {
        this.blue = blue;

        start = pose(29.805, 134.7744, 270);
        Pose movetowaitEnd    = pose(20.2589, 12.7568, 180);
        Pose movetoshootStart = pose(20.2589, 12.7568, 180);
        Pose movetoshootEnd   = pose(58.3054, 13.0161, 180);

        movetowait  = Paths.line(start, movetowaitEnd).linear(start, movetowaitEnd);
        movetoshoot = Paths.line(movetoshootStart, movetoshootEnd).linear(movetoshootStart, movetoshootEnd);
    }

    /** A RED pose, rotated 180 deg for blue. */
    private Pose pose(double x, double y, double headingDeg) {
        return blue ? poseFactory.of(144 - x, 144 - y, (headingDeg + 180) % 360)
                : poseFactory.of(x, y, headingDeg);
    }
}
