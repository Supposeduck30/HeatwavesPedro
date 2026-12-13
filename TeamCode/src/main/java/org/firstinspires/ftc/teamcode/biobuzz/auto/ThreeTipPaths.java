package org.firstinspires.ftc.teamcode.biobuzz.auto;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.biobuzz.teleop.BioBuzzAlliance;

/**
 * Pedro Pathing visualizer export for the 3 Tip autos. The numbers are the RED side; BLUE is every point rotated
 * 180 deg about the field center (x -> 144-x, y -> 144-y, heading + 180), except the start pose. Edit RED only.
 */
class ThreeTipPaths {

    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final boolean blue;

    final Pose start;
    /** The route, in driving order, and a name for each path (telemetry). */
    final Path[] route;
    final String[] names = {
            "shootOnMoveToIntakeFlower", "moveToNextIntakePosition", "intakeFromRobot", "path4",
            "intakeFromGardenShoot", "intakeFromFlower", "flowerToShootPosition", "park"
    };

    ThreeTipPaths(boolean blue) {
        this.blue = blue;

        // Same start pose as the teleop (and the same spot as the Solo2 autos): not rotated, it comes from BioBuzzAlliance.
        start = (blue ? BioBuzzAlliance.BLUE : BioBuzzAlliance.RED).startPose;
        Pose shootOnMoveToIntakeFlower         = pose(47.0192, 128.7321, 90);
        Pose shootOnMoveToIntakeFlowerControl1 = pose(68.6447, 17.1395, 0);
        Pose shootOnMoveToIntakeFlowerControl2 = pose(64.4005, 114.6767, 0);
        Pose moveToNextIntakePosition          = pose(28.9755, 69.9866, 180);
        Pose moveToNextIntakePositionControl1  = pose(28.6682, 107.3284, 0);
        Pose intakeFromRobot                   = pose(8.5481, 69.9155, 180);
        Pose point4Start                       = pose(8.5481, 69.9155, 270); // same spot, heading 270 (export)
        Pose point4                            = pose(30.6398, 125.5017, 270);
        Pose point4Control1                    = pose(16.1147, 129.6024, 0);
        Pose intakeFromGardenShoot             = pose(11.3547, 9.8194, 270);
        Pose intakeFromGardenShootControl1     = pose(32.3974, 79.8662, 0);
        Pose intakeFromFlower                  = pose(12.5287, 46.911, 180);
        Pose intakeFromFlowerControl1          = pose(45.6193, 49.2954, 0);
        Pose flowerToShootPosition             = pose(35.1119, 12.0436, 180);
        Pose park                              = pose(14.4178, 92.2932, 180);

        route = new Path[]{
                Paths.curve(start, shootOnMoveToIntakeFlowerControl1, shootOnMoveToIntakeFlowerControl2,
                        shootOnMoveToIntakeFlower).linear(start, shootOnMoveToIntakeFlower),
                Paths.curve(shootOnMoveToIntakeFlower, moveToNextIntakePositionControl1, moveToNextIntakePosition)
                        .linear(shootOnMoveToIntakeFlower, moveToNextIntakePosition),
                Paths.line(moveToNextIntakePosition, intakeFromRobot).constant(intakeFromRobot),
                Paths.curve(point4Start, point4Control1, point4).linear(point4Start, point4),
                Paths.curve(point4, intakeFromGardenShootControl1, intakeFromGardenShoot)
                        .constant(intakeFromGardenShoot),
                Paths.curve(intakeFromGardenShoot, intakeFromFlowerControl1, intakeFromFlower)
                        .linear(intakeFromGardenShoot, intakeFromFlower),
                Paths.line(intakeFromFlower, flowerToShootPosition).linear(intakeFromFlower, flowerToShootPosition),
                Paths.line(flowerToShootPosition, park).linear(flowerToShootPosition, park)
        };
    }

    /** A RED pose, rotated 180 deg for blue. */
    private Pose pose(double x, double y, double headingDeg) {
        return blue ? poseFactory.of(144 - x, 144 - y, (headingDeg + 180) % 360)
                : poseFactory.of(x, y, headingDeg);
    }
}
