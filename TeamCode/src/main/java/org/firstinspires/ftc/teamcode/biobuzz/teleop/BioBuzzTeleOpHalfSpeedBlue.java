package org.firstinspires.ftc.teamcode.biobuzz.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** Same as BioBuzz TeleOp Blue, but the robot drives (and turns) at HALF speed. Everything else is unchanged. */
@TeleOp(name = "BioBuzz TeleOp Blue Half Speed", group = "BioBuzz")
public class BioBuzzTeleOpHalfSpeedBlue extends BioBuzzTeleOpV2Base {
    public BioBuzzTeleOpHalfSpeedBlue() {
        super(BioBuzzAlliance.BLUE, false, 0.5);
    }
}
