package org.firstinspires.ftc.teamcode.biobuzz.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** Same as BioBuzz TeleOp Red, but the robot drives (and turns) at HALF speed. Everything else is unchanged. */
@TeleOp(name = "BioBuzz TeleOp Red Half Speed", group = "BioBuzz")
public class BioBuzzTeleOpHalfSpeedRed extends BioBuzzTeleOpV2Base {
    public BioBuzzTeleOpHalfSpeedRed() {
        super(BioBuzzAlliance.RED, false, 0.5);
    }
}
