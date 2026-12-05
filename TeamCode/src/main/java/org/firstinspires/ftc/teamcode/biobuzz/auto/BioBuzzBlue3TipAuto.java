package org.firstinspires.ftc.teamcode.biobuzz.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

@Disabled
@Autonomous(name = "Blue Old 3 Tip Auto", group = "BioBuzz Auto", preselectTeleOp = "BioBuzz TeleOp Blue")
public class BioBuzzBlue3TipAuto extends BioBuzz3TipAutoBase {
    public BioBuzzBlue3TipAuto() {
        super(true);
    }
}
