package org.firstinspires.ftc.teamcode.biobuzz.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

@Disabled
@Autonomous(name = "Red Old 3 Tip Auto", group = "BioBuzz Auto", preselectTeleOp = "BioBuzz TeleOp Red")
public class BioBuzzRed3TipAuto extends BioBuzz3TipAutoBase {
    public BioBuzzRed3TipAuto() {
        super(false);
    }
}
