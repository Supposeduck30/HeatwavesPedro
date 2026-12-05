package org.firstinspires.ftc.teamcode.biobuzz.teleop;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@Disabled // 2026-12-04: replaced by "Turret Gain Tuner Red / Blue" (TurretGainTunerBase)
@TeleOp(name = "Turret Limit Panels Red", group = "BioBuzz Tuning")
public class TurretLimitPanelsRed extends TurretLimitPanelsBase {
    public TurretLimitPanelsRed() {
        super(BioBuzzAlliance.RED);
    }
}
