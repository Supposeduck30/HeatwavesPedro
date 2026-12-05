package org.firstinspires.ftc.teamcode.biobuzz.teleop;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@Disabled // 2026-12-04: replaced by "Turret Gain Tuner Red / Blue" (TurretGainTunerBase)
@TeleOp(name = "Turret Tuner Red (KS)", group = "BioBuzz")
public class TurretTunerRed extends TurretTunerBase {
    public TurretTunerRed() {
        super(BioBuzzAlliance.RED);
    }
}
