package org.firstinspires.ftc.teamcode.biobuzz.teleop;

import static org.firstinspires.ftc.teamcode.biobuzz.teleop.BioBuzzConfig.*;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import java.util.ArrayList;
import java.util.List;

/**
 * Does the REAL turret gear ratio match the code (145.1 ticks/motor rev x 116/30 = 561.0 ticks per turret turn)?
 * Turn the turret by hand between tape marks; the motor never gets power.
 *
 * HOW TO USE
 *   1. Put a tape mark on the turret and one on the robot. Line them up, THEN init and start.
 *   2. Turn the turret ONE way only. Every time the marks line up again, stop exactly on them and press cross.
 *      Do 5+ turns. Always come onto the mark from the same direction you're turning (takes out gear slop).
 *   3. Read the verdict.
 *
 * WHY PRESS EVERY TURN: one turn can't tell "a gear has the wrong tooth count" from "the gears skipped a tooth or two"
 * (one tooth on the 116 gear = ~4.8 ticks; a 114-tooth gear would also read ~10 ticks short). A wrong ratio is off by
 * the SAME amount every turn; skipping is random. So this shows every turn separately.
 *
 * gamepad1: cross = marks lined up now (record), square = undo last press, triangle = marks lined up, start over (re-zero).
 */
@TeleOp(name = "Turret Gear Ratio Check", group = "BioBuzz Tuning")
public class TurretGearRatioCheck extends OpMode {

    /** goBILDA Yellow Jacket ticks per output rev, to name the motor if the 145.1 itself looks wrong. */
    private static final double[] GOBILDA_TPR = {28.0, 103.8, 145.1, 384.5, 537.7, 751.8, 1425.1};
    private static final String[] GOBILDA_RPM = {"6000", "1620", "1150", "435", "312", "223", "117"};

    private DcMotorEx motor;
    private final double cfgPerTurn = TURRET_TICKS_PER_DEGREE * 360.0;      // 561.0 with 116/30
    private final double toothTicks = cfgPerTurn / TURRET_GEAR_TEETH_TURRET; // ticks per turret-gear tooth (~4.84)

    private int zeroTicks;
    private final List<Integer> marks = new ArrayList<>(); // ticks since zero at each press
    private boolean lTri, lCross, lSquare;

    @Override
    public void init() {
        motor = hardwareMap.get(DcMotorEx.class, TURRET);
        motor.setDirection(TURRET_DIR); // same as BioBuzzTurret: + = counter-clockwise
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT); // easy to turn by hand
        motor.setPower(0);
        zeroTicks = motor.getCurrentPosition();
        telemetry.addData("Status", "Marks must be lined up RIGHT NOW. Press start, then turn by hand.");
        telemetry.addData("Code expects", "%.1f ticks per turret turn (%.1f x %.0f/%.0f)",
                cfgPerTurn, TURRET_MOTOR_TICKS_PER_REV, TURRET_GEAR_TEETH_TURRET, TURRET_GEAR_TEETH_MOTOR);
        telemetry.update();
    }

    @Override
    public void loop() {
        int ticks = motor.getCurrentPosition() - zeroTicks;

        if (gamepad1.triangle && !lTri) { zeroTicks += ticks; ticks = 0; marks.clear(); }
        if (gamepad1.cross && !lCross) marks.add(ticks);
        if (gamepad1.square && !lSquare && !marks.isEmpty()) marks.remove(marks.size() - 1);
        lTri = gamepad1.triangle; lCross = gamepad1.cross; lSquare = gamepad1.square;

        telemetry.addData("Live", "%d ticks since zero = %.2f turns by code ratio", ticks, ticks / cfgPerTurn);
        telemetry.addData("Code expects", "%.1f ticks per turret turn (1 tooth = %.2f ticks)", cfgPerTurn, toothTicks);
        telemetry.addLine();

        // Each press -> whole turns from zero (rounded) -> ticks for each turn between presses.
        List<Double> turns = new ArrayList<>();
        int prevTicks = 0;
        long prevN = 0, totalN = 0;
        boolean bad = false;
        for (int m : marks) {
            long n = Math.round(Math.abs(m) / cfgPerTurn);
            long dn = n - prevN;
            if (dn <= 0) { bad = true; continue; } // pressed twice on the same turn (or turned back)
            double perTurn = Math.abs(m - prevTicks) / (double) dn;
            for (long i = 0; i < dn; i++) turns.add(perTurn); // skipped presses split evenly
            prevTicks = m;
            prevN = n;
            totalN = n;
        }

        if (turns.isEmpty()) {
            telemetry.addData("Turns", "- (turn until the marks line up, then press cross)");
        } else {
            StringBuilder sb = new StringBuilder();
            double min = Double.MAX_VALUE, max = -Double.MAX_VALUE;
            for (double v : turns) { sb.append(String.format("%.1f  ", v)); min = Math.min(min, v); max = Math.max(max, v); }
            double perTurn = Math.abs(prevTicks) / (double) totalN;
            telemetry.addData("Ticks each turn", sb.toString());
            telemetry.addData("Spread", "%.1f ticks (= %.1f teeth)", max - min, (max - min) / toothTicks);
            report(perTurn, (int) totalN, max - min);
        }
        if (bad) telemetry.addData("NOTE", "a press was on the same turn as the one before: ignored (square = undo)");
        telemetry.addLine();
        telemetry.addData("Buttons", "cross = lined up, square = undo, triangle = re-zero / start over");
        telemetry.update();
    }

    @Override
    public void stop() {
        motor.setPower(0);
    }

    /** Verdict + what the measured number implies about the teeth and the motor. */
    private void report(double perTurn, int n, double spread) {
        double diff = perTurn - cfgPerTurn;
        double pct = (perTurn / cfgPerTurn - 1.0) * 100.0;
        double ratio = perTurn / TURRET_MOTOR_TICKS_PER_REV; // turret teeth / motor teeth, if 145.1 is right
        telemetry.addData("Measured", "%.1f ticks per turn over %d turns   (%+.1f ticks, %+.2f%%, %+.1f deg per turn)",
                perTurn, n, diff, pct, 360.0 * (perTurn / cfgPerTurn - 1.0));
        telemetry.addData("Gear ratio", "measured %.4f : 1, code %.4f : 1", ratio,
                TURRET_GEAR_TEETH_TURRET / TURRET_GEAR_TEETH_MOTOR);
        telemetry.addData("If the motor gear is " + (int) TURRET_GEAR_TEETH_MOTOR + "T", "turret gear acts like %.1f teeth",
                ratio * TURRET_GEAR_TEETH_MOTOR);
        telemetry.addData("If the turret gear is " + (int) TURRET_GEAR_TEETH_TURRET + "T", "motor gear acts like %.2f teeth",
                TURRET_GEAR_TEETH_TURRET / ratio);
        double motorTpr = perTurn * TURRET_GEAR_TEETH_MOTOR / TURRET_GEAR_TEETH_TURRET;
        int best = 0;
        for (int i = 1; i < GOBILDA_TPR.length; i++)
            if (Math.abs(GOBILDA_TPR[i] - motorTpr) < Math.abs(GOBILDA_TPR[best] - motorTpr)) best = i;
        telemetry.addData("If the gears are right", "motor = %.1f ticks/rev (closest goBILDA: %s rpm = %.1f)",
                motorTpr, GOBILDA_RPM[best], GOBILDA_TPR[best]);

        String verdict;
        if (n < 3) {
            verdict = "keep going: need 3+ turns for a verdict";
        } else if (spread > 0.6 * toothTicks) {
            verdict = String.format("turns DISAGREE by %.1f ticks: gears / pinion SKIPPING, a set screw slipping, or a "
                    + "sloppy line-up. Redo carefully; if it repeats, fix the mechanism, don't paste.", spread);
        } else if (Math.abs(pct) < 0.3) {
            verdict = "MATCHES the code. Ratio is right, keep TURRET_TICKS_PER_DEGREE.";
        } else {
            verdict = String.format("consistently %s by %.1f ticks every turn (~%.1f teeth): the real ratio is different. "
                    + "Count the teeth, then paste.", diff < 0 ? "SHORT" : "OVER", Math.abs(diff), Math.abs(diff) / toothTicks);
        }
        telemetry.addData("VERDICT", verdict);
        telemetry.addData("PASTE (only if verdict says so)", "TURRET_TICKS_PER_DEGREE = %.5f;", perTurn / 360.0);
    }
}
