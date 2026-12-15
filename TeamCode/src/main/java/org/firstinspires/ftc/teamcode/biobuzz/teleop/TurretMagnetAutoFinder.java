package org.firstinspires.ftc.teamcode.biobuzz.teleop;

import static org.firstinspires.ftc.teamcode.biobuzz.teleop.BioBuzzConfig.*;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.TouchSensor;
import com.qualcomm.robotcore.util.Range;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

/**
 * Motor-driven magnet finder. Two tests, both using the motor so they measure the turret the way the teleop moves it:
 *
 *   1. TURNS: spins clockwise at a steady speed and counts encoder ticks between one left-edge hit and the next =
 *      ticks per TURRET turn, exactly. Same edge, same direction, same speed every hit, so gear slop and switch delay
 *      cancel. Settles gear math 1.5585 vs the hand Encoder Tuner's 1.53056:
 *        ~561 every turn = gear math is right;  ~551 every turn = a gear isn't 116/30 (count teeth);
 *        different every turn = the gears are skipping.
 *   2. HOMES: from a random angle, runs the teleop's two-edge button homing (same config numbers: stage
 *      TURRET_HOME_STAGE_DEG past the edge, creep clockwise at TURRET_HOME_CREEP_SPEED_DEG_PER_SEC onto the LEFT edge,
 *      cross the magnet, back TURRET_HOME_BACKOFF_DEG past it, creep counter-clockwise onto the RIGHT edge), N times.
 *      Shows left edge, right edge, center and band width for every home, their average and spread.
 *
 * HOW TO USE
 *   1. Point the turret EXACTLY straight forward (tape marks help: this is the reference for every angle), THEN init.
 *   2. Press start, then gamepad1:  cross = both tests (TURNS then HOMES),  square = TURNS only,  circle = HOMES only,
 *      triangle = STOP (any time).
 *   3. Copy the PASTE lines. Spread under ~0.5 deg = repeatable.
 *
 * LIMIT: like the hand finder, the angles are only as good as "pointing forward" at init. The trim-onto-goal numbers in
 * the teleop ("Paste as TURRET_MAGNET_CENTER_DEG") are still the best absolute calibration. What this adds: the real
 * ticks per degree, and numbers measured with the same motion as the teleop's homing (no hand / gear-slop offset).
 * If you paste a new TURRET_TICKS_PER_DEGREE, use the matching "with measured ticks/deg" angle lines.
 *
 * Panels: graph "Angle", "Magnet", "CW speed", "Power". Configurables -> "TurretMagnetAutoFinder".
 */
@Configurable
@TeleOp(name = "Turret Magnet Auto Finder", group = "BioBuzz Tuning")
public class TurretMagnetAutoFinder extends OpMode {

    // ================= EDITABLE IN PANELS =================
    /** Turns to measure (one extra warm-up turn is added and thrown away). */
    public static int TURNS = 5;
    /** Clockwise speed for the TURNS test (deg/s). Steady matters more than slow; 30 = ~12 s per turn. */
    public static double TURN_SPEED_DEG_PER_SEC = 30;
    /** Homes to run in the HOMES test. */
    public static int HOMES = 5;
    /** Each home starts from a random spot at least this far (deg) from the magnet, either side. */
    public static double SCATTER_MIN_DEG = 40;
    /** Power cap for the TURNS spin (homing uses the config's caps). */
    public static double MAX_POWER = 0.5;
    // =======================================================

    private static final double SPIN_KI = 0.01;        // TURNS speed loop: power per second per deg/s of error
    private static final double SCATTER_TIMEOUT_SEC = 6.0;
    private static final double MAX_SEEK_DEG = 400;      // no magnet after this much travel = stop with a message
    private static final double WRONG_WAY_SEC = 1.5;     // turning the wrong way this long = stop with a message
    /** Telemetry is built / sent at most this often (ms): formatting every loop costs loop time, and loop time = edge precision. */
    private static final long TELEMETRY_MS = 50;
    /** Turret power changes smaller than this are not re-sent (each write is ~1-2 ms). */
    private static final double POWER_WRITE_TOLERANCE = 0.002;

    private enum State { IDLE, BACKOFF, SPIN, SCATTER, STAGE, CREEP, CROSS, RETURN }

    private DcMotorEx motor;
    private TouchSensor limit;
    private List<LynxModule> hubs;
    private TelemetryManager panels;
    private final Random random = new Random();

    private State state = State.IDLE;
    private State afterBackoff = State.IDLE;
    private boolean runHomesNext = false;
    private String message = "Press cross (both), square (turns) or circle (homes). Triangle = stop.";

    private final double tpdConfig = TURRET_TICKS_PER_DEGREE;
    private long lastNanos, lastTelemetryNanos;
    private double loopMs, loopMsAvg;
    private final WriteCache powerCache = new WriteCache(POWER_WRITE_TOLERANCE);
    private int prevTicks;
    private boolean prevMag;
    private double power;

    // Generic moves
    private double backoffPower;
    private int backoffClearTicks;
    private boolean backoffCleared;
    private double moveTargetTicks, moveStartSec, stallSinceSec;
    private int seekStartTicks;
    private double spinBase;
    private double creepBoost, lastDt = 0.02;
    private double wrongWaySince;

    // TURNS results
    private final List<Double> spinEdges = new ArrayList<>();
    private final List<Double> spinWidths = new ArrayList<>();
    private final List<Double> spinHitSpeeds = new ArrayList<>();
    private double measuredTpt = Double.NaN; // ticks per turret turn (NaN = not measured)
    private double tptSpread = Double.NaN;

    // HOMES results (ticks)
    private final List<Double> homeLeft = new ArrayList<>();
    private final List<Double> homeRight = new ArrayList<>();
    private final List<Double> homeLeftSpeed = new ArrayList<>();
    private double leftTicks, exitTicks;
    private int crossStartTicks, returnStartTicks;
    private double edgeRefTicks; // a left-edge position (ticks) used to aim the staging
    private int homesDone;

    private boolean lCross, lSquare, lCircle, lTriangle;

    @Override
    public void init() {
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL); // same as the teleop
        motor = hardwareMap.get(DcMotorEx.class, TURRET);
        motor.setDirection(TURRET_DIR); // same as BioBuzzTurret: angle = 90 + ticks / ticks-per-deg, + = CCW
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE); // same as the teleop
        motor.setPower(0);
        powerCache.changed(0);
        limit = hardwareMap.tryGet(TouchSensor.class, TURRET_LIMIT);
        panels = PanelsTelemetry.INSTANCE.getTelemetry();
        telemetry.addData("Status", limit == null
                ? "NO \"" + TURRET_LIMIT + "\" in the robot config (REV Touch Sensor)"
                : "Turret must be pointing EXACTLY straight forward right now. Then press start.");
        telemetry.update();
    }

    @Override
    public void start() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        prevTicks = motor.getCurrentPosition();
        prevMag = magnet();
        lastNanos = System.nanoTime();
    }

    @Override
    public void loop() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        long now = System.nanoTime();
        double dt = Math.min((now - lastNanos) / 1e9, 0.1);
        loopMs = (now - lastNanos) / 1e6;
        loopMsAvg = loopMsAvg == 0 ? loopMs : 0.95 * loopMsAvg + 0.05 * loopMs;
        lastNanos = now;
        double t = now / 1e9;
        lastDt = dt;

        int ticks = motor.getCurrentPosition();
        double ccwSpeed = motor.getVelocity() / tpdConfig; // deg/s, + = counter-clockwise
        double cwSpeed = -ccwSpeed;
        boolean mag = magnet();

        /* ---------- BUTTONS ---------- */
        boolean cross = gamepad1.cross, square = gamepad1.square, circle = gamepad1.circle, tri = gamepad1.triangle;
        if (tri && !lTriangle) abort("Stopped (triangle).");
        if (state == State.IDLE && limit != null) {
            if (cross && !lCross) startTurns(true, mag, ticks);
            else if (square && !lSquare) startTurns(false, mag, ticks);
            else if (circle && !lCircle) startHomes(ticks, t);
        }
        lCross = cross; lSquare = square; lCircle = circle; lTriangle = tri;

        /* ---------- STATE MACHINE ---------- */
        switch (state) {
            case IDLE:
                setAnglePower(0);
                break;
            case BACKOFF:
                // Counter-clockwise off the magnet and TURRET_HOME_BACKOFF_DEG past where it cleared (same as the teleop).
                if (!mag && !backoffCleared) { backoffCleared = true; backoffClearTicks = ticks; }
                if (backoffCleared && !mag && ticks - backoffClearTicks >= TURRET_HOME_BACKOFF_DEG * tpdConfig) {
                    setAnglePower(0);
                    enter(afterBackoff, ticks, t);
                } else {
                    if (Math.abs(ccwSpeed) < TURRET_HOME_STALL_SPEED_DEG_PER_SEC) backoffPower = Math.min(1.0, backoffPower + 0.5 * dt);
                    setAnglePower(backoffPower);
                }
                break;
            case SPIN:
                updateSpin(t, dt, ticks, cwSpeed, mag);
                break;
            case SCATTER:
            case STAGE:
                updateMove(t, ticks, ccwSpeed, mag);
                break;
            case CREEP:
                // Clockwise creep onto the LEFT edge; edge = middle of the last clear loop and the first magnet loop.
                if (mag && !prevMag) {
                    leftTicks = (prevTicks + ticks) / 2.0;
                    homeLeftSpeed.add(cwSpeed);
                    crossStartTicks = ticks;
                    exitTicks = Double.NaN;
                    state = State.CROSS;
                    creep(-1, ccwSpeed);
                } else if ((seekStartTicks - ticks) / tpdConfig > MAX_SEEK_DEG) {
                    abort("No magnet after " + (int) MAX_SEEK_DEG + " deg clockwise. Check the switch / magnet.");
                } else {
                    creep(-1, ccwSpeed);
                }
                break;
            case CROSS:
                // Keep creeping clockwise through the magnet and TURRET_HOME_BACKOFF_DEG past its far side.
                if (mag) {
                    if ((crossStartTicks - ticks) / tpdConfig > TURRET_HOME_CROSS_MAX_DEG) {
                        finishHome(Double.NaN, ticks, t); // never came off the magnet: left edge only
                    } else {
                        creep(-1, ccwSpeed);
                    }
                    break;
                }
                if (Double.isNaN(exitTicks)) exitTicks = (prevTicks + ticks) / 2.0;
                if ((exitTicks - ticks) / tpdConfig < TURRET_HOME_BACKOFF_DEG) {
                    creep(-1, ccwSpeed);
                } else {
                    returnStartTicks = ticks;
                    state = State.RETURN;
                    creep(+1, ccwSpeed);
                }
                break;
            case RETURN:
                // Creep counter-clockwise until the magnet = the RIGHT edge.
                if (mag && !prevMag) {
                    finishHome((prevTicks + ticks) / 2.0, ticks, t);
                } else if ((ticks - returnStartTicks) / tpdConfig > TURRET_HOME_BACKOFF_DEG + TURRET_HOME_MISS_DEG) {
                    finishHome(Double.NaN, ticks, t); // missed it on the way back
                } else {
                    creep(+1, ccwSpeed);
                }
                break;
        }
        prevTicks = ticks;
        prevMag = mag;

        /* ---------- TELEMETRY (throttled) ---------- */
        if (now - lastTelemetryNanos < TELEMETRY_MS * 1_000_000L) return;
        lastTelemetryNanos = now;
        double angle = wrap180(TURRET_START_ANGLE_DEG + ticks / tpdConfig);
        panels.addData("Angle", angle);
        panels.addData("Magnet", mag ? 1 : 0);
        panels.addData("CW speed", cwSpeed);
        panels.addData("Power", power);

        panels.addData("State", state + (state == State.SPIN ? String.format("  (edge %d of %d)", spinEdges.size(), TURNS + 2)
                : isHomeState() ? String.format("  (home %d of %d)", homesDone + 1, HOMES) : ""));
        panels.addData("Message", message);
        panels.addData("Angle (front = 90, config ticks/deg)", String.format("%.2f   magnet %s   loop %.1f ms (avg %.1f)",
                angle, mag ? "DETECTED" : "clear", loopMs, loopMsAvg));
        addTurnsResults();
        addHomesResults();
        panels.update(telemetry);
    }

    @Override
    public void stop() {
        motor.setPower(0);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
    }

    /* =============================== TURNS =============================== */

    private void startTurns(boolean thenHomes, boolean mag, int ticks) {
        spinEdges.clear();
        spinWidths.clear();
        spinHitSpeeds.clear();
        measuredTpt = Double.NaN;
        tptSpread = Double.NaN;
        runHomesNext = thenHomes;
        message = "TURNS: spinning clockwise, counting ticks between left-edge hits...";
        if (mag) beginBackoff(State.SPIN);
        else enter(State.SPIN, ticks, 0);
    }

    private void updateSpin(double t, double dt, int ticks, double cwSpeed, boolean mag) {
        double target = Math.max(5, TURN_SPEED_DEG_PER_SEC);
        double err = target - cwSpeed;
        spinBase = Range.clip(spinBase + SPIN_KI * err * dt, 0, MAX_POWER);
        power = Range.clip(spinBase + TURRET_HOME_CREEP_KP * err, 0, Range.clip(MAX_POWER, 0, 1));
        setAnglePower(-power);

        if (cwSpeed < -TURRET_HOME_STALL_SPEED_DEG_PER_SEC) {
            if (Double.isNaN(wrongWaySince)) wrongWaySince = t;
            if (t - wrongWaySince > WRONG_WAY_SEC) { abort("Turned COUNTER-clockwise on a clockwise command: check TURRET_POWER_SIGN."); return; }
        } else {
            wrongWaySince = Double.NaN;
        }

        double expectedTpt = Double.isNaN(measuredTpt) ? tpdConfig * 360.0 : measuredTpt;
        if (mag && !prevMag && cwSpeed > 0) {
            double edge = (prevTicks + ticks) / 2.0;
            // A second hit less than half a turn after the last = a bounce, not a new turn.
            if (spinEdges.isEmpty() || spinEdges.get(spinEdges.size() - 1) - edge > 0.5 * expectedTpt) {
                spinEdges.add(edge);
                spinHitSpeeds.add(cwSpeed);
                seekStartTicks = ticks;
            }
        }
        if (!mag && prevMag && cwSpeed > 0 && !spinEdges.isEmpty()) {
            double exit = (prevTicks + ticks) / 2.0;
            double width = (spinEdges.get(spinEdges.size() - 1) - exit) / tpdConfig;
            if (width > 0 && width < TURRET_HOME_CROSS_MAX_DEG) spinWidths.add(width);
        }
        if ((seekStartTicks - ticks) > 1.6 * expectedTpt) {
            abort("No magnet for 1.6 turns while spinning. Check the switch / magnet.");
            return;
        }
        // Edge 0 is a warm-up (speed may not be steady yet); TURNS intervals come from edges 1..TURNS+1.
        if (spinEdges.size() >= Math.max(1, TURNS) + 2) {
            List<Double> intervals = intervals();
            double sum = 0, min = Double.MAX_VALUE, max = -Double.MAX_VALUE;
            for (double v : intervals) { sum += v; min = Math.min(min, v); max = Math.max(max, v); }
            measuredTpt = sum / intervals.size();
            tptSpread = max - min;
            edgeRefTicks = spinEdges.get(spinEdges.size() - 1);
            setAnglePower(0);
            if (runHomesNext) {
                startHomes(ticks, t);
            } else {
                state = State.IDLE;
                message = "TURNS done.";
            }
        }
    }

    private List<Double> intervals() {
        List<Double> out = new ArrayList<>();
        for (int i = 2; i < spinEdges.size(); i++) out.add(spinEdges.get(i - 1) - spinEdges.get(i));
        return out;
    }

    private void addTurnsResults() {
        double cfgTpt = tpdConfig * 360.0;
        if (!spinEdges.isEmpty() || !Double.isNaN(measuredTpt)) {
            StringBuilder sb = new StringBuilder();
            for (double v : intervals()) sb.append(String.format("%.1f  ", v));
            panels.addData("TURNS ticks per turn", sb.length() == 0 ? "-" : sb.toString());
            if (!spinWidths.isEmpty()) panels.addData("TURNS band width (deg, CW pass)", fmtList(spinWidths, 2));
            if (!spinHitSpeeds.isEmpty()) panels.addData("TURNS hit speeds (deg/s)", fmtList(spinHitSpeeds, 0));
        }
        if (Double.isNaN(measuredTpt)) return;
        double tpd = measuredTpt / 360.0;
        double pct = (tpd / tpdConfig - 1.0) * 100.0;
        panels.addData("Measured", String.format("%.1f ticks per turn (spread %.1f)   config %.1f   -> off by %.2f%% = %.1f deg per turn",
                measuredTpt, tptSpread, cfgTpt, pct, 360.0 * (tpd / tpdConfig - 1.0)));
        panels.addData("Gear ratio turret/motor", String.format("measured %.4f, config %.4f (%.0f/%.0f)",
                measuredTpt / TURRET_MOTOR_TICKS_PER_REV, TURRET_GEAR_TEETH_TURRET / TURRET_GEAR_TEETH_MOTOR,
                TURRET_GEAR_TEETH_TURRET, TURRET_GEAR_TEETH_MOTOR));
        String verdict = tptSpread > 3 ? "turns DISAGREE by " + String.format("%.1f", tptSpread) + " ticks: gears skipping?"
                : Math.abs(pct) < 0.3 ? "config ticks/deg is right, keep it"
                : "config ticks/deg is OFF: count the gear teeth, then paste";
        panels.addData("TURNS verdict", verdict);
        panels.addData("PASTE (ticks/deg)", String.format("TURRET_TICKS_PER_DEGREE = %.5f;", tpd));
    }

    /* =============================== HOMES =============================== */

    private void startHomes(int ticks, double t) {
        homeLeft.clear();
        homeRight.clear();
        homeLeftSpeed.clear();
        homesDone = 0;
        if (Double.isNaN(measuredTpt) || spinEdges.isEmpty()) {
            edgeRefTicks = (TURRET_LIMIT_ANGLE_DEG - TURRET_START_ANGLE_DEG) * tpdConfig; // from the config
        }
        message = "HOMES: teleop two-edge homing from random spots...";
        enter(State.SCATTER, ticks, t);
    }

    private boolean isHomeState() {
        return state == State.SCATTER || state == State.STAGE || state == State.CREEP || state == State.CROSS
                || state == State.RETURN || (state == State.BACKOFF && afterBackoff != State.SPIN);
    }

    private double turnTicks() {
        return Double.isNaN(measuredTpt) ? tpdConfig * 360.0 : measuredTpt;
    }

    /** The left-edge position (ticks) closest to `ticks`. */
    private double nearestEdge(int ticks) {
        double tpt = turnTicks();
        return edgeRefTicks + Math.round((ticks - edgeRefTicks) / tpt) * tpt;
    }

    /** Shortest-way target from `ticks` to the equivalent of `goal` (any number of whole turns away). */
    private double shortestTo(int ticks, double goal) {
        double tpt = turnTicks();
        double d = (goal - ticks) % tpt;
        if (d > tpt / 2) d -= tpt;
        if (d < -tpt / 2) d += tpt;
        return ticks + d;
    }

    /** Drive to moveTargetTicks with the teleop's staging push; SCATTER then goes to STAGE, STAGE then to CREEP. */
    private void updateMove(double t, int ticks, double ccwSpeed, boolean mag) {
        double errDeg = (moveTargetTicks - ticks) / tpdConfig;
        boolean outside = Math.abs(errDeg) > TURRET_HOME_STAGE_TOLERANCE_DEG;
        boolean slow = Math.abs(ccwSpeed) < TURRET_STALL_SPEED_DEG_PER_SEC;
        boolean stuck = Math.abs(ccwSpeed) < TURRET_HOME_STALL_SPEED_DEG_PER_SEC;
        if (outside && stuck) {
            if (Double.isNaN(stallSinceSec)) stallSinceSec = t;
        } else {
            stallSinceSec = Double.NaN;
        }
        boolean stalled = !Double.isNaN(stallSinceSec) && t - stallSinceSec >= TURRET_HOME_STAGE_STALL_MS / 1000.0;
        double timeout = state == State.SCATTER ? SCATTER_TIMEOUT_SEC : TURRET_HOME_STAGE_MAX_MS / 1000.0;
        boolean tooLong = t - moveStartSec >= timeout;
        if ((outside || !slow) && !stalled && !tooLong) {
            if (outside) {
                double p = Math.signum(errDeg) * TURRET_HOME_KS + TURRET_KP * errDeg - TURRET_KD * ccwSpeed;
                setAnglePower(Range.clip(p, -TURRET_HOME_STAGE_POWER, TURRET_HOME_STAGE_POWER));
            } else {
                setAnglePower(0); // there but still moving: let BRAKE stop it
            }
            return;
        }
        setAnglePower(0);
        if (state == State.SCATTER) {
            // Teleop's beginHoming(): on the magnet = back off then seek; else stage first.
            if (mag) beginBackoff(State.CREEP);
            else enter(State.STAGE, ticks, t);
        } else {
            if (mag) beginBackoff(State.CREEP); // landed on the magnet: back off so the creep comes in from outside
            else enter(State.CREEP, ticks, t);
        }
    }

    /** Teleop's creep(): friction + proportional speed correction. dir -1 = clockwise, +1 = counter-clockwise. */
    private void creep(int dir, double ccwSpeed) {
        boolean stalled = Math.abs(ccwSpeed) < TURRET_HOME_STALL_SPEED_DEG_PER_SEC; // same stall escape as the teleop
        creepBoost += (stalled ? 1 : -2) * TURRET_HOME_CREEP_BOOST_PER_SEC * lastDt;
        creepBoost = Range.clip(creepBoost, 0, TURRET_HOME_CREEP_MAX_BOOST);
        power = TURRET_HOME_KS + TURRET_HOME_CREEP_KP * (TURRET_HOME_CREEP_SPEED_DEG_PER_SEC - dir * ccwSpeed) + creepBoost;
        power = Range.clip(power, 0, TURRET_HOME_STAGE_POWER + creepBoost);
        setAnglePower(dir * power);
    }

    private void finishHome(double rightTicks, int ticks, double t) {
        homeLeft.add(leftTicks);
        homeRight.add(rightTicks);
        edgeRefTicks = leftTicks; // aim the next staging at the edge we just found
        homesDone++;
        setAnglePower(0);
        if (homesDone >= Math.max(1, HOMES)) {
            state = State.IDLE;
            message = "HOMES done.";
        } else {
            enter(State.SCATTER, ticks, t);
        }
    }

    private void addHomesResults() {
        if (homeLeft.isEmpty()) return;
        boolean measured = !Double.isNaN(measuredTpt);
        double tpt = turnTicks();
        // Bring every home onto the same turn as the first one, then average in ticks (no angle-wrap problems).
        double ref = homeLeft.get(0);
        List<Double> left = new ArrayList<>(), right = new ArrayList<>(), center = new ArrayList<>(), width = new ArrayList<>();
        for (int i = 0; i < homeLeft.size(); i++) {
            double shift = Math.round((homeLeft.get(i) - ref) / tpt) * tpt;
            double l = homeLeft.get(i) - shift;
            left.add(l);
            double r = homeRight.get(i);
            if (!Double.isNaN(r)) {
                r -= shift;
                right.add(r);
                center.add((l + r) / 2.0);
                width.add((l - r) / tpdConfig);
            }
        }
        panels.addData("HOMES left edge (deg, config ticks/deg)", fmtAngles(left, tpdConfig, tpt));
        panels.addData("HOMES center (deg, config ticks/deg)", center.isEmpty() ? "- (right edge never found)" : fmtAngles(center, tpdConfig, tpt));
        panels.addData("HOMES band width (deg)", width.isEmpty() ? "-" : fmtList(width, 2));
        panels.addData("HOMES left-edge hit speed (deg/s)", fmtList(homeLeftSpeed, 0));
        double leftSpread = spreadDeg(left), centerSpread = spreadDeg(center);
        panels.addData("Spread (max - min)", String.format("left %.2f deg, center %s   %s", leftSpread,
                center.isEmpty() ? "-" : String.format("%.2f deg", centerSpread),
                Math.max(leftSpread, center.isEmpty() ? 0 : centerSpread) <= 0.5 ? "(repeatable)" : "(NOT repeatable: slop / skipping / loose magnet)"));

        double meanLeft = mean(left), meanCenter = mean(center);
        String keep = String.format("TURRET_LIMIT_ANGLE_DEG = %.2f;%s", toAngle(meanLeft, tpdConfig, tpt),
                center.isEmpty() ? "" : String.format("   TURRET_MAGNET_CENTER_DEG = %.2f;", toAngle(meanCenter, tpdConfig, tpt)));
        panels.addData("PASTE (keeping config ticks/deg)", keep);
        if (measured) {
            double tpd = measuredTpt / 360.0;
            panels.addData("PASTE (with measured ticks/deg)", String.format("TURRET_LIMIT_ANGLE_DEG = %.2f;%s",
                    toAngle(meanLeft, tpd, tpt),
                    center.isEmpty() ? "" : String.format("   TURRET_MAGNET_CENTER_DEG = %.2f;", toAngle(meanCenter, tpd, tpt))));
        }
        panels.addData("Config now", String.format("TURRET_LIMIT_ANGLE_DEG = %.2f, TURRET_MAGNET_CENTER_DEG = %.2f",
                TURRET_LIMIT_ANGLE_DEG, TURRET_MAGNET_CENTER_DEG));
    }

    /* =============================== HELPERS =============================== */

    private void beginBackoff(State next) {
        afterBackoff = next;
        backoffPower = TURRET_HOME_BACKOFF_POWER;
        backoffCleared = false;
        state = State.BACKOFF;
    }

    private void enter(State next, int ticks, double t) {
        state = next;
        moveStartSec = t;
        stallSinceSec = Double.NaN;
        seekStartTicks = ticks;
        switch (next) {
            case SPIN:
                spinBase = TURRET_HOME_KS;
                wrongWaySince = Double.NaN;
                break;
            case SCATTER: {
                double off = SCATTER_MIN_DEG + random.nextDouble() * Math.max(0, 360 - 2 * SCATTER_MIN_DEG);
                moveTargetTicks = shortestTo(ticks, nearestEdge(ticks) + off * tpdConfig);
                break;
            }
            case STAGE:
                // Teleop: drive (shortest way) to TURRET_HOME_STAGE_DEG counter-clockwise of the edge.
                moveTargetTicks = shortestTo(ticks, nearestEdge(ticks) + TURRET_HOME_STAGE_DEG * tpdConfig);
                break;
            default:
                break;
        }
    }

    private void abort(String why) {
        setAnglePower(0);
        state = State.IDLE;
        message = why;
    }

    /** + = counter-clockwise, - = clockwise (applies TURRET_POWER_SIGN, same as the teleop). */
    private void setAnglePower(double p) {
        power = Math.abs(p);
        double cmd = TURRET_POWER_SIGN * Range.clip(p, -1, 1);
        if (powerCache.changed(cmd)) motor.setPower(cmd); // only send when it changed (IDLE / BRAKE = no writes)
    }

    private boolean magnet() {
        return limit != null && limit.isPressed();
    }

    /** Ticks since init -> angle (front = 90), measured within one real turn of forward. */
    private static double toAngle(double ticks, double tpd, double tpt) {
        double d = ticks % tpt;
        if (d > tpt / 2) d -= tpt;
        if (d < -tpt / 2) d += tpt;
        return wrap180(TURRET_START_ANGLE_DEG + d / tpd);
    }

    private static String fmtAngles(List<Double> ticks, double tpd, double tpt) {
        StringBuilder sb = new StringBuilder();
        for (double v : ticks) sb.append(String.format("%.2f  ", toAngle(v, tpd, tpt)));
        return sb.toString();
    }

    private double spreadDeg(List<Double> ticks) {
        if (ticks.size() < 2) return 0;
        double min = Double.MAX_VALUE, max = -Double.MAX_VALUE;
        for (double v : ticks) { min = Math.min(min, v); max = Math.max(max, v); }
        return (max - min) / tpdConfig;
    }

    private static double mean(List<Double> v) {
        if (v.isEmpty()) return Double.NaN;
        double s = 0;
        for (double x : v) s += x;
        return s / v.size();
    }

    private static String fmtList(List<Double> v, int decimals) {
        StringBuilder sb = new StringBuilder();
        String f = "%." + decimals + "f  ";
        for (double x : v) sb.append(String.format(f, x));
        return sb.toString();
    }

    private static double wrap180(double deg) {
        deg %= 360.0;
        if (deg > 180.0) deg -= 360.0;
        if (deg <= -180.0) deg += 360.0;
        return deg;
    }
}
