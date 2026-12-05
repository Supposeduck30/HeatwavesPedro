package org.firstinspires.ftc.teamcode.biobuzz.teleop;

/**
 * Loop-time helper: every setPower / setPosition / setVelocity is its own message to the hub (~1-2 ms), so only send
 * one when the value really changed. Going to exactly 0 is always sent (so "stop" can never be skipped).
 *
 *   if (intakeCache.changed(power)) intake.setPower(power);
 *
 * Call {@link #reset()} if something else wrote to the same device, so the next value is sent for sure.
 */
public final class WriteCache {
    private final double tolerance;
    private double last = Double.NaN;

    /** @param tolerance changes smaller than this are not sent (0 = send any change). */
    public WriteCache(double tolerance) {
        this.tolerance = tolerance;
    }

    /** True if {@code value} should be sent to the hub (and remembers it as sent). */
    public boolean changed(double value) {
        if (!Double.isNaN(last)) {
            boolean same = tolerance <= 0 ? value == last : Math.abs(value - last) < tolerance;
            boolean toZero = value == 0 && last != 0;
            if (same && !toZero) return false;
        }
        last = value;
        return true;
    }

    /** Forget the last value: the next {@link #changed} is always true. */
    public void reset() {
        last = Double.NaN;
    }
}
