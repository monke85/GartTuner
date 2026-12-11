package org.firstinspires.ftc.teamcode.control;

import java.util.Locale;

/**
 * Which flywheel encoder gives the speed: motor 1 (dih1), motor 2 (dih2) or the average of both. Shared by
 * Flywheel, the auto tuner and DEBUG. Pure Java.
 *
 * <p>With both, a reading that is clearly wrong is reported instead of averaged: one encoder near 0 while the
 * other turns (unplugged or broken), or the two disagreeing by more than {@link #MAX_MISMATCH_SHARE}.
 */
public final class FlywheelEncoders {
    public static final int MOTOR1 = 1, MOTOR2 = 2, BOTH = 3;
    /** Below this (ticks/s) an encoder counts as not turning. */
    public static final double STILL_TPS = 50;
    /** With both, the other encoder must turn faster than this before a still one counts as broken. */
    public static final double MOVING_TPS = 300;
    /** With both, readings further apart than this share of their mean (or MIN_MISMATCH_TPS) are an error. */
    public static final double MAX_MISMATCH_SHARE = .15;
    public static final double MIN_MISMATCH_TPS = 150;

    private FlywheelEncoders() {}

    /** True for 1, 2 or 3. */
    public static boolean valid(int source) {
        return source == MOTOR1 || source == MOTOR2 || source == BOTH;
    }

    public static boolean usesMotor2(int source) {
        return source == MOTOR2 || source == BOTH;
    }

    public static String name(int source) {
        switch (source) {
            case MOTOR1: return "motor 1 (dih1)";
            case MOTOR2: return "motor 2 (dih2)";
            case BOTH: return "average of both";
            default: return "invalid (" + source + ")";
        }
    }

    /**
     * The fault with these readings, or null when they are usable. velocity2 is NaN when motor 2 is not
     * available.
     */
    public static String fault(int source, double velocity1, double velocity2) {
        if (!valid(source)) return "Encoder source must be 1 (dih1), 2 (dih2) or 3 (both), not " + source + ".";
        if (source != MOTOR2 && !Double.isFinite(velocity1)) return "Encoder 1 (dih1) gives no reading.";
        if (source != MOTOR1 && !Double.isFinite(velocity2)) return "Encoder 2 (dih2) gives no reading: is dih2 configured?";
        if (source != BOTH) return null;
        double a = Math.abs(velocity1), b = Math.abs(velocity2);
        if (a < STILL_TPS && b > MOVING_TPS) {
            return String.format(Locale.US, "Encoder 1 (dih1) reads %.0f t/s while encoder 2 reads %.0f: encoder 1 is broken or unplugged. Use source 2.", velocity1, velocity2);
        }
        if (b < STILL_TPS && a > MOVING_TPS) {
            return String.format(Locale.US, "Encoder 2 (dih2) reads %.0f t/s while encoder 1 reads %.0f: encoder 2 is broken or unplugged. Use source 1.", velocity2, velocity1);
        }
        double limit = Math.max(MIN_MISMATCH_TPS, MAX_MISMATCH_SHARE * (a + b) / 2);
        if (Math.abs(velocity1 - velocity2) > limit) {
            return String.format(Locale.US, "Encoders disagree: dih1 %.0f t/s, dih2 %.0f t/s (limit %.0f). Check a reversed or slipping encoder, or use one source.", velocity1, velocity2, limit);
        }
        return null;
    }

    /** The speed from the chosen source; call {@link #fault} first (NaN when the readings are unusable). */
    public static double velocity(int source, double velocity1, double velocity2) {
        if (fault(source, velocity1, velocity2) != null) return Double.NaN;
        switch (source) {
            case MOTOR1: return velocity1;
            case MOTOR2: return velocity2;
            default: return (velocity1 + velocity2) / 2;
        }
    }
}
