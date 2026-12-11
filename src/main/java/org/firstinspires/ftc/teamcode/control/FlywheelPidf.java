package org.firstinspires.ftc.teamcode.control;

/** Power-domain PIDF. Velocity is ticks/s, dt is seconds; D acts on measured velocity. */
public final class FlywheelPidf {
    private double integral, previousVelocity, derivative;
    private boolean initialized;

    public void reset() {
        integral = derivative = 0;
        initialized = false;
    }

    public double update(double target, double velocity, double dt, double p, double i,
                         double d, double f, double ks, double zone, double limit,
                         double voltageScale, double maxPower) {
        if (!Double.isFinite(target) || !Double.isFinite(velocity)
                || !Double.isFinite(dt) || dt <= 0 || dt > 0.25
                || !Double.isFinite(voltageScale) || voltageScale <= 0) {
            reset();
            return 0;
        }
        if (target <= 0) { reset(); return 0; }
        double error = target - velocity;
        double rawDerivative = initialized ? (velocity - previousVelocity) / dt : 0;
        derivative += dt / (0.06 + dt) * (rawDerivative - derivative);
        previousVelocity = velocity;
        initialized = true;
        double next = Math.abs(error) <= zone ? clip(integral + error * dt, -limit, limit) : 0;
        double base = ks + f * target + p * error - d * derivative;
        double proposed = (base + i * next) * voltageScale;
        // Do not wind up while saturated; allow the integral to unwind.
        if ((proposed >= 0 && proposed <= maxPower)
                || (proposed > maxPower && error < 0) || (proposed < 0 && error > 0)) {
            integral = next;
        }
        if (Math.abs(error) > zone) integral = 0;
        double output = (base + i * integral) * voltageScale;
        if (!Double.isFinite(output)) { reset(); return 0; }
        return clip(output, 0, maxPower);
    }

    private static double clip(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
