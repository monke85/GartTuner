package org.firstinspires.ftc.teamcode.control;

import org.firstinspires.ftc.teamcode.control.FlywheelAutoTuner.Gains;

/**
 * The whole match flywheel output, pure Java: bang-bang outside ±gains.bang (0 = off), PIDF inside it, and
 * the multi-rate write hold. Flywheel runs it on the robot, the auto-tuner replays recorded bursts through
 * it and GartTuner's bursts drive the wheel with it, so the tuner scores exactly the controller the match uses.
 */
public final class FlywheelController {
    /** Settings that are not searched (from Flywheel's Panels values). Times in seconds. */
    public static final class Settings {
        public double ks, zone = 1000, integralLimit = 1200, maxPower = 1;
        /** Power changes below powerDeadband are not written; below immediateWriteStep they wait writeInterval. */
        public double powerDeadband, writeInterval, immediateWriteStep = 1;

        /** Old tuner behaviour: every power written at once. */
        public static Settings plain(double ks, double zone, double integralLimit, double maxPower) {
            Settings s = new Settings();
            s.ks = ks; s.zone = zone; s.integralLimit = integralLimit; s.maxPower = maxPower;
            return s;
        }

        public Settings copy() {
            Settings s = plain(ks, zone, integralLimit, maxPower);
            s.powerDeadband = powerDeadband; s.writeInterval = writeInterval; s.immediateWriteStep = immediateWriteStep;
            return s;
        }
    }

    private final FlywheelPidf pidf = new FlywheelPidf();
    private double written, sinceWrite = Double.POSITIVE_INFINITY, lastTarget;

    public void reset() {
        pidf.reset();
        written = 0;
        sinceWrite = Double.POSITIVE_INFINITY;
        lastTarget = 0;
    }

    /** Power to apply this loop (the held value when the change waits for its write slot). */
    public double update(double target, double velocity, double dt, double voltage, Gains gains, Settings s) {
        sinceWrite += Double.isFinite(dt) ? dt : 0;
        if (!(target > 0) || !Double.isFinite(velocity) || !(dt > 0) || dt > .25 || !(voltage > 0)) {
            pidf.reset();
            lastTarget = 0;
            return write(0, s);
        }
        // Big target change: drop the old integral.
        if (Math.abs(target - lastTarget) > s.zone) pidf.reset();
        lastTarget = target;
        double error = target - velocity, out;
        if (gains.bang > 0 && error > gains.bang) {
            out = s.maxPower;   // spin up / recover after a shot as fast as possible
            pidf.reset();
        } else if (gains.bang > 0 && error < -gains.bang) {
            out = 0;            // too fast: let it coast down
            pidf.reset();
        } else {
            out = pidf.update(target, velocity, dt, gains.p, gains.i, gains.d, gains.f,
                    s.ks, s.zone, s.integralLimit, 12 / voltage, s.maxPower);
        }
        if (!Double.isFinite(out)) { reset(); return 0; }
        return write(Math.max(0, Math.min(s.maxPower, out)), s);
    }

    private double write(double power, Settings s) {
        boolean zeroChange = (power == 0) != (written == 0);
        double change = Math.abs(power - written);
        if (!zeroChange && change < s.powerDeadband) return written;
        if (!zeroChange && change < s.immediateWriteStep && sinceWrite < s.writeInterval) return written;
        written = power;
        sinceWrite = 0;
        return power;
    }
}
