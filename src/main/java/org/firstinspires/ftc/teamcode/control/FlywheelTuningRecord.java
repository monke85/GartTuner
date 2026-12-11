package org.firstinspires.ftc.teamcode.control;

import org.firstinspires.ftc.teamcode.control.FlywheelAutoTuner.Gains;
import org.firstinspires.ftc.teamcode.control.FlywheelAutoTuner.Model;
import org.firstinspires.ftc.teamcode.control.FlywheelAutoTuner.Sample;

import java.util.ArrayList;
import java.util.List;

/**
 * Everything a flywheel tuning session has measured and decided, as plain arrays so Gson writes and reads it
 * without custom adapters. Saved after every step (see GartTuner) and loaded to resume a session after
 * a lost link or a restarted OpMode. Pure Java.
 */
public final class FlywheelTuningRecord {
    public static final String FILE = "flywheel-session.json";
    public static final int VERSION = 1;

    public int version = VERSION;
    public long savedAtMillis;
    public String stage;
    // Settings of the session
    public double target, cap, speedCap, ks, zone, integralLimit;
    public int encoderSource;
    /** 0 = both motors (also the default for older recordings). */
    public int driveMotor;
    /** {p, i, d, f, bang-bang band} (older files: {p, i, d, f}, recorded without bang-bang) */
    public double[] seed;
    /** Write hold: {powerDeadband, writeInterval s, immediateWriteStep}; null in older files (every power written). */
    public double[] controller;
    /** {drive, drag, friction, error}, null before calibration. */
    public double[] model;
    /** Samples as {dt, before, after, power, voltage}. */
    public double[][] calibration;
    public double[][][] baseline;
    // Live check
    public double[][] candidates;
    /** Per candidate, its recorded validation bursts. */
    public double[][][][] candidateBursts;
    public int round;
    public int[] roundOrder;
    public int orderPosition;
    /** Index of the chosen candidate, -1 before the result. */
    public int chosen = -1;
    public boolean passed, applied;
    public String java;

    public static double[] gains(Gains g) {
        return g == null ? null : new double[]{g.p, g.i, g.d, g.f, g.bang};
    }

    public static Gains gains(double[] g) {
        if (g == null || (g.length != 4 && g.length != 5)) return null;
        return new Gains(g[0], g[1], g[2], g[3], g.length == 5 ? g[4] : 0);
    }

    public static double[] controller(FlywheelController.Settings s) {
        return new double[]{s.powerDeadband, s.writeInterval, s.immediateWriteStep};
    }

    /** The session's controller settings; plain PIDF for files saved before they were recorded. */
    public static FlywheelController.Settings settings(FlywheelTuningRecord r) {
        FlywheelController.Settings s = FlywheelController.Settings.plain(r.ks, r.zone, r.integralLimit, r.cap);
        double[] c = r.controller;
        if (c != null && c.length == 3) {
            s.powerDeadband = c[0]; s.writeInterval = c[1]; s.immediateWriteStep = c[2];
        }
        return s;
    }

    public static double[] model(Model m) {
        return m == null ? null : new double[]{m.drive, m.drag, m.friction, m.error};
    }

    public static Model model(double[] m) {
        return m == null || m.length != 4 ? null : new Model(m[0], m[1], m[2], m[3]);
    }

    public static double[][] samples(List<Sample> samples) {
        double[][] data = new double[samples.size()][];
        for (int n = 0; n < samples.size(); n++) {
            Sample s = samples.get(n);
            data[n] = new double[]{s.dt, s.before, s.after, s.power, s.voltage};
        }
        return data;
    }

    /** Rebuilds the samples; invalid rows (a damaged file) are skipped. */
    public static List<Sample> samples(double[][] data) {
        List<Sample> samples = new ArrayList<>();
        if (data == null) return samples;
        for (double[] row : data) {
            if (row == null || row.length != 5) continue;
            try {
                samples.add(new Sample(row[0], row[1], row[2], row[3], row[4]));
            } catch (IllegalArgumentException ignored) {
                // skip
            }
        }
        return samples;
    }

    public static double[][][] bursts(List<List<Sample>> bursts) {
        double[][][] data = new double[bursts.size()][][];
        for (int n = 0; n < bursts.size(); n++) data[n] = samples(bursts.get(n));
        return data;
    }

    public static List<List<Sample>> bursts(double[][][] data) {
        List<List<Sample>> bursts = new ArrayList<>();
        if (data == null) return bursts;
        for (double[][] burst : data) bursts.add(samples(burst));
        return bursts;
    }
}
