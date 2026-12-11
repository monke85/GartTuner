package org.firstinspires.ftc.teamcode.control;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;
import org.firstinspires.ftc.teamcode.control.FlywheelAutoTuner.Gains;
import org.firstinspires.ftc.teamcode.control.FlywheelAutoTuner.Sample;

/** Standalone deterministic regression suite: runs with a JDK, no Android device or JUnit. */
public final class FlywheelAutoTunerSimulation {
    private static final double TARGET = 1500, CAP = .85;
    private static final Gains SEED = new Gains(.008, 0, 0, .000367);
    private static void check(boolean success, String message) {
        if (!success) throw new AssertionError(message);
    }

    private static List<Sample> calibration(double drive, double drag, double voltage) {
        List<Sample> samples = new ArrayList<>();
        double velocity = 0;
        double[] levels = {.3, .65, .4, 1, .5, .8, .35, .7};
        for (int n = 0; n < 96; n++) {
            double power = CAP * levels[n / 12];
            double next = Math.max(0, velocity + .1 * (drive * power * voltage / 12 - drag * velocity - drive * .036));
            samples.add(new Sample(.1, velocity, next, power, voltage));
            velocity = next;
        }
        return samples;
    }

    private static List<Sample> burst(Gains gains, int balls, double drive, double drag,
                                    double voltage, boolean noisy, long seed) {
        Random random = new Random(seed);
        FlywheelPidf controller = new FlywheelPidf();
        List<Sample> samples = new ArrayList<>();
        double velocity = 0, measured = 0, elapsed = 0;
        double power = controller.update(TARGET, 0, .02, gains.p, gains.i, gains.d, gains.f,
                .036, 1000, 1200, 12 / voltage, CAP);
        int fired = 0;
        while (elapsed < FlywheelAutoTuner.SPIN_UP_SECONDS + 5) {
            double dt = noisy ? .015 + random.nextDouble() * .01 : .02;
            double volts = voltage - (noisy ? .25 * elapsed / 8 : 0);
            double before = measured;
            // Separate plant, with load variation and slight speed-dependent loss in noisy cases.
            velocity = Math.max(0, velocity + dt * (drive * power * volts / 12 - drag * velocity
                    - drive * .036 - (noisy ? .00002 * velocity * velocity : 0)));
            elapsed += dt;
            if (fired < balls && elapsed >= FlywheelAutoTuner.SPIN_UP_SECONDS + .2 + fired * .35) {
                velocity = Math.max(0, velocity - (noisy ? 220 + random.nextDouble() * 100 : 260));
                fired++;
            }
            measured = velocity + (noisy ? random.nextGaussian() * 3 : 0);
            samples.add(new Sample(dt, before, measured, power, volts));
            power = controller.update(TARGET, measured, dt, gains.p, gains.i, gains.d, gains.f,
                    .036, 1000, 1200, 12 / volts, CAP);
            check(Double.isFinite(power) && power >= 0 && power <= CAP, "Bounded finite power");
        }
        check(fired == balls, "All shots injected");
        return samples;
    }

    private static void scenario(String name, double drive, double drag, double voltage, boolean noisy) {
        FlywheelAutoTuner.Model model = FlywheelAutoTuner.identify(calibration(drive, drag, voltage));
        check(Math.abs(model.drive / drive - 1) < .001, "Identify drive");
        check(Math.abs(model.drag / drag - 1) < .001, "Identify drag");
        List<List<Sample>> bursts = new ArrayList<>();
        for (int n = 1; n <= 4; n++) bursts.add(burst(SEED, n, drive, drag, voltage, noisy, 10 + n));
        FlywheelAutoTuner tuner = new FlywheelAutoTuner(model, bursts, TARGET, .036, 1000, 1200, CAP, SEED);
        int iterations = 0;
        while (!tuner.step(16)) check(++iterations < 3000, "Search bounded");
        check(tuner.evaluated == FlywheelAutoTuner.CANDIDATE_COUNT, "All sweep candidates evaluated");
        check(tuner.bestScore <= tuner.baselineScore, "Never lose incumbent");
        double before = 0, after = 0;
        for (int n = 1; n <= 4; n++) {
            double a = FlywheelAutoTuner.measuredScore(burst(SEED, n, drive, drag, voltage, noisy, 100 + n), TARGET);
            double b = FlywheelAutoTuner.measuredScore(burst(tuner.best, n, drive, drag, voltage, noisy, 100 + n), TARGET);
            check(b <= a * 1.1, name + ": regression for " + n + " balls: " + a + " -> " + b);
            before += a; after += b;
            System.out.printf(java.util.Locale.US, "%s, %d balls: %.5f -> %.5f%n", name, n, a, b);
        }
        check(after < before * .9, name + ": expected >=10% aggregate improvement");
        check(tuner.pruned > 0, "Early pruning exercised");
        System.out.println("  " + tuner.best + "; evaluated=" + tuner.evaluated + ", pruned=" + tuner.pruned);
    }

    private static void failureChecks() {
        FlywheelPidf c = new FlywheelPidf();
        check(c.update(1500, Double.NaN, .02, 1, 1, 1, 1, 0, 1000, 1200, 1, .85) == 0, "Bad encoder stops");
        check(c.update(1500, 0, .5, 1, 1, 1, 1, 0, 1000, 1200, 1, .85) == 0, "Stale loop stops");
        check(c.update(0, 1000, .02, 1, 1, 1, 1, 0, 1000, 1200, 1, .85) == 0, "Zero target stops");
        for (int n = 0; n < 500; n++) c.update(1500, 0, .02, .01, .01, 0, 0, 0, 2000, 1200, 1, .85);
        check(c.update(1500, 1600, .02, .01, .01, 0, 0, 0, 2000, 1200, 1, .85) == 0, "No integral windup");
        boolean failed = false;
        List<Sample> flat = new ArrayList<>();
        for (int n = 0; n < 60; n++) flat.add(new Sample(.1, 1000, 1000, .5, 12));
        try { FlywheelAutoTuner.identify(flat); } catch (IllegalArgumentException expected) { failed = true; }
        check(failed, "Reject unidentifiable model");
        failed = false;
        try { new Sample(.02, 0, 0, .5, Double.NaN); } catch (IllegalArgumentException expected) { failed = true; }
        check(failed, "Reject invalid voltage");
        failed = false;
        try { new FlywheelAutoTuner(new FlywheelAutoTuner.Model(9000, 3, 324, 0),
                new ArrayList<>(), TARGET, .036, 1000, 1200, CAP, SEED);
        } catch (IllegalArgumentException expected) { failed = true; }
        check(failed, "Require all four burst counts");

        // Match the on-robot ~100 ms identification bins against a faster, noisy plant.
        Random random = new Random(42);
        List<Sample> binned = new ArrayList<>();
        double actual = 0, observed = 0;
        double[] levels = {.3, .65, .4, 1, .5, .8, .35, .7};
        for (int n = 0; n < 96; n++) {
            double power = CAP * levels[n / 12];
            for (int k = 0; k < 5; k++) actual = Math.max(0, actual + .02 * (9000 * power - 3 * actual - 324));
            double nextObserved = actual + random.nextGaussian() * 3;
            binned.add(new Sample(.1, observed, nextObserved, power, 12));
            observed = nextObserved;
        }
        FlywheelAutoTuner.Model fit = FlywheelAutoTuner.identify(binned);
        check(Math.abs(fit.drive / 9000 - 1) < .15 && Math.abs(fit.drag / 3 - 1) < .15,
                "Identification tolerates binning and encoder noise");
        check(fit.error < .45, "Held-out noisy calibration accepted");

        List<Sample> original = burst(SEED, 4, 9000, 3, 12, false, 99);
        List<Sample> padded = new ArrayList<>(original);
        Sample last = original.get(original.size() - 1);
        for (int n = 0; n < 100; n++) padded.add(new Sample(.02, TARGET, TARGET, last.power, 12));
        check(FlywheelAutoTuner.measuredScore(padded, TARGET) >= FlywheelAutoTuner.measuredScore(original, TARGET),
                "Idle padding cannot hide burst loss");
    }

    public static void main(String[] args) {
        failureChecks();
        scenario("nominal", 9000, 3, 12, false);
        scenario("low voltage + noise + jitter", 9000, 3, 10.5, true);
        scenario("higher inertia + noise + jitter", 6000, 2, 13, true);
        System.out.println("PASS: all simulation and failure checks");
    }
}
