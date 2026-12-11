package org.firstinspires.ftc.teamcode.control;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Random;
import org.firstinspires.ftc.teamcode.control.FlywheelAutoTuner.Gains;
import org.firstinspires.ftc.teamcode.control.FlywheelAutoTuner.Sample;

/**
 * The match flywheel controller (bang-bang, write hold) and the tuner's dead-time identification,
 * hit-speed loss and bang-bang band sweep, on a test wheel whose power acts DELAY loops late and whose balls hit
 * 0.15-0.25 s after the block opens. Plain main, no JUnit.
 */
public final class FlywheelMatchControllerSimulation {
    private static final double TARGET = 1500, CAP = .85, DRIVE = 9000, DRAG = 3, KS = .036;
    /** Time between balls (s): GAP_SLOW like a hand-fed tuner burst, GAP_FAST like a full intake. */
    static double gap = .35;
    /** The robot's current setup: bang-bang ±80. */
    private static final Gains SEED = new Gains(.004, .001, .00005, .000367, 80);

    private static void check(boolean ok, String message) {
        if (!ok) throw new AssertionError(message);
    }

    private static FlywheelController.Settings match() {
        FlywheelController.Settings s = FlywheelController.Settings.plain(KS, 1000, 1200, CAP);
        s.powerDeadband = .01; s.writeInterval = .04; s.immediateWriteStep = .1;
        return s;
    }

    private static List<Sample> calibration() {
        List<Sample> samples = new ArrayList<>();
        double velocity = 0;
        double[] levels = {.3, .65, .4, 1, .5, .8, .35, .7};
        for (int n = 0; n < 96; n++) {
            double power = CAP * levels[n / 12];
            double next = Math.max(0, velocity + .1 * (DRIVE * power - DRAG * velocity - DRIVE * KS));
            samples.add(new Sample(.1, velocity, next, power, 12));
            velocity = next;
        }
        return samples;
    }

    /** One burst on the test wheel driven by the match controller; power acts `delay` loops late. */
    static List<Sample> burst(Gains gains, FlywheelController.Settings s, int balls, int delay, long seed) {
        Random random = new Random(seed);
        FlywheelController controller = new FlywheelController();
        List<Sample> samples = new ArrayList<>();
        List<Double> history = new ArrayList<>(); // power written at the end of each loop
        double velocity = 0, measured = 0, elapsed = 0, written = 0;
        int fired = 0, n = 0;
        double[] hits = new double[balls];
        for (int b = 0; b < balls; b++) hits[b] = FlywheelAutoTuner.SPIN_UP_SECONDS + .15 + random.nextDouble() * .1 + b * gap;
        while (elapsed < FlywheelAutoTuner.SPIN_UP_SECONDS + 5) {
            double dt = .018 + random.nextDouble() * .006;
            double before = measured;
            int source = n - 1 - delay; // the power written `delay` loops before the last one
            double acting = source >= 0 ? history.get(source) : 0;
            velocity = Math.max(0, velocity + dt * (DRIVE * acting - DRAG * velocity - DRIVE * KS));
            elapsed += dt;
            while (fired < balls && elapsed >= hits[fired]) {
                velocity = Math.max(0, velocity - (220 + random.nextDouble() * 80));
                fired++;
            }
            measured = velocity + random.nextGaussian() * 3;
            samples.add(new Sample(dt, before, measured, written, 12));
            written = controller.update(TARGET, measured, dt, 12, gains, s);
            check(Double.isFinite(written) && written >= 0 && written <= CAP, "bounded power");
            history.add(written);
            n++;
        }
        check(fired == balls, "all balls fired");
        return samples;
    }

    private static void controllerChecks() {
        FlywheelController.Settings s = match();
        FlywheelController c = new FlywheelController();
        check(c.update(TARGET, 0, .02, 12, SEED, s) == CAP, "bang-bang below the band");
        check(c.update(TARGET, 1700, .02, 12, SEED, s) == 0, "bang-bang above the band");
        c.reset();
        check(c.update(TARGET, 1300, .02, 12, new Gains(.0005, 0, 0, .000367, 0), s) < CAP, "band 0 = no bang-bang");
        c.reset();
        double first = c.update(TARGET, 1490, .02, 12, SEED, s);
        double held = c.update(TARGET, 1480, .01, 12, SEED, s);
        check(held == first, "small change waits for the write slot");
        double later = c.update(TARGET, 1470, .04, 12, SEED, s);
        check(later != first, "written once the slot is due");
        check(c.update(0, 1000, .02, 12, SEED, s) == 0, "target 0 stops");
        System.out.println("controller: bang-bang band, write hold OK");
    }

    private static void delayChecks(FlywheelAutoTuner.Model model) {
        for (int delay = 0; delay <= 3; delay++) {
            List<List<Sample>> bursts = new ArrayList<>();
            for (int b = 1; b <= 4; b++) bursts.add(burst(SEED, match(), b, delay, 40 + b));
            FlywheelAutoTuner tuner = new FlywheelAutoTuner(model, bursts, TARGET, match(), SEED);
            System.out.printf(Locale.US, "delay %d loops: found %d (%.0f ms), residuals %s%n", delay, tuner.delayLoops,
                    tuner.delaySeconds * 1000, java.util.Arrays.toString(round(tuner.delayResiduals)));
            check(tuner.delayLoops == delay, "delay " + delay + " identified as " + tuner.delayLoops);
        }
    }

    private static double[] round(double[] values) {
        double[] out = new double[values.length];
        for (int n = 0; n < values.length; n++) out[n] = Math.round(values[n] * 1000) / 1000.0;
        return out;
    }

    private static double live(FlywheelAutoTuner tuner, Gains gains, int delay) {
        double total = 0;
        for (int b = 1; b <= 4; b++)
            for (int r = 0; r < 3; r++)
                total += tuner.liveScore(burst(gains, match(), b, delay, 500 + 10 * b + r));
        return total / 12;
    }

    private static void searchCheck(FlywheelAutoTuner.Model model, int delay) {
        List<List<Sample>> bursts = new ArrayList<>();
        for (int b = 1; b <= 4; b++) bursts.add(burst(SEED, match(), b, delay, 10 + b));
        for (int b = 1; b <= 4; b++) bursts.add(burst(SEED, match(), b, delay, 20 + b));
        FlywheelAutoTuner tuner = new FlywheelAutoTuner(model, bursts, TARGET, match(), SEED);
        while (!tuner.step(4096)) { }
        Gains searchedGains = tuner.best;
        double searchedScore = tuner.bestScore;
        tuner.sweepBangBang();
        check(tuner.bestScore <= searchedScore, "bang-bang sweep never worse in simulation");
        double seed = live(tuner, SEED, delay), searched = live(tuner, searchedGains, delay), swept = live(tuner, tuner.best, delay);
        System.out.printf(Locale.US, "delay %d: live loss seed %.4f, searched %.4f, + band sweep %.4f  (%s)%n",
                delay, seed, searched, swept, tuner.best);
        check(searched <= seed * 1.05, "searched gains no worse than the seed on the test wheel");
        check(swept <= searched * 1.05, "band sweep no worse on the test wheel");
        check(tuner.shortlist(3).size() >= 1, "shortlist");
    }

    public static void main(String[] args) {
        controllerChecks();
        FlywheelAutoTuner.Model model = FlywheelAutoTuner.identify(calibration());
        delayChecks(model);
        searchCheck(model, 0);
        searchCheck(model, 2);
        gap = Double.parseDouble(System.getProperty("gap", ".12"));
        System.out.println("balls " + gap + " s apart:");
        searchCheck(model, 2);
        System.out.println("FlywheelMatchControllerSimulation passed");
    }
}
