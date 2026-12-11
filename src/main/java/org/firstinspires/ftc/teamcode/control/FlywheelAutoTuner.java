package org.firstinspires.ftc.teamcode.control;

import java.util.List;

/** Hardware-independent identification and bounded brute-force replay search. */
public final class FlywheelAutoTuner {
    /** Burst spin-up time (s): the block stays closed this long so the flywheel settles at the target first. */
    public static final double SPIN_UP_SECONDS = 4;
    private static final double MAX_CALIBRATION_ERROR = .60;

    public static final class Gains {
        public final double p, i, d, f;
        /** Bang-bang band (ticks/s): full power below target - bang, 0 above target + bang; 0 = off. */
        public final double bang;
        public Gains(double p, double i, double d, double f) { this(p, i, d, f, 0); }
        public Gains(double p, double i, double d, double f, double bang) {
            if (!valid(p) || !valid(i) || !valid(d) || !valid(f) || !valid(bang))
                throw new IllegalArgumentException("Gains must be finite and nonnegative");
            this.p = p; this.i = i; this.d = d; this.f = f; this.bang = bang;
        }
        public Gains withBang(double bang) { return new Gains(p, i, d, f, bang); }
        private static boolean valid(double n) { return Double.isFinite(n) && n >= 0; }
        @Override public String toString() {
            return String.format(java.util.Locale.US, "P=%.4f I=%.6f D=%.7f F=%.10f bang=%.0f", p, i, d, f, bang);
        }
    }

    /** One measured transition. Power and voltage belong to the preceding interval. */
    public static final class Sample {
        public final double dt, before, after, power, voltage;
        public Sample(double dt, double before, double after, double power, double voltage) {
            if (!Double.isFinite(dt) || dt <= 0 || dt > .25 || !Double.isFinite(before)
                    || !Double.isFinite(after) || !Double.isFinite(power) || power < 0 || power > 1
                    || !Double.isFinite(voltage) || voltage < 8 || voltage > 16)
                throw new IllegalArgumentException("Invalid motor sample or loop interval");
            this.dt = dt; this.before = before; this.after = after;
            this.power = power; this.voltage = voltage;
        }
    }

    public static final class Model {
        public final double drive, drag, friction, error;
        public Model(double drive, double drag, double friction, double error) {
            this.drive = drive; this.drag = drag; this.friction = friction; this.error = error;
        }
        public double next(double velocity, double power, double voltage, double dt) {
            return Math.max(0, velocity + dt * (drive * power * voltage / 12 - drag * velocity - friction));
        }
    }

    // Fit acceleration = drive * normalized power - drag * velocity - friction.
    // Use alternating transitions for held-out residual validation.
    public static Model identify(List<Sample> samples) {
        if (samples.size() < 40) throw new IllegalArgumentException("Too few calibration samples");
        double[][] matrix = new double[3][4];
        for (int n = 0; n < samples.size(); n += 2) {
            Sample s = samples.get(n);
            if (s.before < 100) continue; // static friction is nonlinear near rest
            double[] x = {s.power * s.voltage / 12, -s.before, -1};
            double y = (s.after - s.before) / s.dt;
            for (int r = 0; r < 3; r++) {
                for (int c = 0; c < 3; c++) matrix[r][c] += x[r] * x[c];
                matrix[r][3] += x[r] * y;
            }
        }
        for (int c = 0; c < 3; c++) {
            int pivot = c;
            for (int r = c + 1; r < 3; r++)
                if (Math.abs(matrix[r][c]) > Math.abs(matrix[pivot][c])) pivot = r;
            double[] row = matrix[c]; matrix[c] = matrix[pivot]; matrix[pivot] = row;
            double divisor = matrix[c][c];
            if (Math.abs(divisor) < 1e-8) throw new IllegalArgumentException("Calibration lacks excitation");
            for (int k = c; k < 4; k++) matrix[c][k] /= divisor;
            for (int r = 0; r < 3; r++) if (r != c) {
                double factor = matrix[r][c];
                for (int k = c; k < 4; k++) matrix[r][k] -= factor * matrix[c][k];
            }
        }
        double a = matrix[0][3], b = matrix[1][3], c = matrix[2][3];
        if (!Double.isFinite(a + b + c) || a <= 0 || b <= 0 || c < -a * .1)
            throw new IllegalArgumentException("Unphysical calibration; check encoder direction/data");
        Model model = new Model(a, b, Math.max(0, c), 0);
        double residual = 0, signal = 0;
        for (int n = 1; n < samples.size(); n += 2) {
            Sample s = samples.get(n);
            residual += Math.pow(model.next(s.before, s.power, s.voltage, s.dt) - s.after, 2);
            signal += Math.pow(s.after - s.before, 2);
        }
        double error = Math.sqrt(residual / Math.max(1, signal));
        if (error > MAX_CALIBRATION_ERROR)
            throw new IllegalArgumentException("Calibration too noisy or model inaccurate: " + error);
        return new Model(model.drive, model.drag, model.friction, error);
    }

    public final double target, ks, zone, integralLimit, maxPower;
    public final Model model;
    /** The match controller settings the bursts are replayed with (bang-bang, write hold, ...). */
    public final FlywheelController.Settings settings;
    /** Extra loops between a power write and its effect, identified from the bursts' spin-up (0-3). */
    public final int delayLoops;
    /** delayLoops x the median loop period (s). */
    public final double delaySeconds;
    /** Residual of the spin-up fit for each tried delay 0..MAX_DELAY_LOOPS (relative, 1 = no delay). */
    public final double[] delayResiduals;
    static final int MAX_DELAY_LOOPS = 3;
    /**
     * Bang-bang bands tried on each leader after the search (ticks/s, 0 = off). With a delay a narrow band
     * makes the wheel hunt (simulated: 2 loops of delay, band 40 = 5x the loss of no bang-bang).
     */
    static final double[] BANG_LEVELS = {60, 80, 100, 120, 150, 200, 300};
    /**
     * Weight of the speed when a ball hits the wheel (what sets its exit speed): mean relative error at the
     * hits x this, added to the time-weighted loss. A hit = a drop the model cannot explain larger than
     * hitDrop(target) in one loop, after the cue (the start of each run of such loops).
     */
    public static final double HIT_WEIGHT = 1;
    public static double hitDrop(double target) { return Math.max(40, .04 * target); }
    static final int STARTS = 4, LEVELS = 20;
    static final double P_STEP = .005, I_STEP = .0004, D_STEP = .0001;
    private static final int COARSE_AXIS_POINTS = 11;
    static final int COARSE_GRID_COUNT = 21 * COARSE_AXIS_POINTS * COARSE_AXIS_POINTS * COARSE_AXIS_POINTS;
    static final int ANCHOR_COUNT = 6 * 4 * 4 * 4, NEIGHBOR_COUNT = 81;
    /** Neighbor whose four offsets are all zero, i.e. the level's center itself. */
    static final int CENTER_NEIGHBOR = NEIGHBOR_COUNT / 2;
    /**
     * Evaluation order: anchors first (sensible gains near the model's feedforward, so the pruning
     * cutoff is tight from the start), then the coarse grid, then the multi-level refinement.
     */
    static final int REFINEMENT_START = ANCHOR_COUNT + COARSE_GRID_COUNT;
    public static final int CANDIDATE_COUNT = COARSE_GRID_COUNT + ANCHOR_COUNT
            + STARTS * LEVELS * NEIGHBOR_COUNT;
    private static final double[] ANCHOR_P = {0, .0001, .0003, .001, .003, .01};
    private static final double[] ANCHOR_I = {0, .0001, .0005, .002};
    private static final double[] ANCHOR_D = {0, .00001, .00005, .0002};
    // Large enough that the shortlist still finds 3 clearly different gains when the best ones cluster.
    private static final int POOL = 256;
    private final java.util.List<Gains> poolGains = new java.util.ArrayList<>();
    private final java.util.List<Double> poolScores = new java.util.ArrayList<>();
    private final Gains[] leaders = new Gains[STARTS];
    private final double[] leaderScores = new double[STARTS];
    // Center and step sizes used by each lane's previous refinement level.
    private final Gains[] levelCenters = new Gains[STARTS];
    private final double[][] levelSteps = new double[STARTS][];
    // Bursts as primitive arrays: replaying them is the hot loop of the search.
    private final double[][] burstDt, burstVoltage, disturbances;
    private final boolean[][] hits;
    private final double[] burstStart, durations;
    private final FlywheelController replayController = new FlywheelController();
    private final double[] lagBuffer = new double[MAX_DELAY_LOOPS + 1];
    private boolean bangSwept;
    private final double fStep, nominalF, seedF;
    private Gains center;
    public int evaluated, pruned;
    public Gains best;
    public double bestScore, baselineScore;

    /** Old form: replays plain PIDF (no bang-bang, no write hold). */
    public FlywheelAutoTuner(Model model, List<List<Sample>> bursts, double target,
                             double ks, double zone, double integralLimit, double maxPower, Gains seed) {
        this(model, bursts, target, FlywheelController.Settings.plain(ks, zone, integralLimit, maxPower), seed);
    }

    public FlywheelAutoTuner(Model model, List<List<Sample>> bursts, double target,
                             FlywheelController.Settings settings, Gains seed) {
        if (bursts.size() < 4 || !Double.isFinite(target) || target <= 0
                || settings.maxPower <= 0 || settings.maxPower > 1) throw new IllegalArgumentException("Need at least four bursts and valid target/power");
        this.settings = settings.copy();
        this.model = model; this.target = target; this.ks = settings.ks; this.zone = settings.zone;
        this.integralLimit = settings.integralLimit; this.maxPower = settings.maxPower;
        delayResiduals = delayResiduals(model, bursts);
        delayLoops = pickDelay(delayResiduals);
        delaySeconds = delayLoops * medianDt(bursts);
        fStep = .1 * model.drag / model.drive;
        nominalF = model.drag / model.drive;
        seedF = seed.f;
        int count = bursts.size();
        burstDt = new double[count][];
        burstVoltage = new double[count][];
        disturbances = new double[count][];
        hits = new boolean[count][];
        burstStart = new double[count];
        durations = new double[count];
        for (int index = 0; index < count; index++) {
            List<Sample> burst = bursts.get(index);
            double duration = 0;
            double[] dt = new double[burst.size()], voltage = new double[burst.size()];
            double[] load = new double[burst.size()];
            boolean[] feed = new boolean[burst.size()];
            for (int n = 0; n < burst.size(); n++) {
                Sample sample = burst.get(n);
                feed[n] = duration >= SPIN_UP_SECONDS; // GartTuner opens the block at the spin-up cue: balls from here
                duration += sample.dt;
                dt[n] = sample.dt;
                voltage[n] = sample.voltage;
                // What the model cannot explain (the balls), with the power that really acted (delayed).
                double acting = n >= delayLoops ? burst.get(n - delayLoops).power : 0;
                load[n] = sample.after - model.next(sample.before, acting, sample.voltage, sample.dt);
            }
            hits[index] = hitStarts(load, feed, hitDrop(target));
            if (duration < 5) throw new IllegalArgumentException("Each burst needs at least five seconds");
            burstDt[index] = dt;
            burstVoltage[index] = voltage;
            disturbances[index] = load;
            burstStart[index] = burst.get(0).before;
            durations[index] = duration;
        }
        baselineScore = score(seed, Double.POSITIVE_INFINITY);
        best = quantize(seed);
        bestScore = score(best, Double.POSITIVE_INFINITY);
        java.util.Arrays.fill(leaderScores, Double.POSITIVE_INFINITY);
        retain(best, bestScore);
    }

    /** Bounded work per robot loop. Returns true after the complete search. */
    public boolean step(int budget) {
        return step(budget, Long.MAX_VALUE);
    }

    public boolean step(int budget, long deadlineNanos) {
        if (budget < 1) throw new IllegalArgumentException("Positive budget required");
        for (int n = 0; n < budget && evaluated < CANDIDATE_COUNT; n++) {
            if (deadlineNanos != Long.MAX_VALUE && System.nanoTime() - deadlineNanos >= 0) return false;
            int index = evaluated++;
            if (index < ANCHOR_COUNT) consider(anchorCandidate(index, nominalF, seedF));
            else if (index < REFINEMENT_START) consider(coarseCandidate(index - ANCHOR_COUNT, fStep));
            else refine(index - REFINEMENT_START);
        }
        return evaluated == CANDIDATE_COUNT;
    }

    /** True while the anchors or the coarse grid are still being evaluated. */
    public boolean inCoarseStage() {
        return evaluated < REFINEMENT_START;
    }

    /**
     * Ends the coarse stage early so the remaining time goes to refinement. Only used when the search
     * would otherwise hit its time limit before refining anything.
     */
    public void skipToRefinement() {
        if (evaluated < REFINEMENT_START) evaluated = REFINEMENT_START;
    }

    private void consider(Gains gains) {
        for (Gains leader : leaders) if (leader != null && same(leader, gains)) return;
        retain(gains, score(gains, leaderScores[STARTS - 1]));
    }

    private void refine(int index) {
        int group = index / NEIGHBOR_COUNT, neighbor = index % NEIGHBOR_COUNT;
        int lane = group % STARTS, level = group / STARTS + 1;
        if (neighbor == 0) {
            center = leaders[lane];
            double[] steps = refinementSteps(fStep, level);
            if (center != null && levelCenters[lane] != null && same(center, levelCenters[lane])
                    && java.util.Arrays.equals(steps, levelSteps[lane])) {
                // This lane's previous level used the same center and step sizes and found nothing
                // better, so all 81 candidates and their scores would repeat exactly.
                evaluated += NEIGHBOR_COUNT - 1;
                center = null;
                return;
            }
            levelCenters[lane] = center;
            levelSteps[lane] = steps;
        }
        if (center == null || neighbor == CENTER_NEIGHBOR) return;
        Gains gains = refinementCandidate(center, fStep, level, neighbor);
        // Re-scoring the center or the current leader can never beat the leader's own score.
        if (same(gains, center) || (leaders[lane] != null && same(gains, leaders[lane]))) return;
        double loss = score(gains, leaderScores[lane]);
        if (loss < leaderScores[lane]) {
            leaders[lane] = gains;
            leaderScores[lane] = loss;
            updateBest(gains, loss);
        }
    }

    static boolean same(Gains a, Gains b) {
        return a.p == b.p && a.i == b.i && a.d == b.d && a.f == b.f && a.bang == b.bang;
    }

    private void retain(Gains gains, double loss) {
        for (Gains leader : leaders) {
            if (leader != null && same(gains, leader)) return;
        }
        for (int n = 0; n < STARTS; n++) {
            if (loss >= leaderScores[n]) continue;
            System.arraycopy(leaders, n, leaders, n + 1, STARTS - n - 1);
            System.arraycopy(leaderScores, n, leaderScores, n + 1, STARTS - n - 1);
            leaders[n] = gains;
            leaderScores[n] = loss;
            updateBest(gains, loss);
            return;
        }
    }

    private void updateBest(Gains gains, double loss) {
        if (loss < bestScore) {
            bestScore = loss;
            best = gains;
        }
    }

    static Gains coarseCandidate(int index, double fStep) {
        int f = index % COARSE_AXIS_POINTS;
        index /= COARSE_AXIS_POINTS;
        int d = index % COARSE_AXIS_POINTS;
        index /= COARSE_AXIS_POINTS;
        int i = index % COARSE_AXIS_POINTS;
        int p = index / COARSE_AXIS_POINTS;
        return quantize(new Gains(p * P_STEP, i * I_STEP, d * D_STEP, (5 + f) * fStep));
    }

    static Gains anchorCandidate(int index, double nominalF, double seedF) {
        double[] feedforward = {nominalF * .8, nominalF, nominalF * 1.2, seedF};
        return quantize(new Gains(ANCHOR_P[index / 64], ANCHOR_I[index / 16 % 4],
                ANCHOR_D[index / 4 % 4], feedforward[index % 4]));
    }

    static Gains refinementCandidate(Gains center, double fStep, int level, int neighbor) {
        return quantize(new Gains(
                around(center.p, levelStep(P_STEP, 1e-4, level), neighbor / 27),
                around(center.i, levelStep(I_STEP, 1e-6, level), neighbor / 9 % 3),
                around(center.d, levelStep(D_STEP, 1e-7, level), neighbor / 3 % 3),
                around(center.f, levelStep(fStep, 1e-10, level), neighbor % 3)));
    }

    /** The P, I, D and F step sizes that refinementCandidate uses at this level. */
    static double[] refinementSteps(double fStep, int level) {
        return new double[]{levelStep(P_STEP, 1e-4, level), levelStep(I_STEP, 1e-6, level),
                levelStep(D_STEP, 1e-7, level), levelStep(fStep, 1e-10, level)};
    }

    private static double levelStep(double coarse, double minimum, int level) {
        return level == LEVELS ? minimum : Math.max(minimum, Math.scalb(coarse, -level));
    }

    static Gains quantize(Gains gains) {
        return new Gains(Math.min(1000, Math.round(gains.p * 1e4)) / 1e4,
                Math.min(4000, Math.round(gains.i * 1e6)) / 1e6,
                Math.min(10000, Math.round(gains.d * 1e7)) / 1e7,
                Math.round(gains.f * 1e10) / 1e10, Math.round(gains.bang));
    }

    private static double around(double value, double step, int offset) {
        return Math.max(0, value + (offset - 1) * step);
    }

    public double power(FlywheelPidf controller, Gains gains, double velocity, double dt, double voltage) {
        return controller.update(target, velocity, dt, gains.p, gains.i, gains.d, gains.f,
                ks, zone, integralLimit, 12 / voltage, maxPower);
    }

    private double score(Gains gains, double cutoff) {
        double total = 0;
        int bursts = burstDt.length;
        for (int index = 0; index < burstDt.length; index++) {
            double[] dt = burstDt[index], voltage = burstVoltage[index], load = disturbances[index];
            double duration = durations[index];
            replayController.reset();
            java.util.Arrays.fill(lagBuffer, 0);
            boolean[] hit = hits[index];
            double velocity = burstStart[index], previousPower = 0, elapsed = 0, cost = 0, hitError = 0;
            int hitCount = 0;
            for (int n = 0; n < dt.length; n++) {
                if (hit[n]) { hitError += Math.abs(target - velocity) / target; hitCount++; }
                double power = replayController.update(target, velocity, dt[n], voltage[n], gains, settings);
                // The wheel feels the power written delayLoops loops ago.
                lagBuffer[n % (delayLoops + 1)] = power;
                double acting = n >= delayLoops ? lagBuffer[(n - delayLoops) % (delayLoops + 1)] : 0;
                velocity = Math.max(0, model.next(velocity, acting, voltage[n], dt[n]) + load[n]);
                elapsed += dt[n];
                cost += loss(target, velocity, power - previousPower, elapsed) * dt[n] / duration;
                previousPower = power;
                if (!Double.isFinite(cost) || total + cost / bursts >= cutoff) { pruned++; return Double.POSITIVE_INFINITY; }
            }
            if (hitCount > 0) cost += HIT_WEIGHT * hitError / hitCount;
            total += cost / bursts; // Equal weight for every burst (1–4 balls, each count recorded as often).
        }
        if (Double.isFinite(total)) remember(gains, total);
        return total;
    }

    /** Keeps the best POOL distinct gains for {@link #shortlist}. */
    private void remember(Gains gains, double loss) {
        for (Gains existing : poolGains) if (same(existing, gains)) return;
        int at = 0;
        while (at < poolScores.size() && poolScores.get(at) <= loss) at++;
        if (at >= POOL) return;
        poolGains.add(at, gains);
        poolScores.add(at, loss);
        if (poolGains.size() > POOL) {
            poolGains.remove(POOL);
            poolScores.remove(POOL);
        }
    }

    /**
     * Up to count clearly different gains, best simulated loss first: the live check runs each on the robot.
     * Gains within 10% of a better one in P, I, D and F are skipped (testing both would teach nothing).
     */
    public java.util.List<Gains> shortlist(int count) {
        java.util.List<Gains> result = new java.util.ArrayList<>();
        for (Gains candidate : poolGains) {
            boolean distinct = true;
            for (Gains chosen : result) if (similar(chosen, candidate)) distinct = false;
            if (distinct) result.add(candidate);
            if (result.size() == count) break;
        }
        if (result.isEmpty()) result.add(best);
        return result;
    }

    /** Simulated loss of these gains on the recorded bursts (lower is better). */
    public double simulatedScore(Gains gains) {
        return score(gains, Double.POSITIVE_INFINITY);
    }

    /**
     * Within 10% (or a fifth of a coarse grid step, for gains near 0) in every gain: the robot could not tell
     * them apart, so only the better one is live-checked.
     */
    static boolean similar(Gains a, Gains b) {
        return close(a.p, b.p, P_STEP / 5) && close(a.i, b.i, I_STEP / 4) && close(a.d, b.d, D_STEP / 4)
                && close(a.f, b.f, 0) && Math.abs(a.bang - b.bang) <= 15;
    }

    /**
     * After the search (also when it was cut by the time limit): tries each bang-bang band on each leader
     * (the search itself runs without bang-bang) and keeps the best. The leaders themselves stay, so the
     * result can only get better in simulation. Cheap (STARTS x BANG_LEVELS replays). Runs once.
     */
    public void sweepBangBang() {
        if (bangSwept) return;
        bangSwept = true;
        Gains[] lanes = leaders.clone();
        for (Gains leader : lanes) {
            if (leader == null) continue;
            for (double band : BANG_LEVELS) {
                Gains gains = leader.withBang(band);
                double loss = score(gains, Double.POSITIVE_INFINITY);
                if (Double.isFinite(loss)) retain(gains, loss);
            }
        }
    }

    /** First loop of each run of unexplained drops larger than drop, after the cue. */
    static boolean[] hitStarts(double[] load, boolean[] feeding, double drop) {
        boolean[] start = new boolean[load.length];
        boolean previous = false;
        for (int n = 0; n < load.length; n++) {
            boolean now = feeding[n] && load[n] < -drop;
            start[n] = now && !previous;
            previous = now;
        }
        return start;
    }

    /** Spin-up residual (before the cue, no balls) for each delay, relative to delay 0. */
    static double[] delayResiduals(Model model, List<List<Sample>> bursts) {
        double[] residual = new double[MAX_DELAY_LOOPS + 1];
        for (int k = 0; k <= MAX_DELAY_LOOPS; k++) {
            for (List<Sample> burst : bursts) {
                double elapsed = 0;
                for (int n = 0; n < burst.size(); n++) {
                    Sample s = burst.get(n);
                    elapsed += s.dt;
                    if (elapsed >= SPIN_UP_SECONDS) break;
                    if (n < MAX_DELAY_LOOPS || s.before < 100) continue; // same samples for every k
                    Sample source = burst.get(n - k);
                    double error = model.next(s.before, source.power, source.voltage, s.dt) - s.after;
                    residual[k] += error * error;
                }
            }
        }
        double base = residual[0];
        for (int k = 0; k <= MAX_DELAY_LOOPS; k++) residual[k] = base > 0 ? residual[k] / base : 1;
        return residual;
    }

    /** Smallest delay whose residual is within 3% of the best one (noise must not add a delay). */
    static int pickDelay(double[] residual) {
        double best = Double.POSITIVE_INFINITY;
        for (double r : residual) if (Double.isFinite(r)) best = Math.min(best, r);
        for (int k = 0; k < residual.length; k++) if (residual[k] <= best * 1.03) return k;
        return 0;
    }

    private static double medianDt(List<List<Sample>> bursts) {
        java.util.List<Double> all = new java.util.ArrayList<>();
        for (List<Sample> burst : bursts) for (Sample s : burst) all.add(s.dt);
        if (all.isEmpty()) return 0;
        java.util.Collections.sort(all);
        return all.get(all.size() / 2);
    }

    private static boolean close(double a, double b, double floor) {
        return Math.abs(a - b) <= Math.max(floor, .1 * Math.max(Math.abs(a), Math.abs(b))) + 1e-12;
    }

    public static double loss(double target, double velocity, double powerChange, double elapsed) {
        double error = (target - velocity) / target;
        // Emphasize shooting/recovery after the spin-up cue.
        return (elapsed < SPIN_UP_SECONDS ? .2 : 1) * (Math.abs(error) + 2 * error * error
                + (error < 0 ? -error : 0)) + .015 * Math.abs(powerChange);
    }

    /**
     * Loss of a burst measured on the robot, the same terms as the search: time-weighted loss plus the speed at
     * each ball hit (found with this tuner's model and delay, so a coasting wheel is not taken for a ball).
     */
    public double liveScore(List<Sample> samples) {
        double elapsed = 0, cost = 0, previous = 0, hitError = 0;
        int hitCount = 0;
        boolean dropping = false;
        for (int n = 0; n < samples.size(); n++) {
            Sample s = samples.get(n);
            double acting = n >= delayLoops ? samples.get(n - delayLoops).power : 0;
            double load = s.after - model.next(s.before, acting, s.voltage, s.dt);
            boolean drop = elapsed >= SPIN_UP_SECONDS && load < -hitDrop(target);
            if (drop && !dropping) { hitError += Math.abs(target - s.before) / target; hitCount++; }
            dropping = drop;
            elapsed += s.dt;
            cost += loss(target, s.after, s.power - previous, elapsed) * s.dt;
            previous = s.power;
        }
        // Same weight as in the search: the search loss is per second, this one is integrated over the burst.
        if (hitCount > 0) cost += HIT_WEIGHT * hitError / hitCount * elapsed;
        return cost;
    }

    /** Time-weighted loss only (no model needed). */
    public static double measuredScore(List<Sample> samples, double target) {
        double elapsed = 0, cost = 0, previous = 0;
        for (Sample s : samples) {
            elapsed += s.dt;
            cost += loss(target, s.after, s.power - previous, elapsed) * s.dt;
            previous = s.power;
        }
        // Integrated loss: extra idle time after recovery cannot dilute a bad burst.
        return cost;
    }
}
