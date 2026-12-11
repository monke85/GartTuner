package org.firstinspires.ftc.teamcode.control;

import com.google.gson.Gson;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.control.FlywheelAutoTuner.Gains;
import org.firstinspires.ftc.teamcode.control.FlywheelAutoTuner.Sample;
import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.IOException;
import java.io.InputStream;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import java.util.function.Consumer;
import java.util.function.DoubleConsumer;

/** Browser-based FTC flywheel tuner. Register a team subclass as a tuning OpMode. */
public abstract class FlywheelTunerOpMode extends OpMode {
    /** Adapter for the team's flywheel. Power bypasses its closed-loop controller during tuning. */
    public interface FlywheelHardware {
        double velocity1();
        default double velocity2() { return Double.NaN; }
        default boolean hasSecondMotor() { return false; }
        void setMotorPowers(double motor1, double motor2);
        default void setBrake(boolean brake) {}
        Gains currentGains();
        FlywheelController.Settings controllerSettings();
        default int encoderSource() { return FlywheelEncoders.MOTOR1; }
        default int driveMotor() { return hasSecondMotor() ? 0 : 1; }
        default boolean canApplyGains() { return false; }
        default void applyGains(Gains gains, FlywheelController.Settings settings, int driveMotor, int encoderSource) {}
        default void stop() {
            setMotorPowers(0, 0);
            setBrake(false);
        }
    }

    /** Optional feeder. A power of zero stops the feeder. */
    public interface IntakeFeed extends DoubleConsumer {
        default double feedScale() { return Double.NaN; }
        default void setFeedScale(double scale) {}
    }

    protected abstract FlywheelHardware createFlywheelHardware();
    protected IntakeFeed createIntakeFeed() { return null; }
    protected Consumer<Boolean> createBlocker() { return null; }
    protected boolean webToolsAllowed() { return true; }
    protected boolean brakeWhileWaiting() { return true; }
    protected double intakePower() { return 1; }
    protected double intakeLeadSeconds() { return 2; }
    protected DoubleConsumer createMatchLoad() { return null; }
    protected boolean matchLoadEnabled() { return false; }
    protected void setMatchLoadEnabled(boolean enabled) {}
    protected double matchLoadPower() { return 0; }
    protected String storageFolder() { return "FlywheelTuner"; }

    /** Twice the old 300 s: the search replays twice as many bursts, so each candidate costs twice as much. */
    private static final double SEARCH_LIMIT_SECONDS = 600;
    /** Recorded with the current gains: 1, 2, 3, 4 balls, twice. */
    private static final int BASELINE_BURSTS = 8;
    /** Distinct candidates the live check runs on the robot; the best two of them run a second round. */
    private static final int SHORTLIST = 3;
    private static final int SECOND_ROUND = 2;
    /** Validation bursts per candidate per round: 1, 2, 3, 4 balls. */
    private static final int BURSTS_PER_ROUND = 4;
    /** Search work per loop. The motors are off during the search, so the loop can spend most of its time here. */
    private static final long SEARCH_SLICE_NANOS = 30_000_000L;
    /** Past this share of the time limit, a search still in its coarse stage moves on to refinement. */
    private static final double REFINEMENT_RESERVE_FRACTION = 0.6;
    /** The web page polls every 100 ms, so rebuilding the JSON snapshots more often only costs loop time. */
    private static final long PUBLISH_INTERVAL_NANOS = 50_000_000L;
    /** Battery voltage is read every loop while a motor is under test, otherwise at this interval. */
    private static final double IDLE_VOLTAGE_INTERVAL = 0.1;
    private enum State { IDLE, CALIBRATE, READY, RECORD, REVIEW, SEARCH, RESULT, FAILED }
    private State state = State.IDLE;
    private FlywheelHardware flywheel;
    private DoubleConsumer matchLoad;
    private boolean driveLoadWritten, loadFlip;
    private IntakeFeed intake;
    private Consumer<Boolean> blocker;
    private List<LynxModule> hubs;
    private boolean brakeEnabled;
    private long lastPublishNanos, publishedRevision = -1;
    private double lastVoltageTime = Double.NEGATIVE_INFINITY;
    private VoltageSensor sensor;
    private FlywheelTunerServer server;
    private TunerStorage storage;
    private FlywheelTuningRecord saved;
    private String saveStatus = "";
    private final Gson gson = new com.google.gson.GsonBuilder().serializeSpecialFloatingPointValues().create();
    // Ghi được NaN (giá trị chưa đo) khi lưu phiên tune; new Gson() sẽ báo lỗi và dừng tune.
    private final ElapsedTime clock = new ElapsedTime();
    private final FlywheelController controller = new FlywheelController();
    /** Match controller settings of this session (Flywheel's at calibration, maxPower = cap). */
    private FlywheelController.Settings settings = FlywheelController.Settings.plain(0, 1000, 1200, 1);
    private final List<Sample> calibration = new ArrayList<>();
    private final List<List<Sample>> baseline = new ArrayList<>();
    private List<Sample> recording = new ArrayList<>();
    private FlywheelAutoTuner.Model model;
    private FlywheelAutoTuner tuner;
    private Gains seed;
    // Live check: candidates from the search, the bursts each one recorded, and the order they run in.
    private final List<Gains> candidates = new ArrayList<>();
    private final List<List<List<Sample>>> candidateBursts = new ArrayList<>();
    private final List<Integer> roundOrder = new ArrayList<>();
    private int round, orderPosition, chosen = -1;
    private int encoderSource = FlywheelEncoders.MOTOR1;
    private static final String NO_MOTOR2 = "This flywheel has one motor. Choose Motor 1.";
    /** 0 = both motors, 1 or 2 = only that motor. */
    private int driveMotor;
    private double target = 1500, cap = .85, speedCap = 3500, ks, zone, integralLimit;
    private double lastTime, phaseStart, previousVelocity, previousPower, previousVoltage;
    private double binTime, binStart, binPower, binVoltage;
    private double velocity, velocity1, velocity2, voltage, elapsed;
    private String encoderFault;
    private long revision;
    private boolean validating, passed, applied;
    private String message = "Calibrate without balls, then record " + BASELINE_BURSTS + " bursts.";

    @Override public final void init() {
        if (!webToolsAllowed()) throw new IllegalStateException("Flywheel tuner web tools are disabled.");
        flywheel = Objects.requireNonNull(createFlywheelHardware(), "Flywheel hardware is required");
        flywheel.setMotorPowers(0, 0);
        flywheel.setBrake(false);
        driveMotor = flywheel.hasSecondMotor() ? flywheel.driveMotor() : 1;
        encoderSource = flywheel.hasSecondMotor() && FlywheelEncoders.valid(flywheel.encoderSource())
                ? flywheel.encoderSource() : FlywheelEncoders.MOTOR1;
        intake = createIntakeFeed();
        if (intake != null) intake.accept(0);
        blocker = createBlocker();
        if (blocker != null) blocker.accept(false);
        matchLoad = createMatchLoad();
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        sensor = hardwareMap.voltageSensor.iterator().hasNext() ? hardwareMap.voltageSensor.iterator().next() : null;
        storage = new TunerStorage(new File(AppUtil.FIRST_FOLDER, storageFolder()));
        loadSaved();
        try {
            server = new FlywheelTunerServer(readAsset("flywheel-tuner/index.html"));
            server.start(1500, true);
        } catch (Exception failure) { throw new IllegalStateException("Cannot start tuner on port 24751", failure); }
        telemetry.addLine("GARTtuner: connect to robot Wi-Fi, open http://192.168.43.1:24751 (flywheel PIDF tuner)");
        if (saved != null) telemetry.addLine("A saved flywheel session can be resumed from the website.");
        telemetry.addLine("Press Driver Station Start, then use the website."); telemetry.update();
    }

    private String readAsset(String path) throws IOException {
        try (InputStream input = hardwareMap.appContext.getAssets().open(path)) {
            ByteArrayOutputStream bytes = new ByteArrayOutputStream();
            byte[] buffer = new byte[4096]; int length;
            while ((length = input.read(buffer)) != -1) bytes.write(buffer, 0, length);
            return bytes.toString("UTF-8");
        }
    }

    @Override public final void start() {
        clearBulkCache();
        lastTime = clock.seconds();
        readVelocity();
        previousVelocity = Double.isFinite(velocity) ? velocity : 0;
        previousVoltage = sensor == null ? Double.NaN : sensor.getVoltage();
        publishNow();
    }

    private void clearBulkCache() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
    }

    /** Speed from the chosen encoder(s); NaN with encoderFault set when the readings are unusable. */
    private void readVelocity() {
        velocity1 = flywheel.velocity1();
        velocity2 = flywheel.hasSecondMotor() ? flywheel.velocity2() : Double.NaN;
        encoderFault = FlywheelEncoders.fault(encoderSource, velocity1, velocity2);
        velocity = encoderFault == null ? FlywheelEncoders.velocity(encoderSource, velocity1, velocity2) : Double.NaN;
    }

    @Override public final void loop() {
        double now = clock.seconds(), dt = now - lastTime;
        if (dt < .015) return; // Fixed minimum sampling interval, independent of web polling.
        lastTime = now;
        clearBulkCache();
        readVelocity();
        boolean testing = state == State.CALIBRATE || state == State.RECORD;

        if (testing || !(voltage >= 8) || now - lastVoltageTime >= IDLE_VOLTAGE_INTERVAL) {
            // Every sample under test needs the voltage of its own interval; idle states only need a recent value.
            voltage = sensor == null ? Double.NaN : sensor.getVoltage();
            lastVoltageTime = now;
        }
        double power = 0;
        try {
            boolean moving = state == State.CALIBRATE || state == State.RECORD;
            if (moving) validateFlywheelReadings();
            if (moving && (dt > .25 || System.nanoTime() - server.lastContactNanos > 2_000_000_000L)) {
                // Motors stop this loop. Only the unfinished burst is lost: everything before it is saved.
                interrupt(dt > .25 ? "Control loop stalled" : "Browser connection lost");
            } else {
                // Capture the interval that just ended BEFORE processing a browser Stop.
                if (state == State.RECORD) recording.add(new Sample(dt, previousVelocity, velocity, previousPower, previousVoltage));
                if (state == State.CALIBRATE) {
                    new Sample(dt, previousVelocity, velocity, previousPower, previousVoltage);
                    binTime += dt; binPower += previousPower * previousVoltage / 12 * dt;
                    binVoltage += previousVoltage * dt;
                    if (binTime >= .1) {
                        double meanVoltage = binVoltage / binTime;
                        calibration.add(new Sample(binTime, binStart, velocity, Math.min(1, binPower / binTime * 12 / meanVoltage), meanVoltage));
                        binStart = velocity; binTime = binPower = binVoltage = 0;
                    }
                }
            }
            FlywheelTunerServer.Command command = server.poll();
            if (command != null && command.name.startsWith("matchLoad")) {
                // The header button on every tab: no revision check, allowed in any state.
                if (matchLoad != null) setMatchLoadEnabled(command.name.equals("matchLoadOn"));
                revision++;
            } else if (command != null && (command.revision == revision || command.name.equals("abort"))) {
                revision++;
                handle(command, now);
            }
            elapsed = Math.max(0, now - phaseStart);
            if (state == State.CALIBRATE) {
                double[] levels = {.3, .65, .4, 1, .5, .8, .35, .7};
                if (elapsed >= 9.6) {
                    model = FlywheelAutoTuner.identify(calibration);
                    if ((model.drive * cap * voltage / 12 - model.friction) / model.drag < target * 1.08)
                        throw new IllegalArgumentException("Target lacks power headroom; lower target or raise power limit.");
                    transition(State.READY, "Calibration complete. Prepare 1 ball; wait for both wheels to stop.");
                    save("calibrated");
                    updateExport();
                } else power = cap * levels[(int)(elapsed / 1.2)];
            } else if (state == State.RECORD) {
                if (elapsed >= 30) {
                    transition(State.READY, "30-second timeout. Recording discarded; retry this burst.");
                } else {
                    message = elapsed < FlywheelAutoTuner.SPIN_UP_SECONDS
                            ? "Spinning up. Feed after the " + (int) FlywheelAutoTuner.SPIN_UP_SECONDS + "-second cue."
                            : "Feed " + balls() + " ball(s), wait for recovery, then press Stop recording.";
                    Gains gains = gainsInUse();
                    // The match controller (bang-bang band of these gains, write hold), as the search replays it.
                    power = controller.update(target, velocity, dt, voltage, gains, settings);
                }
            } else if (state == State.SEARCH) {
                // Never run out of time before refining: the coarse grid alone only gives coarse gains.
                if (elapsed >= SEARCH_LIMIT_SECONDS * REFINEMENT_RESERVE_FRACTION && tuner.inCoarseStage())
                    tuner.skipToRefinement();
                if (elapsed >= SEARCH_LIMIT_SECONDS || tuner.step(4096, System.nanoTime() + SEARCH_SLICE_NANOS)) {
                    tuner.sweepBangBang(); // bang-bang bands on the best gains (cheap, also after the time limit)
                    startLiveCheck(tuner.evaluated < FlywheelAutoTuner.CANDIDATE_COUNT
                            ? "Search time limit reached. " : "Search complete. ");
                    updateExport();
                }
            }
            if ((state == State.CALIBRATE || state == State.RECORD) && elapsed > 2 && velocity < 50)
                throw new IllegalArgumentException("Missing/reversed/stalled encoder (" + FlywheelEncoders.name(encoderSource) + ").");
        } catch (IllegalArgumentException failure) {
            transition(State.FAILED, failure.getMessage()); power = 0;
        }
        boolean flywheelIdle = state != State.CALIBRATE && state != State.RECORD;
        boolean brake = brakeWhileWaiting() && flywheelIdle;
        if (brake != brakeEnabled) {
            flywheel.setBrake(brake);
            brakeEnabled = brake;
        }
        if (flywheelIdle) power = 0;
        flywheel.setMotorPowers(driveMotor == 2 ? 0 : power, driveMotor == 1 ? 0 : power);
        boolean loadEnabled = matchLoad != null && matchLoadEnabled();
        loadFlip = !loadFlip;
        if (loadEnabled || driveLoadWritten) {
            matchLoad.accept(loadEnabled && loadFlip ? Math.abs(matchLoadPower()) : 0);
            driveLoadWritten = loadEnabled;
        }
        previousPower = power; previousVelocity = Double.isFinite(velocity) ? velocity : 0; previousVoltage = voltage;
        boolean recordingNow = state == State.RECORD;
        double intakePower = intakePower();
        double intakeLeadSeconds = blocker == null ? 0 : Math.max(0, intakeLeadSeconds());
        if (intake != null) {
            double startFeeding = FlywheelAutoTuner.SPIN_UP_SECONDS - intakeLeadSeconds;
            intake.accept(recordingNow && elapsed >= startFeeding && intakePower > 0 ? intakePower : 0);
        }
        if (blocker != null) {
            blocker.accept(recordingNow && elapsed >= FlywheelAutoTuner.SPIN_UP_SECONDS
                    && (intake == null || intakePower > 0));
        }
        long nowNanos = System.nanoTime();
        if (revision != publishedRevision
                || nowNanos - lastPublishNanos >= PUBLISH_INTERVAL_NANOS) publishNow();
        telemetry.addLine("http://192.168.43.1:24751"); telemetry.addData("State", state);
        if (loadEnabled) telemetry.addLine("Match load ON: 0 / " + matchLoadPower()
                + String.format(java.util.Locale.US, " · loop %.0f ms", dt * 1000));
        telemetry.addLine(message);
        telemetry.addData("Speed (" + FlywheelEncoders.name(encoderSource) + ")", "%.0f", velocity);
        telemetry.addData("Encoder 1 / 2", "%.0f / %.0f", velocity1, velocity2);
        if (!saveStatus.isEmpty()) telemetry.addLine(saveStatus);
        telemetry.update();
    }

    /** Fastest reading of the encoders in use (a broken unused encoder is ignored). */
    private double usedSpeed() {
        double a = encoderSource != FlywheelEncoders.MOTOR2 && Double.isFinite(velocity1) ? Math.abs(velocity1) : 0;
        double b = FlywheelEncoders.usesMotor2(encoderSource) && Double.isFinite(velocity2) ? Math.abs(velocity2) : 0;
        return Math.max(a, b);
    }

    private void validateFlywheelReadings() {
        if (encoderFault != null) throw new IllegalArgumentException(encoderFault);
        if (!Double.isFinite(velocity) || !Double.isFinite(voltage) || voltage < 8 || voltage > 16)
            throw new IllegalArgumentException("Invalid encoder or battery reading.");
        if (Math.abs(velocity) > speedCap || usedSpeed() > speedCap)
            throw new IllegalArgumentException("Maximum velocity exceeded.");
    }

    /** A lost link or stalled loop while the wheel runs: stop and drop only the unfinished step. */
    private void interrupt(String reason) {
        if (state == State.RECORD) {
            transition(State.READY, reason + ": motors stopped and this burst was discarded (everything before it is saved). Record " + balls() + " ball(s) again.");
        } else if (state == State.CALIBRATE) {
            calibration.clear();
            transition(State.IDLE, reason + ": motors stopped and calibration was discarded. Start calibration again.");
        }
    }


    /** Rebuilds both JSON snapshots served to the web page. */
    private void publishNow() {
        publish();
        publishedRevision = revision;
        lastPublishNanos = System.nanoTime();
    }

    private void handle(FlywheelTunerServer.Command command, double now) {
        switch (command.name) {
            case "setFeedScale":
                if (intake != null && Double.isFinite(intake.feedScale())) intake.setFeedScale(command.feedScale);
                break;
            case "abort": transition(State.FAILED, "Aborted. Restart the OpMode to begin a new session (the saved session stays and can be resumed)."); break;
            case "calibrate":
                if (state != State.IDLE) return;
                if (!flywheel.hasSecondMotor() && (command.driveMotor != 1
                        || FlywheelEncoders.usesMotor2(command.encoderSource))) { message = NO_MOTOR2; return; }
                target = command.target; cap = command.cap; speedCap = command.speedCap;
                settings = flywheel.controllerSettings().copy();
                settings.maxPower = cap;
                ks = settings.ks; zone = settings.zone; integralLimit = settings.integralLimit;
                if (!Double.isFinite(target + cap + speedCap + ks + zone + integralLimit)
                        || target <= 100 || target > 10000 || speedCap <= target || speedCap > 15000
                        || cap < .25 || cap > 1 || ks < 0 || zone < 0 || integralLimit < 0)
                    throw new IllegalArgumentException("Invalid tuning settings.");
                if (FlywheelEncoders.valid(command.encoderSource)) encoderSource = command.encoderSource;
                readVelocity();
                if (encoderFault != null) { message = "Choose a working encoder before calibrating."; return; }
                if (!stopped()) { message = "Wait for the selected encoder(s) below 30 ticks/s."; return; }
                validateFlywheelReadings();
                driveMotor = command.driveMotor;
                seed = flywheel.currentGains();
                resetSession();
                binStart = velocity; binTime = binPower = binVoltage = 0;
                phaseStart = now; transition(State.CALIBRATE, "Calibrating without balls..."); break;
            case "resume":
                if (state != State.IDLE || saved == null) return;
                if (!flywheel.hasSecondMotor() && (saved.driveMotor != 1 || FlywheelEncoders.usesMotor2(saved.encoderSource))) {
                    message = "The saved session requires motor 2. Calibrate a new session.";
                    return;
                }
                resume(now); break;
            case "discard":
                if (state != State.IDLE) return;
                storage.delete(FlywheelTuningRecord.FILE);
                saved = null; message = "Saved session deleted. Calibrate to start a new one."; break;
            case "start":
                if (state != State.READY) return;
                if (!stopped()) { message = "Wait for both wheels below 30 ticks/s."; return; }
                validateFlywheelReadings();
                recording = new ArrayList<>(); controller.reset(); phaseStart = now;
                transition(State.RECORD, "Recording started."); break;
            case "stop":
                if (state == State.CALIBRATE) transition(State.FAILED, "Calibration stopped early. Restart the OpMode.");
                else if (state == State.RECORD) {
                    if (now - phaseStart < FlywheelAutoTuner.SPIN_UP_SECONDS + 2)
                        transition(State.READY, "Less than " + (int) (FlywheelAutoTuner.SPIN_UP_SECONDS + 2) + " seconds recorded; retry this burst.");
                    else transition(State.REVIEW, "Confirm exactly " + balls() + " ball(s) fired after the cue, with full recovery before Stop.");
                }
                break;
            case "retry":
                if (state == State.REVIEW) transition(State.READY, "Recording discarded. Retry " + balls() + " ball(s).");
                break;
            case "accept":
                if (state != State.REVIEW) return;
                if (!validating) acceptBaseline(now); else acceptValidation();
                updateExport(); break;
            case "apply":
                if (state != State.RESULT || !passed || chosen < 0 || !flywheel.canApplyGains()) return;
                Gains gains = candidates.get(chosen);
                flywheel.applyGains(gains, settings.copy(), driveMotor, encoderSource);
                applied = true; message = "Applied for this app session. Copy the Java settings to persist them.";
                save("applied");
                updateExport(); break;
            default: break;
        }
    }

    private void acceptBaseline(double now) {
        baseline.add(recording);
        if (baseline.size() < BASELINE_BURSTS) {
            transition(State.READY, "Baseline " + (baseline.size() + 1) + " of " + BASELINE_BURSTS + ": prepare "
                    + balls() + " ball(s). Wait for the wheels to stop.");
        } else {
            tuner = new FlywheelAutoTuner(model, baseline, target, settings, seed);
            phaseStart = now;
            transition(State.SEARCH, "Searching " + FlywheelAutoTuner.CANDIDATE_COUNT
                    + " gain combinations (up to " + (int) (SEARCH_LIMIT_SECONDS / 60) + " min). Motors are off.");
        }
        save(baseline.size() < BASELINE_BURSTS ? "baseline" : "searching");
    }

    /** After the search: the distinct best candidates each run one round of validation bursts. */
    private void startLiveCheck(String reason) {
        candidates.clear();
        candidates.addAll(tuner.shortlist(SHORTLIST));
        candidateBursts.clear();
        for (int n = 0; n < candidates.size(); n++) candidateBursts.add(new ArrayList<>());
        roundOrder.clear();
        for (int n = 0; n < candidates.size(); n++) roundOrder.add(n);
        round = 1; orderPosition = 0; chosen = -1; passed = false; validating = true;
        transition(State.READY, reason + candidates.size() + " candidate(s) to check on the robot. "
                + "Candidate 1: prepare 1 ball, same feeding cadence.");
        save("live check");
    }

    private void acceptValidation() {
        int candidate = activeCandidate();
        if (candidate < 0) return;
        candidateBursts.get(candidate).add(recording);
        if (candidateBursts.get(candidate).size() % BURSTS_PER_ROUND == 0) orderPosition++;
        if (orderPosition < roundOrder.size()) {
            transition(State.READY, String.format(java.util.Locale.US, "Round %d, candidate %d: prepare %d ball(s).",
                    round, activeCandidate() + 1, balls()));
        } else if (round == 1 && rankedCandidates().size() >= SECOND_ROUND) {
            List<Integer> best = rankedCandidates().subList(0, SECOND_ROUND);
            roundOrder.clear();
            roundOrder.addAll(best);
            round = 2; orderPosition = 0;
            transition(State.READY, String.format(java.util.Locale.US,
                    "Round 1 done. Round 2: the best two (candidates %d and %d) run again. Candidate %d: prepare 1 ball.",
                    best.get(0) + 1, best.get(1) + 1, best.get(0) + 1));
        } else {
            finishLiveCheck();
        }
        save(state == State.RESULT ? "result" : "live check");
    }

    private void finishLiveCheck() {
        List<Integer> ranked = rankedCandidates();
        chosen = ranked.isEmpty() ? -1 : ranked.get(0);
        passed = false;
        if (chosen >= 0) {
            passed = candidateRatio(chosen) < 1;
            for (int balls = 1; balls <= BURSTS_PER_ROUND; balls++) {
                double base = baselineMean(balls), mine = candidateMean(chosen, balls);
                if (Double.isFinite(base) && Double.isFinite(mine)) passed &= mine <= base * 1.1;
            }
        }
        String nextStep = flywheel.canApplyGains() ? "Review and apply." : "Copy the Java settings to your flywheel subsystem.";
        transition(State.RESULT, chosen < 0 ? "No candidate was recorded." : passed
                ? String.format(java.util.Locale.US, "Candidate %d is best on the robot (%.0f%% of the current gains' loss). %s",
                chosen + 1, candidateRatio(chosen) * 100, nextStep)
                : String.format(java.util.Locale.US, "Best candidate %d is not better than the current gains on the robot. Gains have not been applied.",
                chosen + 1));
        storage.write("flywheel-result-" + System.currentTimeMillis() + ".json", exportJson());
    }

    private int activeCandidate() {
        return validating && orderPosition < roundOrder.size() ? roundOrder.get(orderPosition) : -1;
    }

    /** Live loss of a burst: with the hit-speed term once the tuner (model + delay) exists. */
    private double burstScore(List<Sample> burst) {
        return tuner != null ? tuner.liveScore(burst) : FlywheelAutoTuner.measuredScore(burst, target);
    }

    private Gains gainsInUse() {
        int candidate = activeCandidate();
        return candidate >= 0 ? candidates.get(candidate) : seed;
    }

    /** Candidates with at least one full round, best (lowest loss relative to the current gains) first. */
    private List<Integer> rankedCandidates() {
        List<Integer> ranked = new ArrayList<>();
        for (int n = 0; n < candidates.size(); n++) {
            if (candidateBursts.get(n).size() >= BURSTS_PER_ROUND && Double.isFinite(candidateRatio(n))) ranked.add(n);
        }
        ranked.sort((a, b) -> Double.compare(candidateRatio(a), candidateRatio(b)));
        return ranked;
    }

    /**
     * Measured loss of the candidate's bursts divided by the current gains' loss for the same ball counts:
     * below 1 = better on the robot. Every round of every candidate counts equally.
     */
    private double candidateRatio(int candidate) {
        double mine = 0, base = 0;
        List<List<Sample>> bursts = candidateBursts.get(candidate);
        for (int n = 0; n < bursts.size(); n++) {
            mine += burstScore(bursts.get(n));
            base += baselineMean(n % BURSTS_PER_ROUND + 1);
        }
        return bursts.isEmpty() || !(base > 0) ? Double.NaN : mine / base;
    }

    private double baselineMean(int balls) {
        double sum = 0; int count = 0;
        for (int n = 0; n < baseline.size(); n++) {
            if (n % BURSTS_PER_ROUND + 1 != balls) continue;
            sum += burstScore(baseline.get(n)); count++;
        }
        return count == 0 ? Double.NaN : sum / count;
    }

    private double candidateMean(int candidate, int balls) {
        double sum = 0; int count = 0;
        List<List<Sample>> bursts = candidateBursts.get(candidate);
        for (int n = 0; n < bursts.size(); n++) {
            if (n % BURSTS_PER_ROUND + 1 != balls) continue;
            sum += burstScore(bursts.get(n)); count++;
        }
        return count == 0 ? Double.NaN : sum / count;
    }

    private void resetSession() {
        calibration.clear(); baseline.clear(); candidates.clear(); candidateBursts.clear(); roundOrder.clear();
        model = null; tuner = null; round = orderPosition = 0; chosen = -1;
        validating = passed = applied = false;
    }

    private boolean stopped() {
        return usedSpeed() < 30; // the encoders in use (a broken, unused one could read anything)
    }

    private int balls() {
        if (!validating) return baseline.size() % BURSTS_PER_ROUND + 1;
        int candidate = activeCandidate();
        return candidate < 0 ? 1 : candidateBursts.get(candidate).size() % BURSTS_PER_ROUND + 1;
    }

    private void transition(State next, String text) { state = next; message = text; revision++; }

    private String javaSettings() {
        if (chosen < 0 || !passed) return "";
        String setup = driveMotor == 0 ? "both motors" : "motor " + driveMotor + " only";
        return "// Tuned with " + setup + ".\n"
                + formatGains(candidates.get(chosen), settings.copy(), driveMotor, encoderSource)
                + "\n// Measured delay: " + (tuner == null ? "?" : tuner.delayLoops + " loop(s), " + Math.round(tuner.delaySeconds * 1000) + " ms") + ".";
    }

    protected String formatGains(Gains gains, FlywheelController.Settings settings, int driveMotor, int encoderSource) {
        return "FlywheelAutoTuner.Gains gains = new FlywheelAutoTuner.Gains(" + gains.p + ", " + gains.i + ", " + gains.d + ", " + gains.f + ", " + gains.bang
                + ");\nFlywheelController.Settings settings = FlywheelController.Settings.plain("
                + settings.ks + ", " + settings.zone + ", " + settings.integralLimit + ", " + settings.maxPower
                + ");\nsettings.powerDeadband = " + settings.powerDeadband
                + ";\nsettings.writeInterval = " + settings.writeInterval
                + ";\nsettings.immediateWriteStep = " + settings.immediateWriteStep
                + ";\nint driveMotor = " + driveMotor + ";\nint encoderSource = " + encoderSource + ";";
    }

    private void loadSaved() {
        String text = storage.read(FlywheelTuningRecord.FILE);
        if (text == null) return;
        try {
            FlywheelTuningRecord record = gson.fromJson(text, FlywheelTuningRecord.class);
            if (record != null && record.version == FlywheelTuningRecord.VERSION && record.model != null) saved = record;
        } catch (RuntimeException damaged) {
            saveStatus = "The saved flywheel session could not be read: " + damaged.getMessage();
        }
    }

    private void save(String stage) {
        FlywheelTuningRecord record = new FlywheelTuningRecord();
        record.savedAtMillis = System.currentTimeMillis();
        record.stage = stage;
        record.target = target; record.cap = cap; record.speedCap = speedCap;
        record.ks = ks; record.zone = zone; record.integralLimit = integralLimit;
        record.controller = FlywheelTuningRecord.controller(settings);
        record.encoderSource = encoderSource;
        record.driveMotor = driveMotor;
        record.seed = FlywheelTuningRecord.gains(seed);
        record.model = FlywheelTuningRecord.model(model);
        record.calibration = FlywheelTuningRecord.samples(calibration);
        record.baseline = FlywheelTuningRecord.bursts(baseline);
        record.candidates = new double[candidates.size()][];
        record.candidateBursts = new double[candidates.size()][][][];
        for (int n = 0; n < candidates.size(); n++) {
            record.candidates[n] = FlywheelTuningRecord.gains(candidates.get(n));
            record.candidateBursts[n] = FlywheelTuningRecord.bursts(candidateBursts.get(n));
        }
        record.round = round;
        record.roundOrder = new int[roundOrder.size()];
        for (int n = 0; n < roundOrder.size(); n++) record.roundOrder[n] = roundOrder.get(n);
        record.orderPosition = orderPosition;
        record.chosen = chosen; record.passed = passed; record.applied = applied;
        record.java = javaSettings();
        String failure = storage.write(FlywheelTuningRecord.FILE, gson.toJson(record));
        saveStatus = failure == null ? "Saved (" + stage + ") to " + storage.folder() : failure;
        saved = failure == null ? record : saved;
    }

    /** Continues a saved session where it stopped: the unfinished burst (if any) is recorded again. */
    private void resume(double now) {
        FlywheelTuningRecord r = saved;
        resetSession();
        target = r.target; cap = r.cap; speedCap = r.speedCap; ks = r.ks; zone = r.zone; integralLimit = r.integralLimit;
        settings = FlywheelTuningRecord.settings(r);
        if (FlywheelEncoders.valid(r.encoderSource)) encoderSource = r.encoderSource;
        driveMotor = r.driveMotor == 1 || r.driveMotor == 2 ? r.driveMotor : 0;
        seed = FlywheelTuningRecord.gains(r.seed);
        model = FlywheelTuningRecord.model(r.model);
        if (seed == null || model == null) { message = "The saved session is incomplete; calibrate a new one."; return; }
        calibration.addAll(FlywheelTuningRecord.samples(r.calibration));
        baseline.addAll(FlywheelTuningRecord.bursts(r.baseline));
        if (r.candidates != null) {
            for (int n = 0; n < r.candidates.length; n++) {
                Gains gains = FlywheelTuningRecord.gains(r.candidates[n]);
                if (gains == null) continue;
                candidates.add(gains);
                candidateBursts.add(r.candidateBursts != null && n < r.candidateBursts.length
                        ? FlywheelTuningRecord.bursts(r.candidateBursts[n]) : new ArrayList<>());
            }
        }
        if (r.roundOrder != null) for (int index : r.roundOrder) if (index >= 0 && index < candidates.size()) roundOrder.add(index);
        round = r.round; orderPosition = r.orderPosition; chosen = r.chosen < candidates.size() ? r.chosen : -1;
        passed = r.passed; applied = r.applied;
        if (baseline.size() >= BASELINE_BURSTS) {
            tuner = new FlywheelAutoTuner(model, baseline.subList(0, BASELINE_BURSTS), target, settings, seed);
        }
        if (candidates.isEmpty()) {
            validating = false;
            if (tuner != null) {
                phaseStart = now;
                transition(State.SEARCH, "Resumed: all baseline bursts were saved, searching again.");
            } else {
                transition(State.READY, "Resumed: baseline " + (baseline.size() + 1) + " of " + BASELINE_BURSTS
                        + ". Prepare " + balls() + " ball(s).");
            }
        } else {
            validating = true;
            if (chosen >= 0) transition(State.RESULT, "Resumed: the saved result. " + (passed ? "Review and apply." : "It did not beat the current gains."));
            else transition(State.READY, String.format(java.util.Locale.US,
                    "Resumed live check: round %d, candidate %d, prepare %d ball(s).", round, activeCandidate() + 1, balls()));
        }
        updateExport();
    }

    // ---------------- Web page ----------------

    private void publish() {
        Map<String, Object> data = new LinkedHashMap<>();
        data.put("feedScale", intake == null ? null : finiteOrNull(intake.feedScale()));
        data.put("hasIntake", intake != null);
        data.put("hasBlocker", blocker != null);
        data.put("hasSecondMotor", flywheel.hasSecondMotor());
        data.put("matchLoadSupported", matchLoad != null);
        data.put("matchLoad", matchLoad != null && matchLoadEnabled());
        data.put("state", state); data.put("message", message); data.put("revision", revision); data.put("token", server.token);
        data.put("otherActive", false);
        data.put("target", finite(target)); data.put("velocity", finite(velocity));
        data.put("velocity1", finite(velocity1)); data.put("velocity2", finite(velocity2));
        data.put("encoderSource", encoderSource); data.put("encoderName", FlywheelEncoders.name(encoderSource));
        data.put("driveMotor", driveMotor);
        data.put("encoderFault", encoderFault);
        data.put("voltage", finite(voltage)); data.put("power", previousPower); data.put("elapsed", elapsed);
        data.put("balls", balls()); data.put("validating", validating); data.put("baselineCount", baseline.size());
        data.put("baselineTotal", BASELINE_BURSTS); data.put("round", round);
        data.put("activeCandidate", activeCandidate() + 1);
        data.put("passed", passed); data.put("applied", applied); data.put("saveStatus", saveStatus);
        if (saved != null && state == State.IDLE) {
            Map<String, Object> s = new LinkedHashMap<>();
            s.put("savedAtMillis", saved.savedAtMillis); s.put("stage", saved.stage);
            s.put("baseline", saved.baseline == null ? 0 : saved.baseline.length);
            s.put("candidates", saved.candidates == null ? 0 : saved.candidates.length);
            s.put("target", saved.target);
            s.put("driveMotor", saved.driveMotor);
            s.put("encoderSource", saved.encoderSource);
            data.put("saved", s);
        }
        List<String> actions = new ArrayList<>();
        if (state == State.IDLE) actions.add("calibrate");
        if (state == State.IDLE && saved != null) actions.addAll(Arrays.asList("resume", "discard"));
        if (state == State.READY && stopped()) actions.add("start");
        if (state == State.RECORD || state == State.CALIBRATE) actions.add("stop");
        if (state == State.REVIEW) actions.addAll(Arrays.asList("accept", "retry"));
        if (state == State.RESULT && passed && !applied && flywheel.canApplyGains()) actions.add("apply");
        if (state != State.FAILED) actions.add("abort");
        data.put("actions", actions);
        if (tuner != null) {
            data.put("candidateCount", FlywheelAutoTuner.CANDIDATE_COUNT); data.put("evaluated", tuner.evaluated); data.put("pruned", tuner.pruned);
            data.put("simulatedBaseline", tuner.baselineScore); data.put("simulatedBest", tuner.bestScore);
            data.put("delayLoops", tuner.delayLoops); data.put("delayMs", tuner.delaySeconds * 1000);
            data.put("delayResiduals", tuner.delayResiduals);
            data.put("gains", chosen >= 0 ? candidates.get(chosen) : tuner.best);
        }
        data.put("candidates", candidateTable());
        data.put("chosen", chosen + 1);
        List<double[]> scores = new ArrayList<>();
        int shown = chosen >= 0 ? chosen : activeCandidate();
        if (shown >= 0) for (int balls = 1; balls <= BURSTS_PER_ROUND; balls++) {
            double mine = candidateMean(shown, balls);
            if (Double.isFinite(mine)) scores.add(new double[]{balls, baselineMean(balls), mine});
        }
        data.put("scores", scores); data.put("java", javaSettings());
        server.snapshot = gson.toJson(data);
    }

    private List<Map<String, Object>> candidateTable() {
        List<Map<String, Object>> rows = new ArrayList<>();
        for (int n = 0; n < candidates.size(); n++) {
            Map<String, Object> row = new LinkedHashMap<>();
            row.put("index", n + 1);
            row.put("gains", candidates.get(n));
            row.put("simulated", tuner == null ? null : finiteOrNull(tuner.simulatedScore(candidates.get(n))));
            row.put("bursts", candidateBursts.get(n).size());
            row.put("ratio", finiteOrNull(candidateRatio(n)));
            List<Double> perBall = new ArrayList<>();
            for (int balls = 1; balls <= BURSTS_PER_ROUND; balls++) perBall.add(finiteOrNull(candidateMean(n, balls)));
            row.put("perBall", perBall);
            row.put("chosen", n == chosen);
            rows.add(row);
        }
        return rows;
    }

    private static double finite(double value) { return Double.isFinite(value) ? value : 0; }
    private static Double finiteOrNull(double value) { return Double.isFinite(value) ? value : null; }

    private String exportJson() {
        Map<String, Object> data = new LinkedHashMap<>();
        data.put("target", target); data.put("maxPower", cap); data.put("kS", ks);
        data.put("integralZone", zone); data.put("integralLimit", integralLimit); data.put("model", model);
        data.put("controller", settings);
        if (tuner != null) { data.put("delayLoops", tuner.delayLoops); data.put("delayMs", tuner.delaySeconds * 1000); }
        data.put("encoderSource", encoderSource);
        data.put("driveMotor", driveMotor);
        data.put("seed", seed); data.put("candidates", candidateTable()); data.put("chosen", chosen + 1);
        data.put("passed", passed); data.put("applied", applied); data.put("java", javaSettings());
        List<List<Number>> baselineScores = new ArrayList<>();
        for (int balls = 1; balls <= BURSTS_PER_ROUND; balls++) {
            baselineScores.add(Arrays.asList(balls, finiteOrNull(baselineMean(balls))));
        }
        data.put("baselineMeanPerBall", baselineScores);
        data.put("calibration", calibration); data.put("baselineBursts", baseline); data.put("validationBursts", candidateBursts);
        return gson.toJson(data);
    }

    private void updateExport() {
        server.export = exportJson();
    }

    @Override public final void stop() {
        if (flywheel != null) flywheel.stop();
        if (intake != null) intake.accept(0);
        if (blocker != null) blocker.accept(false);
        if (matchLoad != null) matchLoad.accept(0);
        if (hubs != null) for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.OFF);
        if (server != null) server.stop();
    }
}
