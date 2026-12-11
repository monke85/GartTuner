# Single-motor flywheel on Pedro Quickstart

This example uses Pedro Quickstart with FTC SDK 12.0. It registers **Quickstart
Flywheel Tuner** and reads one `DcMotorEx` named `flywheel`. The subsystem reads
its encoder in ticks per second and uses the library's controller in `update()`.
The tuning OpMode calls `setPower()` directly and leaves the two optional feeder
hooks at their defaults. Supply balls at the four-second cue for live recordings.

Copy the example's `TeamCode/src/main/java` files into Quickstart's corresponding
folder and include `:GartTuner` as a [Gradle dependency](../../docs/flywheel-autotuning.md#gradle-module).
Set the motor direction for your hardware so positive power produces positive
encoder velocity. Use **Copy Java settings** to transfer the resulting gains and
controller settings to `QuickstartFlywheel`.

## Desktop simulation

Run these commands from the repository root with the FTC SDK dependencies cached
by Gradle and Android SDK Platform 30 installed.

```powershell
.\gradlew.bat :GartTuner:assembleRelease
.\examples\quickstart-flywheel\simulate.ps1
```

The simulation drives the packaged tuner through its HTTP server on localhost
port 24751. A simulated motor, 12 V battery and ball loads exercise calibration,
recording, disconnect, saved-session resume, gain search, and live validation.
The simulation also runs the example subsystem with the exported gains. The
desktop-only FTC platform shims stay in the `simulation` folder.
