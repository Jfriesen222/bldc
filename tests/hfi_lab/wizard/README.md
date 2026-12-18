# Motor setup and drive replay

This suite measures what a sensorless motor gets after a fresh desktop setup. Start with an empty output directory. Each setup gets a different rotor angle and noise sequence. A rejected calibration stays in the setup count. Its missing drive cases do not count as successes.

## Run it

Use a C99 compiler, GNU Make, awk, Node.js 22 or newer and a built **desktop** VESC Tool with the matching HFI overlay. Run the commands below from `tests/hfi_lab`. Supply the checkout and the directory containing the desktop qmake Makefile and compiled objects. Use consistent paths without whitespace for the make builds.

```sh
export VESC_TOOL=/path/to/vesc_tool
export DESKTOP_BUILD=/path/to/desktop-build
OUT="$(mktemp -d)"
mkdir -p "$OUT/qt"
make -C "$DESKTOP_BUILD" -f Makefile -f "$PWD/wizard/readback.mk" \
    WIZARD_SOURCE="$PWD/wizard" WIZARD_OUT="$OUT/qt" wizard-client
export WIZARD_CLIENT="$OUT/qt/client"

make -j2 BUILD="$OUT/low" LOW=1 ZV=30000 wizard-check
make -j2 BUILD="$OUT/phase" LOW=0 ZV=40000 wizard-check

node wizard/run.cjs --tool "$VESC_TOOL" --client "$WIZARD_CLIENT" \
    --layout low --build "$OUT/low" --suite fleet --out "$OUT/fleet-low"
node wizard/run.cjs --tool "$VESC_TOOL" --client "$WIZARD_CLIENT" \
    --layout phase --build "$OUT/phase" --suite fleet --out "$OUT/fleet-phase"
node wizard/check.cjs "$OUT/fleet-low" "$OUT/fleet-phase"
```

Keep separate build directories for the two sampling layouts. Rebuild the desktop client when the tool changes. The client links the desktop objects without the GUI entry point. No controller or network connection is used.

`wizard-check` runs all exercise types on three 48 V assemblies of the 6374, checks known setup and drive results, and injects six errors into temporary copies. `wizard-tools` builds the same binaries without running the Qt test. A completed fleet run verifies coverage, inputs, calibration packets and saved profiles, then writes `complete.json`. Re-running the checker verifies the file hashes first. A nonzero exit means the replay is invalid or the smoke test failed. A complete fleet run may contain failed drives.

## Inputs

| Option | Meaning |
|---|---|
| `--suite fleet` | All models with motor-appropriate virtual inverters. The high-voltage and high-current cases exceed the ratings of the bench boards. |
| `--suite pack` | Transport subset at 48 V using the Duet XS60 or 60 MK3 defaults, shunt model and controller limits. |
| `--suite bench` | Separate 23.5 V stress test. Excludes high-voltage traction models. |
| `--layout low` or `phase` | Dual low-side or single phase shunts. Default zero-vector frequencies are 30 and 40 kHz respectively. |
| `--hz` | Override the final zero-vector frequency. Both layouts accept 20000, 23000 or 30000. The single phase-shunt layout also accepts 40000. The firmware still uses its normal detection frequencies. |
| `--models` | Comma-separated model names within the suite. Unknown or excluded names fail the run. |
| `--seed` | Integer 0 through 100. Changes initial angle, board ID and noise seed. Use the same value for paired frequency comparisons. |
| `--tests` | Comma-separated exercises. All except stress run by default. Pair runs only for low-side builds. |

Each model gets three assemblies. The plan uses the motor loss input, the Generic usage preset and the motor preset from the desktop QML. For a custom loss the starting preset is Large Inrunner. For equal preset losses, the first entry is used except at 400 W, where Large Inrunner is used. The old hand-set current column is discarded. The simulator defines the supply, load, ADC, position and physical motor constants. Only the measured signals and settings produced by the setup chain enter the controller. The 48 V set and the virtual fleet overlap. Count them separately.

## What's exercised

1. Start from firmware defaults. Replay the resistance, inductance and flux tests, including free-shaft motion. The harness extracts the firmware functions at build time and rejects unrecognized function boundaries.
2. Attempt flux calibration. Run HFI calibration on eligible sensorless setups, including recoverable flux refusals. The firmware adapter produces a 44-byte result for each attempt.
3. Use the real desktop XML, overlay, packet parser and apply functions. Replay the 509-byte configuration through the firmware serializer, EEPROM pack/unpack and desktop readback check. The next desktop edit uses the returned packet. The drive starts from the latest accepted write. A one-count rounding change on a read is logged. Neither the tracking gain nor the injection scale is tuned by the runner.
4. Use the resulting motor current limit as 100%. Run HFI trials only for accepted HFI profiles and observer trials only with a fitted observer. Road trials use the final sensor mode, including a plain sensorless fallback after a failed HFI test.

| Exercise | Trials per eligible setup | What it measures |
|---|---:|---|
| drives | 7 | Stalled current reversals at 15%, 50%, 85% and 100%, followed by driven shaft reversals at 25%, 65% and 100%. |
| pair | 14 channel results | Same seven demands on two simultaneous copies of the motor with opposite directions and different positions and noise. Each pair shares a calibration. |
| rolling | 10 | Apply braking current after 12 ms of undriven voltage samples at five speeds in both directions. |
| road | 10 | Full current command path, warm winding cases, voltage pickup and reversal at speed in both directions. |
| observer | 12 | Isolated regular observer and current loop with a running initial state. Includes heating, initial position and speed errors, field weakening and load steps. |
| fast | 6 | Additional isolated observer trials near the voltage limit. |
| stress | 162 | Voltage-only pickup after 5 ms, with speed, direction, angle and signal disturbance varied. A refusal is distinct from a wrong pickup. No torque trial is implied. |

## Reading a run

`run.json` records the chosen inputs, presets and executable and schema hashes. `setup.plan` lists the motor, noise setting, seed, controller ID, starting angle, frequency, loss and preset values. The controller ID joins the CSV files within one run. The stage files retain the raw replies, writes, readbacks, rounding changes and actual parameter values. Each drive input also contains its exact settings packet.

Angles are electrical degrees. The scorer records stops, incomplete trials, RMS error above 15°, peak error above 60°, peak current above 120% of the configured limit and failed torque direction checks. It reports the first failing class in that order. The raw columns retain the other measurements. `current_pu` (or `pu`) is the peak in the switching simulation including ripple. `adc_pu` is the peak reconstructed current seen by control. A 1.5× simulated peak ends a trial. This is a harness cutoff. A controller stop has its own code. A map exit means the trajectory left the measured model domain. Keep these cases visible.

The detection fixture emulates time, ADC and bridge behavior, reports no Hall sensor or encoder, and commissions the motors separately. It does not exercise the sensor search, real-time scheduling, GUI clicks, flash power interruption or transport errors. The dual replay runs both control paths after commissioning. The isolated observer tests deliberately initialize a running state and use specified current commands. Use the road and rolling results for end-to-end pickup. All cases are simulations. Validate timing on the target and acoustics on a motor.
