# Low-speed HFI lab

The host simulation and the opt-in MK3 and Duet XS60 firmware share a C estimator and commissioning routine. The base is `bytecode-all` at `5bc735439d`. Normal firmware builds leave the experimental observers disabled. None of the host targets open a serial port or flash hardware.

**The central idea** is to measure how magnetic saturation moves the apparent rotor axis. Apply opposite flux excursions. Their difference measures the local inductance tensor. Their sum reveals the curvature that distinguishes the magnetic poles and predicts the change in apparent angle with load. On some outrunners the current that remains after a pulse gives a better reference than the peak current. The free-shaft calibration chooses the observation and keeps a mode, a polarity bit and up to two numbers. It needs no encoder or locked-rotor load sweep.

* [30 kHz comparison](RESULTS_30KHZ.md) covers 104 models and variants, commissioning, observer accuracy and timing.
* [Saturated flux and low-speed HFI](SENSORLESS.md) explains the observer, free-shaft calibration and earlier reversal tests.
* [Method and calibration](METHOD.md) explains the existing HFI modes, the derivation, pulse timing and the controller interface.
* [Motor and inverter models](MODEL.md) describes the field solutions, materials, errors, mechanics and measured MK3 noise.
* [DUET XS60](XS60.md) compares measured low-side shunt noise with the MK3 and replays it in the host model.
* [QS138](QS138.md) records the 90H teardown, nonlinear field checks, winding variants and paired V4 comparison.
* [QSJ165A-60 V3](qsj165/README.md) combines a VESC configuration with three saturation scenarios and a backdrivable gearbox. Run `make qsj165` for both shunt layouts.
* [Unidentified 9 kW](field/india9kw.md) tests how uncertainty in cross-saturation affects the second supplied motor.
* [Hairpin](hairpin/README.md) models the SIA155-48 winding, uncertain magnetics and sensitivity to cogging.
* [Current limits and motor families](RANGE.md) explains the wizard comparison and the wider current sweep.
* [Injection spectra](SPECTRUM.md) compares the startup burst and steady tones across shunt layouts.
* [Results and limitations](RESULTS.md) covers blind starts, failures, independent checks, flash and interrupt deadlines.
* [Estimator](../../motor/hfi_saturation.c) and [calibration](../../motor/hfi_calibration.c) have no dependency on the plant or test data.

## Replaying the wizard

`make -C tests/hfi_lab -j3 commissioned` runs both shunt layouts at 30 kHz. It estimates motor parameters, runs both firmware calibrations and replays the settings in fresh starts with four stalled loads and three dynamometer reversals per accepted profile. Results count refusals separately. Passing drives complete without a stop, stay within 15° RMS and 60° peak angle error, and remain below or at 120% of the configured current. Lost tracks cross 90° electrical.

Choose `LEVELS=wizard` for the current derived from measured resistance and the preset copper loss. `half` halves that setting, `margin` uses the fixed loss budget with 25% headroom, and `plus25` adds 25% to the measured limit. Use a fresh `BUILD` directory when changing the motor set or seeds. The voltage and ADC model is simulated. The low-side pass here uses a single motor. Run `make dual` to exercise the shared Duet interrupt.

## Run locally

From the repository root with GNU Make, a GNU99 C compiler, libm, awk and gzip, run

```sh
make -C tests/hfi_lab -j3 test
```

The first target builds phase and three-low-side shunt variants. It checks physics, fault handling, observer handover and configuration persistence, replays MK3 ADC scans and a saved field trajectory, fits the dispersive model, analyzes idle current records and runs a small paired regression. A fresh build takes its stock HFI functions from the local firmware sources using [extract.awk](extract.awk).

For a fixed zero-vector frequency, use `make -C tests/hfi_lab ZV=30000 margin` for HFI or `make -C tests/hfi_lab ZV=30000 observer` for the flux estimator. Both calibrate and drive at the requested rate. With `ZV` omitted they test each motor at its nominal frequency and at 4/3 of that frequency. Some high-voltage models normally run at 8 or 16 kHz. In the plans, a rate of 2 or less is a multiplier, and values from 4000 to 60000 are in Hz. Each fixed rate has its own default output directory.

| Additional target | Work |
| --- | --- |
| `hairpin` and `hairpin-verify` | Five SIA155 scenarios at two rates, plus independent winding and energy checks. |
| `matrix` | 1,680 paired trials per layout at 40 kHz. Allow time for fresh free-shaft calibration on every assembly. |
| `followup` | Two variants of a shorter 12-slot, 14-pole motor, 160 pairs per layout. |
| `drift` | Reduce magnet remanence by 8%. Compare fresh commissioning with keeping the original settings. |
| `battery` and `laptop` | Replay each 6374 idle capture at the recorded sampling rate, 160 pairs per layout per recording. |
| `distortion` | Compare pole scans with commissioning on non-magnetic controls and a weak PM motor under shunt nonlinearity. |
| `report` | Summarize the completed matrix, followup, drift, battery and laptop campaigns in `native.csv`. |
| `reversals` | Run 2,592 direct current reversals and 3,600 restarts after coasting through the switched FOC model. |
| `normal`, `adapter`, `settings` | Exercise the FOC handover, MK3 fixture and the wire format of the settings separately. |
| `geared` | Replay the weak-pole inrunner measurements and test false poles, conflicting signs and acquisition timeout. |
| `field`, `fit`, `noise` | Run just the field replay, AC coefficient fit or noise analysis. |

For example, `make -C tests/hfi_lab matrix` writes `matrix-lab.csv` and `matrix-lab_low.csv` to `build/hfi_lab/native`. Each new-method row is paired with a stock row at the same seed. [campaign.c](campaign.c) shows the protocol and [summary.awk](summary.awk) checks the pairs. Run different campaign targets separately when using the same build directory. Use `BUILD=/absolute/path` for independent builds.

For optional sizing, put the Arm embedded toolchain on PATH and run `sh tests/hfi_lab/footprint.sh` with the firmware build dependencies available. It creates separate link maps and never flashes a board. The data directory supplies precomputed field inputs. Generating the original meshes, repeating the exploratory sweeps and instrumenting QEMU are offline research steps outside the native test targets.

## Opt-in HFI builds

The HFI firmware includes both on-board calibrations. Use a separate build directory to avoid mixing objects that have different motor configuration layouts.

```sh
for target in 60_mk3 duet_xs60; do
    dir="$PWD/build/hfi_$target"
    make "fw_$target" BUILD_DIR="$dir" DEPPATH="$dir/$target/.dep" app_custom_mkfile=motor/hfi.mk
done
```

The same build links for `stormcore_100d` and `stormcore_100d_v2`. Hardware timing was measured on the 60 MK3 and Duet XS60 only.

In VESC Tool, **FOC → Sensorless** contains the new flux observer and its detection. **FOC → HFI** contains the injection settings and the HFI Saturation detection. VESC Tool offers the detections when the controller answers their status request, and runs them over USB. Sensor mode stays under **FOC → General**. See [commissioning and test conditions](SENSORLESS.md) for the supported settings, current scaling and remaining limits.

The earlier [6374 and geared-inrunner bench checks](RESULTS.md#geared-inrunner-on-the-mk3) apply to the hardware revision and firmware described there. The current observer results are simulated.
