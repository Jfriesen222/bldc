# Low-speed HFI lab

The host simulation and the opt-in MK3 test firmware share a C estimator and commissioning routine. The base is `bytecode-all` at `5bc735439d`. Normal firmware builds are unchanged. None of the host targets open a serial port or flash hardware.

**The central idea** is to measure how magnetic saturation moves the apparent rotor axis. Apply opposite flux excursions. Their difference measures the local inductance tensor. Their sum reveals the curvature that distinguishes the magnetic poles and predicts the change in apparent angle with load. On some outrunners the current that remains after a pulse gives a better reference than the peak current. The free-shaft calibration chooses the observation and keeps a mode, a polarity bit and up to two numbers. It needs no encoder or locked-rotor load sweep.

* [Method and calibration](METHOD.md) explains the existing HFI modes, the derivation, pulse timing and the controller interface.
* [Motor and inverter models](MODEL.md) describes the field solutions, materials, errors, mechanics and measured MK3 noise.
* [QS138](QS138.md) records the 90H teardown, nonlinear field checks, winding variants and paired V4 comparison.
* [Hairpin](hairpin/README.md) models the SIA155-48 winding, uncertain magnetics and sensitivity to cogging.
* [Current limits and motor families](RANGE.md) explains the wizard comparison and the wider current sweep.
* [Injection spectra](SPECTRUM.md) compares the startup burst and steady tones across shunt layouts.
* [Results and limitations](RESULTS.md) covers blind starts, failures, independent checks, flash and interrupt deadlines.
* [Estimator](../../motor/hfi_saturation.c) and [calibration](../../motor/hfi_calibration.c) have no dependency on the plant or test data.

## Run locally

From the repository root with GNU Make, a GNU99 C compiler, libm, awk and gzip, run

```sh
make -C tests/hfi_lab -j3 test
make -C tests/hfi_lab -j3 compact
```

The first target builds phase and three-low-side shunt variants. It checks physics, fault handling, observer handover and configuration persistence, replays MK3 ADC scans and a saved field trajectory, fits the dispersive model, analyzes idle current records and runs a small paired regression. The compact target runs controller checks and the smaller regression, including expected refusal of an unsupported motor. A fresh build takes its stock HFI functions from the local firmware sources using [extract.awk](extract.awk).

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
| `normal`, `adapter`, `settings` | Exercise the FOC handover, MK3 fixture and stock–experimental–stock EEPROM round trip separately. |
| `geared` | Replay the weak-pole inrunner measurements and test false poles, conflicting signs and acquisition timeout. |
| `field`, `fit`, `noise` | Run just the field replay, AC coefficient fit or noise analysis. |

For example, `make -C tests/hfi_lab matrix` writes `matrix-lab.csv` and `matrix-lab_low.csv` to `build/hfi_lab/native`. Each new-method row is paired with a stock row at the same seed. [campaign.c](campaign.c) shows the protocol and [summary.awk](summary.awk) checks the pairs. Run different campaign targets separately when using the same build directory. Use `BUILD=/absolute/path` for independent builds.

For optional sizing, put the Arm embedded toolchain on PATH and run `sh tests/hfi_lab/footprint.sh` with the firmware build dependencies available. It creates separate link maps and never flashes a board. The data directory supplies precomputed field inputs. Generating the original meshes, repeating the exploratory sweeps and instrumenting QEMU are offline research steps outside the native test targets.

## Opt-in MK3 build

Use a separate build directory to avoid mixing objects that have different motor configuration layouts.

```sh
make fw_60_mk3 BUILD_DIR="$PWD/build/hfi_mk3" app_custom_mkfile=motor/hfi_lab.mk
```

This experimental build pairs with the matching desktop VESC Tool. The **HFI Saturation** entry in **Motor Settings → FOC → General → Sensor Mode** runs the new estimator with ordinary FOC commands. The numbered HFI modes are the stock methods. The HFI tab also has separate, short bench operations. They use their own test drive, independent of a normal throttle command.

On the MK3 test build, start with the motor's own measured parameters, 30 kHz zero-vector frequency and V0 control. If the saved mode is Hall or another sensor, write Sensorless first. With the rotor free to turn, **FOC → HFI → Calibrate** energizes the motor, identifies a profile and selects HFI Saturation in the editor. Write the motor configuration to keep it. An empty profile cannot enable the mode. Recalibrate after swapping motors or changing the normalization current. The two optional controls are tracker gain and carrier scale. The saved profile includes its reference current, sign, response type and at most two measured coefficients.

The bench adapter in [hfi_lab.c](../../motor/hfi_lab.c) is specific to the test rig. It checks the controller state, motor parameters, PI gains, application timeout, voltage, temperature and current limits. It uses a test current scale of at most 31 A and limits the two test moves to 5 A of requested q current. Those restrictions do **not** cap normal motor commands. With that reference, a 5.58 A alignment can retry at up to 11.78 A with a wider sweep. The separate scan and q-current measurements can draw more. See [bench results](RESULTS.md#geared-inrunner-on-the-mk3) for the inrunner with its gearbox and the unloaded 6374. Neither test establishes a load rating or road qualification.
