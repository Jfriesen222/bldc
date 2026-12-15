# Low-speed HFI lab

This is a host experiment on the `bytecode-all` firmware at `5bc735439d`. Normal firmware builds are unchanged. The estimator and commissioning routine are standalone C modules. Nothing in the lab connects to a motor controller.

**The central idea** is to measure how magnetic saturation moves the apparent rotor axis. Apply opposite flux excursions. Their difference measures the local inductance tensor. Their sum reveals the curvature that distinguishes the magnetic poles and predicts the change in apparent angle with load. On some outrunners the current that remains after a pulse gives a better reference than the peak current. The free-shaft calibration chooses the observation and keeps a mode, a polarity bit and up to two numbers. It needs no encoder or locked-rotor load sweep.

* [Method and calibration](METHOD.md) explains the existing HFI modes, the derivation, pulse timing and the controller interface.
* [Motor and inverter models](MODEL.md) describes the field solutions, materials, errors, mechanics and measured MK3 noise.
* [Results and limitations](RESULTS.md) covers blind starts, failures, independent checks, flash and interrupt deadlines.
* [Estimator](../../motor/hfi_saturation.c) and [calibration](../../motor/hfi_calibration.c) have no dependency on the plant or test data.

## Run locally

From the repository root with GNU Make, a GNU99 C compiler, libm, awk and gzip, run

```sh
make -C tests/hfi_lab -j3 test
make -C tests/hfi_lab -j3 compact
```

The first target builds phase and three-low-side shunt variants, checks physics and fault handling, fits the dispersive model, compares a saved field trajectory, analyzes idle current records and runs a small paired regression. The compact target runs controller checks and the smaller regression, including expected refusal of an unsupported motor. A fresh build takes its stock HFI functions from the local firmware sources using [extract.awk](extract.awk).

| Additional target | Work |
| --- | --- |
| `matrix` | 1,680 paired trials per layout at 40 kHz. Allow time for fresh free-shaft calibration on every assembly. |
| `followup` | Two variants of a shorter 12-slot, 14-pole motor, 160 pairs per layout. |
| `drift` | Reduce magnet remanence by 8%. Compare fresh commissioning with keeping the original settings. |
| `battery` and `laptop` | Replay each 6374 idle capture at the recorded sampling rate, 160 pairs per layout per recording. |
| `field`, `fit`, `noise` | Run just the field replay, AC coefficient fit or noise analysis. |

For example, `make -C tests/hfi_lab matrix` writes `matrix-lab.csv` and `matrix-lab_low.csv` to `build/hfi_lab/native`. Each new-method row is paired with a stock row at the same seed. [campaign.c](campaign.c) shows the protocol and [summary.awk](summary.awk) checks the pairs. Run different campaign targets separately when using the same build directory. Use `BUILD=/absolute/path` for independent builds.

For optional sizing, put the Arm embedded toolchain on PATH and run `sh tests/hfi_lab/footprint.sh` with the firmware build dependencies available. It creates separate link maps and never flashes a board. The data directory supplies precomputed field inputs. Generating the original meshes, repeating the exploratory sweeps and instrumenting QEMU are offline research steps outside the native test targets.
