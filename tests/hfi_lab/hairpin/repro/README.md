# Replaying the weak-curvature failures

The following results describe firmware at `5d2cfa5c`. These are frozen diagnostic inputs to the host simulator. They contain known prior detections and calibration results. Use `make -j2 hairpin` in the parent lab for a fresh end-to-end study. To repeat just the problematic board from detection onwards, run in `tests/hfi_lab` with B set to the absolute build directory.

```sh
export MOTOR_ERR=.5 DRAG=.006
awk -v hz=30000 -f hairpin/plan.awk |
    awk '$1=="hairpin_weak" && $3==58604000' | "$B/lab_low" study
head -1 hairpin/repro/lab_low-cal.jobs | "$B/lab_low" caltrace >"$B/motion.csv"
"$B/lab_low" <hairpin/repro/lab_low.jobs
"$B/lab" <hairpin/repro/lab.jobs
make -j2 BUILD="$B" hairpin-diagnose
```

The 18 failing inputs are in [lab.jobs](lab.jobs) and [lab_low.jobs](lab_low.jobs). The corresponding commissioning inputs are in [lab-cal.jobs](lab-cal.jobs) and [lab_low-cal.jobs](lab_low-cal.jobs). Columns follow bench.c. Each row retains board ID separately from noise seed. [replay.awk](../replay.awk) expands the two generated plans to `detect` jobs, then with `-v detect=path/to/detection.csv` to `cal` jobs, then with both that flag and `-v cal=path/to/calibration.csv` to individual start jobs. Against the frozen simulator all 256 weak-case single-run RMS results matched the corresponding study results to printed precision.

## One incorrect calibration propagated to eight starts

For the 30 kHz low-side stress assembly 58604000, detection starts at 10.588° and returns 30.845021 and 91.283068 µH. The free shaft starts at 83.898°. The calibration returns success, HFI_ROTATING, invert=1, a=−0.049278505 and b=0.12697259. In this configuration the following sequence occurs.

| Time ms | Truth rad | Truth speed electrical rad/s | Estimated angle rad |
| --- | --- | --- | --- |
| 25.867 | 1.41489 | −3.21768 | 1.441945 |
| 68.533 | 1.31733 | −0.20946 | 1.320329 |
| 111.200 | 1.29604 | +0.30057 | 1.298050 |

The first estimate is within 1.56° of the correct pole. The shaft continues to turn during the opposed q impulses. In `motion_sign` in motor/hfi_calibration.c the two signed displacements are −0.121616 and +0.022279 rad. They differ by less than 0.48 rad. The average −0.0496685 just exceeds the 0.048 magnitude threshold, so the first pair sets inversion. Even the true mechanical response expressed electrically gives a negative average of about −0.0381 rad, and the first scan error pushes the estimate across the threshold. The test measures rotor drift as well as the applied impulses.

Seven of eight subsequent starts are already 179.53–179.98° wrong at first ready. On those seven the uncorrected scan pole errors stay within 11.54° of the initial pole. The eighth (roll) returns HFI_INCONCLUSIVE before ready. Changing only **the stored inversion bit** on the same inputs recovers all eight, including roll, with peak absolute first-ready error 0.58° and worst scored RMS 1.62°. This is a diagnostic counterfactual using knowledge of the plant, not an estimator change.

## One-factor checks

The diagnosis target links the same observer, calibration, ADC and bridge with [a wrapper](../diagnose.c) around plant setup. Each experiment starts from the original saved inputs. When testing commissioning it holds the detected L pair fixed. When testing acquisition it holds the calibration fixed as well. Numeric traces, final calibration codes and board values are written or printed by [diagnose.sh](../diagnose.sh). The original board has gains −1.114%, +0.918%, −0.076%, offsets +0.257, +0.279, +0.110 A, noise 0.1773 A RMS per channel, 212 ns actual dead time, 69.49 V before ripple, 1.936 µs sensor time constant and 5.114 mΩ phase R.

* Removing only the assumed 0.2 N·m slot torque keeps the 25.867 ms scan but leaves speed +0.128 rather than −3.218 electrical rad/s. The first-pair score becomes +0.03535 rad. A later pair resolves the correct sign. Increasing inertia by 20% also restores the proper sign, reducing inertia by 20% or removing drag leaves the inversion.
* Zero ADC noise, continuous ADC resolution, nominal bus before ripple, or nominal phase R, each independently, shortens the first scan to 8.667 ms. With less time to drift, each finishes with invert=0. Individually zeroing gain errors, offsets, V7 pedestals or bus ripple, setting nominal 1.2 µs bandwidth or matching dead time does not correct inversion. V7 is unavailable in this layout. Increasing drive subdivisions to eight or dead slices to 32 separately leaves inversion.
* Holding board and angle fixed and sweeping only commissioning noise seed (58604002 + 200i, i=0…95) gives 52 normal, 42 inverted and 2 HFI_CAL_WEAK. Holding board and seed fixed and sweeping initial electrical angle (83.898° + 3.75°i modulo 360°) gives 86 normal, 5 inverted and 5 weak. All inversions fall at 23.898° modulo 30° on this discrete grid. The effect depends on the **assumed** cogging harmonic. The tested sets are chosen around a known failure.
* Outside this one assembly, seven of ten other failures are roll at ±375 ERPM, all with SNR 4.40–5.55, below the normal six threshold. Setting only roll speed to zero recovers all seven. Three other stress starts (phase launch 58604114, low crawl 58604113 and low reverse 58704112) recover when only additive ADC noise is removed. Zeroing the V7 pedestal also recovers the phase launch. Matching sensor bandwidth or removing bus ripple recovers low crawl. Several individual changes recover low reverse, including removing gain errors. This is sensitivity evidence, not a unique attribution.
* All eleven aborts have HFI_INCONCLUSIVE before ready. With the lab's assisted `warm_` profile (known initial angle and no acquisition wait), all 18 failed starts complete with worst RMS 1.494°. This changes the stimulus timing, so the first-ready and inversion-bit tests give a more direct isolation of the incorrect polarity from subsequent tracking.
