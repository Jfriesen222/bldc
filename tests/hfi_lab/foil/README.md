# Flipsky 65161, nominal 120 KV

Use this as a small-inertia marine inrunner sensitivity study. No specimen
was measured here. [Flipsky's listing](https://flipsky.net/products/brushless-motor-sensorless-amphibious-fully-waterproof-motor-65161-120kv-100kv-6000w-for-efoil-ejet-boards-ebike-electric-surfboard)
gives 65 × 161 mm, 18 slots, 6 poles, 60 A rated, 200 A peak and 9 Nm max.
It gives 58 mΩ and 170 µH once across both 100 and 120 KV options, without
a line/phase convention, axis, temperature or frequency. [Earlier vendor
data](https://flipsky.net/blogs/vesc-tool/more-known-about-fs65161-motor)
specify 2T, 45SH magnets, 0.2 mm stator laminations and 1.3 m 8 AWG leads.
[Teardown photos](https://foil.zone/t/pictures-from-65161-inside/7247)
show a narrow-mouth slotted bore, overlapping end turns and a banded
rotor. They do not establish the winding connection, pole arc, magnetic
gap, grade of steel, internal dimensions or the exact motor revision.

## Physical hypotheses

With sinusoidal back EMF at ideal linear SVM voltage, 120 rpm/V gives
60/(2π × 120 × √3 × 3) = 15.31 mWb peak phase linkage. This is the geometry
target. The 120 A trial ceiling gives about 8.2 Nm at that linkage.
Interpreting 58 mΩ and 170 µH as line-to-line on the 100 KV option gives
roughly 20 mΩ and 59 µH per phase at 120 KV by squared turns scaling.
Interpreting them as line-to-line on the 120 KV option gives 29 mΩ and
85 µH. A [reported 120 KV VESC
installation](https://foil.zone/t/vesc-a200s-75-300-esc-and-flipsky-65161-120kv-6000w-motor-issues/9843)
mentions ~30 mΩ expected and 90 mΩ on a malfunctioning system. No
credible specimen-specific pair of Ld and Lq was available.

Assume a balanced, full-pitch winding, one slot per pole per phase.
Four effective conductors per slot correspond to two layers of two turns
and 12 series turns per phase. A copper check with 35.4 mm² slot area,
40% fill, 0.29 m mean turn and 17.2 nΩ m resistivity gives ~17 mΩ,
plus ~2.7 mΩ of lead. The high-L sensitivity uses five effective
conductors per slot and a shorter stack. This alternative relaxes the 2T
assumption to test the other terminal interpretation at similar KV.

| Case | stack / magnet / effective gap / tooth mm | pole coverage | R mΩ | PM mWb | DC d/q µH | 15 kHz d/q µH |
|---|---|---|---:|---:|---:|---:|
| foil | 111 / 4 / .75 / 3.3 | 62/72 | 20 | 15.108 | 47.01 / 55.40 | 43.69 / 54.50 |
| foil_thin | 111 / 3 / .65 / 3 | 66/72 | 20 | 15.045 | 40.12 / 54.75 | 36.50 / 53.32 |
| foil_high | 96 / 2.5 / .75 / 3.3 | 60/72 | 29 | 15.258 | 76.06 / 82.88 | 67.41 / 80.90 |

PM and DC entries average 13 positions from 0 to 30 electrical degrees.
AC columns are the real parts from six interleaved positions. Values
are field predictions. Assume 14 mm PM outer radius, uniform parallel
magnetization within each arc at 1.32 T, 30 mm stator radius, surrogate
M-19 steel and 95% stack factor. A periodic two-pole nonlinear field
solve gives one energy spline including cross-saturation, cogging and
back EMF. Independent differential solves include sheet diffusion,
isolated conducting magnets and a solid conducting rotor core. The
time-domain plant adds eight passive relaxation modes. End turns and
leads use 3 µH lumped leakage (4.7 µH high-L). Unknown skew, sleeve,
segment insulation, strand proximity losses, hysteresis, axial end
effects and temperature dependence limit accuracy.

## Reproduce from tests/hfi_lab

`make -j2 foil` runs the unchanged paired plan at 48 V and 30/40 kHz
with phase and three low-side shunts. Detection caps the rate at 30 kHz
and measures Ld/Lq. R and PM use the scenario estimates with the lab's
MOTOR_ERR=0.5 perturbation. Each case has six boards per layout/rate and
eight cold trials per board, including loaded shaft and prescribed
reversals. Calibration refusals count against all eight.

A separate propeller run repeats detection and automatic commissioning
on the bare shaft, then applies ±3 A through a start and reversal
from rest. Rotor inertia 56 (49 high-L) × 10⁻⁶ kg m² approximates a 14 mm
radius steel cylinder plus shaft. Add 380 × 10⁻⁶ kg m² for an assumed 150 g
prop at 50 mm radius of gyration. A [user's static water
test](https://foil.zone/t/has-anyone-successfully-used-the-flipsky-fsesc-75200-with-the-fs65161-motor/12052/45)
reported 5400 rpm and 100 A with a 165 mm prop. Treating that as
phase peak near 6.8 Nm gives about 21 µNm/(rad/s)² of quadratic drag.
The current convention and actual propeller are uncertain. Use equal
drag in both directions, smoothed seal friction and no forward flow,
cavitation or transient wake model. Near zero speed the prop test
emphasizes inertia and cogging. Check both shaft signs at reversal
command and finish, plus the 15° RMS and 1.2 pu peak current limits.
The encoder control separates mechanical limitations from estimation.

## Numerical checks

On macOS, `make -j2 foil-maps` rebuilds the tables with Accelerate and
compares bytes. `make -j2 foil-verify` checks each case against 143
independent current-driven solves and 270 withheld complex admittance
matrices. The latter span 375 Hz to 30 kHz. Across cases RMS current
error was 0.037–0.073 A, torque 0.028–0.039 Nm against air-gap stress,
and admittance 0.49–0.86% (worst point 1.993%). The much smaller polarity
cue is less accurate. All 90 held-out signs of Re[Ldd(−5 A) − Ldd(+5 A)]
agreed, with 18–23% relative RMS size error. These checks use a separate
25% relative polarity bound and 0.1 A, 1 µH static RMS bounds. The tighter
absolute hub tolerances would reject some of these fits.

At 9.6 kHz, id=0 and iq=130 A the training field's low-inductance
axis rotates on average 30°, 23° and 37° respectively over the sampled
half-period, from ½ atan2(−2Ldq,Lq−Ld) using real components.
This gives a mechanism for loaded angle errors even with a strong
zero-bias saliency signal. The 130 A points exceed the trial ceiling.

At zero angle, doubling mesh resolution from 2 to 4 shifted 15 kHz
Re Ld by up to 1.04 µH and Re Lq by 0.71 µH (`solver foil_high spot 4`).
A separate finite-difference check found positive definite static
differential inductance at 226,833 sampled valid flux points up to 144 A.

## Paired host results

Counts show research / untuned stock V4, each out of 48.
Detected Ld/Lq are approximate means in µH.

| Model | detected d/q | phase 30 | phase 40 | low 30 | low 40 |
|---|---:|---:|---:|---:|---:|
| foil | 45.6 / 53.4 | 48 / 15 | 48 / 20 | 48 / 12 | 48 / 13 |
| foil_thin | 41.1 / 53.9 | 48 / 21 | 47 / 28 | 48 / 17 | 48 / 15 |
| foil_high | 70.9 / 78.6 | 48 / 15 | 47 / 23 | 42 / 6 | 45 / 4 |

For example, low-side seed 38411110 acquired within 4.2°, then settled
about 25° off at −120 A command, with approximately −50 A on d and
−109 A on q. The trace supports a load-dependent tracking error.
Thin-model phase seed 38511111 crossed 15° RMS on the step, especially
during the positive 96 A interval following reversal. Replay the former
using its detected values and automatic calibration from the standard plan.

```sh
B=../../build/hfi_lab/native
echo 'foil_high new hold adc5 38411110 169.768 -1 0 1 .3 1 0 0 .031052364 0 7.076279e-5 7.8465199e-5 0 0 0 0 38411100 0 16' |
  env -i PATH="$PATH" MOTOR_ERR=.5 DRAG=.006 "$B/lab_low" trace
```

All 72 calibrations completed. The 11 research misses reproduced within
the lab's output precision, all with less than 10° absolute acquisition
error. None aborted. Across the separate ±3 A propeller tests, research
passed 61/72, stock 55/72 and encoder 56/72. The thin model accounted
for 16 encoder misses. Its peak computed cogging torque (~0.25 Nm)
is comparable to the 3 A command (~0.20 Nm). Doubling only the command
gave 72/72, 70/72 and 72/72 respectively. For that sensitivity, multiply
field seven in each generated `*-prop.plan` by two and replay with the
matching executable's `ride` command and the same environment as above.
These synthetic outcomes depend on the assumed geometry and shaft load.
