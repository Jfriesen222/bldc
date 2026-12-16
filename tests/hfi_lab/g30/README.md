# Ninebot Max G30, early 27-slot hub

The target is the original 36 V direct-drive wheel with a 115 mm stator. These are physically constrained hypotheses. No instrumented G30 bench trace was available.

## Identification

* [RollerPlausch teardown reports](https://rollerplausch.com/threads/ninebot-g30d2-controller-tausch-schwarz-auf-silber.7996/page-2) describe 27 coils, 30 magnets and nine 0.50 mm strands per phase. A [second post](https://rollerplausch.com/threads/g-30d2-fehlercode-18.8290/) distinguishes the later 125 mm, 36-slot, 40-pole motor. A [G30 repair discussion](https://4pda.to/forum/index.php?showtopic=953858&st=27740) gives 30 × 11.2 × 3 mm magnets, generation unspecified. Their width fits the older 12.2 mm pitch. These are owner reports.
* A [G30P VESC user](https://vesc-project.com/node/1868) posted [a detection screenshot](https://vesc-project.com/sites/default/files/imce/u17170/V%C3%BDb%C4%9Br_026.png) reading 146.09 µH, 15.496 mWb and 752.80 mΩ. The setup had trouble turning. That R would dissipate 452 W at just 20 A peak and contradicts the strand estimate below. I discarded R and treated L and flux as tentative fast-winding clues.
* A [VESC 5.3 conversion](https://www.reddit.com/r/ElectricScooters/comments/zq9awm/snsc_20_project_finished/) reports successful operation around 90 mΩ, 300 µH, 130 µH axis difference and 18 mWb, and warns of erratic L detection at high frequency. Its original SNSC 2.0 Gen 1 is the [rental relative of the retail winding](https://wiki.scooterhacking.org/doku.php?id=nbmotoranatomy). The owner's tentative pole count conflicts with the teardown reports. No signed impedance sweep or calibration record accompanies either set.
* [Reported full-pack freewheel speeds](https://joeybabcock.me/wiki/Ninebot_Max_G30_Motor_Generations) are 32 and 38 km/h for prefix 6 and 9 respectively. Use these as checks under unknown modulation, tire diameter and speed limits. The variants do not identify serial prefixes.

## Reconstruction

| Case | Series turns per tooth | Tooth mm | Gap mm | Effective Br T | End leakage µH | Phase mΩ |
|---|---:|---:|---:|---:|---:|---:|
| g30 | 11 | 4.5 | 0.55 | 1.12 | 12 | 90 |
| g30_wide | 11 | 5.8 | 0.70 | 1.05 | 12 | 90 |
| g30_fast | 9 | 4.5 | 0.70 | 1.05 | 8 | 75 |

All table inputs are assumptions. A wye phase has nine series coils. At 20 °C, 86 mm mean turn length and 1.77 mm² parallel copper give 83 or 68 mΩ plus an estimated 7 mΩ of leads. The 11-turn slot needs 38.9 mm² of copper. The simulated 40 A phase-peak ceiling is a brief test condition. Inertia 0.016 kg·m² approximates a [650 g tire](https://ebikescooter.com/product/60-70-6-5-vacuum-tubeless-tire-originally-for-ninebot-max-g30-f-r/) at 110 mm effective radius plus 1.6 kg of rotor and wheel at 71 mm. The stator and axle stay fixed.

[Geometry](mesh.h) uses a periodic third of the motor, nine tooth coils and ten alternating surface PMs covering 11/12 of each pitch. A three-tooth shift permutes the phase belts by 120 electrical degrees modulo full turns. Reversal of all fields gives a 180° repeat, so 60° suffices. Ideal cogging has 270 periods per wheel revolution or three per 60° electrical. Each sector has 38,160 unknowns and 77,760 triangles. The inner yoke is 5 mm, the outer ring 4 mm and the active length 30 mm. The [shared field solver](../qs138/ipm.cpp) uses nonlinear isotropic steel. Current and torque derive from one energy spline, with explicit slot torque.

[AC solves](ac.h) linearize around nonlinear DC biases and include isolated PMs, a conductive rim and 0.35 mm laminations at assumed conductivities of 0.67, 5.8 and 3 MS/m respectively. The lab fits eight passive branches to the inverse differential inductance. Each suffix `_dc` removes only this dispersion. Axial end effects, skew, magnet temperature, copper proximity losses and minor-loop hysteresis remain uncertain.

## Reproduction

From `tests/hfi_lab`, using a separate absolute build directory. The last line requires macOS Accelerate. The study uses the supplied tables.

```sh
B="$(pwd)/../../build/g30-test"
make -j2 BUILD="$B" both
"$B/lab" check && "$B/lab_low" check
make -j2 BUILD="$B" g30
make -j2 BUILD="$B" g30-diag
make -j2 BUILD="$B" g30-maps g30-verify
```

The study repeats [six assemblies](../study.awk) per layout, carrier and model across adc5, adc10 and bench. The detector caps its zero-vector rate at 30 kHz, reports the ordered axes with a 0.9 multiplier and cannot independently verify their sign. R and linkage estimates are supplied. MOTOR_ERR=0.5 perturbs R by up to 10%, linkage by 6% and measured L by 4.5% plus 0.5% per axis. DRAG=0.006 sets Coulomb drag. Each free-shaft calibration precedes eight blind starts including hold, step, reverse, crawl, launch, roll, shaft and immediate. Launch and shaft use a dynamometer. Reversal imposes speed. The comparison uses stock V4 defaults. Pass requires ≤15° RMS electrical error, peak ≤1.2 pu and no refusal or abort.

## Field checks

| Case | PM mWb | Ideal rpm/V | DC dd/qq µH | 15 kHz dd/qq µH | 15 kHz bias µH | 40 A torque N·m |
|---|---:|---:|---:|---:|---:|---:|
| g30 | 20.778 | 17.69 | 187/220 | 169/202 | 20.6–27.8 | 17.98 |
| g30_wide | 21.062 | 17.45 | 338/318 | 293/289 | 36.6–43.3 | 18.34 |
| g30_fast | 15.941 | 23.06 | 147/163 | 132/150 | 16.9–23.1 | 13.85 |

These are means from the uncompressed field solves over 0–30 electrical degrees. Torque uses mid-gap Maxwell stress at id = 0, iq = 40 A. Bias is the range of Ldd(−5 A) − Ldd(+5 A) with iq = 0. Inductance columns are unloaded real parts. Linear SVPWM gives Kv = 60/(2π√3 × 15 × PM). At 42 V on a nominal 249.1 mm tire, the three ideal no-load speeds are 34.9, 34.4 and 45.5 km/h, above the stock freewheel reports. The fast model's linkage is 2.9% above the G30P screenshot. The wide model approaches the rental L, yet none reproduces the reported 130 µH split. That discrepancy and absent terminal sweeps limit confidence in the torque and HFI predictions.

For each geometry 7,800 energy solves passed the packer's residual and reciprocity checks. Against 143 independent current solves per map the largest RMS errors were 0.008 A, 1.40/0.25/0.33 µH (dd/qq/dq) and 0.009 N·m. Each 147-point AC bias/angle fit was checked at six interleaved angles, nine current pairs and five frequencies spanning 375 Hz to 30 kHz. Admittance matrix RMS errors were 0.471%, 0.505% and 0.420%, worst 1.425%. All 90 bias contrast signs agreed. Two of 810 signed Lq−Ld comparisons flipped near zero, at 375 Hz on wide and 7.5 kHz on fast. Both reference gaps were below 0.3 µH in magnitude. **Wide is especially sensitive**. Its six unloaded gaps move from −6.76…−0.79 µH at 15 kHz to +2.51…+9.30 µH at 30 kHz. A small total admittance error can still matter for tracking.

## Blind trials

Each cell shows the new method's p90 electrical RMS error and the V4 pass count out of 48. Both methods saw the same conditions. Every numeric new-method cell passed 48/48. Every refusal cell passed 0/48.

| Case | 30 kHz phase | 30 kHz low | 40 kHz phase | 40 kHz low |
|---|---:|---:|---:|---:|
| g30 | 3.02° / 9 | 2.99° / 5 | 3.29° / 8 | 3.48° / 7 |
| g30_wide | refused / 0 | refused / 0 | refused / 0 | refused / 0 |
| g30_fast | 3.83° / 0 | 4.07° / 0 | 3.70° / 1 | 3.56° / 1 |
| g30_dc | 4.06° / 2 | 3.86° / 4 | 3.73° / 1 | 4.33° / 3 |
| g30_wide_dc | refused / 0 | refused / 0 | refused / 0 | refused / 0 |
| g30_fast_dc | 5.99° / 0 | 6.17° / 0 | 7.30° / 2 | 7.20° / 2 |

**Both wide cases refused every calibration with HFI_CAL_AMBIGUOUS**, including the lossless magnetic model. Those 48 assemblies account for 384 unattempted starts. The other 96 assemblies selected HFI_AXIS_SIX. Their 768 starts had zero aborts, worst RMS 10.22° and maximum current 1.028 pu. These are correlated synthetic cases. Resolving the real winding requires signed two-axis impedance at several rotor angles and DC biases, plus a measured speed/EMF trace.

All 144 detection runs reached the last duty step (0.34171875), with mean probe currents of 1.71–3.77% of the ceiling. Ordered detected Lq−Ld was 21.19–46.62 µH for g30 and **21.46–31.74 µH even for g30_wide**. The magnitude alone cannot establish trackability. Replaying detection, calibration and accepted starts with the board identifiers in `g30-diag` reproduced the calibration codes, modes, coefficients and all 768 reported RMS values. No calibration or accepted replay left the field domain. Maximum calibration duration was 6.015 s, travel 0.943 mechanical turns and speed 68.65 rpm.

A finer nominal mesh with 154,080 unknowns checked 275 current points at 1.25° spacing. Relative to these points the packed model's RMS errors were 0.276 A, 2.07/0.98/0.60 µH (dd/qq/dq) and 0.023 N·m. Peak sampled unloaded Maxwell torque fell from 0.035 to 0.022 N·m. Cogging remains poorly resolved. Repeat after the offline checks.

```sh
VECLIB_MAXIMUM_THREADS=1 "$B/g30/hub" g30 validate 4 >"$B/g30/mesh4.csv"
"$B/qs138/verify" g30 <"$B/g30/mesh4.csv" >"$B/g30/mesh4-errors.csv"
```
