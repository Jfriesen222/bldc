# 2200 Kv RC car inrunner

The two field reconstructions here test how much an unknown internal geometry matters even within a single 2200 rpm/V, 12-slot, four-pole envelope. The numeric anchor is the NeuMotors 1515/1Y. These are synthetic motors. No tested unit, waveforms, inductance measurements, bias sweeps or teardown dimensions were available for this winding.

## Evidence

* The [NeuMotors 15xx data sheet](https://neumotors.com/wp-content/uploads/2024/02/2024-02-FEB-12-neumotors-15xx-datasheet.pdf#page=6), PDF pages 2 and 6, lists 4 poles, 12 slots, 38 × 69 mm, 340 g, 2200 rpm/V, 6 mΩ Rm, 2.5 A no load at 10 V and 4.349 mN·m/A. Its 73 A column is peak watts divided by maximum voltage. We use a separate 60 A peak-phase test limit. The [family description](https://neumotors.com/brushless-motor-manufacturing/neumotors-1500-series-bldc-motor-500-5000-watts-2/) includes a 5 mm shaft option.
* [Castle's 1515 V2](https://www.castlecreations.com/en/1-8-scale-brushless-motors/castle-1515-sensored-motor-2200kv-mod-4mm-bullets-12awg-wire-060-0110-00) corroborates the 1/8-scale car application, 2200 Kv, 4p12s, 0.20 mm stator laminations and wrapped sintered neodymium rotor for a related design. The vendor describes a rotor and stator redesign. Transferring those features is an assumption.
* [VESC forum, posts 1–3 and follow-up](https://vesc-project.com/node/1824) describes a 2250 Kv 3S RC proposal and a different owner's VESC 6 test at 2200 Kv. The original poster later chose a 1900 Kv motor. [Another car project](https://vesc-project.com/node/3299) names a smaller four-pole XTI2430. These reports support testing the class. Neither establishes use of this particular SKU with HFI.

## Reconstruction

Use a sinusoidal fundamental at the linear SVPWM limit. For two pole pairs, phase-peak linkage is 60 / (2π × 2 × √3 × 2200) = 1.253 mWb. Thus torque per peak q amp is 3 × 1.253 = 3.76 mN·m/A. The catalog constant follows the DC input convention near 60 / (2π × 2200), with DC current √3/2 times q current at unity power factor and full modulation. Actual harmonics, drag and commutation affect a no-load Kv measurement.

| Assumption | rc | rc_thin |
| --- | ---: | ---: |
| Rotor OD × stack mm | 16 × 38.1 | 16 × 38.1 |
| Magnet depth mm / pole coverage | 2.2 / 5⁄6 | 2.2 / 5⁄6 |
| Remanence T / effective gap mm | 1.26 / 0.75 | 1.21 / 0.60 |
| Tooth / mouth width mm | 3.00 / 0.85 | 2.45 / 0.65 |
| Stator OD / slot root radius mm | 35.6 / 14.5 | 35.6 / 14.5 |
| Sheet thickness mm | 0.20 | 0.35 |
| Copper area / slot area mm² | 6.22 / 16.81 | 6.22 / 19.96 |

Stack length is an inference from 1.5 inches and the 7–8 mm steps between adjacent 15xx sizes. The two hypotheses vary the tooth knee and magnetic circuit together, constraining the fundamental linkage before any HFI runs. Each uses parallel magnetization within each surface arc, one electrically isolated magnet per pole, an effective air gap including retention, and laminated steel on both sides. A periodic half-machine covers one pole pair. The 12/4 winding has one slot per phase per pole and pitch three slots. With two conductor sides per slot it has four effective series turns per phase, equivalent to a double layer of one-turn coils in wye. A slot's two halves carry the same current. The axial current sheet for d excitation is proportional to sin(2θ) for a radial cos(2θ) fundamental, so the winding axes are offset by 90 electrical degrees from the slot centers.

Assume 44 parallel 0.30 mm round strands and 50 mm of end connections per turn. With 58 MS/m copper the 504.8 mm path in 3.11 mm² is 2.80 mΩ before leads. We use 3 mΩ per phase by reading Rm as line-to-line. Variant `rc_r` tests 6 mΩ per phase by changing only series resistance. The catalog leaves this convention unclear. Scalar end leakage is estimated at 0.18 µH per phase. Bare copper occupies 37% or 31% of the slot. Approximate copper, stator and rotor masses of 42, 144–152 and 57 g leave 89–97 g of the catalog mass for housing, hardware, shaft extensions and leads. A solid cylinder at 7500 kg/m³ gives 1.84×10⁻⁶ kg·m². Use 1.8×10⁻⁶ for the bare rotor. For free detection and calibration, assigning the 25 W no-load input to speed-dependent loss at 22,000 rpm gives 4.7×10⁻⁶ N·m·s/rad. That extrapolation to low speed is uncertain. Launch and shaft use the lab's viscous dynamometer. No gearing, tires or attached vehicle enter these measurements.

## Field checks

The [field solver](../qs138/ipm.cpp) uses M-19 at 95% fill with a 0.2 mm central reference radius. Each 8,208-unknown flux-driven calculation contributes one point to the 13 × 24 × 25 energy grid. Reflection extends it to 60 electrical degrees. Current, incremental inductance and torque derive from the same periodic scalar energy. A separate 18,576-unknown current-driven mesh tests 19 angles × 13 current pairs, including direct Maxwell stress at the gap center.

For the AC tangent we assume 0.67 MS/m magnets, 3 MS/m sheets and no solid rim. See [material assumptions](../MODEL.md) and [Meeker's round-strand proximity model](https://www.femm.info/dmeeker/pdf/FEMTEC2011_DCM.pdf#page=6). The wire check compares the low-frequency limit and switches proximity off and on. The passive reduction fits 245 angle/bias combinations × 15 frequencies including DC, then compares both columns of native time-domain admittance at 64 steps per cycle against the complex solve on the same mesh at six interleaved angles, nine current pairs and 375, 3750, 7500, 15000 and 30000 Hz. Missing effects include skew, finite axial eddy returns, unknown PM segmentation, strand circulation, end-winding proximity, hysteresis and thermal drift. Small polarity cues can be less accurate than the complete admittance.

| Computed quantity | rc | rc_thin |
| --- | ---: | ---: |
| Mean phase linkage mWb | 1.2470 | 1.2495 |
| Implied rpm/V | 2210.6 | 2206.1 |
| No-load Ld / Lq µH | 2.786 / 2.811 | 2.533 / 2.843 |
| 60 A q mean torque N·m | 0.2244 | 0.2246 |
| 60 A q Ld / Lq µH | 2.777 / 2.791 | 2.521 / 2.782 |
| Ld > Lq at ±60 A q | 15/38 | 0/38 |
| Peak sampled cogging mN·m | 5.15 | 6.13 |
| 15 kHz no-load Ld µH | 2.565 − j0.380 | 2.302 − j0.370 |
| 15 kHz no-load Lq µH | 2.763 − j0.099 | 2.752 − j0.144 |
| 15 kHz winding proximity contribution Rd / Rq mΩ | 1.05 / 1.08 | 0.68 / 0.83 |
| 15 kHz Ld(−5 A) − Ld(+5 A) nH | 10.3 | 41.6 |

Static means use the finer mesh with reflection and both q signs for torque. AC means use six interleaved angles on the training mesh. The wire contribution uses −ω ΔIm(L) at 15° electrical. The nominal no-load gap grows from 0.027 µH DC to 0.430 µH at 30 kHz on this mesh. An axis visible at high frequency can still have a very small signal for distinguishing its two ends.

Both 7,800-point fits had maximum reciprocity residuals below 1.5×10⁻²¹ H. RMS discrepancies between the packed model and the finer static solve for nominal / alternate were 0.397 / 0.417 A current and 0.87 / 1.18 mN·m torque. Ld, Lq and Ldq RMS discrepancies were respectively 21.7, 18.7 and 0.8 nH nominal and 24.5, 25.5 and 2.1 nH alternate. Relative admittance RMS errors were 0.577% / 0.541%. No-load Lq − Ld RMS errors were 14.49 / 11.19 nH. Across all five test frequencies, the d-bias difference had the correct sign in all 30 comparisons per motor, with RMS errors 1.49 / 6.79 nH against RMS signals 12.12 / 49.40 nH. Agreement within the reconstruction cannot establish a real motor's small polarity signal.

## Blind simulated commissioning and operation

Both [three-shunt builds](../Makefile) use a 60 A limit and 0.08058 A/count at 11.1 V nominal, or 22.2 V for `rc_6s`. Each layout and zero-vector rate uses [six assemblies](../study.awk), two directions each in adc5, adc10 and bench. Their board and trial seeds match across variants. The [detector](../detect.c) applies actual classic injection and FFT on the free shaft with deterministic polling, a 30 kHz cap and a 0.9 multiplier. It covers the inductance stage. R and PM flux are supplied approximately with seeded lab errors (`MOTOR_ERR=.5`). The [study](../campaign.c) reuses the assembly for blind free-shaft calibration and eight independent cold starts at different angles. There are no Hall or encoder inputs, per-motor gains or stored motor identification tables in the estimator. V4 uses the same measured inductance and nominal carrier without a separate tuning pass.

Pass counts below are **new / V4** out of 48. Parentheses give successful free calibrations out of six. Every refusal counts against all eight planned starts. Passing requires no abort, ≤15° RMS electrical error and peak current ≤1.2 pu.

| Motor | Phase 30 kHz | Low 30 kHz | Phase 40 kHz | Low 40 kHz |
| --- | ---: | ---: | ---: | ---: |
| rc | 42/19 (6) | 0/4 (0) | 44/39 (6) | 0/2 (0) |
| rc_thin | 48/45 (6) | 39/30 (6) | 48/45 (6) | 48/32 (6) |
| rc_6s | 29/11 (6) | 0/3 (0) | 34/29 (6) | 0/5 (0) |
| rc_r | 40/13 (6) | 0/1 (0) | 44/25 (6) | 0/2 (0) |

Overall 416/768 new and 305/768 V4 passed. Counts for each profile out of 96 were hold 54/44, step 55/44, reverse 55/43, crawl 42/34, launch 57/33, roll 44/19, shaft 53/42 and immediate 56/46. Conditions share hardware draws and three cases share a field, so these counts cannot predict a population success rate.

Each row below summarizes all 24 simulated detections for a case.

| Motor | Mean detected Ld / Lq µH | Mean detector current A | Free calibrations passed |
| --- | ---: | ---: | ---: |
| rc | 2.689 / 2.717 | 24.31 | 12/24 |
| rc_thin | 2.459 / 2.749 | 25.31 | 24/24 |
| rc_6s | 2.726 / 2.754 | 31.97 | 12/24 |
| rc_r | 2.743 / 2.766 | 23.85 | 12/24 |

* All 36 refusals returned `HFI_CAL_WEAK` on low-side assemblies with the nominal geometry. These 288 planned starts have no post-calibration operating data. For example, on board 38411000 with `rc` at 30 kHz, the initial scan and all five repositioning scans reached tracking. Their five repositioning spatial vectors had RMS magnitude 0.00474, and absolute mean cross coefficient 0.00240. These fall below 0.017 and 0.020 in the weak-response branch of [classify](../../../motor/hfi_calibration.c). It declined calibration after 4.636 s. The corresponding phase-shunt board accepted the sixth-harmonic mode.
* The thinner teeth and smaller gap increased the modeled d-bias cue about fourfold at 15 kHz. All 24 `rc_thin` boards accepted that mode, with 183/192 starts passing. Matching Kv and resistance alone leaves both outcomes plausible. Doubling the bus voltage on the nominal field reduced phase-shunt passes from 86 to 63 out of 96. Neither method passed a rolling start on `rc_6s`.
* With fixed measured settings and the same random seeds, the `rc_thin` low-side rolling job 38412015 at 30 kHz first resolved within 1.38° but exceeded 90° throughout scoring. RMS errors at SUB/SLICES 2/8, 4/16 and 8/32 were 173.74°, 173.76° and 173.65°. The `rc_r` phase reversal 38413112 scored 53.38°, 53.34° and 54.09°. In contrast, nominal phase rolling 38412015 started within 8° and scored 164.61° at default resolution but only 10.39° and 9.96° at the finer resolutions. The table retains that numerically sensitive miss. A nominal phase shaft refusal to lock on job 38412116 persisted at all three resolutions.
* All 527 failed post-commission jobs replayed within 0.001° of their scored RMS without exceeding the magnetic map. The new method had 16 failures to acquire, 15 crossings of 90° in the scoring window after initially resolving within 90°, and 33 smaller angle misses. V4 had 193 initial errors above 90°, 114 subsequent crossings and 156 smaller misses. Its one peak over 1.2 pu coincided with initial error −176° on `rc_6s` job 38413010.

## Reproduction

From `tests/hfi_lab`, use a separate absolute build path. The field generator requires macOS Accelerate. Native operation uses the checked-in grids.

```sh
BUILD="$PWD/out/rc-build"
make -j2 BUILD="$BUILD" both
"$BUILD/lab" check
"$BUILD/lab_low" check
make -j2 BUILD="$BUILD" rc
make -j2 BUILD="$BUILD" rc-verify
make -j2 BUILD="$BUILD" rc-maps
```

The study leaves the detector and commissioning jobs in `$BUILD/rc`. Inspect the nominal low-side weak result and replay the narrow-tooth rolling failure using its measured settings.

```sh
head -1 "$BUILD/rc/rc-30000-lab_low-cal.plan" |
    env -i PATH="$PATH" MOTOR_ERR=.5 "$BUILD/lab_low" caltrace >"$BUILD/rc/weak.csv"
for sub in 2 4 8; do
    echo 'rc_thin new roll adc10 38412015 228.548 -0.2 375 1 .3 1 5 0 0.0286719 -0.025 2.4531135e-06 2.744473e-06 0 0 0 0 38412000 0 16' |
        env -i PATH="$PATH" MOTOR_ERR=.5 SUB="$sub" SLICES=$((4*sub)) "$BUILD/lab_low"
done
```
