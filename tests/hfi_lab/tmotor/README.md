# Seven T-Motor outrunners

Each case has 36 slots, 42 poles and its own nonlinear field and frequency response. One mechanical revolution spans 21 electrical revolutions. [Sources, dimensions and conversions](SOURCES.md) distinguish bench measurements, manufacturer CAD and model assumptions. The U8 family has independent no-bias terminal measurements. **All biased and high-frequency responses are predictions.** These are host simulations for exercising estimators. No physical inverter, motor or propeller was operated.

## Run from the repository root

```sh
make -C tests/hfi_lab tmotor-rating
make -C tests/hfi_lab tmotor
make -C tests/hfi_lab tmotor-paired
(cd tests/hfi_lab && sh tmotor/replay.sh)
```

The first target checks the C maps against their configured no-load constants and computes the torque and voltage cross-checks. The second also runs both shunt layouts, writes the plans and raw results under `build/hfi_lab/native/tmotor`, and summarizes them in `phase-summary.csv`, `low-summary.csv`, `observer.csv` and `fast-observer.csv`. The last two commands add a stock HFI comparison and replay selected cases with more integration steps. These commands read the included maps. The shared `check` exercises their derivatives and energy balance.

Only the optional field solves require C++17 and macOS Accelerate. The following targets rebuild and compare the maps, test independent currents and AC operating points, check a finer mesh and estimate parameter sensitivity.

```sh
make -C tests/hfi_lab -j2 tmotor-maps
make -C tests/hfi_lab -j2 tmotor-verify tmotor-refine tmotor-spread
```

For a single field model, append e.g. `TM_MOTORS=tm_u8lite`. The HFI assembly seeds depend on list order, so retain the full list to reproduce the results below.

## What is modeled

[model.cpp](model.cpp) builds a slotted external-rotor cross section with double-layer tooth coils, uniform block magnetization along each pole axis and a fixed per-phase end leakage. The phase belt is the nearest signed phase axis to each tooth center. One six-tooth, seven-pole sector has antiperiodic field boundaries. Shifting two teeth rotates the belts by 60° electrical modulo one turn. The balanced field repeats at 60° with mirror symmetry about zero. Ideal cogging has lcm(36,42) = 252 periods per mechanical revolution.

The [nonlinear solver](../fem/solver.h) uses 12,600 unknowns, 26,208 triangles and the 95% stacked M-19 curve as an effective magnetic law for both iron regions. Per motor, 13 angles from 0° to 30° and 24 × 25 imposed flux pairs yield 7,800 solves. [Packing](../qs138/pack.cpp) preserves a scalar energy, so both currents and torque include the slot dependence. The 150 A packing scale fixes numerical units only. The [host plant](../plant.c) flags excursions outside the spline or the per-component current bounds.

The [AC solver](../fem/ac.h) uses a periodic 12-tooth sector, half the angular resolution, isolated conductive magnets (0.67 MS/m), a solid bell (5.8 MS/m) and sheet diffusion (0.20 mm, 3 MS/m). [Eight passive relaxation modes](../MODEL.md#what-happens-at-injection-frequency) fit the field at four positions, 21 biases and 13 nonzero frequencies from 80 Hz to 500 kHz. The bias grid extends to the base q current, or 225 A for U15 II to include its 221 A stress point. Beyond this range the AC fit extrapolates even if the static map is valid.

The model includes reversible saturation, cross-saturation and eddy-current memory. Material assumptions, simplified pole shapes and 2D geometry limit accuracy. The solver omits delta circulation, winding proximity losses and irreversible hysteresis.

## Torque and saturation

At zero d current, [rating.c](rating.c) averages the static field over an electrical period. Base currents are short simulation scales chosen near the largest catalogue torque divided by Kt, with 30 A chosen for the earlier U8. The 100% endpoint check solves for the q current giving the published torque. It estimates the ideal SVPWM bus fraction as √3 × hypot(ωe ψq, ωe ψd + R iq) / Vbus. The remaining input power is Vbus Idc − ωm T − 1.5 R iq². Both checks ignore speed harmonics, temperature, inverter loss and the particular ESC's modulation.

| Motor | rpm/V | Kt N·m/A | Unloaded Ldd / Lqq µH | Base Lqq µH | Base N·m | Endpoint Iq A | Bus use | Remaining W |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `tm_u8` | 95.25 | 0.0868 | 49.45 / 64.50 | 52.18 | 2.45 | — | — | — |
| `tm_u8lite` | 100.47 | 0.0823 | 27.67 / 42.11 | 34.86 | 2.66 | 34.9 | 93.0% | 190 |
| `tm_p80` | 99.63 | 0.0830 | 10.79 / 15.65 | 15.00 | 5.99 | 74.9 | 86.3% | 326 |
| `tm_mn1018` | 72.24 | 0.1145 | 11.04 / 16.30 | 14.08 | 12.53 | 121.9 | 75.3% | 694 |
| `tm_u15ii` | 80.26 | 0.1030 | 8.36 / 10.91 | 9.18 | 17.65 | 183.9 | 85.8% | 1465 |
| `tm_mn1330` | 40.06 | 0.2064 | 13.73 / 19.40 | 15.15 | 44.00 | 244.0 | 87.9% | 2109 |
| `tm_u15xxl` | 29.05 | 0.2847 | 17.05 / 21.98 | 17.59 | 74.29 | 291.8 | 93.8% | 1039 |

The C model's no-bias two-terminal ranges are 98.3–129.6 µH for U8 and 54.3–84.9 µH for Lite, against the fit targets 100.9–129.0 and 50.6–84.8 µH. The other five lack this constraint. The original U8 has a separate propeller power curve and no matched DC endpoint. These static checks are separate from the drive commands. For instance, the U15XXL observer sweep uses a 204 A stress limit.

## Numerical checks

[Verification](verify.awk) compares the C reduction with 156 current-driven static points per motor on the original mesh. The torque reference integrates mid-gap Maxwell stress. The refined check uses 51,408 unknowns and 144 points at interleaved angles. Relative RMS errors use the reference current vector, full inductance tensor or torque norm over all samples. AC verification compares the voltage-to-current matrix at held-out positions (5°, 15° and 25°), 18 current pairs and five held-out frequencies from 375 Hz through 30 kHz.

- Across seven motors, worst per-motor RMS errors on the original mesh were 0.080% current, 0.637% inductance and 0.120% torque. Against the finer mesh these reached 4.85%, 3.27% and 1.54%, all on P80. Small cogging predictions are especially uncertain. For MN1330 the sampled unloaded stress peaks were 0.078 and 0.181 N·m on the two angle grids.
- AC matrix error ranged from 0.516% to 0.795% RMS per motor, with 2.35% peak. The ±5 A bias contrast retained its sign in 105/105 comparisons. The signed Lqq − Ldd gap disagreed in 19/1,890 comparisons, all at negative Id with a reference gap magnitude ≤0.404 µH. Treat behavior near that zero crossing cautiously.
- These compare numerical models of the same nominal geometry. They cannot establish the accuracy of the physical predictions.

The offline [sensitivity study](spread.awk) varies effective remanence by −8% and +8% (capped at 1.44 T), adjusting turns to hold unloaded d linkage fixed at zero angle. Two further scenarios vary sheet thickness to 0.10 and 0.35 mm. All five scenarios use the same geometry. The reported 15 kHz bias is Ldd(−5 A) − Ldd(+5 A) at zero iq. A similar Kv can coexist with different pole-identification signals.

| Motor | Nominal Ldd / Lqq µH | Lqq − Ldd range µH | Nominal bias µH | Bias range µH |
|---|---:|---:|---:|---:|
| `tm_u8` | 46.62 / 61.46 | 11.21–15.55 | 15.912 | 11.848–18.564 |
| `tm_u8lite` | 27.31 / 41.31 | 13.63–14.26 | 6.279 | 5.804–8.684 |
| `tm_p80` | 10.27 / 15.04 | 4.30–5.52 | 0.993 | 0.662–1.438 |
| `tm_mn1018` | 10.43 / 15.51 | 4.64–5.23 | 0.698 | 0.480–1.000 |
| `tm_u15ii` | 7.65 / 10.12 | 1.92–2.60 | 0.352 | 0.231–0.675 |
| `tm_mn1330` | 12.71 / 18.04 | 4.99–5.43 | 0.538 | 0.415–0.783 |
| `tm_u15xxl` | 15.91 / 20.64 | 3.79–4.81 | 0.609 | 0.412–1.192 |

All entries are real parts at 15 kHz, averaged over the three AC test angles. The unloaded gap and biased contrast are distinct. U15XXL keeps a gap above 3.7 µH while the contrast varies almost threefold. These scenarios illustrate sensitivity and have no probability interpretation.

## Controller runs

These host results use `650c81d7` plus this model extension and the move of `hfi_foc_config_ok` into `hfi_foc.c` for the sensorless build. Rerun on changed firmware. [study.sh](study.sh) uses the [wizard margin protocol](../RANGE.md) with 1.25 × wizard peak current, MOTOR_ERR = 0.5, SUB = 1 and SLICES = 3. HFI uses 0.006 × nominal base torque as dry friction. Both layouts have three shunts, with separate phase and low-side sampling.

### Detection and HFI

For each motor and layout, the 30 and 40 kHz zero-vector rates, three noise cases and two directions give 12 assemblies. Each has a 10 kHz inductance probe, unloaded commissioning and eight independent cold starts. The mean probed inductances include the firmware's 0.9 factor and coincide across layouts. The harness perturbs the controller's resistance, inductance and PM flux estimates.

| Motor | Mean Ld / Lq µH | Highest probe peak / stress limit | Phase passes / 96 | Low-side passes / 96 |
|---|---:|---:|---:|---:|
| `tm_u8` | 50.84 / 64.13 | 0.412 | 96 | 96 |
| `tm_u8lite` | 31.69 / 44.30 | 0.723 | 96 | 96 |
| `tm_p80` | 11.87 / 15.79 | 1.097 | 96 | 96 |
| `tm_mn1018` | 11.83 / 16.40 | 0.726 | 96 | 96 |
| `tm_u15ii` | 8.28 / 10.70 | 0.361 | 96 | 95 |
| `tm_mn1330` | 13.43 / 18.74 | 0.553 | 94 | 91 |
| `tm_u15xxl` | 16.66 / 21.00 | 0.443 | 96 | 96 |

All 168 calibrations succeeded. The margin test includes five increasing holds, a step, a reversal and an immediate start. A refused fit counts against all eight. Of 1,344 trials, eight exceeded 15° RMS at full command, with errors of 15.10–17.00°. Seven were MN1330 (±206.7 A) and one was U15 II (+221.4 A). None aborted, clipped or left the map. [Replaying](replay.sh) all 56 starts on the affected assemblies with fresh detection, commissioning, SUB = 2 and SLICES = 8 preserved every classification.

`tmotor-paired` uses the same assemblies with [eight distinct profiles](../study.awk) and a [shared score](../campaign.c) of successful setup, no abort, ≤15° RMS and ≤120% peak current. The new tracker passed 670/672 phase and 666/672 low-side starts, with median RMS of 2.22° and 1.71°. V4 passed 276/672 and 268/672, with medians of 17.36° and 17.87°. The matching pass totals for the new tracker in these two experiments are coincidental.

The [propeller profile](prop.h) adds inertia after commissioning, a viscous coefficient of 0.00015 N·m·s/rad and a quadratic torque opposing either rotation direction. Relative to the end of the common 40 ms acquisition window, it ramps to ±8% of the stress current at 25–37 ms and reverses the command at 68–80 ms. A pass needs the expected speed signs before reversal and at 150 ms, ≤15° electrical RMS, no ≥90° error in the scored interval, ≤120% peak current, valid samples and a completed run. V4 uses the measured inductance. Encoder sees true angle. The simulated reversal tests low-speed torque, with no flight or thrust-control model.

All three methods passed 168/168 propeller reversals each. Mean trajectory RMS was 1.86° for the new tracker, 3.39° for V4 and 0.027° for encoder. The new tracker's final speeds were only 4–29 mechanical rpm in magnitude.

### Running sensorless

For [ordinary sensorless](../SENSORLESS.md), six assemblies per layout receive independent identification. Each accepted fit generates 12 dynamometer trials per method and two adc10 assemblies also supply six faster trials each. These begin in motion with forced speed and controlled initial errors. The fitted method uses the nonlinear observer. Matched retains the existing observer with the fitted resistance, voltage reconstruction and decoupling. Stock uses its own controller settings. Encoder provides a reference. [Scoring](../sensorless_report.awk) requires a completed trajectory, ≤15° RMS and ≤60° peak electrical error, ≤120% peak current and no wrong-torque flag.

All 84 identifications succeeded. Pass counts include stopped runs in the denominators.

| Speed | Shunts | Trials per method | Encoder | Fitted | Stock | Matched |
|---|---|---:|---:|---:|---:|---:|
| Standard | Phase | 504 | 504 | 504 | 419 | 439 |
| Standard | Low-side | 504 | 504 | 504 | 419 | 439 |
| Fast | Phase | 84 | 74 | 57 | 10 | 9 |
| Fast | Low-side | 84 | 74 | 56 | 11 | 9 |

Near the estimated speed ceiling, all 55 fitted failures had simulated current-vector peaks above 120% while the highest sampled peak among them was 118.76%. These included all 20 corresponding encoder failures. Eight fitted runs tripped the 150% stop. Fitted and encoder stayed within the maps. Four stock and 38 matched fast runs left the model bounds and cannot establish physical behavior.

The MN1018 ramp at 30 kHz (seed 87812002, 6,072 electrical rad/s) reached 1.679 per unit with 1.062 sampled on both layouts. Repeating fast encoder and fitted trials with fixed identification and finer integration gave 1.677–1.678 for this peak. Encoder kept 148/168 passes. Fitted improved from 113 to 114 because a U15 II unload changed from 1.200065 to 1.199215 per unit. Treat decisions this close to the numerical threshold as uncertain.
