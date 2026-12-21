# Nine low-voltage motor scenarios

[models.inc](models.inc) adds nine analytic plants to the host lab. Six use VESC measurements, configuration values or detection ranges. Three use manufacturer data. All use **assumed magnetic behavior under load**. None supplies a measured two-axis saturation map, high-frequency impedance or polarity signal. The performance numbers below apply to the scenarios. They cannot qualify controllers or predict how an individual motor will start.

## Electrical evidence

The table gives per-phase resistance R in mΩ, mean inductance L and difference Δ in µH, peak phase magnet linkage ψ in mWb and pole pairs p. An asterisk marks an extrapolation or choice. The VESC rows keep the reported inductance convention. The vendor rows show the equivalent wye phase after dividing line-to-line values by two, including the delta-connected RO80. The scenario omits its circulating current.

| Model | R | L | Δ | ψ | p | Basis |
|---|---:|---:|---:|---:|---:|---|
| `sting` | 5.1 | 38.86 | 2.19 | 12.685 | 5* | [TRAMPA STR500 manual, section 17.3](https://trampaboards.com/dcdc-heatsink-thermal-pad-small-for-vesc-str500--p-36359.html?download=279#page=10) shows standard detection on a stock Talaria Sting. Use [Nucular’s TL3000](https://docs.nucular.tech/doku.php?id=en%3Amotor_information) for p. Exact generation unknown. |
| `hypercore` | 92.5* | 210* | 40* | 28* | 15 | [Float Hub, original Hypercore](https://pev.dev/t/float-hub-documentation/2406) lists expected detection ranges 80–105, 190–230, 25–55 and 26–30. These are independent midpoints. |
| `mxus_5t` | 76.68 | 214.40 | 63.91 | 28.677 | 23 | [MXUS 3K Turbo 5T, post 30](https://endless-sphere.com/sphere/threads/72v-8kw-rockrider-with-mxus-3k-turbo-and-vesc-controller.129559/page-2) reports repeat detections, 46 magnets and a 72 V build. The thread also reports variation in R and drive problems. |
| `fs6384` | 32.2 | 23.87 | 7.66 | 5.566 | 7* | [75100 Pro and 140 Kv 6384 setup](https://foil.zone/t/help-with-vesc-tool-config/26458) reports configuration values. Assume the [waterproof 12N/14P version](https://flipsky.net/products/flipsky-waterproof-brushless-dc-6384-motor-140kv-4400w-for-surfing-boat-underwater-thruster-hydro-efoil). Its 35 mΩ and 80 µH lack axis and terminal conventions. |
| `pancake5010` | 157.2 | 85.26 | 36.86 | 2.294 | 7* | [VESC HFI post on an 11.3 V, 360 Kv 5010](https://vesc-project.com/node/3887) supplies the detection. Seven is the nearest integer inferred from Kv and ψ under ideal SVM. Winding and maker unknown. |
| `takuma_v1` | 13.5 | 4.2 | 0.252* | 3.49 | 3 | [Takuma Cruiser V1, post 3](https://foil.zone/t/bringing-a-dead-takuma-cruiser-v1-back-to-life/27157) reports these values after correcting the shunt scale, three pole pairs and a fifth harmonic. Δ is assumed at 6% of L. |
| `ro80_lite` | 60 | 51.5 | 5.15* | 2.500* | 21 | [CubeMars RO80 KV105 Lite](https://www.cubemars.com/goods-1186-RO80KV105Litewithouthall.html) lists 120 mΩ and 103 µH terminal, 5040 rpm at 48 V and 1600 g cm² for the Lite. |
| `gl35` | 1800 | 1050 | 105* | 9.547* | 7 | [CubeMars GL35 KV100](https://www.cubemars.com/product/gl35-kv100-gimbal-motor.html) gives 3600 mΩ and 2100 µH terminal and 61 g cm². Use the electrical table's 1320 rpm at 16 V, or 82.5 rpm/V. Its model name alone suggests 100. |
| `ec4_30` | 124 | 14.75 | 0* | 3.930* | 2 | [maxon EC-4pole 30, 309756](https://www.maxongroup.com/medias/sys_master/root/9402694500382/Cataloge-Page-EN-293.pdf#page=1) gives 248 mΩ and 29.5 µH terminal, 13.1 mNm/A and 18.3 g cm². Use an isotropic linear control for the [ironless winding](https://www.maxongroup.com/assets/public/caas/v1/media/111478/data/c55d89b1da5e5902f565288ea7a724db/knowledge-support-support-antriebswissen-kurz-erklaert-ec-motor-download.pdf#page=1). Real magnet and yoke properties are unknown. |

[Motor detection](../../../motor/mcpwm_foc.c) sorts the axes by inverse-inductance amplitude, assumes Ld ≤ Lq and applies 0.9 to both L and Δ. Recover nominal Ld and Lq as (L ∓ Δ/2)/0.9 for the first six rows. Use scale 1 for vendor data. The VESC estimate cannot verify the true axis ordering. The Sting page also shows 28 µH after tuning. That controller setting gives no direct measurement of a loaded secant. The ordinary [lab detector](../detect.c) still runs on every simulated assembly.

Use ψ = 60/(2π √3 p Kv) in Wb for both CubeMars motors, assuming sinusoidal back EMF and linear SVM at no load. Use a 10% gap for both, between the lab's nearly round and salient outer rotors. For maxon use Kt ≈ 0.90 × 0.0131 Nm/A with a peak sine-current reference per [maxon's commutation conversion](https://support.maxongroup.com/hc/en-us/articles/360006288554-Strength-of-BLDC-EC-motor-with-sinusoidal-commutation), then ψ = Kt/(1.5 p). The formula from Kv gives 5.63 mWb at 140 rpm/V for the 6384 and 33.53 mWb at the cited 7.15 rpm/V for the MXUS. The MXUS estimate exceeds its VESC value by 17%. Keep the reported VESC linkage in both cases.

### Detection check

Across 12 nominal sensorless assemblies per case, the simulated range of detected mean L was 39.61–39.74 µH for Sting, 213.01–215.29 for Hypercore, 214.16–215.79 for MXUS, 26.02–26.11 for the 6384, 95.27–95.76 for the 5010 and 5.40–5.41 for Takuma. The 0.9 reversal is approximate. Resistance, inverter drops, rotor angle, bias and probe timing influence the result. Takuma differs by about 29% even before uncertainty in the published setup. The vendor cases returned 50.10–50.25, 1047.73–1054.20 and 30.19–30.25 µH respectively. The EC-4pole electrical time constant is only 119 µs, close to the 100 µs detection half-period. Treat its inferred inductance as particularly uncertain.

## Load and inertia

The common [margin plan](../RANGE.md) requests 1.25 √(loss / 1.5 R) phase-peak amps. The values below describe only the simulation, including its assumed ADC resolution. The reference current column in the C include normalizes the polynomial and sets the limit for non-wizard tests. The wizard replaces the current limit while preserving the physical saturation scale.

| Model | V | Loss W | Margin A | Inertia kg m² | Basis for inertia |
|---|---:|---:|---:|---:|---|
| sting | 60 | 400 | 285.83 | 0.0037 | 2 kg at 43 mm effective radius inside an [approximately 7 kg motor](https://www.talariausa.net/product/talaria-sting-mx3/). |
| hypercore | 54 | 150 | 41.10 | 0.035 | Assume the unloaded [SuperFlux](../superflux/README.md) wheel scale. |
| mxus_5t | 72 | 400 | 73.71 | 0.25 | Assume the unloaded [QS205](../qs205/README.md) wheel scale including tire. |
| fs6384 | 44.4 | 120 | 62.31 | 0.00036 | Assume 0.43 kg rotating at 29 mm effective radius, about a third of the listed total mass. |
| pancake5010 | 11.3 | 20 | 11.51 | 0.0000105 | Assume 26 g rotating at 20 mm effective radius on the reported small outrunner. |
| takuma_v1 | 43.2 | 150 | 107.58 | 0.000025 | Assume a 0.32 kg rotor cylinder of 12.5 mm radius. |
| ro80_lite | 48 | 50 | 29.46 | 0.000160 | Vendor inertia × 10⁻⁷. |
| gl35 | 16 | 20 | 3.40 | 0.00000610 | Vendor inertia × 10⁻⁷. |
| ec4_30 | 24 | 20 | 12.96 | 0.00000183 | Vendor inertia × 10⁻⁷. |

Ignore gearbox, propeller, rider and robot loads. The [lab](../commission.c) uses generic 0.00015 Nm s/rad viscous drag here, likely high for the smallest rotors. HFI adds 0.006 times the reference torque as Coulomb drag. The GL35 and EC-4pole cases assume finer shunt resolution than a 60 MK3. No thermal model, airframe or balance dynamics enter the score.

## A convex magnetic energy

Let x and y be d and q flux increments from the angle-dependent no-current linkage, divided by ψ. Set ρ = Lq/Ld and c = slot × cos(6θ). The reversible energy in [plant.c](../plant.c), before the 3/2 Clarke factor and the passive rotor lag, is

    H = (ψ²/Lq) [ ρ (1+c) x²/2 + (1−c) y²/2
                 + A x³ + B x y² + G x⁴/4 + T (2 x² y² + y⁴)/4 ].

[models.inc](models.inc) changes variables exactly into the lab's existing polynomial. The common mixed coefficient enforces reciprocity. For G > T > 0, complete the powers T ((x+B/T)² + y²)² / 4 and (G−T) (x+(A−B)/(G−T))⁴ / 4. Both are convex. The remaining quadratic gives lower bounds on Lq times the flux Hessian,

    d = ρ (1−|slot|) − 3 B²/T − 3 (A−B)²/(G−T),
    q = 1−|slot| − B²/T.

[check.c](check.c) verifies both are positive, with a separate linear case. The smallest nominal bound is 0.646. At positive q load it independently differences the full current response, holding the 90 µs rotor lag fixed. Its high-frequency reluctance contribution is `damper/L` per axis. This assumed lag models some loss and screening. The displacement of the highest-reluctance axis from d can be large even for a strictly convex energy.

### Origin of the coefficients

A single detected gap cannot separate geometric anisotropy, magnet bias, cross saturation and slotting. Choose engineering scenarios from the scales in this lab's other motor families. To expose those choices, the checker samples ±0.12 ψ on each axis at 24 rotor angles and differences against the local tangent. For the cubic terms the even d-current response to d flux estimates A, and the even d-current response to q flux estimates B. The odd excess d and q currents estimate G and T. The complete comparison is in generated `priors.csv`.

* The [QS138](../QS138.md) field variants give A from 0.006 to 0.310, B from −0.006 to 0.077 and T from −0.909 to 0.785. Sting uses 0.150, 0.055 and 0.450. The hypothesized loaded q-axis slope can overtake the d-axis slope. In this model the principal axis reaches 52°, 74° and 83° from d over a slot period at 71, 143 and 286 A. These are instantaneous differential axes, independent of the controller's estimated angle.
* SuperFlux, QS205 and G30 give A about 0.34–0.51 and B about 0.15–0.24. Their slot coefficients are 0.039–0.066. The hub scenarios retain stronger angle dependence than the 6384. The outer rotor priors `skate_dc`, `short_dc`, `wide_dc`, `lrk` and `ten` span A about 0.20–0.48 and B about 0.11–0.21. They inform the 6384, 5010 and CubeMars cases.
* The inrunner models `rc` and `foil` give A from 0.038 to 0.300 and B from 0.013 to 0.144. The Takuma uses 0.11 and 0.055. Equal and opposite 2% d cosine and q sine terms represent a backward fifth harmonic. At high speed the simple inductive estimate 0.02 ψ / L gives about 15 A peak, of the order of the reported ripple. Its phase and magnitude are speculative.

Some field models have negative local fourth-order terms. This globally convex polynomial deliberately excludes that softening and cannot reproduce every bias curve. Positive T values span moderate and strong saturation. The sign, harmonics, linkage and scaling at high load remain uncertain. These are useful cases for studying estimator failure under changing saliency. They cannot establish the actual high-frequency axis of a named motor.

## Native simulation, nominal assumptions

Run [run.sh](run.sh) from `tests/hfi_lab` with a fresh absolute build directory. The numbers here use the 650c81d7 test harness and controller with `hfi_foc_config_ok` moved to hfi_foc.c so the ordinary observer target can compile. No board or physical input was involved.

* HFI uses [study.awk](../study.awk) with shared starts, 30 and 40 kHz zero-vector rates, `adc5`, `adc10`, `bench`, two signs and eight starts per assembly. A calibration refusal blocks all eight. The [margin scorer](../campaign.c) checks completion, RMS at most 15 electrical degrees, no samples at 90° or more, peak current at most 120% and ADC validity.
* Ordinary sensorless uses [sensorless.awk](../sensorless.awk), filtered to these nine models before assigning board seeds, at the same two rates and three noise settings. Each successful fit drives twelve imposed-speed profiles, including deliberate phase and speed perturbations. The [paired scorer](../sensorless_report.awk) adds a 60° peak-angle limit and a sustained wrong-torque check. Rejected assemblies appear separately in `cal.csv`.
* Both use `WIZARD=1.25 MOTOR_ERR=.5 SUB=1 SLICES=3`. The HFI study adds `DRAG=.006`. The current, switching and observer loops are active. These tests isolate HFI startup and the ordinary observer at speed. They do not exercise the handover.

| Model | HFI phase /96 | HFI low /96 | HFI blocked /192 | HFI ≥90° /192 | Fitted at speed | Encoder at speed |
|---|---:|---:|---:|---:|---:|---:|
| sting | 12 | 12 | 0 | 130 | 144/144 | 144/144 |
| hypercore | 82 | 91 | 0 | 0 | 144/144 | 144/144 |
| mxus_5t | 96 | 91 | 0 | 4 | 144/144 | 144/144 |
| fs6384 | 96 | 96 | 0 | 0 | 144/144 | 144/144 |
| pancake5010 | 96 | 96 | 0 | 0 | 144/144 | 144/144 |
| takuma_v1 | 96 | 96 | 0 | 0 | 84/144 | 84/144 |
| ro80_lite | 78 | 71 | 0 | 0 | 144/144 | 144/144 |
| gl35 | 61 | 60 | 16 | 18 | 118/120 | 120/120 |
| ec4_30 | 0 | 0 | 192 | 0 | 58/144 | 60/144 |
| Total | 617/864 | 613/864 | 208 | 152 | 1124/1272 | 1128/1272 |

All 26 HFI refusals reported a weak signal. Of the 1,520 attempted starts, 132 aborted and 93 exceeded the current criterion. Flags overlap. The EC-4pole control has no modeled standstill polarity information. All 18 large GL35 angle errors were in `adc10`. The first failing Sting hold on the phase layout at seed 38401011 reached 20.0° RMS at 50% load. The next hold at seed 38401012 reached 178.4° peak and aborted at 80% load.

The ordinary observer accepted 106/108 assemblies. Both GL35 refusals were at bench seed 87083002, code 6, before twelve drives per layout. Of 1,272 attempted drives, the fitted observer passed 562/636 on each layout with zero lost locks and mean 1.61° RMS across all drives. Stock passed 946/1272 with 148 losses of lock. Stock with matched voltage, R and decoupling passed 954/1272 with 130 losses of lock. Fitted and encoder both completed every attempted drive. Current peaks breached 120% on 146 fitted drives. Of these, 144 also breached with an ideal rotor angle on the matched drive. In every fitted current breach the peak among ADC readings stayed below 120%. Both remaining fitted misses were the GL35 heated low-speed sine case, seed 87081002, with 60.86° and 61.67° peak errors.

### Numerical checks

Both `lab check` and `lab_low check` passed. For the nine additions the largest absolute energy residual was 6.96×10⁻⁸ J. [refine.sh](refine.sh) reruns four HFI cases at two integration subdivisions and eight dead-time slices. Combined passes moved from 24 to 24 for Sting, 187 to 188 for MXUS, 149 to 150 for RO80 and 121 to 114 for GL35. Counts reaching 90° moved from 130 to 132, 4 to 1, 0 to 0 and 18 to 20 respectively. On the Sting `adc5` subset at four subdivisions and sixteen slices the original aggregate counts held, with 8/64 passes, 42 aborts and 46 runs reaching 90°. The threshold cases show that individual trajectories can change under integration refinement.

[peaks.sh](peaks.sh) repeats identification and the 408 attempted drives on the GL35, EC-4pole and Takuma at four subdivisions and sixteen slices. Fitted current breaches change from 146 to 145. The encoder count stays at 144 and the same two GL35 angle misses remain.

### Sensitivity to magnetic assumptions

The coefficient multiplier scales A, B, G and T together while preserving the no-current axes, magnet linkage, lag and slot terms. It changes both polarity strength and load-dependent axis displacement. These are matched scenarios on the same boards and angle plans. They do not estimate population probabilities.

| Multiplier | HFI passes /1728 | HFI blocked | HFI ≥90° | Sting passes /192 | RO80 passes /192 | Ordinary fitted passes / attempted | Fitted slips |
|---|---:|---:|---:|---:|---:|---:|---:|
| 0.25 | 1041 | 344 | 104 | 48 | 56 | 1126/1272 | 0 |
| 1 | 1230 | 208 | 152 | 24 | 149 | 1124/1272 | 0 |
| 1.5 | 1033 | 200 | 169 | 26 | 24 | 1148/1296 | 0 |

The quarter-strength GL35 blocked 152 starts. The high-strength version blocked eight. A more detectable polarity signal can coexist with a larger displacement of the differential axis under load.

[load.sh](load.sh) holds initial angle, board, noise and calibration constant for each of the 24 nominal Sting assemblies. It starts from the first hold on each board and changes only q current. The largest startup error stayed below 0.80° over the 456 drives. Pass counts were 24 at 85.75 A, 23 at 100.04 A, 19 at 114.33 A, seven at 128.62 A and zero at 142.92 A and every higher test point through 285.83 A. This separates correct initial polarity from subsequent loss of tracking in this model.

### Sensitivity to an unknown inductance difference

[gaps.sh](gaps.sh) varies only the estimated difference for the three cases without published Δ. It preserves mean inductance, magnetic coefficients in physical flux coordinates, noise and board seeds. Each HFI cell is out of 192 planned starts. Fitted results combine the three motors after any ordinary calibration refusals.

| Gap multiplier | Takuma passes | RO80 passes | GL35 passes | Blocked HFI starts | Fitted passes / attempted |
|---|---:|---:|---:|---:|---:|
| 0.25 | 0 | 12 | 28 | 248 | 370/432 |
| 1 | 192 | 149 | 121 | 16 | 346/408 |
| 2 | 192 | 192 | 152 | 0 | 348/408 |

Takuma at 1.5% of mean L blocked all 24 assemblies, ten weak signals, thirteen ambiguous fits and one fit failure. At 6% and 12% it passed every drive. The model could not resolve this uncertainty from the reported resistance, inductance and flux alone.

### Current between samples

[trigger.sh](trigger.sh) replays all 146 nominal fitted drives above the current criterion and matches their summary lines byte for byte. It measures the simulated winding-current vector at each V0 control instant from the trace, before filtering. The maximum among those instants was 1.128 times the limit on Takuma and 1.050 on EC-4pole. The corresponding maximum ADC indications were 1.137 and 1.037. Yet the switched plant reached 1.305 and 1.336 between samples. This separates PWM ripple from front-end filtering and from an observer slip. The model neglects the actual frequency-dependent resistance and lead impedance of both installations.

## Reproduction

From `tests/hfi_lab`, using an absolute path on a host with the ordinary lab build tools, run

```sh
base="$PWD/../../build/hfi_lab/field-study"
sh field/run.sh "$base/nominal"
"$base/nominal/lab" check
"$base/nominal/lab_low" check
sh field/refine.sh "$base/nominal"
sh field/peaks.sh "$base/nominal"
sh field/trigger.sh "$base/nominal"
sh field/load.sh "$base/nominal"
sh field/gaps.sh "$base/nominal"
CC='cc -DFIELD_IRON=.25' sh field/run.sh "$base/quarter"
CC='cc -DFIELD_IRON=1.5' sh field/run.sh "$base/strong"
```

The main results under each build's `field/` directory are `hfi.csv`, `cal.csv`, `observer.csv`, `paired.csv`, `physics.csv` and `priors.csv`. Layout-specific subdirectories retain raw drives and detected settings. The tests use the margin path. There are no separately tuned stock HFI coefficients for these cases. The stock comparison above is for the ordinary observer.
