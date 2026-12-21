# SIA155-48 hairpin PMSM

This is a **measurement-constrained scenario** for the 72 V SIA155-48. No rotor CAD, slot section, winding schedule, bias sweep, impedance spectrum or synchronized shaft-angle/current trace for this motor was available. It is possible to test how solid rectangular bars affect injected pulses. It is not possible to certify an HFI operating range on a customer motor with these sources.

## Evidence and conflicts

* SiAECOSYS calls the [2023 SIA155-48](https://www.siaecosys.com/list/?classid=15&page=7) a hairpin PMSM and quotes 5 kW, 18 kW peak, 65 N·m, 7,000 rpm and 10.5 kg. The [later sheet](https://ae01.alicdn.com/kf/S9e248f4fe40146a1ad6cf99de0ea7f09E.jpg) says 8 kW but 15 N·m at 3,183 rpm is 5.00 kW. The [outline drawing](https://ae01.alicdn.com/kf/Sa6f4e92ec8d245a88f0bae89d57c0471l.jpg) shows the package and shaft only. None of these identifies the number, dimensions or connections of the bars.
* [mxlemming, post 11, June 2024](https://endless-sphere.com/sphere/threads/sia155-48-hairpin-motor.120965/) reports 4.8 mΩ by VESC, 17.6 mWb, 30/90 µH, and noticeable cogging. Use these as equivalent phase estimates. Only resistance is explicitly attributed to VESC. The current, temperature, frequency and instrument settings are unknown. Post 16 reports a very different sample (34 mΩ between leads and 500 µH). Even allowing for phase versus line readings these cannot be reconciled as one known winding. We model post 11.
* SiAECOSYS [300 A](https://ae01.alicdn.com/kf/S2e114ca28bcd489394ad5e01811c6fc1g.jpg) and [200 A](https://ae01.alicdn.com/kf/Sd703517c9d3e455a9340d53abdb2af3aO.jpg) dyno sheets dated 2023-03-16 are associated with the motor by the [kit listing](https://e-smartway.com/products/siaecosys-sia155-48-18kw-peak-72v100kph-pmsm-hairpin-motor-kits-with-sia72400-controller-for-high-quality-assurance). Both sheets themselves say **4000wZZ**. Applicability to the owner's motor is uncertain. DC current limits in the listing differ from AC phase current. Interpret AC V as line-line RMS and AC A as RMS line current because √3 VI PF matches the tabulated AC power. For example 51.468 V × 230.49 A × √3 × 0.980 agrees with 20.135 kW.
* Use four pole pairs. At 7,011.9 rpm the 300 A sheet gives 467.29 Hz (4.00 pairs). At 6,837.2 rpm the 200 A sheet gives 456.16 Hz (4.00 pairs). This is stronger evidence than a [retail speedometer setting](https://e-smartway.com/products/new-motor-kit-siaecosys-sia155-48-18kw-peak-pmsm-hairpin-motor-with-nd72890b-encoder-controller-for-high-power-e-motorcycle) of five. The 300 A max-torque row gives 34.288 Hz at 198.2 rpm, inconsistent with four pairs. Treat this last transient as a rough current/torque scale only.
* [Benjamin Vedder's SIA155 dyno](https://www.youtube.com/watch?v=DxD_SbPTKeA) mentions about 400 A phase with no cooling. Exact winding and amperage convention are not specified. The simulated 150 A and 300 A limits are peak phase commands for comparison, not thermal ratings.

## Rectangular winding

The two assemblies are hypotheses chosen to satisfy similar low-frequency terminal constraints. Assume a balanced, full-pitch, 48-slot, eight-pole, wye-equivalent winding with all layers in a slot carrying equal in-phase current, perfectly transposed parallel paths, 48 mm active length and 59 mm of end connection per active side. None is inferred from a photograph. Four 2.50 × 2.60 mm bare copper bars in a 3.10 mm wide slot with two paths give 48 × 4 / (6 × 2) = 16 turns per phase. Eight 2.50 × 1.30 mm bars and four paths preserve total copper and turns. Assuming 1.724 × 10⁻⁸ Ω m copper, 32 sides give 2.037 mΩ in slots and 2.504 mΩ in ends. Assign 0.259 mΩ of leads and joints to reach 4.800 mΩ. This does not identify dimensions uniquely. Parallel imbalance, fringing at the mouth, 2-D edge fields, end proximity and thermal feedback are omitted.

The one-dimensional approximation follows the layered-slot treatment in [Hairpin Windings for Electric Vehicle Motors, section 3](https://www.mdpi.com/2075-1702/10/11/1029) and [Arzillo et al.](https://iris.unimore.it/bitstream/11380/1227006/2/An%20Analytical%20Approach%20for%20the%20Design%20of.pdf). With bar height h, copper/slot width ratio f, resistivity ρ, n layers, let q² = s μ₀ h² f / ρ. Solve H″ = q² H in normalized height with boundary fields j−1 and j for layer j (1 through n). Integrating the surface power gives the complex impedance factor

    Zslot/Rslot = q coth(q) + 2 (n²−1)/3 q tanh(q/2).

The first term describes a single bottom bar and the second adds proximity from the stack. An isolated slab with fields −½ and +½ approximates each end, with f = 1 and factor (q/2) coth(q/2). The reactive parts include stored energy inside the conductor. Air, insulation and other fixed leakage remain in the magnetic fit. The internal DC inductance is 4.420 µH or 4.343 µH, already included in the total DC slopes.

[fit.c](fit.c) reduces the two complex functions over 50 Hz to 2 MHz with positive parameters and the exact DC leakage sum, using eight series sections, each an inductor in parallel with a resistor. The normalized winding impedance is Rdc + Σ s Lₖ/(1+s τₖ). In [model.h](model.h) the stationary αβ branch currents obey τₖ żₖ = i − zₖ. Add Σ Lₖ zₖ to linkage, ¾ Σ Lₖ |zₖ|² to energy and 3/2 Σ (Lₖ/τₖ) |i−zₖ|² to power loss. When stress changes R, scale branch resistances in proportion and keep L fixed. State propagation is exact for affine terminal current. Solve for the unknown endpoint current and endpoint branch states together. This preserves diffusion history through dead time, voltage reversals and rotor motion. A frequency lookup at the nominal carrier cannot do that.

## Magnetics and mechanical assumptions

Strong saliency is inferred from the owner's inductance split. A particular rotor topology is **not** identified. With peak Clarke quantities define DC coenergy W as the affine PM term plus the two quadratic DC terms, then add

    C [sqrt(1 + (1 + id/230)² + (iq/220)²) − Taylor polynomial through order two at zero].

The square root models saturation of a shared biased iron path. The 230 A and 220 A scales and C = 1 J (0.25 J for the weak case) are assumptions. Removing the Taylor terms preserves the intercept and slopes for both scenarios. The magnetic part subtracts ½ Lcu,dc |i|² from W before inversion. Its Hessian remains positive definite globally because the remaining quadratic coefficients exceed 25 µH and 89 µH and the norm is convex. The torque and both cross derivatives follow from this one potential. Reject magnetizing current above 500 A. High-current extrapolation, sign and strength of local curvature, and spatial harmonics other than the single cogging term are uncertain.

For an additional rotor-frame lag use the lab's positive damper, driven by magnetic flux only. At zero bias and locked rotor its incremental inverse inductance addition on axis k is 0.125/Lk × sτ/(1+sτ), τ = 90 µs. This phenomenological rotor contribution is independent of the stationary winding states. It vanishes in synchronous steady state. Neither its split from other losses nor its time constant can be recovered uniquely from the evidence. In the series winding the stator voltage equation integrates **total** linkage. Only magnetic linkage enters electromagnetic torque. The control case `hairpin_dc` retains fixed series leakage and the same rotor lag.

Assume 0.0035 kg m² inertia (order of a 2.8 kg rotor at 50 mm radius as a solid cylinder) and sinusoidal cogging of 0.2 N·m peak at 12 cycles per electrical revolution from the hypothetical slot count. There is no measured inertia or cogging amplitude. The uncertainty matters to free-shaft calibration, as shown below.

### Choosing the DC slopes

Use 17.6 mWb and the owner resistance directly. At four pairs this gives 0.1056 N·m per peak q amp at low current, and 78.31 rpm per DC volt under ideal linear SVPWM. At 7,000 rpm open-circuit back EMF would be 63.20 V RMS line-line. A 72 V ideal linear bridge provides 50.91 V RMS, so 7,000 rpm requires weakening or a different flux/voltage convention. The quoted top speed divided by 72 V is not a no-load Kv measurement.

The following is a hand-constrained fit, not a unique identification.

1. With 50.864 A RMS of weakening current near zero torque at 7,011.9 rpm, 37 µH total DC Ld gives a 53.281 V minimum versus the reported 53.308 V. Under that exact voltage ceiling the upper torque is just 0.237 N·m vs 0.66 reported. These small residuals near the voltage limit are sensitive to terminal conventions, dynamics and losses.
2. At 293.30 A RMS, 109 µH total DC Lq gives 65.98 N·m peak vs 65.81 reported. Fit this scale only approximately, given the frequency inconsistency. With the winding model fixed, choose the common rotor lag magnitude to approximate the reported pulse inductances. Before the separate calibration, the lab detector at 23° in ideal conditions returns 30.23 and 90.96 µH. With bench seed 1 it gives 31.05 and 92.45 µH. The detector includes the firmware's 0.9 factor. These fitting checks are not independent physical validation.
3. For the six other 300 A sheet points and six 200 A points, maximize torque over current angles at reported RMS current with voltage no greater than reported. The respective electromagnetic margins above the measured 10, 20, …, 60 N·m shaft torques are 1.46, 2.01, 1.07, 1.63, 3.97, 6.03 and 1.64, 0.59, 0.29, 1.74, 4.32, 6.95 N·m. The second sweep was read after choosing the fit. Both share motor and instrumentation. These are consistency bounds, not errors against known dq currents. Shaft losses, current angle, harmonics, saturation and the controller's voltage convention can all affect the margins. The model does not predict dyno efficiency.

### Impedance and time integration

[verify.c](verify.c) independently solves each slab on a 1,024-cell grid, integrating Joule and magnetic energies. Across 121 points from 53 Hz to 1.855 MHz, largest grid vs reduced winding deviations are 0.193% R and 0.133% internal L for four bars and 0.097% R and 0.069% L for eight. Applying sinusoidal voltage through the actual C integrator on both locked axes at eleven frequencies from 50 Hz to 100 kHz gives maximum terminal deviations of 0.080% R and 0.005% L from the grid plus analytical rotor solution. Near-periodic small-signal initialization suppresses long L/R transients. These are calculations, with **no physical impedance sweep**.

| Frequency | Four bars Rcu / Lcu | Eight bars Rcu / Lcu | Four bars terminal d | Four bars terminal q |
| --- | --- | --- | --- | --- |
| DC | 4.800 / 4.420 | 4.800 / 4.343 | 4.800 / 37.00 | 4.800 / 109.00 |
| 1 kHz | 10.08 / 4.212 | 6.20 / 4.329 | 19.22 / 35.88 | 41.89 / 105.58 |
| 7.5 kHz | 78.36 / 1.683 | 69.72 / 3.701 | 109.36 / 31.17 | 184.82 / 95.54 |
| 15 kHz | 106.19 / 1.080 | 174.03 / 2.685 | 138.06 / 30.47 | 215.98 / 94.58 |
| 30 kHz | 145.49 / 0.769 | 295.68 / 1.591 | 177.86 / 30.13 | 256.42 / 94.18 |

Each cell gives mΩ and µH. The thin-bar winding has less low-frequency loss, but can exceed the thick-bar loss at high frequency because the proximity field penetrates more copper. At 15 kHz the assumed copper skin depth is about 0.54 mm. Neglected 2-D fields and current sharing may change these predictions considerably.

Replaying 180 identical half-period commands with two drive subdivisions and eight dead-time slices vs 16 and 32 respectively for each topology and rate gave 1.91 mA worst sensor deviation, below 0.09 W difference in mean added loss and below 0.009% energy defect relative to absolute incremental work. The regular gradient test holds stationary branch currents fixed, including nonzero internal currents. The lab's generic damper power column includes AC winding loss on these machines. Its copper column includes DC loss only.

## Baseline on the original carrier

The table and diagnostic replays use firmware at `5d2cfa5c`, before the response to cogging was changed.

From `tests/hfi_lab`, set an absolute BUILD if desired and use `make -j2 hairpin-fit hairpin-verify`, `make -j2 both`, then `make -j2 hairpin`. The optional first target writes regenerated modes into BUILD/hairpin. Compare them numerically with [modes.h](modes.h) since optimizer rounding can differ by host. Run `lab check` and `lab_low check` for the general physics tests. The run plans and CSVs stay in BUILD/hairpin.

Each of two rates (30 and 40 kHz zero-vector events) and two three-shunt layouts uses eight assemblies per scenario. The two signs in each of adc5, adc10, bench and stress get different boards. All variants reuse their seeds and initial angles. Each assembly runs blind inductance detection then free-shaft calibration, followed by hold, step, reverse, crawl, launch, roll, shaft and immediate cold starts. R and PM are supplied with errors as in the main study. The standard MOTOR_ERR=0.5 and DRAG=0.006 settings apply. The only change at 300 A apart from the command limit is ADC scale, 0.252 A/count (about ±516 A vs ±330 A at 0.16117). This is a synthetic inverter. There is no per-motor observer tuning. V4 uses detected L and the stock defaults, without a training set.

| Scenario | New phase 30 / 40 | New low 30 / 40 | New total | V4 total |
| --- | --- | --- | --- | --- |
| hairpin | 64 / 64 | 64 / 64 | 256 | 238 |
| hairpin_thin | 64 / 64 | 64 / 64 | 256 | 242 |
| hairpin_weak | 62 / 59 | 55 / 62 | 238 | 196 |
| hairpin_dc | 64 / 64 | 64 / 64 | 256 | 237 |
| hairpin_300 | 64 / 64 | 64 / 64 | 256 | 231 |

Each rate/layout cell is out of 64, each total out of 256. Pass requires no abort or refusal, RMS error ≤15° electrical, peak ≤1.2 pu. No commissioning refusal occurred in this plan. The 18 V4 nominal failures were all under stress with RMS above 90°. The new method's nominal worst RMS was 2.14°, peak 1.037 pu. For the 300 A case these were 3.21° and 1.027 pu. On the weak case **seven wrong poles and eleven aborts** demonstrate that successful commissioning alone is insufficient. Results share assemblies and are scenario tests, not failure probabilities.

See [failure replays and one-factor tests](repro/README.md) for the affected board, inputs and diagnostics.

## Checking the two displacements

On board 58604000 the two sign-normalized moves measured −0.1216 and +0.0223 rad. Averaging them gave −0.0497 rad, just past the 0.048 rad decision threshold. Both moves went in the same physical direction. The calibration now also requires the smaller excursion to exceed 0.015 rad in the expected direction. Otherwise it repeats with a longer impulse within the original limit. Run `make hairpin-polarity` to re-commission all eleven assemblies associated with those failures.

For a separate low-side test, use the first line of [the calibration inputs](repro/lab_low-cal.jobs). For i from 0 through 359, replace the noise seed with 61282000 + 7i, the board with that seed minus two, and the initial electrical degrees with (41.713 + 137.5077i) modulo 360 rounded to six significant figures. With identical measured inductances and DRAG=.006, MOTOR_ERR=.5, the original decision inverted 14 of 355 accepted profiles. The two-direction check inverted none. Both refused the other five before the impulse test. Mean time over all attempts increased from 232 to 264 ms. This tests a hypothetical cogging amplitude and phase.

## Rotor rebound at reduced current

The two excursions can agree and still give the wrong pole. On a light rotor,
cogging torque can pull the shaft back past its starting angle before the
second scan. Immediate braking shortens that delay. The two scans separate
repeatable displacement from drift. A large response to a short pulse or
outward motion after braking calls for a second check using slow field moves.

`make check` replays 19 accepted wrong-pole profiles through the firmware
calibration adapter. The two rebound files contain the measured input settings
at 30 kHz, with the loss-based current limit halved in 18 cases and increased
by 25% in one. In these five hairpin models the expected polarity is normal.
The test requires a completed fit, correct polarity and no map exit.
