# Saturated flux and low-speed HFI

Use **Saturated Flux** for the ordinary sensorless observer. It runs without HFI. **HFI Saturation** supplies the angle at low speed and can hand over to this observer as the motor accelerates. These are separate settings with separate calibrations.

## Commissioning the MK3 and Duet XS60

Use the matching desktop tool over direct USB with an unloaded shaft. Calibration energizes the motor and can move the shaft. The motor wizard fits the flux observer after detection. It offers HFI for sensorless motors and keeps detected Hall sensors and encoders. It can calibrate both motors of a local Duet.

The [FOC checks](../../motor/hfi_foc.c) require V0 sampling at 20–30 kHz on dual controllers and 20–40 kHz on single controllers. They check the current loop gains against Ld and the control period. Both Duet motors share one PWM rate. The [calibration checks](../../motor/foc_calibration.c) require idle motors, supply voltage within the configured limits and MOSFET temperature below the derating threshold. The comparisons below use 30 kHz unless specified. For manual calibration, follow these steps.

1. Run ordinary motor detection. Write the detected motor parameters and appropriate current limits. For a motor without sensors, select Sensorless under **FOC → General**. Calibration reads the controller's stored settings.
2. With the shaft unloaded, select **FOC → Sensorless → Flux observer calibration**. The result reports resistance, effective dead time and whether Lq was measured or estimated. Review and write the settings.
3. For low-speed injection, use **FOC → HFI → Calibrate**. The wizard selects the method, magnetic polarity and response coefficients, then selects HFI Saturation under **General**. Review and write. Changing the motor or the HFI reference current requires a fresh HFI calibration.

The flux wizard selects cross and back-EMF decoupling and Lambda and Factor compensation. It scales current-loop Ki with R to preserve Ki/R. It leaves the HFI profile and sensor mode alone. HFI method, polarity and coefficients are editable. Gain and carrier scale are the two optional tuning controls. A lower carrier setting can lose tracking.

The new observer adds one byte, `foc_flux_lq`, expressed as a percentage of the detected Lq. `foc_sat_comp` stores the fractional drop in secant Lq at the current where unsaturated q flux equals magnet linkage. Both numbers stay fixed when a current limit changes. The engineering image uses the HFI Lab 2 motor packet (508 serialized bytes, signature 780602785). The storage tests cover legacy settings and return to stock.

## What changes under load

The voltage integral estimates total stator flux. To recover the rotor angle, the controller must account for the flux made by the winding currents. On a heavily loaded IPM, Lq changes with current and the q current also changes d flux. The incremental inductance measured by a fast pulse can differ considerably from flux divided by current.

[The implementation](../../motor/foc_flux.c) derives flux and differential inductance from one magnetic co-energy function. Let `t = 1/sqrt(1 + k iq²)`. With magnet linkage λ, leakage Lσ, coupling C and cross-saturation x, it uses

```
W = λ id + [Ld − C(1 − t)] id²/2 + Lσ iq²/2
    + [(1 − x id)Lq − Lσ] iq² t/(1 + t)
```

Taking the gradient gives the two winding fluxes including the magnet. The Hessian gives differential inductance D with equal off-diagonal terms. At id = 0 the secant is Lσ + (Lq − Lσ)t. Leakage, the knee, and cross terms are inferred from the measured quantities using bounded fits. These are approximations, especially at large negative id.

Each sample uses the following information.

1. Integrate applied voltage minus the resistive drop in the stationary frame. Use raw modulation, account for timer preload and correct for the effective voltage lost at switching. At PWM restart advance magnet flux through the first unpowered interval.
2. Rotate the integrated flux into the predicted rotor frame and subtract the model flux. For a 90° rotation J, the sensitivity to an angle error at fixed measured current is `g = J ψ − D J i`. Project the flux error onto g. The d component can retain angle information when the q component is small. A bounded PLL applies the correction.
3. Use the residual perpendicular to g to track winding resistance and, when enabled, magnet flux. Reduce the d contribution during slow regeneration when the copper drop dominates. The PI decoupling uses the saturated flux. Advance voltage to the pulse centroid while keeping measured current at the sampling angle.

This does not solve standstill polarity. During coast the phase-voltage path can catch a turning rotor. During a powered reversal HFI can resume with the running observer's angle and speed. The entry decision uses estimated motion, independent of the sign of the requested torque.

## Free-shaft measurement

[The calibration](../../motor/foc_flux_calibration.c) starts with R, Ld, Lq and magnet linkage from detection. The reference limit is the smallest of forward, reverse and absolute current limits after scaling. The MK3 fixture also checks the live derated limits.

* Align to phase A. The upper level is at most 48% of the limit, reduced for available voltage or saliency. Average the last 32 ms of this plateau and another at 38% of the upper level. The slope of V against I gives R. The intercept gives effective dead time including switch drops. Reusing the alignment plateau saved 168 ms and reduced mean simulated calibration energy from 33.4 to 27.0 J.
* Check the axis with opposite pulse pairs. Apply two opposite q-current triangles. Integrate voltage minus RI and interpolate both crossings of 30% and 70% current. A return to zero measures integration drift. The difference in closure between the triangles estimates a bounded correction for shaft motion. The nominal turn point is 84% with a prediction for voltage already in flight.
* Fit the leakage plus saturating secant to both levels. Where armature flux is small, blend toward a 10.6% prior. For a weak response with too few samples or too little armature flux, estimate Lq from the wizard measurement and R and use that prior directly. Very salient motors that start on a rising shoulder get a floor on the inferred drop. This procedure approximates a single operating curve. A full 2-D flux map would require additional measurements.

In 924 standard assemblies, 658 used the q pulses and 266 used the estimate. Increasing the q target by 20% reduced RMS secant error at the drive target from 3.89% to 3.77%. Mean drive RMS moved from 1.347° to 1.330° with no additional passes. In the higher-current simulation 333 assemblies exceeded the original wizard current during calibration. The engineering firmware keeps the original probe.

## Low-speed changes

[The carrier](../../motor/hfi_saturation.c) scales with measured inductance, the reference current and pulse width. A weak response needs more voltage for the same angle information. Strong saliency allows the carrier to shrink at rest. Slot harmonics can oppose the main slope, so the reduction uses their worst contribution. A manual reduction counts toward the automatic cut. In 1,184 simulated paired loaded measurements the strongest torque line fell by 5.43 dB on average and mean angle RMS increased by 0.13°. This comparison predates the last slot correction. It is a spectral proxy in the 500 Hz to 16 kHz band. It does not measure sound pressure.

The HFI reference is also bounded by magnet linkage divided by Ld and by the current reachable within the longest scan pulse, including IR drop. It is rounded down to 0.1 A before the fit. Keep this reference with the coefficients when reducing the drive or regen limit. A new calibration needs current in both directions. A stored reference must still resolve on the shunts and fit the absolute phase limit.

The drive profile and live derating bound the nominal scan excursion and tracking voltage separately. The actual phase currents also depend on motor saturation, speed and PWM ripple. The absolute overcurrent check remains active. At low drive limits the polarity signal may be too weak for a reliable start. An inconclusive scan releases the affected motor.

A noisy G30 variant could miss the axis classifier while producing too few samples for a slot-centre fit. A promising directional result now gets an independent sweep. It must confirm the sixth harmonic. The load-dependent correction stops extrapolating at the reference current. The original low-side calibration and all eight starts are checked by `make slot-fit`.

## Earlier simulation results

See [the 30 kHz comparison](RESULTS_30KHZ.md) for the current suite. The earlier data set below has 77 models and variants. It includes different windings, sensitivity cases and three intentionally linear controls. These are not 77 independent physical motors. All angles below are electrical. See [the plant description](MODEL.md) for parameter sources and model limits.

For each shunt layout the ordinary observer comparison uses 77 models, two PWM rates, three noise environments and twelve command profiles at up to 125% of the wizard current. The dynamometer imposes speed. Initial angle and speed are seeded, sometimes with deliberate errors. Currents, PWM and the estimator run closed loop. The [scorer](sensorless_report.awk) compares stimulus records before pairing trials. RMS means exclude stopped runs. Failures remain in the denominator for pass and slip counts.

| Observer at speed | Pass / 11,088 | Lost lock |
| --- | ---: | ---: |
| Stock MXLEMMING Lambda | 8,048 | 1,891 |
| Same with measured R, dead time and decoupling | 8,491 | 1,936 |
| Matched MXLEMMING with 12% factor | 8,758 | 1,634 |
| New observer with fixed Lq and PM adaptation | 9,977 | 601 |
| New observer with a generic saturation curve | 10,213 | 298 |
| New observer with free-shaft fit | 11,024 | 0 |
| Simulated encoder | 11,028 | 0 |

Stock and fitted both finished 8,956 trials. Mean RMS on those pairs fell from 4.18° to 1.08°. The fitted mean across all its completions was 1.35°. A slip is an error over 90°. A pass requires completion, RMS at most 15°, peak error at most 60°, peak current at most 120% of the test target, and no sustained wrong torque. The 64 fitted misses were 46 exits from the Baldor flux map and 18 current peaks on `ten_ac`. A map exit leaves performance unknown.

* **Different seeds and disturbances.** With twice the parameter perturbation and a ringing case, 919 of 924 calibrations succeeded. The five refusals removed 60 planned drives for all methods. Of the 11,028 remaining, stock passed 7,645 with 1,995 slips, the fit passed 10,867 with zero slips, and the encoder passed 10,870.
* **Near the voltage ceiling.** Out of 1,848 drives stock passed 765 with 123 slips, the fit passed 1,703 with zero slips, and the encoder passed 1,787. The fit exceeded 120% current in 139 drives, including intersample peaks. Map exits and current flags can overlap. A small initial angle error at speed can still cause a large current transient.
* **Blind HFI.** The independent angle plan produced 14,055 passes in 14,784 planned starts. All 576 calibration refusals were on the linear controls. Of 14,208 starts with accepted calibrations, 96 left the maps and one noisy RC acquisition stopped. The other 56 misses were angle or current limits. No in-map run reached 90° error. The six accepted method counts in enum order were 699, 192, 72, 24, 48 and 741. A single calibration supplies eight starts.
* **HFI to flux.** In 5,328 handover trials 24 left their maps. None slipped. Of the 5,304 completions, 43 changed observer more than three times, 14 exceeded an angle criterion and 72 exceeded 120% current. In a separate 6374 simulation, 7,776 reversals at a 100 A command and gains 0.15, 0.30 and 0.60 completed without missed or repeated handovers or slips. Highest current was 110.37 A.
* **Coasting.** Phase voltage supplied the first angle in all 3,552 fast starts. Of those, 3,508 passed. Of 12,988 slower starts, 12,961 passed. Neither set lost lock. The pickup scorer requires correctly signed braking current after a 4 ms settling interval.

I repeated the blind tests using the shared starting angles in the default `margin` target. Of 14,784 starts, 14,053 passed, none slipped and 584 were blocked by commissioning. The extra eight refusals came from one `smooth` assembly where the independent sweep did not confirm a sixth harmonic. Both plans have one `rc_r` acquisition that cannot establish pole confidence. I kept those checks in place.

The blind HFI and handover tests exercise different controllers. The former isolates the low-speed estimator while the latter uses the firmware integration. A held linear motor with a fixed magnet flux has no electrical polarity signal. Changing the rotor angle by π changes neither the inductance nor the derivative of the constant magnet flux. Deliberate motion can break the symmetry, but adds travel and relies on sensing very small voltages.

## Reproduction

Use a fresh build directory for a changed test plan, probe strength or compiler flags. The host targets use C and awk, run both shunt layouts by default, and never send commands to hardware.

```sh
make -C tests/hfi_lab -j3 test
make -C tests/hfi_lab -j3 observer
make -C tests/hfi_lab -j3 observer-fast
make -C tests/hfi_lab -j3 observer-stress
make -C tests/hfi_lab -j3 observer-bench
make -C tests/hfi_lab -j3 margin
make -C tests/hfi_lab -j3 handover
make -C tests/hfi_lab -j3 pickup
make -C tests/hfi_lab -j3 loaded
```

The stock, matched and new recipes are in [sensorless.c](sensorless.c). The main summary is `build/hfi_lab/native/observer.csv`. The extended stock factor grid is optional (`observer-grid`). Use `flux-check` for differential and boundary checks and `slot-fit` for the G30 regression. The default `margin` plan shares starting angles between motors. The independent angle campaign uses the same C runner and scoring rules with its own saved plan.

The q-pulse experiment changes only the bench probe and permits the higher simulation limit. For example, from the repository root, run

```sh
make -C tests/hfi_lab -j3 BUILD="$PWD/build/hfi_lab/probe120" \
  OBS_IDENTIFY="probe 1.20" OBS_METHODS="encoder fitted" observer
```

The engineering image was linked for the single 60 MK3. Only 620 bytes remained before the CRC region with the tested Arm GCC 14.3 toolchain. QEMU timings include modeled flash and interrupt costs. They cannot establish the worst interrupt time on a physical board. The new flux measurement and observer still need encoder-referenced hardware validation, especially at high speed and under field weakening.
