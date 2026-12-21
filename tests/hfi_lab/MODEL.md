# The plant and its validation

The drive simulation has two sides. [firmware.c](firmware.c) runs a single-precision controller on timer events. [plant.c](plant.c), [inverter.c](inverter.c) and the material models integrate the drive in double precision between those events. The controller sees measured currents, bus voltage, its applied duty history and the configured quantities described in [METHOD.md](METHOD.md). Rotor position, internal flux, phase currents during missing apertures, degradation, load, inertia and material data stay on the plant side. The explicitly assisted comparisons and outputs used for scoring are exceptions.

Three kinds of evidence are kept distinct.

* **Physical observations** include three undriven MK3 captures, [powered scans](evidence/mk3_scans.csv), [moving Hall transitions](evidence/mk3_edges.csv) on a free 6374 and published motor maps. They do not measure HFI error under dynamometer load on these simulated outrunners.
* **Field calculations** predict flux, torque, bias-dependent differential inductance, winding currents, diffusion and some small hysteresis loops. These predictions depend on geometry and the material assumptions below.
* **Reduced simulations** make repeated closed-loop and noise tests affordable. Comparing them with a second calculation from the field equations measures approximation error within the model. It cannot validate the chosen materials against a physical motor.

## State equations

Use peak, amplitude-invariant Clarke coordinates and rotor electrical angle \(\theta\). Integrate flux linkage. A balanced pair of volt-seconds can take the operating point through significantly different incremental inductances. The state equations in the rotor frame are

$$
\dot\psi_d=v_d-Ri_d+\omega_e\psi_q,\qquad
\dot\psi_q=v_q-Ri_q-\omega_e\psi_d.
$$

With \(H\) normalized so \(i=\nabla_\psi H\), magnetic energy is \(3H/2\) and

$$
T_e=\tfrac32 p\left(\psi_di_q-\psi_qi_d-\left.\partial_\theta H\right|_{\psi}\right).
$$

The explicit partial derivative is important for cogging and winding harmonics. The rotor equation uses mechanical inertia, load torque, damping and optional friction, with \(\dot\theta=p\omega_m\). For prescribed-motion tests the external speed source absorbs the balance. For launch, free shaft and hill profiles, torque accelerates the plant. No speed source helps during free-shaft calibration.

[checks.c](checks.c) differentiates energy independently, checks reciprocity, positive incremental stiffness and dissipated power, verifies the direction and magnitude of torque, tests flux inversion and energy balance, and exercises invalid input, lost samples, missing voltage headroom and abort paths. The measured-map machines use a scalar coenergy \(W(i)\) and solve \(\psi=\nabla_i W\) at each evaluation. All finite-dimensional fits can fail outside their supported domain. Domain exits are reported and stop a trial.

### Machine families

* `ipm750` and `spm1500` use the normalized saturation terms from [Jebai et al., Table I](https://arxiv.org/pdf/1207.5743#page=5). `interior`, `outrunner` and `hub` are engineering scenarios with mixed derivatives, periodic terms and a small relaxation branch. `smooth`, `steep` and `roundpm` use independent radial laws. See also the [energy-based formulation](https://arxiv.org/abs/1103.2923).
* `magnet`, `magnet_hot`, `magnet_six` and `magnet_weak` isolate PM-biased saturation in geometrically round iron. The name `magnet_hot` denotes a strong armature reaction example. It does not imply a measured temperature. `round`, `linear` and `magnet_linear` are negative controls for polarity. The last matches the no-load inductances of `magnet` using purely linear geometric anisotropy.
* `baldor` and `brusa` use measured current and flux data from [Aalto Electric Drives](https://github.com/Aalto-Electric-Drives/motulator-gradnet/tree/f6d7fec799132d64d89fa9262b9186ee11b4b441/examples/datasets). The offline reduction pins the inputs and fits a convex spline. The [MIT notice](data/Aalto-LICENSE.txt) accompanies the fits. Holding out a lattice of points gave RMS flux errors of 0.903 mWb on 113 Baldor points and 0.325 mWb on 696 Brusa points. The independently measured Brusa torque gave 0.765 N·m RMS error on the latter subset. All points were then used for the plant. A static map does not give the machine's high-frequency loss spectrum.
* The sign of the curvature on those maps matters. On Baldor the raw d-flux sum at ±4 A minus twice its center was +65.09 mWb, versus +61.25 mWb after fitting. On Brusa raw d-flux near zero is locally non-monotone. The curvature inferred from the regularized fit at small current is uncertain. Treat polarity comparisons on Brusa as a sensitivity test.
* `lrk` uses the [FEMM WholeMotor benchmark](https://www.femm.info/doku/doku.php?id=SlidingBandBenchmark). `ten` changes the rotor and winding to 12 slots and 10 poles. The original 12-slot, 14-pole reference is much smaller than the skateboard machines below. `_ac` here adds conductive diffusion. `_hy` adds the reduced hysteresis model as well.
* `skate`, `wide` and `short` are 12-slot, 14-pole external rotors. Their default plants include diffusion. Suffix `_dc` selects the reversible static solution, `skate_hy` adds hysteresis, and `skate_delta` includes the circulating mode of a closed delta. Variants of one geometry are correlated experiments.
* [Current limits and motor families](RANGE.md) lists the hub motors, mid-drives, marine drive and RC inrunner.
* [QS138](QS138.md) adds three 12-slot, 10-pole interior-magnet field solutions and four scalar winding cases with a measured impedance sweep.

### Radium Performance 6485 V8.0, 138 Kv

`radium_6485` fits one room-temperature, free-shaft Duet XS60 detection and calibration, including the 30 cm 12 AWG phase leads. The supplied manufacturer specifications give a 64 × 85 mm envelope, 1.1 kg total mass, 8 mm shaft, 2.5 mm steel can and curved N45SH magnets. Assume a 12-slot, 14-pole outrunner. Only the seven pole pairs enter the equations. The wizard pole count was a default. Stack length, gap, winding turns and termination are unknown. No slot ripple or delta circulation is assumed. Rotor inertia is estimated at 0.00038 kg m² from the can, magnets and end plate, with the ordinary wizard shaft drag.

The [terminal parameters](cases.c) are effective inputs fitted through the detector. In particular 20.74 mΩ includes the leads and leaves room for the simulated inverter's contribution to the reported resistance. The two inductances are relaxed, zero-current values before the detector's scaling. The single 35 µs relaxation branch is a fitted approximation to dispersion. Its strength and time constant are poorly identified by one frequency.

[Plant energy](plant.c) uses the analytical polynomial plus two knees in each of the normalized flux combinations 0.95x ± y. Positive-part cubics keep the differential response continuous. Differentiating the same energy for both currents gives reciprocal coupling and opposite cross response on reversal. Fit targets were R, mean L, Lq − Ld, peak phase linkage, the two observer outputs and four cross ratios. Bias and inversion were left to calibration. The observer's small-response rule can return 0.056 at its floor, so agreement there says little about curvature. Treat loads beyond 60 A and operation at other frequencies or temperatures as extrapolation.

| XS60, V0 sampling, 23 kHz zero-vector rate | Bench | Simulation mean |
| --- | ---: | ---: |
| Phase R, mΩ | 23.285 | 23.260 |
| Mean L, µH | 23.05 | 23.052 |
| Lq − Ld, µH | 12.76 | 12.758 |
| PM linkage, mWb | 6.077 | 6.078 |
| Saturation compensation | 0.056 | 0.056 |
| Unsaturated Lq, % of detected | 95 | 95 |
| Bias %, invert | 0, 0 | 0, 0 |
| Cross %, 15 / 30 / 45 / 60 A | 0.45 / 1.86 / 4.67 / 14.89 | 0.49 / 1.81 / 4.62 / 14.75 |

Use `wizard/run.cjs --layout low --suite pack --hz 23000 --models radium_6485 --tests drives` with the usual build, client, tool and output arguments. The 120 W medium outrunner preset yields about 58.6 A. For the table, take each of the three seed-zero wizard-board detection packets (adc5, adc10, bench). Replay flux and HFI separately with wizard-calibrate at the runner's usual seeds and angles, retaining detected motor parameters and setting the recorded ±60 A limits, 80 A absolute limit, Kp 0.0461, Ki 46.57 and 0.269 µs controller compensation. The simulated bridge uses the XS60 default 200 ns. The bus was unrecorded. At the assumed 48 V the fitted dead-time estimate from flux calibration was 0.140 µs, well below the recorded setting. At 23.5 V the same plant gave 15.06% mean cross at 60 A. A repeat with logged bus voltage and signed d/q carrier currents at each load would separate the inverter and magnetic contributions better.

### Representative skateboard motors

These are synthetic examples of the 63 mm class. The outer and active dimensions are informed by a [6374 teardown](https://forum.esk8.news/t/flipsky-6374-vs-maytech-6374-vs-ali-c6374-dickyho-motors/33471), a [6374 product example](https://flipsky.net/products/bldc-belt-motor-6374-190kv-3250w-for-electric-skateboard) and a [published detection example](https://vesc-project.com/node/811). The geometry in the research archive defines the actual winding and cross sections. The models are not vendor CAD or measured magnetic maps.

| Quantity | skate | wide | short |
| --- | ---: | ---: | ---: |
| Stator OD × active length, mm | 53 × 45 | 53 × 45 | 53 × 40 |
| Tooth width / mouth, mm | 5.0 / 2.8 | 5.6 / 2.0 | 5.35 / 2.4 |
| Air gap, mm | 0.30 | 0.45 | 0.38 |
| Magnet thickness, mm | 2.0 | 2.0 | 1.85 |
| Fractional pole arc | 0.86 | 0.86 | 0.79 |
| Remanence, T | 1.32 | 1.30 | 1.24 |
| Phase R, mΩ | 13.35 | 13.35 | 12.5 |
| Nominal PM flux scale, mWb | 4.16 | 4.06 | 3.54 |

The normalization is five turns per tooth in delta, or \(5/\sqrt 3\) effective wye turns at balanced terminals. Each design uses 48 V and a 67 A phase-peak limit, 0.4 µH lumped leakage and seven pole pairs. The delta is a separate dynamical connection. Its third flux state has zero applied voltage, its own resistance drop and coupling to the two balanced axes. A branch current circulating around all three windings is invisible in line currents but can still change saturation, torque and loss. The delta winding transformation specifies the normalization and the 30° frame shift. For background see [Rasilo et al.](https://homepages.tuni.fi/paavo.rasilo/pubs/Rasilo2014c.pdf).

#### Closed-delta boundary check

[The field solver](fem/skate.cpp) drives all three winding modes independently. The simulator receives only the three computed fluxes and electrical angle. It must recover the three currents and torque. The [225 static solutions](data/delta-field.csv) span drive, braking and field weakening through 106 A on q and ±38 A in the circulating coordinate. They use M-19 laminations, a solid 1018 bell and the same nominal geometry as the skate model. This checks the reduction and its normalization. It cannot establish a real rotor's steel grade, leakage or response at PWM frequency.

The reduced model stops outside a balanced flux radius of 1.30 × 0.90 mWb around the PM flux, or above 40 A in the circulating coordinate (16.3 A per branch). Nine reference cases cross the first limit and three more cross the second. Of the 213 accepted points, 196 would have exceeded the previous bounds. Their RMS errors are 1.27 A for the dq vector, 0.82 A for the circulating coordinate and 0.047 Nm for torque. Worst errors across all 213 are 3.29 A, 2.16 A and 0.152 Nm respectively. The energy fit is unchanged. The sweep deliberately concentrates on the boundary.

`make -C tests/hfi_lab field` checks the stored solutions and the switched field trace. To regenerate and test the static reference on macOS with Accelerate, run

```sh
make -C tests/hfi_lab delta-check DELTA_FIELD=../../build/hfi_lab/native/delta-field.csv
```

## Nonlinear field calculation

The magnetostatic model uses first-order triangles in the full cross section with axial magnetic vector potential, permanent-magnet coercivity, stranded winding source functions and a Newton solve with a differential material Jacobian. The stator uses the FEMM M-19 curve at 95% stacking factor and the back iron uses the FEMM 1018 curve. The winding flux operator is the transpose of the current source operator with the same length and Clarke normalization. Rotor angle is varied by rebuilding the mesh. Torque is also measured in the air gap.

For each base geometry the static grid has 13 angular positions and 625 current pairs per angle. A separate check uses 12 interleaved positions with 45 current pairs each and a finer mesh. The offline reduction uses periodic symmetry and fits **one scalar energy** to flux, current and torque data. That gives consistent derivatives in both axes. For `skate`, the interleaved check gave about 0.21 A vector-current RMS and 0.011 N·m torque RMS. For `short`, errors were 0.225 A and 0.0071 N·m with 0.061, 0.027 and 0.020 µH RMS for \(L_{dd},L_{qq},L_{dq}\). Those are errors against another discretization of the same problem.

### What happens at injection frequency

The AC field solver solves the linearized complex field at each nonlinear bias. A floating longitudinal potential in each isolated conductor imposes zero net axial current. The conductive rotor bell and magnets can screen flux. Sheet diffusion modifies both eigenvalues of the incremental permeability using the [lamination solution in the FEMM manual](https://www.femm.info/Archives/doc/manual.pdf#page=154).

Skateboard assumptions are 0.20 mm laminations at 3 MS/m, magnet resistivity 1.4 µΩ·m and back-iron conductivity 6 MS/m. The reference machines use 0.3556 mm sheets, 0.667 MS/m magnets and a 5.8 MS/m ring. These are estimates. See the [Shin-Etsu N42SH data](https://www.shinetsu-rare-earth-magnet.jp/e/download/N42SHsheet.pdf#page=2) and [1018 steel properties](https://quickparts.com/wp-content/uploads/2024/05/Steel-1018.pdf). The steel grades, skin depth, reversible permeability and segmentation of a real rotor are high-impact unknowns.

The two-axis reduction in [acfit.c](acfit.c) fits eight passive modes from 120 Hz through 1.3 MHz. A mode contributes \(F_k^\mathsf T F_k\,s\tau_k/(1+s\tau_k)\) to inverse inductance. Fitting square roots preserves positive semidefinite residues between sampled operating points. [relaxation.c](relaxation.c) keeps the internal flux states, adds the energy derivatives with respect to bias and angle, and advances the lag exactly for affine flux with coefficients held over a short step. For the delta case the complete C voltage-to-line-current response differed from held-out field calculations by 0.192%, 0.238%, 0.256% and 0.329% RMS at 375 Hz, 3.75, 15 and 30 kHz respectively.

### Large pulses and history

The time-domain field solver independently solves the nonlinear transient problem with variable-step BDF2, a through-thickness Galerkin sheet model, conductive rotor and constrained terminal flux or voltage. It recomputes the material tangent as the pulse moves through the knee. It does not use the reduced energy spline or its eight time constants. The treatment of laminations follows the class of [time-domain homogenization methods](https://orbi.uliege.be/handle/2268/197762).

Optional vector stops at the sheet quadrature points add irreversible minor loops. A stop of radius \(r\) and limiting field \(h\) stores \(h |B-z|^2/(2r)\) and dissipates \(h |dz|\). The tangent follows the active projection. Their scale comes from [Zhao et al., section II.B](https://doi.org/10.1109/TMAG.2017.2701299) for a different non-oriented sheet, with extrapolation at the extremes. [hysteresis.c](hysteresis.c) uses three fitted stops for rapid runs. On 168 held-out current components the incremental effect of hysteresis was 11.8 mA RMS for LRK and 62.4 mA for skate. The reduced model missed 2.8 mA and 8.4 mA respectively.

Only `lrk_hy` and `skate_hy` enable the three stops in the drive tests. Other machines may have nonlinear flux and eddy-current memory without irreversible iron loops. To isolate the effect, we replayed identical starts with all three gains set to zero, unchanged, or tripled. The diffusive branches and loop radii stayed fixed.

| Model | HFI RMS at zero gain | Fitted gain | Triple gain | Ordinary observer RMS across all three |
| --- | ---: | ---: | ---: | ---: |
| LRK | 5.36° | 5.43° | 5.63° | 1.43–1.45° |
| Skate | 1.99° | 2.05° | 2.08° | 1.13–1.15° |

For each gain, 384 HFI and 288 ordinary observer drives passed. A second sensitivity test initialized the two rate-independent stops at their positive and negative d and q boundaries, solving for zero terminal current before commissioning. All 1,536 HFI and 1,152 ordinary drives passed. These initial states bound a possible effect of magnetic history. The iron grades and magnetization histories of the actual motors remain unknown.

A second test compares both models on the same large excursions and switching segments, using the packed field outputs in [pulses.csv.gz](data/pulses.csv.gz). The small polarity contrast can have much larger **relative** error than the main pulse. For instance the fine LRK echo tests include a case with about 70% relative error in that small component. Fitting bulk inductance well does not demonstrate accurate polarity or angle prediction. The direct voltage-driven check in the [recorded field run](data/field.csv.gz) therefore closes the current loop around the full field equations as a separate test.

## PWM edges and ADCs

The bridge is event driven. Split each half-period at the six turn-off and turn-on times. Integrate each driven interval with finite on-resistance. In a floating leg, winding current charges one device capacitance and discharges the other until a diode conducts. Use the integral of voltage against charge to get mean voltage over a slice. Near a zero crossing the solver refines time and predicts midpoint current. This matters because a change of sign during a short pulse can shift the apparent angle.

The illustrative low-voltage charge curve fits three capacitances and one output charge from the [Infineon IRF7759L2 data, page 2](https://www.infineon.com/assets/row/public/documents/24/49/infineon-irf7759l2-datasheet-en.pdf#page=2). The industrial bridge uses a simpler diode approximation. Neither identifies the actual transistors on a particular board. Reported watts account for the components identified in [bench.c](bench.c). They omit gate drive, reverse recovery, skin and proximity loss in the winding, unmodeled core losses and thermal feedback. Compare changes within a motor. There is no calibrated acoustic model.

The shunt front end has a first-order response, nominally 1.2 µs on the low-voltage examples. Low-side amplifiers see conduction windows including approximate diode current. At a low-side V7 the host passes no valid current. Short windows and saturation are counted. In the main scenarios three simultaneous ADC channels have separate gains, offsets and V7 pedestals. `ringplus` adds a damped edge pickup with random channel phases, 0.45–1.35 MHz frequency, 0.65–2.05 µs time constant and initial amplitude of 5% of rated current in the switched leg. It is deliberately severe and hypothetical.

[convergence.c](convergence.c) repeats prescribed CCRs from the same initial state, with quantization and the observer disabled. For the usual two drive subdivisions and eight dead-time slices, the largest sampled current-vector discrepancy at 40 kHz versus the fine reference was below 0.8 mA on each shunt layout. The worst native-rate case was below 3 mA. These are numerical errors on this test waveform. They say nothing about the size of unmodeled disturbances.

### Disconnected MK3 observation

The included [metadata](data/mk3.json) and [samples](data/mk3.bin) are from a 60 MK3, firmware 8.0, 26.1 V, 23.9 °C, zero duty and no motor. The recording used read-only sampling on the wall-powered setup. It contains 24 blocks of 1,000 simultaneous three-channel V0 readings, stored as signed ADC counts relative to 2048. One count is about 80.59 mA. V0 recurs at 15 kHz. Adjacent blocks do not imply contiguous time.

After three-channel Clarke projection, the unloaded standard deviations were about 61.8 and 60.4 mA on α and β. Reconstructing from two channels gave about 120 and 184 mA. A strong common component near 5 kHz was much smaller after projection. With no driven motor, the record cannot estimate PWM pickup under load or separate the supply from other sources. It supplies a noise case and a reason to preserve simultaneous three-channel information.

### Battery and a connected 6374

The follow-up captures used the same controller and sampling cadence with a stationary, connected 6374 at 24.5 V. [The initial recording](data/battery.json) was followed by [a second recording](data/laptop.json) after disconnecting laptop power and changing the USB path. Duty, ERPM and fault status were zero before, during and after both. The two battery records had the same current offsets. [noise.c](noise.c) reproduces [the RMS table](evidence/adc.csv) from the ADC counts. The polarities and amplitudes of individual harmonics can change when switching begins.

| Condition | α AC RMS | β AC RMS | Common-mode RMS |
| --- | ---: | ---: | ---: |
| Wall supply, open phases | 61.8 mA | 60.4 mA | 104.4 mA |
| Battery, 6374 connected | 75.7 mA | 72.1 mA | 109.2 mA |
| Same, laptop unplugged | 77.1 mA | 73.2 mA | 108.5 mA |

The last change had little effect here. USB remained connected, and removing power also changed the port path. This cannot distinguish converter noise, grounding, ADC pickup or noise coupled through the windings. Battery and wall cases differ in more than the supply.

| Environment | Assumption |
| --- | --- |
| `battery5`, `battery10` | 5 or 10 mA RMS per channel with effective continuous resolution. Optimistic scenarios suggested for a quiet supply. Clipping and gain mismatch remain. |
| `adc5`, `adc10` | Same input noise followed by the modeled board's 12-bit quantizer. Sub-count noise does not guarantee sub-count resolution. |
| `bench` | 0.42 count RMS before quantization, up to 0.3% gain error, 0.4 count offset and 0.18 count pedestal. |
| `stress` | 1.1 counts RMS, larger mismatch, bus modulation and uncertainty in dead time, inductances, resistance and bandwidth. |
| `supply`, `ringplus` | Stress plus common and differential coherent interference with a frequency fixed for each assembly. The latter also adds edge pickup. |
| `xs1off`, `xs2off`, `xs1on`, `xs2on` | [DUET XS60](XS60.md) low-side V0 records with both bridges off or switching at 2%, 23.5 V, 11.5 kHz sampling. |
| `pack`, `laptop` | Replay the two 24.5 V captures with the original rate and offsets. |
| `cell5`, `cell10`, `mk3`, `mk3plus` | 26.1 V, 30 kHz zero-vector rate. Compare idealized battery noise with the actual recording, alone and with stress. For phase V7, use a displaced section of the V0 record. No simultaneous V7 recording exists. |

The raw noise is never resampled to claim a measured 40 kHz case. [cases.c](cases.c) defines the exact distributions. Their ranges were selected for sensitivity testing. They are not estimates of population probabilities.

## Change in magnet strength

The `faded` variant repeats the field solution with magnet remanence reduced by 8%. Saturation also changes, so scaling the original PM flux alone would miss the change in differential inductance. The finer static check gave 0.273 A and 0.01363 N·m RMS error. [The C fitter](acfit.c) reduces [195 operating points](data/faded.csv.gz) with 2,925 frequency solutions to 352 coefficients. The [held-out response](evidence/dispersion.csv) used 40 bias points and 64 integration steps per cycle. The normalized current RMS deviation grew from 0.283% at 375 Hz to 0.447% at 30 kHz. In `drift` the plant changes after commissioning and the controller keeps its original measurements and coefficients.

## Free-shaft motion on the 6374

Run `make -C tests/hfi_lab motion` to fit the [decimated MK3 records](data/mk3_motion.csv.gz). The five imposed-field records include one partial run and its repeat. The four HFI-controlled moves serve as a separate prediction set. Both sets include V0-only and phase sampling. After acquisition the record interval is 42 triggers at 30 kHz. The angles are electrical and come from HFI. The Hall signals are too coarse to differentiate for acceleration.

For a rotor with \(p\) pole pairs, define \(K_t=1.5p\psi\). [motionfit.c](motionfit.c) brings the measured currents into the estimated rotor frame and fits

\[
  i_q(1-(L_q-L_d)i_d/\psi) =
  \frac{J}{pK_t}\dot\omega_e + D\tanh(\omega_e/3.5)
  + A\sin(k\theta_e) + B\cos(k\theta_e).
\]

The fit uses smoothed integrals over windows of 19.6, 39.2 and 58.8 ms. With the middle window the held-out current prediction errors were 1.59 A RMS with drag and inertia alone, 1.58 A including the 12th harmonic, and 1.09 A including the second. The second harmonic describes a repeatable disturbance in these records. It may include estimator error. These data cannot separate cogging from estimator bias or establish an exact shaft inertia.

The three fits give \(J/(pK_t)\) of 0.000400, 0.001047 and 0.001518 A s². The reversal test uses the whole range, with the middle fit for drag (2.24 A) and the two periodic terms (−1.75 and −0.84 A). Seven pole pairs and 2.45 mWb are assumptions. The fit supplies the plant only. No part of this log or fit is required by motor calibration.
