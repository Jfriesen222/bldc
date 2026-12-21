# What the pulses measure

For current scaling, commissioning and handover in the revised MK3 experiment, see [Saturated flux and low-speed HFI](SENSORLESS.md). The original method and tuning follow.

The magnets push the iron up its magnetization curve. A positive flux increment can therefore produce a different current from a negative increment of the same size. A round surface-magnet rotor can show a very useful saliency, even when the air gap itself has no preferred axis.

The catch is that a load current also magnetizes the iron. An observer that accurately follows the easiest direction in which to change the current can still point at the wrong place. The experimental estimator measures both effects. It uses the polarity-dependent part of the current to find a pole and to estimate how far torque current will move the measured axis. Where that axis is a poor landmark it tries another observable from the same terminal measurements.

## What the existing routines do

The baseline compiles code from [mcpwm_foc.c](../../motor/mcpwm_foc.c) and [foc_math.c](../../motor/foc_math.c) with [extract.awk](extract.awk). Look at `hfi_inject_v1`, `hfi_inject`, `hfi_update` and `foc_hfi_adjust_angle`. The study uses `bytecode-all` at `5bc735439d`, including the FFT sample validation and negative d-current ambiguity vote. [Upstream firmware history](https://github.com/vedderb/bldc/blob/5bc735439d0014b3677b3a56613860daeffb92d5/CHANGELOG.md) describes the feature evolution.

| Existing path | Measurement | What can move the estimate |
| --- | --- | --- |
| Scanned HFI | Probe directions around a circle. Use the second spatial harmonic for the axis and the first for a polarity vote. | The line repeats every 180 electrical degrees. Weak or reversed first harmonic and slot harmonics complicate the vote. |
| V2 / V3 | Probe at +45 or −45 degrees relative to the estimate, selected with torque sign and hysteresis. Subtract the configured mean inverse inductance. | Both the mean and principal axes of the differential inductance can move under load. |
| V4 / V5 | Inject along estimated d and measure the coupled response along estimated q. Normalize with the inverse-inductance difference. | Avoids the mean-inductance offset. Cross-saturation can create a q response even at the correct angle. |
| Startup ambiguity | Six-vector scan or d-axis saturation measurement during coupled tracking. Single pulse compares +d with zero, double pulse compares +d with −d. | Either sign of magnetic nonlinearity can occur in a fitted material or machine. |
| HFI start / VSS | Resolve position at launch, initialize the flux observer and give it control. | This solves a different operating problem from estimating position during a long standstill under torque. |

V2 and V4 can exploit V0 and V7 with phase shunts. V3 and V5 are the V0 variants. The firmware also has compile-time and sample-mode fallbacks. With three low-side shunts the lab never supplies V7 currents. The two assisted baselines in the results are explicitly labeled. One starts with exact angle and then tracks using stock HFI. The other uses the true angle throughout.

The coupled and 45-degree modes already exploit saturation produced by the magnets. They do not require a visibly salient rotor. The additional measurement here is the derivative of their angular error with torque current. Cross-saturation and timing are known sources of bias in HFI, as discussed in [Energies 15, 2246](https://www.mdpi.com/1996-1073/15/6/2246). Saturation-based polarity tests also have [prior art](https://www.mdpi.com/1996-1073/15/3/1131).

## A motor that isolates the maintainer's point

Take the magnetic energy in rotor flux coordinates, with phase-peak Clarke scaling and the common 3/2 factor stripped off,

$$
H(\psi) = F(\psi_d^2 + \psi_q^2) - I_m \psi_d,\quad
i=\nabla H,\quad G=\nabla^2 H.
$$

Here \(I_m=\psi_\mathrm{pm}/L_q\) represents the magnet source. The permeance of the geometry is isotropic. Differentiating gives

$$
i+I_m\hat d=2F'\psi,\qquad
G=2F'\mathbf{1}+4F''\psi\psi^\mathsf{T}.
$$

With a linear material, \(F''=0\) and the probe has no angular signal. When the iron saturates, the principal axis of \(G\) follows **the sum of magnet and armature excitation**. Its tilt at a fixed physical current is \(\operatorname{atan2}(i_q,I_m+i_d)\). A controller that holds its current vector in its estimated frame changes that current as the estimate changes. With zero commanded d current and a tracker that nulls the transverse response, equilibrium satisfies \(\sin(\hat\theta-\theta)=\hat i_q/I_m\). This feedback makes the error particularly serious at high load. These identities are for the ideal round example only.

[plant.c](plant.c) implements this family and [checks.c](checks.c) tests the alignment, eigenvector and torque identities at random operating points. In a separate experiment I held pole acquisition fixed and removed the load correction. I also reversed and removed the magnet source in two slotted field models. Reversing the magnets should preserve the small-signal line while reversing the polarity cue.

## One scan, several observations

The estimator lives in [hfi_saturation.c](../../motor/hfi_saturation.c). Use complex notation for stationary αβ vectors. Consider the two current excursions \(p,n\) about the local endpoint chord produced by flux increments \(+Fu,-Fu\), with \(u=\exp(j\phi)\). For a locally reversible material, expand \(i=\nabla H\) in flux.

$$
o=(p-n)/2 = FGu + O(F^3),\qquad
e=(p+n)/2 = \tfrac12 F^2 \nabla^3 H[u,u] + O(F^4).
$$

Thus the **difference** measures the incremental inverse inductance. The **sum** measures its change. The zero-current chord removes a first-order baseline drift. The response is sampled over 32 pairs grouped into four blocks. Each block visits eight lines modulo π. The Fourier sums are small enough to keep in the per-motor state.

$$
o=G_0u+G_2\bar u,\qquad
e=H_0+\overline{H_1}u^2+H_3\bar u^2.
$$

The symbols here denote current coefficients including the applied flux step. \(G_2\) rotates twice per electrical turn. \(H_0\) and \(H_1\) rotate once. \(H_3\) rotates three times. Symmetry of the mixed derivatives gives \(H_0=2H_1\). The least-squares projection onto that constraint is

$$
P=(2H_0+H_1)/5.
$$

For a mirror-symmetric rotor observed in its d,q axes, let \(U\) be the real projection of \(P\) along the pole and \(V\) the real projection of \(H_3\) along three times its angle. Then

$$
8U=F^2(H_{ddd}+H_{dqq}),\qquad 8V=F^2(H_{ddd}-3H_{dqq}).
$$

These equations give a practical cancellation. With \(g_d=FH_{dd},\,g_q=FH_{qq}\) and measured current limit \(I_\mathrm{lim}\),

$$
\chi = \frac{2(U-V)I_\mathrm{lim}}{g_dg_q}
      = \frac{H_{dqq}I_\mathrm{lim}}{H_{dd}H_{qq}}.
$$

To first order, \(G_{qd}/G_{dd}\simeq\chi\,i_q/I_\mathrm{lim}\). Subtract that component from the transverse-to-longitudinal ratio before applying angle feedback. The unknown common flux excursion cancels. No B–H curve, rotor map, known position or inertia enters the estimator. With voltage error, finite excitation, hysteresis and diffusion, the Taylor model is an approximation. The finite-load corrections, confidence thresholds and tracker selection in the C code are empirical. They were developed on simulations and are shared across motors.

### Making the pole decision

* When the phase shunts can see a one-half-period pulse, first measure four diameters at half voltage. Limit the subsequent voltage multiplier to the lesser of 1 and $0.38 I_{ref}/I_{peak,pilot}$. Discard the pilot, then start the 32-point measurement with fresh accumulators. This avoids relying on a longer-pulse inductance measurement to predict the instantaneous peak. The pulse response can be nonlinear. The pilot cannot guarantee a maximum current.
* Use real samples on both sides of each excursion. Phase shunts exchange V0 and V7 roles between pulses. Low-side shunts center excursions on successive V0 samples. Regress the common-mode current against the peak differences to estimate a bounded three-channel gain mismatch. Suppress the correction when the residual is noisy.
* Estimate movement between the four blocks using the saliency line, pole displacement and the integral of applied voltage after accounting for resistance and current change. Transport each spatial harmonic at its own angular order to the last V0. Reject implausible movement or disagreement with a significant back-EMF.
* Require sufficient response, a pole above the unexplained harmonic energy, and independent agreement from the two first-order coefficients. The ratio in `resolve` is a quality score. A correlated switching disturbance can defeat an interpretation as Gaussian confidence.
* A long current tail in the even response can occupy the +1 and −1 bins. For a stationary scan, subtract their power from the unexplained energy, retaining a 10% floor and charging two fitted terms. They are orthogonal to the pole bins. This changes the confidence score without rotating the pole.
* A marginal pole with little motion can get a second sweep in reverse order. A short low-side scan can increase voltage by up to 20%, subject to its first measured response and peak. Transport the earlier vote by the movement of the saliency line, or by the second scan's motion estimate on a round rotor. Reject displacement over 0.86 rad or incompatible resolved poles.
* An Axis scan with a clear line ($|G_2|/G_0>0.12$), one-half-period probes and under 0.05 rad of motion per block can accumulate up to eight sweeps. Alternate the stride and offset the grid by 45° for each new pair. Require under 0.15 rad between lines for the extended average. Transport the first-order coefficients by the line displacement and the third harmonic by three times that angle. Weight by squared excursion since the pole signal is quadratic. Run the full pole tests after each addition. At 30 kHz this costs at most 52.6 ms including the pilot, with requested torque held at zero.
* A wide scan can expose a strong line with a weak first harmonic. On a stationary shaft, project the first and third harmonics onto that line. The combination \(3U+V=F^2 H_{ddd}/2\) cancels \(H_{dqq}\). Use it only if both first-order measurements and the third harmonic support the same pole and the combined signal clears the noise test. Permit one extra sweep. Its width is limited by the observed peak, bus voltage and the available sampling instants.
* With a moving line the four blocks can resolve the sign directly. All three angular steps must point the same way, with the smallest exceeding a quarter of the largest. In the candidate rotor frame the measured PM flux change per block must agree with \(j\psi_\mathrm{PM}\Delta\theta\) to within 60% of its magnitude. The sign then chooses one of the two ends of the line. At higher speeds the normal FOC handover uses the phase voltages.
* Apply the sign learned on the free shaft. A clear saliency line can refine the angle after choosing its half-turn. In slot and curvature modes it can be misleading, so retain the pole. The slot scan additionally orders the interchangeable pulse signs using a [Rudin–Shapiro sequence](https://mathworld.wolfram.com/Rudin-ShapiroSequence.html) to spread synchronous interference.

A linear salient machine can have an excellent line and still have no observable pole at standstill. This method declines a blind start in that case. Moving or aligning the shaft, measuring back-EMF or using another sensor would be needed to resolve the ambiguity.

## What the operator supplies

Use the existing measurements of phase resistance, the two small-signal inductances, PM flux, current limit, bus voltage, PWM interval, dead time and shunt arrangement. The harness estimates inductance with a separate detection pass. Resistance and PM flux are treated as already measured, with explicit errors. There is no motor model identifier in the estimator.

The commissioning result [hfi_cal_t](../../motor/hfi_saturation.h) is one automatically chosen response type, one sign bit and **at most two floats**. It contains no table. For operation, `hfi_sat_defaults` computes both pulse amplitudes and sets a common gain. The only optional operator adjustments are run amplitude and tracking gain. No operator adjustment was used for the new method in the comparison. A number of dimensionless constants, decision thresholds and carrier shapes are fixed across all motors. The two-float limit does not imply a two-parameter model of iron.

### Free-shaft commissioning

hfi_calibration.c, in the calibration lib of the Saturation Detection package (vesc_pkg, sat_detect/cal_lib), is a synchronous measurement state machine. [commission.c](commission.c) supplies its simulated drive. The shaft is free throughout. It **moves** and can spin during this test. This does not assume that the attached vehicle can be left on the ground, that an attached gearbox can break free, or that the rotor follows the commanded field precisely.

1. Scan from rest. Use the measured spatial signal to choose which further measurements have enough resolution. A poor initial pole measurement stops the test.
2. With a clear axis, move the stator field slowly to either side of the initial estimate, taper current, damp motion and scan again. The sign of the dot product with the commanded field votes on polarity. First try ±0.68 electrical rad at 18% of the reference current. If the two votes agree but neither demonstrates motion, start from the newly measured angle and retry once at ±1.30 rad and 38% of the reference. The field also has a flux-to-inductance-gap limit. With ordinary polarity, require over 0.14 rad of measured motion in a commanded direction. A swinging rotor can get one shorter follow-up move. With very strong anisotropy, use short, opposite q impulses and the **sign** of the displacement of the line instead. Reverse the experiment to reject drift. Inertia is unnecessary.
3. When the initial line is weak, measure five positions. Project the line onto the forward second and backward fourth spatial harmonics referenced to the independently measured pole. Also measure the lingering current after reversing the voltage, and where needed measure the q-current dependence of the response. Distinguish a delayed signal, a weak conventional axis, a slot-dominated signal and almost equal small-signal inductances. Reject inconsistent evidence.
4. For eligible moderately salient axes, rotate the field at approximately 100 electrical rad/s with a d bias of 20% of the configured current limit. Modulate q at the 27th harmonic of this rotation. Over four full electrical turns regress the transverse response on the measured current while removing a command-correlated term. Measure the sixth and twelfth spatial harmonics. The phase combination \(\phi_{12}-2\phi_6\) cancels a constant rotor lag. Accept a single harmonic when the other is weak or oppositely phased. Poor data leaves the earlier ordinary axis calibration in place.
5. On a strongly rotating saliency, use short balanced q sequences. Remove the position and drift of each group and jointly fit the odd tilt and an integrated-current motion term. Discard the motion term. Require usable positive and negative measured current excursions and a small residual.

The caller owns current, voltage, time and fault limits. The simulated fixture aborts above its measured current limit or eight seconds and separately reports the true continuous plant peak. The result is published only on success. Discard it if the motor, wiring, current normalization or timing changes. A failed calibration remains a failure in the results.

### Can all six results reach VESC Tool?

Yes. The initial scan selects the next experiment. The controller never needs to drive the motor with six complete trackers. Two pairs share a pulse generator. Axis and Axis Six both probe the estimated d axis. Rotating and Slots both use the seven-point polygon, with different coding and demodulation. An Axis result can also include a two-harmonic correction in `b`.

`make -C tests/hfi_lab adapter` runs that lib (the `PKG` directory) on [foc_raw.c](../../motor/foc_raw.c) of the MK3 and the Duet XS60 against the simulated free shaft. It checks the results of ext-cal-result, the current limits, stop, faults, late interrupts and the 1 s heartbeat of the UI. No selected mode is supplied to the controller.

| USB value | Model | Observation used |
| --- | --- | --- |
| 1 | interior | Clear axis, verified by slow motion |
| 2 | salient | Strong saliency and a resolved current-dependent tilt |
| 3 | roundpm | Weak spatial line with measurable curvature |
| 4 | lrk | Dominant backward spatial component |
| 5 | lrk_ac | Directional relaxation after a pulse |
| 6 | wide | Resolved sixth harmonic without the matching twelfth |

The high-saliency example uses an assumed low-voltage interior magnet machine with 9 and 33 µH inductances. Between measurements the test relaxes the windings and lets shaft friction slow the rotor. Simulated speed serves only the idle interlock. The clock and PWM timer are simulated, so this checks selection and command sequencing, not physical interrupt deadlines. Only the Axis result has been confirmed with the MK3 bench recordings.

### What the stored numbers mean

In the following table \(q=i_q/I_\mathrm{ref}\) in the estimated frame. The reference is the current scale saved at calibration and can be below the motor limit. `a` and `b` are the two slots in the result. Every choice is made by the free-shaft routine.

| Response | a | b | Tracking observation |
| --- | --- | --- | --- |
| `HFI_AXIS` | normalized mixed derivative or measured q coupling | zero, or signed spatial amplitude | Balanced groups of d pulses. Remove q coupling from the measured transverse ratio, optionally correct a linked sixth and twelfth harmonic. |
| `HFI_AXIS_SIX` | measured q coupling | signed sixth amplitude | Use just the sixth harmonic and hold a small positive d bias to avoid vanishing slope. |
| `HFI_ROTATING` | tilt slope | tilt curvature | Seven-point rotating carrier. De-rotate its negative sequence by twice \(q(a+bq^2/(1+2q^2))\) before tracking. |
| `HFI_CURVATURE` | quadratic change of the q slope | mixed derivative | Opposite q excursions measure slope and its change. Useful even when the small-signal d and q inductances nearly coincide. |
| `HFI_SLOTS` | mixed derivative | quadratic center coefficient | Coded seven-point carrier. Remove the load-dependent center of the complex locus. Follow the backward fourth harmonic, using the startup pole to select the quadrant. |
| `HFI_ECHO` | mixed derivative | relative relaxation | Separate the prompt response, decay and polarity-dependent current. Blend two projected components of the polarity signal with the transverse decay. |

The **echo** path is worth singling out. In a conductive outrunner bell the induced currents take time to die away. The current after a pulse can carry angular information even if the immediate response mostly follows stator current. In the implemented version four V0-to-V0 increments are projected onto three mutually orthogonal sequences,

```text
+ − − +     imposed flux response
+ + − −     temporal asymmetry / relaxation
+ − + −     asymmetry between opposite excursions
```

A pseudorandom sign reverses the whole group, preserving the contrasts. Each contrast rejects a constant current slope. Apply the same projections to the actual voltage estimates, combine four probe directions and narrow the fan toward d as load rises. This fits the V0-only sample constraint. A sinusoidal resistance-based use of rotor eddy currents predates this work, see [Yang and Lorenz, 2012](https://doi.org/10.1109/TPEL.2011.2171507). The pulse sequence, joint contrasts and fixed mixing weights here are experimental. The mechanism depends on the conductor, its geometry and biased incremental permeability. The fitted dispersion is a hypothesis until measured on a motor.

A second-order angle and speed loop bounds single-update error. A slotted axis can schedule a d bias for torque and edge-current sign margin. A single-harmonic axis retains 5% bias at rest and ramps toward 20% while active. Several more expensive carriers pause between complete balanced groups at idle. The pause duration varies to avoid a regular burst tone. See [the spectra](SPECTRUM.md) for the schedules, costs and limitations. These measures still have real copper, high-frequency and acoustic costs. The angle error alone is an incomplete ranking.

## Timing and interface

At 40 kHz zero-vector rate the interrupt spacing is 25 µs. Current control in V0 mode runs once per 50 µs. Two different half-cycle modulation values can be scheduled. The current used by the PI is the estimate of the fundamental component after removing the carrier.

```text
          V0                      V7                       V0
phase     ia, ib, ic              ia, ib, ic               ia, ib, ic
low side  ia, ib, ic              no current               ia, ib, ic
both      applied duty, bus       applied duty, bus        applied duty, bus
          sample → PI → pulse     queue other compare      sample → PI → pulse
          write first compare     finish scan if ready     write first compare
```

Account for the timer preload. A write and the half-cycle whose current was just measured are different. The host adapter models the preload pipeline. See [RM0090, TIM1/TIM8 output compare preload](https://www.st.com/resource/en/reference_manual/dm00031020-stm32f405-415-stm32f407-417-stm32f427-437-and-stm32f429-439-advanced-arm-based-32-bit-mcus-stmicroelectronics.pdf#page=580). Adding a common duty to all legs preserves ideal line voltages but changes the edge currents and the time available for the shunts to settle. `hfi_sat_window` enforces a minimum all-low interval. `distortion` estimates edge signs from adjacent samples, applied duty and their ideal within-period flux. The low-side path estimates a hidden midpoint for diode conduction only. It never receives hidden V7 currents.

* Initialize a separate `hfi_sat_t` per motor, with one owner. For an already moving rotor, `hfi_sat_motion` can compare two 4 ms undriven phase-voltage averages and choose scan, signed EMF initialization or wait. The separate catch test includes this precheck. The ordinary low-speed rolling test uses the blind scan.
* Feed `hfi_sat_adc` at both markers with the **applied** duty, including preload delay, and bus voltage. At low-side V7 pass a null current pointer. At V0 call `hfi_sat_sample`, update the current controller and then call `hfi_sat_pulse` with the available voltage headroom. Apply window constraints before committing either set of duties.
* Only `HFI_TRACKING` may accept torque. Abort and discard pending duties on a terminal status or missed synchronization. Reset on handover and settings changes. The saturation tracker clips speed at 400 electrical rad/s. [The normal FOC path](../../motor/hfi_foc.c) transfers to the voltage observer before prolonged clipping. It seeds rotor flux for MxLemming and stator flux for Ortega and MXV.

### Braking and picking up a spinning motor

A current sign change leaves the rotor moving in its original direction. The voltage observer stays in control at speed. The commanded crossover is bounded to 30–340 electrical rad/s. Under load the effective threshold is at least |Iq requested| R / ψ, capped at 375 rad/s, so the EMF near handover is comparable to the resistive drop. On the way down, seed HFI at 85% of the threshold, or up to 95% of the load term under braking. Slots and curvature establish their reference before torque resumes.

A correction to angle also appears as a transient speed. In this mode the fast speed filter has a 2.5 ms time constant. During braking, allow three time constants for that transient to decay and require both speeds to clear the crossover by 15% (capped at 375 rad/s) before returning to the voltage observer. This prevents a lagging estimate from switching back twice on the way down. Sustained clipping has a separate exit.

With PWM off, keep a lagging copy of the measured terminal-voltage vector. The signed area between this vector and the current one gives direction. Above both 0.12 V and 400/3 electrical rad/s, use E = jωψ to initialize the flux, speed and current integrators. An off interval shorter than 5 ms is completed with the bridge off. An uninterrupted reversal needs no extra wait. This path is separate from the stand-alone two-window catch test.

The earlier offline ARM fixture places the code in a generated copy of the actual upstream ADC handler for the QEMU experiments. The split fixture writes the compare before finishing ancillary calculations, carries the independent observer inputs to V7 and uses the guaranteed three-channel and HFI angle paths. Timing logs include each write and any previous interrupt overrun. This is a proposal for scheduling in a single-motor configuration. DMA arbitration, competing interrupts, exact flash behavior and gate-drive timing must be measured on the physical target.
