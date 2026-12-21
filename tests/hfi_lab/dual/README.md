# Interleaved V0 host test

From the checkout root, run one of these commands. The longer plan includes two T-Motor windings and several nonlinear skate motor maps.

```sh
make -s -j1 -C tests/hfi_lab dual
make -s -j1 -C tests/hfi_lab dual DUAL_PLAN=dual/extended.txt
make -s -j1 -C tests/hfi_lab dual DUAL_MOTOR=/absolute/path/to/candidate/motor
```

Each adjacent pair of [plan lines](plan.txt) specifies M1 and M2 with the same DC voltage and trigger rate. They use the input format of [sensorless pair](../sensorless.c). The make target detects each motor and fits its flux observer with `sensorless pair`, then runs the package's LC-HFI calibration (`PKG`, see the [Makefile](../Makefile)) on the [adapter](../adapter.c) on a second free shaft. The profile is rounded as the configuration stores it. Each drive run uses new initial angles and noise. Both fits use the native low-side model at the full V0 rate. The combined drive then executes the production dual ISR. Changing `DUAL_MOTOR` rebuilds the ISR and estimators while reusing the same fitted inputs, stored by plan basename under `build/hfi_lab/native/low`. Use a distinct `BUILD` for concurrent runs. Optional `DUAL_FLAGS=-DDUAL_BW=3000` changes the drive PI bandwidth in rad/s. Alternatively `DUAL_FLAGS=-DDUAL_KP=.52` sets the requested proportional gain to 0.52 times the detected Ld times the full V0 frequency. `-DDUAL_MTPA=1` sets the MTPA mode, `-DDUAL_DECOUPLING=0` to `3` the current controller decoupling and `-DDUAL_SAT=` the `SAT_COMP_*` bits. The motors have no saturation model parameters, so with `DUAL_SAT` the model gives the configured inductances at all currents.

## Execution

[extract.awk](extract.awk) retains the three-shunt timer writes, stop/start, current command, timer COM and ADC handlers, dual scheduling helpers and control loop. The lab's existing [extractor](../extract.awk) supplies the current regulator and off-state loop. Each edge first latches the old preload registers on both timers. One COM event handler enables pending outputs. The ADC handler sees one motor at V0 and the other at V7. V7 shunt samples are NaN. Both switched plants advance with the compares latched at that edge. M1 and M2 swap roles on every edge.

| Trigger frequency | Timer top | V0 per motor | HFI samples | Current loop in HFI tracking | Flux control |
| --- | ---: | ---: | ---: | ---: | ---: |
| 23 kHz | 7304 | 11.5 kHz | 11.5 kHz | 11.5 kHz | 11.5 kHz |
| 30 kHz | 5600 | 15 kHz | 15 kHz | 7.5 kHz | 15 kHz |

The dual run uses the firmware startup schedule. The single-motor replays need nothing from the dual run. The gating, PWM compares, angle, speed and torque command must match at every interrupt.

Dual HFI samples every V0. At 24–30 kHz the current PI holds its output on the return sample. The estimator and current protection still see both samples. Axis probes use opposite excursions in pairs. The test checks each timer compare against the voltage history for that half of the period.

The [DUET](../../../hwconf/vesc/duet/hw_duet_core.h) model uses three low-side shunts, 300 ns dead time and 0.161 A/count. [Current groups](../../../hwconf/vesc/duet/hw_duet_core.c) occupy the first two ranks of the triple ADC. Approximate aperture ends are 0.369 and 1.012 µs after the extremum. We assume a two-core-cycle trigger offset, 15 sampling cycles and 12 conversion cycles at the firmware's 42 MHz ADC clock, following [RM0090 §13.5](https://www.st.com/resource/en/reference_manual/rm0090-stm32f407-advanced-armbased-32bit-mcus-stmicroelectronics.pdf#page=400). The transition model places each plant's PWM edges relative to its own aperture.

The default current limit comes from the model's wizard loss setting, rounded to 0.1 A. PM linkage is the lab's perturbed configuration estimate (`MOTOR_ERR=.5`). Fitted R, Ld, Lq, dead-time compensation, flux corrections and HFI coefficients feed the controller. Phase voltages use the plant's assumed 208.25 µs RC divider. Open-circuit braking uses sinusoidal back EMF and omits winding-current decay. The DC bus is ideal and there is no electrical, mechanical or ADC crosstalk. This test does not model task scheduling, IRQ execution time, DMA races, the fault supervisor, production configuration limits or hardware deadline margins.

## Checks

* **dyno** starts both channels at once with opposite 20% q commands. A dynamometer takes them to ±600 electrical rad/s and through zero to the opposite speeds.
* **restart** starts M2 11 ms late. Each held motor stops between V0 and V7 while the other runs. After 10 ms it restarts in the other direction.
* **free** uses 32% q commands. Torque accelerates each rotor against a viscous load sized for 600 electrical rad/s at nominal torque. Both commands reverse at 180 ms.
* **coast** stops each motor from the flux observer at 2100 electrical rad/s and a light load. An external brake stops the rotor. It restarts from rest after 220 ms. The first enabled half should apply nearly zero line voltage, even after high modulation.

Both initial polarities run. Each channel must match its own solo replay bit for bit in all three preload compares, output enable, phase, speed and q target at every interrupt. Additional assertions check ADC routing, PI timing, PWM compares and zero commanded torque before lock.

The CSV reports maximum lock latency, transfers to and from the observer, post-lock electrical angle errors, full-run peak current, settled torque relative to nominal in each direction, peak electrical speeds and current at the end of the first re-enabled half (`kick_A`). Settled torque and q-current error use integrated switching segments, excluding 10 ms after lock or a step and the light load before stopping. `fault` is zero or one plus the HFI status on an unexpected stop. See [report](drive.c) for the pass limits. A failed row makes the command fail after printing the results. `skipped`, `short_dt` and `long_dt` count held PI steps and intervals reported shorter or longer than the elapsed time. An explicit stop clears that history.

## One-sample current fault probes

Run `make -s -j1 -C tests/hfi_lab dual DUAL_TEST=trip`. For each channel [trip.h](trip.h) finds a physical V0 without a timer callback and replays to that exact event. At full PI cadence it uses a regular V0 as a control. Only the chosen bridge's current ADC words are replaced. The other bridge's V7 shunts remain deliberately unreadable. Never treat those missing V7 samples as current readings.

Test 0 is a sub-limit balanced vector. Tests 1 and 2 exceed the Clarke magnitude limit while all phase magnitudes remain below it. Test 3 also exceeds the per-phase limit. Test 4 adds only common mode. These run while tracking, where the timer callback checks the current as without LC-HFI: in instantaneous mode it sees tests 1–3, in filtered mode none of them. On a held PI step the current check should post the overcurrent code and disable only the affected bridge on tests 1–3 in instantaneous mode. Tests 5 and 6 are samples in the scan from rest, a sub-limit vector and one above the Clarke magnitude limit with all phases below it. The scan gives the current controller and the filtered check no current, so test 6 must post the overcurrent code and stop the bridge in both modes.

`posted` records which bridge requested the ISR fault. `stopped` checks immediate PWM disable. On a regular PI update `callback_over` reports whether [the production timer callback](../../../motor/mc_interface.c) would see a limit violation using its selected filtered or instantaneous signal. The host records the callback and fault request. It does not run the fault thread, emulate hardware fault diagnostics or establish timing or hardware safety.
