# Low-speed HFI results

These results describe the earlier HFI comparison and bench firmware. See [Saturated flux and low-speed HFI](SENSORLESS.md) for the current simulation, calibration and timing limits.

**The paired comparison is simulated.** On a 60 MK3 at 30 kHz, a 6374 provided coarse Hall transitions for a repeatability check. A second geared inrunner exercised automatic commissioning and normal current commands with no independent position feedback. Neither had a precision encoder, dynamometer or physical dual-motor controller.

## Main paired test

The [native run](evidence/native.csv) used 40 kHz V0/V7 events, hence 20 kHz V0 control. The 21 low-voltage variants belong to nine related families. Each variant has five noise environments, two randomized assemblies per environment, and eight blind starts per assembly. These are repeat tests on models. Treating the rows as independent motor designs would overstate the evidence.

A pass requires commissioning, acquisition, no abort, at most 15° electrical RMS error and peak current at most 1.2 times rated. Rejected and aborted cases get 180°. Error is the wrapped difference between the actual rotor and the angle used by FOC, including the V7 hold. [The profile definitions](bench.c) specify settling windows. Immediate load starts scoring on acquisition. Launch and free-shaft motion close the mechanical loop. The other main profiles impose motion, so error need not stall the rotor.

| Shunts | Method | Passed / 1,680 | Median RMS | 90th percentile | Median ready | Ripple / rated | Modeled loss |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Low side | Tuned stock | 918 | 13.24° | 79.54° | 11.55 ms | 13.42% | 14.20 W |
| Low side | Experimental | 1,671 | 1.92° | 4.66° | 6.50 ms | 13.67% | 15.22 W |
| Phase | Tuned stock | 945 | 11.99° | 81.47° | 9.55 ms | 13.22% | 14.75 W |
| Phase | Experimental | 1,672 | 1.42° | 3.74° | 4.85 ms | 8.20% | 13.92 W |

Ready time, ripple and loss are separate medians over cases that acquired. The low-side path has a higher modeled median loss. Phase shunts allow a smaller probe. One stressed `smooth` assembly (seed 47220010) aborted commissioning on each layout, taking all eight dependent tests with it. There was one additional low-side miss on `lrk_ac`, stress, immediate load, seed 46620117. It reached 16.46° RMS. The largest current reported by the new method across the main runs was 0.976 times rated.

Stock uses the existing firmware algorithms with [per-motor settings](data/stock40.csv) selected on separate assemblies. The new controller has common defaults and automatically commissioned coefficients. Both receive the same external job. Their switching, injection, measured currents and losses can differ. Both were developed against simulations, including several of these motor families. This comparison cannot establish superiority on a population of physical motors.

## How far does it transfer?

* Two further short-stack 12N14P variants passed 160/160 on each layout. Median error was 2.93° low side and 2.29° phase. Stock passed 61 and 79 respectively.
* Re-solving the skateboard motor with 8% lower remanence and retaining the original calibration raised median error from 2.85° to 4.07° low side and 1.49° to 4.31° phase compared with fresh calibration. Each case passed 80/80. This changes only the modeled magnet strength.
* With the 6374 battery recordings replayed on wye and delta skateboard models, all 640 new runs passed. Median error with laptop power connected and disconnected was 1.94° and 1.90° low side, 1.57° and 1.52° phase. These are 15 kHz V0 records. Phase V7 uses a displaced section of the record. The [measurements](evidence/adc.csv) exclude driven switching noise.
* [Direct field test](evidence/field.json) used a 40,873-node nonlinear transient field model for 5,715 switching intervals over 18 ms. At fixed 37.125° electrical, the low-side controller acquired in 6.5 ms and tracked with 2.31° RMS and 3.60° peak during a reversal from about +43 to −30 A. Peak was 51.31 A. The reduced model driven by the same waveform differed by 0.156 A vector RMS and 0.0184 N·m torque RMS. This is one position with idealized switching. `make field` replays the stored field solution.

## Attempts to break the result

The [expanded study](evidence/overview.csv) below is historical. It predates changes to the estimator and the correction of the inductance perturbation in the stress test. Use [native.csv](evidence/native.csv) for the current paired results. Do not pool the two runs.

* With approximately matched ripple and stock given the initial angle, the new method passed 324/324 per layout. Assisted stock passed 184 low side and 201 phase. [Paired differences](evidence/paired.csv) include losses and ripple.
* At full command, 377/378 passed low side and 373/378 phase. A separate dynamic hill test passed 48/48 each. Severe simulated interference produced three low-side misses on the conductive LRK. See [all exceptions](evidence/exceptions.csv) and [profiles](evidence/profiles.csv).
* [Free-shaft commissioning](evidence/commission.csv) accepted 336/336 per layout in the expanded study, taking a median 4.1 simulated seconds. [Alternate shaft rigs](evidence/shafts.csv) varied inertia and friction. The three [negative controls](evidence/controls.csv) had no usable pole information and were refused in all 180 tests.
* `make distortion` adds a quadratic error to phase A. At 1% of rated current scale the scan alone accepted a false pole on 5/96 phase cases and 1/96 low-side cases. Over five levels (0, 1, 2, 3 and 5%), commissioning rejected all 480 negative controls per layout. On a weak but observable PM rotor, it accepted 32/32 up to 2%, 14/32 at 3% and 0/32 at 5% per layout. These are synthetic faults. A saved profile also bypasses commissioning, so a later change in the sensor can still corrupt acquisition.
* The material model can be wrong in the small signal used to decide polarity even when it predicts the bulk current well. [Model limitations](MODEL.md) cover this and the many unknowns in actual hardware.

## Board feasibility

Standard builds omit the experiment. [Link measurements](evidence/flash.csv) for the stand-alone library retain the whole stock image plus all public estimator and calibration entry points, one state and a calibration record per motor (708 bytes in total per motor). They exclude the board adapter, persistent storage, normal FOC integration and user commands. The separate six-method MK3 test image 06 includes those pieces and compiles selected cold files for size. It leaves **348 bytes of flash** before the CRC and 1,968 bytes of heap. Comparing padded firmware file lengths hides the difference.

| Board | Full flash added | Full space left | Compact flash added | Compact space left |
| --- | ---: | ---: | ---: | ---: |
| 60 MK3 | 30,072 B | 3,796 B | 21,688 B | 12,180 B |
| DUET | 29,640 B | 592 B | 21,712 B | 8,520 B |
| DUET XS100 | 29,632 B | 280 B over | 21,712 B | 7,640 B |
| Stormcore 100D v2 | 29,640 B | 4,836 B over | 21,712 B | 3,092 B |

Compact commissioning supported 17 of the 21 variants in the screen. It explicitly declined `lrk`, `smooth`, `steep` and `roundpm`. The compact variant trades motor coverage for flash.

Earlier [interrupt estimates](evidence/timing.csv) for the split research fixture use ARM instruction traces and a timing model with ADC delay, previous overruns and a 130-cycle dispatch allowance. At 40 kHz the worst modeled compare margins on MK3, 75/100 and HV200 were +653, +142 and +465 cycles respectively. These 40 kHz margins have no physical timing measurement. The earlier [ARM feedback run](evidence/feedback.csv) exercised 4.94 million triggers with an emulated controller and a host plant.

**The earlier DUET fixture at 40 kHz missed deadlines.** Compact interleaved operation missed 4,320 of 5,616 events with the allowance. The aggressive approximation still missed 350 and changed output hashes. At 30 kHz the compact build had no late writes in 4,280 events and at least 805 cycles of margin, including carryover. Some interrupts exceeded one interval. At 25 kHz all tested interrupts fit their interval. A hardware timing trace under competing load is needed before using these rates.

## Physical Hall reference

The [stock sweep results](evidence/hall.csv) are separate from all estimator inputs. Only state 5 qualified at 2 A. At 10 A six states qualified. The ascending commanded electrical centers were 2 at 46.8°, 6 at 113.4°, 4 at 162.0°, 5 at 225.0°, 1 at 293.4° and 3 at 345.6°. The adjacent spacings span 48.6° to 68.4°. The motor configuration matched before and after each sweep. No table was saved by the sweep.

### Powered measurements

* [Scans](evidence/mk3_scans.csv) with the shaft still found a pole contrast of 0.033, 0.111 and 0.239 A for 7.29, 12.88 and 19.28 A peak. The weakest scan was rejected. The other two returned 144.96° and 144.90°. The roughly quadratic growth is consistent with magnetic saturation. It does not rule out nonlinear current sensing.
* Twelve placements covered the six Hall sectors. All twelve phase scans and eleven V0-only scans returned angles. The other V0 attempt stopped at a timing limit. For the eleven pairs the median absolute difference was 0.82° and the maximum was 4.10°. Both series used the MK3's phase shunts. Using V0 only tests the sampling constraint but cannot reproduce a low-side amplifier's recovery.
* The free-shaft test used two slow field movements at 5.58 A. Phase estimates were 52.31° → 69.67° → 53.55°. V0-only estimates were 54.43° → 71.08° → 54.65°. Even with visible cogging, both found Axis with normal polarity at a 31 A reference, giving A = 0.05532 and 0.05754 respectively, B = 0. The motor never left Hall sector 2 in this test.
* The 10 A rotating fields and the later 5 A q-limited HFI position commands are distinct experiments. The first V0 reverse field run stopped early, then completed on a repeat. [Edge records](evidence/mk3_edges.csv) include the partial run. Comparing all 24 HFI-controlled transitions against the mean HFI angle at the matching physical Hall boundary in the field runs, pooling directions, gave 2.22° RMS and 4.66° maximum. This measures repeatability against the same sensors. It cannot establish absolute angle accuracy.
* In phase forward, phase reverse, V0 forward and V0 reverse order, estimated travel before taper was +334°, −353°, +352° and −354°. Final travel was +271°, −354°, +350° and −353°. Phase forward crossed five boundaries then rolled back over one as current was released. A commanded electrical turn is only 1/7 of a mechanical turn on the assumed 14-pole rotor.

### Normal FOC

[The integration test](normal.c) exercises the normal PI, observer and HFI adapter in a switched simulation, separately from both the paired matrix and the physical fixture. It uses measured 6374 resistance and inductances. The magnet flux, inertia and nonlinear coefficients are estimates. Both shunt layouts acquire, hold positive and negative q current, reverse and cross into and out of the normal observer at 30 and 40 kHz. Low-side V7 gets a null current pointer. The free-shaft runs had peak errors up to 15.2° at 30 kHz and 23.3° at 40 kHz. The MXV ramps reached 27.4°. The sub-degree hold error in this particular test should not be extrapolated to the handover or the physical motor.

### Direct reversals and restarts

[Matched simulation runs](evidence/reversal.csv) use the same test driver against the 06 code and the revised handover. Run `make reversals` in this directory for the current implementation. Both layouts at 30 and 40 kHz use a switched approximation to the 6374. A slip means the absolute electrical angle error exceeded 90° while controlling the motor. These runs do not qualify hardware timing.

* On a direct change between +40 and −40 A, 589 of 2,592 runs slipped with 06. The revision had no slips, missed reversals or repeated handoffs. Peak simulated current fell from 89.20 to 44.32 A. The worst angle error still reached 44.94° in the perturbed set. The test varies load, inertia, direction, initial angle and speed. The perturbed half also varies resistance, inductance, PM flux and current measurement.
* For a restart against the previous direction, 203 of 3,600 cases slipped with 06. The revision had no slips and initiated no stationary scans at or above 360 electrical rad/s. Off intervals spanned 0.2–50 ms and imposed coasting speeds reached 3,000 electrical rad/s. The largest revised peak during pickup was 41.84 A. Imposed speed isolates pickup from acceleration and braking dynamics.

## Geared inrunner on the MK3

The controller held 38.52 mΩ, 10.07 µH, a 0.37 µH gap and 3.585 mWb. Tests used a battery near 24 V, the phase shunts, V0 control and a 31 A reference. The gearbox remained attached. Hall code 7 gave no position reference. All angles and speeds below are electrical estimates from the controller.

[Selected command replies](evidence/geared.csv) separate three failure mechanisms. Op 1 means calibration, op 2 means a stationary scan. The profile in a scan reply is the stored setting. A rejected reply can leave the angle and quality fields at zero.

1. **Peak current.** Build 06 stopped a stationary scan after 29 ms with result 10, at 33.142 A sampled peak against a 28.04 A limit. Before and after connector work, a 7 A resistance measurement gave 48.535 and 42.989 mΩ. A separate 13% duty measurement gave 6.61 and 6.17 µH. Current, rotor position, contacts, temperature and pulse width all affect those measurements. They are consistent with a stronger short-pulse response than the saved inductance predicts. The revised pilot reduces pulse voltage without raising the cutoff.
2. **Motion.** After correcting the scan, three diagnostic calibrations stopped with result 3. The first move changed the estimated angle by 1.4–2.5°, below the 8° requirement. Increasing the field alone to roughly 10 A was insufficient. At about 11.7 A with a wider target angle the first move shifted the estimate 33–35° and two trials succeeded. This is consistent with breakaway torque. Gear friction and cogging were not isolated.
3. **Polarity.** At one position near −126°, build 08a accepted one of five scans. The line was clear, while the reciprocal pole terms were weak. With the bounded extension, 08b accepted all nine attempts in that region. This was a development position, not a blind holdout. Calibration then selected Axis with normal polarity three times in 6.77–8.39 s. Peaks were 24.36–25.21 A. The small A coefficient varied between 0.00223 and 0.00679, B stayed zero. Saving the last result and rebooting preserved the profile, other motor settings apart from sensor offsets, and application settings.

[Replay](geared.c) reads [four recordings](data/geared.txt.gz) in two pairs. Rows contain pair number, trigger index, three calibrated phase currents in A, bus V and three timer compares out of 5,600. Each pair joins a two-sweep capture to two sweeps recorded separately at a 45° grid offset at the same resting position. This tests the actual estimator on measured inputs. It does not measure the probability of a correct start. The four-sweep outputs were −126.42° and −126.24°. Separate deterministic tests reject a line with no pole, contradictory resolved votes, a shifted line and a quadratic common-mode artifact.

### Normal current commands

[Ten reversals](evidence/geared_reversals.csv) used 08b and the saved profile. Seven switched directly from the listed q command to its negative. Three sent zero first for 11–12 ms and recorded 10–11 consecutive zero-current samples. The configured handover was 3,000 ERPM. The two direct 16 A runs peaked at −3,084 and +3,026 ERPM. In the two corresponding coasting runs the speed at pickup was −3,056 and +2,978 ERPM. All ten reached opposite estimated rotation with no reported fault. The largest sampled current vector was 18.06 A. Sampling at roughly 1 ms over USB can miss fast peaks.

The table records host elapsed time. Mean reported q current excludes the first 7 ms after engagement and after reversal, and the last 7 ms before releasing or reversing the first command. The 90% column measures time from the opposite command until the first USB sample past 90% in that direction. No internal branch flag or independent shaft sensor was logged. These observations cannot exclude a short phase error or quantify torque ripple.
