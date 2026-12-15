# Low-speed HFI results

**The result is a simulation finding.** The physical 60 MK3 supplied idle current recordings and a Hall reference on the 6374. Its installed firmware ran the Hall routine. The experimental controller has yet to drive a real motor.

## Main paired test

The [native run](evidence/native.csv) used 40 kHz V0/V7 events, hence 20 kHz V0 control. The 21 low-voltage variants belong to nine related families. Each variant has five noise environments, two randomized assemblies per environment, and eight blind starts per assembly. These are repeat tests on models. Treating the rows as independent motor designs would overstate the evidence.

A pass requires commissioning, acquisition, no abort, at most 15° electrical RMS error and peak current at most 1.2 times rated. Rejected and aborted cases get 180°. Error is the wrapped difference between the actual rotor and the angle used by FOC, including the V7 hold. [The profile definitions](bench.c) specify settling windows. Immediate load starts scoring on acquisition. Launch and free-shaft motion close the mechanical loop. The other main profiles impose motion, so error need not stall the rotor.

| Shunts | Method | Passed / 1,680 | Median RMS | 90th percentile | Median ready | Ripple / rated | Modeled loss |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Low side | Tuned stock | 971 | 11.98° | 55.17° | 11.55 ms | 13.53% | 14.47 W |
| Low side | Experimental | 1,679 | 1.88° | 4.46° | 6.50 ms | 13.60% | 15.22 W |
| Phase | Tuned stock | 1,006 | 10.95° | 57.67° | 9.55 ms | 13.24% | 14.73 W |
| Phase | Experimental | 1,680 | 1.41° | 3.69° | 4.85 ms | 8.22% | 13.91 W |

The final columns are separate medians. On low side the main tradeoff was extra heat. On phase shunts the second sample allowed a smaller probe. The only miss was `lrk_ac`, low side, stress, immediate load, seed 46620117. It reached 18.38° RMS, 22.27° peak, without losing polarity. The maximum current across the new main runs was 0.997 times rated.

Stock uses the existing firmware algorithms with [per-motor settings](data/stock40.csv) selected on separate assemblies. The new controller has common defaults and automatically commissioned coefficients. Both receive the same external job. Their switching, injection, measured currents and losses can differ. Both were developed against simulations, including several of these motor families. This comparison cannot establish superiority on a population of physical motors.

## How far does it transfer?

* Two further short-stack 12N14P variants passed 160/160 on each layout. Median error was 2.91° low side and 2.28° phase. Stock passed 70 and 93 respectively.
* Re-solving the skateboard motor with 8% lower remanence and retaining the original calibration raised median error from 2.86° to 4.05° low side and 1.53° to 4.34° phase compared with fresh calibration. Each case passed 80/80. This changes only the modeled magnet strength.
* With the 6374 battery recordings replayed on wye and delta skateboard models, all 640 new runs passed. Median error with laptop power connected and disconnected was 1.94° and 1.92° low side, 1.53° and 1.50° phase. These are 15 kHz V0 records. Phase V7 uses a displaced section of the record. The [measurements](evidence/adc.csv) exclude driven switching noise.
* [Direct field test](evidence/field.json) used a 40,873-node nonlinear transient field model for 5,715 switching intervals over 18 ms. At fixed 37.125° electrical, the low-side controller acquired in 6.5 ms and tracked with 2.31° RMS and 3.60° peak during a reversal from about +43 to −30 A. Peak was 51.31 A. The reduced model driven by the same waveform differed by 0.156 A vector RMS and 0.0184 N·m torque RMS. This is one position with idealized switching. `make field` replays the stored field solution.

## Attempts to break the result

The [expanded study](evidence/overview.csv) predates the final size cleanup. Repeating the primary matrix in native C preserved every pass decision. Floating-point rounding changed some trajectories, so use [native.csv](evidence/native.csv) for the final build.

* With approximately matched ripple and stock given the initial angle, the new method passed 324/324 per layout. Assisted stock passed 184 low side and 201 phase. [Paired differences](evidence/paired.csv) include losses and ripple.
* At full command, 377/378 passed low side and 373/378 phase. A separate dynamic hill test passed 48/48 each. Severe simulated interference produced three low-side misses on the conductive LRK. See [all exceptions](evidence/exceptions.csv) and [profiles](evidence/profiles.csv).
* [Free-shaft commissioning](evidence/commission.csv) accepted 336/336 per layout in the expanded study, taking a median 4.1 simulated seconds. [Alternate shaft rigs](evidence/shafts.csv) varied inertia and friction. The three [negative controls](evidence/controls.csv) had no usable pole information and were refused in all 180 tests.
* The material model can be wrong in the small signal used to decide polarity even when it predicts the bulk current well. [Model limitations](MODEL.md) cover this and the many unknowns in actual hardware.

## Board feasibility

The normal firmware target links none of this code. [Link measurements](evidence/flash.csv) retained the stock image, experimental entry points, state and calibration. Integration, configuration storage and application glue would consume additional space. State reservation is 708 bytes per motor in this test.

| Board | Full flash added | Full space left | Compact flash added | Compact space left |
| --- | ---: | ---: | ---: | ---: |
| 60 MK3 | 28,376 B | 5,492 B | 19,856 B | 14,012 B |
| DUET | 27,960 B | 2,272 B | 19,800 B | 10,432 B |
| DUET XS100 | 27,952 B | 1,400 B | 19,800 B | 9,552 B |
| Stormcore 100D v2 | 27,960 B | 3,156 B over | 19,800 B | 5,004 B |

Compact commissioning supported 17 of the 21 variants in the screen. It explicitly declined `lrk`, `smooth`, `steep` and `roundpm`. The compact variant trades motor coverage for flash.

[Interrupt estimates](evidence/timing.csv) use ARM instruction traces and a timing model with ADC delay, previous overruns and a 130-cycle dispatch allowance. At 40 kHz the worst modeled compare margins on MK3, 75/100 and HV200 were +653, +142 and +465 cycles respectively. Real silicon timing remains unmeasured. The earlier [ARM feedback run](evidence/feedback.csv) exercised 4.94 million triggers with an emulated controller and a host plant.

**DUET at 40 kHz misses deadlines.** Compact interleaved operation missed 4,320 of 5,616 events with the allowance. The aggressive approximation still missed 350 and changed output hashes. At 30 kHz the compact build had no late writes in 4,280 events and at least 805 cycles of margin, including carryover. Some interrupts exceeded one interval. At 25 kHz all tested interrupts fit their interval. A hardware timing trace under competing load is needed before using these rates.

## Physical Hall reference

The [stock sweep results](evidence/hall.csv) are separate from all estimator inputs. Only state 5 qualified at 2 A. At 10 A six states qualified. The ascending commanded electrical centers were 2 at 46.8°, 6 at 113.4°, 4 at 162.0°, 5 at 225.0°, 1 at 293.4° and 3 at 345.6°. The adjacent spacings span 48.6° to 68.4°. A future comparison should log the raw Hall transitions with the observer and check order, polarity and repeated edge errors in each direction. The centers alone cannot establish a few degrees of accuracy. The motor configuration matched before and after each sweep. No table was saved to the MK3.
