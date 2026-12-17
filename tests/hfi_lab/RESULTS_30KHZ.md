# Commissioning and sensorless results at 30 kHz

The December 17, 2026 comparison uses the firmware in `e68526d2` and both shunt layouts. The 104 entries include winding variants, alternative magnetic assumptions and linear controls. They do not represent 104 independently measured motors. See the [QSJ165A-60 V3](qsj165/README.md) and [unidentified 9 kW motor](field/india9kw.md) for the two VESC configurations and the assumptions used to turn each into a motor model.

## From detection to torque

Each entry has three virtual boards on each layout. The simulation measures motor parameters, calibrates the flux observer and then attempts HFI. An accepted HFI profile gets four stalled starts and three dynamometer reversals, with alternating load direction. The estimator sees simulated measurements. The scorer sees the rotor angle.

| Test plan | Flux fits / 624 | HFI profiles / 624 | Passing drives / attempted | Peak error over 90° |
|---|---:|---:|---:|---:|
| Half the measured wizard current | 624 | 565 | 3,686 / 3,955 | 5 |
| Measured wizard current | 624 | 597 | 4,122 / 4,179 | 10 |
| Measured wizard current +25% | 616 | 590 | 4,060 / 4,130 | 9 |
| Nominal resistance, 125% of calculated current | 603 | 574 | 3,884 / 4,018 | 42 |
| New seeds, higher noise, wizard current | 614 | 566 | 3,821 / 3,962 | 23 |

The wizard uses the square root of the copper loss budget divided by 1.5 times the detected resistance. The nominal-resistance plan instead uses the model resistance before adding inverter losses. These are test limits. A pass requires completion without a stop, angle error at most 15° RMS and 60° peak, and peak current no higher than 120% of the limit. Every refusal removes seven possible drives from the denominator. Compare the accepted counts as well as the pass fractions.

At the measured wizard current the 27 refusals were the four controls with no usable stationary polarity signal (`round`, `linear`, `magnet_linear`, `ec4_30`) on both layouts, plus the three low-side `rc_r` cases. The nominal QSJ165 passed 42/42 drives at about 236 A. The 9 kW case passed 24/42 at about 186 A, with two losses of track, and 41/42 at about 93 A. Its XML selects encoder feedback. These runs re-detected the motor and used the wizard gains. They do not claim that either saved controller configuration would pass unchanged.

## Regular sensorless observer

The separate speed plan starts with a seeded angle and speed and uses a dynamometer. It tests tracking under heat, field weakening, braking and load reversals. It does not test blind acquisition. The regular observer got the same motion commands as the reference cases.

| Method | Fixed 30 kHz passes / 7,488 | All distinct passes / 15,984 | Losses of lock, all rates |
|---|---:|---:|---:|
| Stock | 5,030 | 10,200 | 4,189 |
| Stock with matched settings | 5,298 | 10,730 | 4,190 |
| Fitted saturation | 7,258 | 15,426 | 0 |
| Encoder reference | 7,294 | 15,508 | 0 |

The aggregate combines the 30 kHz and per-machine rate plans. It counts the 6,480 overlapping cases once per method and includes rates outside the on-board HFI calibration range. All methods use the same pass limits including current, which can reject an encoder run with perfect angle. The fitted observer had 300 exits from the available magnetic maps and 258 other misses. A map exit gives no evidence of tracking after the exit. For the two new configurations combined the fitted observer passed all 288 distinct drives. Those results cannot establish the saturation curve of either real motor.

The final replay regenerates all calibration inputs from the same firmware as the drive. It includes the 36 low-side Baldor drives that had been skipped when the older ramp stopped before the 70% crossing. The command plan contains all 104 models on both layouts, with three noise conditions and twelve drives per calibration.

## Reproduce on the host

Run from the repository root. Use fresh directories so changing a rate or seed cannot reuse a previous plan.

```sh
b="$PWD/build/hfi_lab/replay"
make -C tests/hfi_lab -j3 BUILD="$b/normal" LEVELS="wizard half plus25 margin" commissioned
make -C tests/hfi_lab -j3 BUILD="$b/noise" LEVELS="wizard half plus25" \
    OBS_PLAN="-v seed=88349211 -v noise='adc10 bench ringplus'" commissioned
for rate in 30000 ""; do
    make -C tests/hfi_lab -j3 BUILD="$b/obs-$rate" ZV="$rate" \
        OBS_METHODS="encoder fitted stock matched" observer
done
make -C tests/hfi_lab -j2 BUILD="$b/paired" dual
make -C tests/hfi_lab -j2 BUILD="$b/paired" dual DUAL_TEST=trip
```

[Commissioning](commissioned.mk) uses one motor at a time. The [dual replay](dual/model.mk) exercises two controllers together, including the different ADC ranks. See [the observer plan](sensorless.awk) and [scoring](sensorless_report.awk) for the initial conditions and rejection codes. Earlier comparisons in [SENSORLESS.md](SENSORLESS.md) use a smaller set of motors.

## What the hardware tests show

A timing build replayed synthetic current samples with the bridge pins isolated on an MK3 and a Duet XS60. Both boards ran at 30 kHz. The XS60 averaged 4,238 cycles per paired HFI interrupt across eight tracking scenarios, down from 5,502. In the extended run, all 123,840 stamped compare writes met the 5,600-cycle deadline. The latest was at cycle 5,144. In 3,075 of those interrupts the handler continued past the next trigger after writing the compare. This result does not guarantee spare time under arbitrary peripheral traffic. The corresponding MK3 run had 12,000 writes and no late writes.

The boards had no motors attached. Timing, measured shunt noise, simulated sound spectra and loaded motor tests are separate kinds of evidence. A spectral peak in simulated current is not a calibrated sound pressure level.
