# Simulated injection noise

Use the switching model to compare carriers at the same shaft position, load, speed, bus, inverter and ADC realization. The three observables are the current vector in the rotor frame, electromagnetic torque, and squared stator flux linkage divided by squared PM linkage. They measure different effects. Even a perfectly aligned d-axis current can change magnetic stress while producing very little shaft torque. Total terminal linkage includes leakage. Neither the local air-gap forces nor the acoustic transfer function of the motor, structure and room are known.

## Reproduce one trace

From this directory run `make both`. Each input uses the normal batch format with a profile, seed, electrical angle, per-unit load, ERPM and the detected parameters. These examples replay one 40 kHz low-side skateboard assembly with the fitted angle corrections. Use `lab` for phase shunts and its own fitted values.

```sh
job='skate new tone adc10 46110128 100.132 .35 100 1 .3 1.3333333333333333 0 0 .040394921 .0089548677 8.0322458e-6 9.0355078e-6 0 0 0 0 46110000 0 16'
printf '%s\n' "$job" | MOTOR_ERR=.5 DRAG=.006 TONE_BINS=1 ../../build/hfi_lab/native/lab_low tones 2>bins.csv
printf '%s\n' "$job" | awk '{$3="identify"; $7=$8=0; print}' | MOTOR_ERR=.5 DRAG=.006 ../../build/hfi_lab/native/lab_low tones
```

* `identify` records the cold start through the first position decision with no torque request. There is no taper. The FFT is zero-padded after subtracting the initial value. Amplitudes are the square root of integrated squared signal divided by **10 ms**, so a longer burst pays for all its energy.
* `tone` ramps to the requested torque current and speed after acquisition. Recording begins 135 ms after the acquisition allowance, well after the ramp, and lasts 8,192 half-periods. A periodic Hann window uses mean-square normalization of 3/8. The reported angle is absolute error at acquisition for a scan and RMS tracking error for a running carrier.
* `TONE_BINS=1` sends frequency in Hz and three one-sided **powers per bin** to standard error, through 24 kHz. Alternatively `TONE_RAW=1` sends the sample time, d and q currents, torque and normalized squared linkage. Use one job per invocation for these streams.
* `failed` marks an unresolved estimate, controller or plant abort, or incomplete recording. Always report angle failures separately. A reversed pole can produce a plausible spectrum.

## Read the numbers

The `i`, `t` and `p` columns use A, N·m and dimensionless linkage squared. For current add d and q **powers** before taking the square root. `bass` covers 20–500 Hz, `band` 500 Hz–16 kHz, `upper` 16–19 kHz and `carrier` 19–23 kHz. Each excludes its upper endpoint. Report higher bands as well, since some people hear the upper tones.

`line` is the largest RMS in any sliding 25 Hz interval inside `band`, widened to 250 Hz for the short scan. Widths round to the nearest whole number of bins. `freq` is the interval center. `width` is the effective width in Hz, Δf (ΣP)²/ΣP². A broad spectrum distributes the same energy across more bins. Compare levels with 20 log₁₀(new/old) and keep the total in view. Spreading a tone can reduce its peak with almost no change to overall excitation.

[tones.c](tones.c) integrates the quadratic through each solver step's endpoints and midpoint, splitting each output bin at PWM edges and dead intervals. This avoids folding fast edges into quiet torque bands. Sixteen output samples per half-period are averaged before the FFT. The lab checks analytical ramps, squared signals, unit RMS, channel summation, transient energy and rejection of an out-of-band line. Changing 16 to 32 samples shifted main-band and peak amplitudes by under 0.02 dB on 48 phase and low-side cases across seven models. Refining the motor solver itself changed peak current by under 0.03 dB and peak torque by up to 1.25 dB on the same cases. These are numerical sensitivity checks. Electrical differences in dB do not predict a change in dB SPL.

## Read the weighted columns

For each signal, `_a` measures RMS over 500 Hz to 20 kHz after applying the [IEC 61672 A response](https://ansyshelp.ansys.com/public/Views/Secured/corp/v251/en/pdf/Ansys_Sound_Analysis_and_Specification_Users_Guide.pdf#page=185) normalized to 1 kHz. Multiply the power of each bin by the **square** of the amplitude response. The lower cutoff keeps the normal drive fundamental out of a low-speed test. The upper cutoff counts tones that move above 16 kHz.

* `_a_line` and `_a_freq` give the strongest weighted interval and its center frequency, with the same 25 or 250 Hz width as `line`.
* `_a_erb` gives the strongest weighted band with a width of one [equivalent rectangular bandwidth](https://ltfat.org/doc/auditory/audfiltbw.html), 24.7 × (1 + 0.00437 f) Hz at center frequency f in Hz. It catches groups of sidebands that might evade a narrow interval.

Compare runs with 20 log10(new RMS / baseline RMS). Report tracking failures before pairing the successful rows. The dB differences describe electrical or torque signals. Converting them into sound pressure or perceived loudness would require a motor, mounting and acoustic measurement.

## Short acquisition

Swapping the two excursions of a diameter leaves its endpoint, even harmonics and number of samples unchanged in the memoryless limit. Dynamic effects still matter. Each pair of identical bytes in `0x4d4d7e7e` preserves opposite directions eight samples apart. The mask distributes the largest Fourier components of the two rotating scan sequences across frequencies. Only the shortest phase and V0 sweeps use the change. They also use 92% of the original voltage to limit the extra peak that can occur when successive excursions approach the same pole. Longer voltage-limited sweeps, calibration and the already coded slot scan keep their ordering and level.

The original sweep can still be replayed from the saved MK3 calibration logs. A reordered sweep requires new currents. The adapter test uses the switching model for a complete calibration and keeps the measured samples for the original commissioning order. The geared capture follows the same convention.

On 317 stationary assembly replays per layout, the new order and voltage changed 245 low-side and 226 phase sweeps. Mean paired changes in the strongest 250 Hz current band were −6.89 and −7.12 dB on those sweeps. Integrated main-band current changed by −0.74 and −0.76 dB. The strongest torque band changed by −6.11 and −5.78 dB. Neither peak current nor time to decision increased on those 634 replays.

Over 2,536 startup positions per layout, including rolling starts, all decisions were within 15 electrical degrees. Mean absolute error was 1.28° low-side and 1.31° phase. The worst was 13.70°. Doubling the voltage cut to 16% pushed one result over 15°. Separate stationary negative controls use an explicitly forced calibration profile on motors with no magnetic pole response. The regression cases in [checks.c](checks.c) target false motion, a weak apparent pole with no saliency and a spurious third harmonic. The latter requires the two pole components to agree with magnetic reciprocity as well as having the correct sign.

## Running carrier

The code changes pulse order in normal tracking. Synchronous calibration retains its regular excitation. A pseudorandom generator in each motor's existing state makes tests reproducible. No new settings are needed.

* **Axis with V0 samples and Axis Six on either layout.** Pick the sign of the first ripple peak of a pair, then invert it for the second. Call the signed voltage vector for peak \(n\) \(a_n\). The two half-period commands are \(a_n-0.85a_{n-1}\) and \(-0.15a_n\). With sufficient headroom, their accumulated volt-seconds leave exactly the intended state for the next step. An opposite pair gives the midpoint used by the current PI. A repeated sign holds that midpoint for at most one tick. The angle loop uses the mean spacing of opposite edges, 4/3 control periods. The nominal amplitude is 85% of the former one.
* **Axis with phase shunts.** Reverse the sign after three to six control periods. Leave a transition half-step blank to exchange the V0 and V7 peaks. Only difference opposite observations at the same position within a group. Amplitude is 82% of the former value.
* **Rotating and Slots.** Perturb the next vertex of the seven-point carrier by one position in either direction every other control period. Fit both sequences to the applied voltage. Nonuniform coverage couples the two coefficients, so remove the cross term and reject groups with little angular diversity. In complex notation, the normalized off-diagonal entry is \(h=\sum v^2/\sum|v|^2\). The normalized determinant \(1-|h|^2\) must exceed 0.05.
* **Echo.** Change sign only between complete four-step contrasts. This preserves the zero-sum excitation and the relationship between the pulse and its relaxation.
* **Curvature.** The running sequence was already randomized. The change here is confined to the pauses at idle.

### Paired replay

The [frozen fixture](data/tones.txt) contains 22 commissioning results per shunt layout with four independent starts each. It covers 12 models, including a QS138 90H. Most use 30 and 40 kHz. Brusa and Baldor use 16 and 8 kHz. To compare against the previous carrier, build revision `6319da54` separately and supply the absolute path of its host binary directory as `OLD`. Run from this directory.

```sh
make both
for side in lo ph
do
    exe=lab
    if [ "$side" = lo ]; then exe=lab_low; fi
    awk -v side="$side" -f tones.awk data/tones.txt > "$side.in"
    for dir in "$OLD" ../../build/hfi_lab/native
    do
        env -i PATH="$PATH" MOTOR_ERR=.5 DRAG=.006 "$dir/$exe" tones < "$side.in" > "$dir/tones-$side.csv"
    done
    awk -v side="$side" -v match_voltage=1 -f tones.awk data/tones.txt |
        env -i PATH="$PATH" MOTOR_ERR=.5 DRAG=.006 "$OLD/$exe" tones > "$OLD/matched-$side.csv"
done
```

The table shows mean paired changes in the strongest 25 Hz current interval during **loaded** tracking. Each setup runs at 35% current and 100 ERPM, 60% at standstill and 7% at 80 ERPM. The fourth, idle case is excluded from this table. Mode selection can differ across shunt layouts.

| Mode | V0 trials | Phase trials | V0 change (dB) | Phase change (dB) |
| --- | ---: | ---: | ---: | ---: |
| Axis | 24 | 30 | −19.9 | −14.9 |
| Rotating | 6 | 6 | −16.9 | −16.9 |
| Curvature | 6 | 6 | +0.1 | +0.1 |
| Slots | 6 | 6 | −2.1 | −4.1 |
| Echo | 6 | 6 | −14.8 | −14.8 |
| Axis Six | 18 | 12 | −19.7 | −20.7 |

With the old pulse voltage reduced to match the new Axis amplitude, the strongest current interval still fell by 18.9 dB on V0 and 13.2 dB on phase shunts. Integrated 500 Hz–16 kHz current changed by −0.2 and +0.2 dB respectively. Idle Axis current lines fell by 13.7 and 12.5 dB against the original voltage.

All 176 replays passed on both revisions. Worst tracking RMS rose from 7.07° to 9.52°. There are tradeoffs. The loaded V0 Axis torque band grew by 0.9 dB on average. On the weak magnet model at 60% current and 40 kHz the strongest torque interval grew from 0.90 to 3.05 mN·m, even as the strongest current interval fell from 7.27 to 0.68 A. These metrics cannot establish acoustic loudness or comfort on a particular installation.
