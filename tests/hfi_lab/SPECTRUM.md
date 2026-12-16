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

## Short acquisition

Swapping the two excursions of a diameter leaves its endpoint, even harmonics and number of samples unchanged in the memoryless limit. Dynamic effects still matter. Each pair of identical bytes in `0x4d4d7e7e` preserves opposite directions eight samples apart. The mask distributes the largest Fourier components of the two rotating scan sequences across frequencies. Only the shortest phase and V0 sweeps use the change. They also use 92% of the original voltage to limit the extra peak that can occur when successive excursions approach the same pole. Longer voltage-limited sweeps, calibration and the already coded slot scan keep their ordering and level.

The original sweep can still be replayed from the saved MK3 calibration logs. A reordered sweep requires new currents. The adapter test uses the switching model for a standalone scan and keeps the measured samples for the original commissioning order. The geared capture follows the same convention.

On 317 stationary assembly replays per layout, the new order and voltage changed 245 low-side and 226 phase sweeps. Mean paired changes in the strongest 250 Hz current band were −6.89 and −7.12 dB on those sweeps. Integrated main-band current changed by −0.74 and −0.76 dB. The strongest torque band changed by −6.11 and −5.78 dB. Neither peak current nor time to decision increased on those 634 replays.

Over 2,536 startup positions per layout, including rolling starts, all decisions were within 15 electrical degrees. Mean absolute error was 1.28° low-side and 1.31° phase. The worst was 13.70°. Doubling the voltage cut to 16% pushed one result over 15°. Separate stationary negative controls use an explicitly forced calibration profile on motors with no magnetic pole response. The regression cases in [checks.c](checks.c) target false motion, a weak apparent pole with no saliency and a spurious third harmonic. The latter requires the two pole components to agree with magnetic reciprocity as well as having the correct sign.
