# SuperFlux Mk1 wheel

`superflux` is a simulated 30-pole external rotor with a tyre and no rider.
`superflux_dc` removes eddy currents from the same magnetic model. Both use
a 74 V bus, 100 A peak phase command limit, 0.16117 A/ADC count, and
30 kHz zero-vector events by default. These are test conditions.
The Mk1 reference does not apply to the later HT and HS variants.

## Evidence and fit

* [Mk1 community survey](https://pev.dev/t/superflux-mk1-reference-motor-setup-values/998)
  gives wizard detections. Use the detected 29.75 mΩ phase R directly.
  Custom rider settings include deliberate resistance increases. Sample size,
  PWM settings, motor temperature and angle distribution are unknown.
* [Float Hub table](https://pev.dev/t/float-hub-documentation/2406) identifies
  30 poles and a separate Mk1 entry. Its ranges are configuration guidance.
* [Fungineers](https://fungineers.us/products/superflux) lists a 115 × 90 mm
  stator and describes HS as having the original Mk1 speed constant. The
  page covers a later revision, so both dimensions are transferred estimates.
  The [HS/HT teardown](https://pev.dev/t/superflux-hs-ht-hall-sensor-swap-guide/2792)
  shows a concentrated winding and straight slots. The
  [first photo](https://pev.dev/uploads/default/original/2X/0/016a48d1ebf976aa4c39ddbeb84b1dd3b3375a5d.jpeg)
  has about 780 pixels of stator width and about 102 pixels between slots
  at the near side. Allowing a roughly 12% perspective enlargement there
  suggests 27 slots. The count, coil connection and all internal dimensions
  remain hypotheses for Mk1.
* An [early freespin test](https://pev.dev/t/superflux-testing-review/199)
  reported 35 mph at 74 V. At the computed 24.07 mWb and 15 pole pairs,
  balanced sinusoidal back EMF gives 15.27 mechanical rpm per DC volt
  at full linear SVPWM and 0.542 N·m per peak q amp near zero. Assuming
  95% utilization and an 11-inch tyre gives 35.1 mph. This is a scale
  check with unknown actual diameter, voltage utilization and drag.
* [A complete wheel](https://pev.dev/t/superflux-weight-comparison/241)
  weighed 9.67 kg with Enduro, sealant and protectors. The stator and
  axle are stationary. The model assumes 2.5 kg of rotating motor parts
  at 66 mm effective radius and 1.6 kg of tyre assembly at 123 mm.
  The resulting 0.035 kg·m² is varied ±30%. The estimated active annuli
  alone give about 0.57 kg of magnets and 1.25 kg of steel.

## Magnetic construction

The static and incremental field methods follow [the lab model](../MODEL.md).
One periodic 120° mechanical sector has nine teeth and ten surface poles.
Each tooth is wound with five series turns, both sides assigned to half
slots. The nearest 60° electrical phase belt sets polarity. Three repeated
sectors give nine coils per phase in assumed wye. At 210 mm mean turn
length, 28 mΩ winding plus 1.75 mΩ leads and 17.24 nΩ·m copper imply
5.82 mm² per turn, about 49% copper in a 118.36 mm² slot. End leakage
is 4 µH per phase. Neither winding topology nor fill is identifiable
from balanced terminal measurements alone.

The 57.5 mm stator radius encloses a 36–41 mm yoke, 3.6 mm teeth,
0.8 mm lips and 0.9 mm flares. Slot mouths widen from 1.34 mm at the
surface to 1.6 mm. Across a 0.82 mm radial gap are 2.55 mm magnets
of 1.20 T remanence and 1.055 relative permeability, parallel magnetization
per pole, 8/9 coverage, and a 4.5 mm solid return ring. Both irons use
the QS138 nonlinear steel curve. The stack factor is 95%. Skew, hysteresis,
end effects other than leakage, temperature dynamics, eccentricity and
iron grade differences are omitted. Dimensions were selected against
mean linkage and wizard L and q−d using no-load field sweeps, before
commissioning or tracking tests. No estimator parameter was fitted.

The 720 circumferential divisions per sector place each 2.5° electrical
advance on a mesh node. The 61,920 unknowns include axial vector potential
with periodic seam and zero inner/outer boundary. The 27/30 combination
has 270 cogging periods per revolution, or 18 per electrical revolution.
The lab's 60° electrical period accommodates three such periods and winding
harmonics. The solver constrains both flux linkages and tabulates one
energy at 13 angles × 24 × 25 knots. The QS138 packer reflects and filters
these values to the periodic cubic spline used for current and torque.

For each of 245 bias points the AC solver uses the nonlinear tangent,
0.35 mm laminations at 3 MS/m, an isolated 0.67 MS/m conductor per
magnet and a 5.8 MS/m ring. It solves 14 nonzero frequencies from 100 Hz
to 1.8 MHz plus DC. The eight passive modes use the existing lab fit.
The assumed material properties have no Mk1 impedance sweep to constrain
them. High-frequency rolloff and polarity at load are predictions.

## Checks

The angularly averaged zero-current differential tensor over six independent
orientations is below. Values are from the complex field solve. For each
axis the quoted excess resistance is −2πf Im(L), excluding copper.
The VESC detection routine instead uses switched pulses and a 0.9 factor,
so a single-frequency LCR reading is only a cross-check.

| Frequency | Real Ld / Lq, µH | Added Rd / Rq, Ω |
|---|---|---|
| DC | 100.99 / 134.44 | 0 / 0 |
| 3.75 kHz | 98.21 / 131.29 | 0.102 / 0.120 |
| 7.5 kHz | 96.41 / 129.08 | 0.320 / 0.371 |
| 15 kHz | 93.13 / 125.14 | 0.947 / 1.076 |
| 30 kHz | 88.18 / 119.18 | 2.563 / 2.821 |
| 60 kHz | 81.65 / 111.63 | 6.693 / 6.884 |

At 15 kHz a separate seven-angle sweep over tip thickness 0.7/0.8/0.9 mm
and sheet thickness 0.20/0.35/0.50 mm gave 101.5–116.2 µH mean L and
28.9–38.5 µH mean q−d. The center case gave 108.4 and 32.5 µH.
These are sensitivity examples and have no probabilistic interpretation.

A finer, 129,600-unknown current-driven field calculation gives mean
no-load d linkage 24.11 mWb over 16 angles. At 100 A q and zero d, mean
Maxwell-stress torque was 50.02 N·m, down from the linear extrapolation of
54.2 N·m. The corresponding mean static differential tensor was
112.25 / 135.95 / −33.16 µH (dd / qq / dq). This illustrates the angle
shift under load. Only the low-current parameters are measured targets.

### Numerical errors

Across 176 current-driven checks, feeding the finer solution's flux to
the packed model produced 0.428 A vector-current RMS error and
0.073 N·m RMS error against Maxwell stress. Differential dd/qq/dq errors
were 1.155/0.504/0.534 µH RMS. These include mesh differences. Over
36 held-out bias/angle combinations, relative Frobenius RMS error of the
full complex inductance tensor was 0.85%, 0.92% and 1.06% at 7.5, 15
and 30 kHz respectively. The 15 kHz real q−d error was 1.03 µH RMS.

For a more sensitive check, compare the d-current sum after opposite
±0.5 mWb static flux excursions minus twice the center current. Across
16 angles the independent solve gave RMS 231/37 mA for d/q excursions
at zero current and 279/58 mA at 70 A q. The reduced model missed
38/8 and 38/6 mA RMS respectively. It agreed on sign for all 64 cases.
This leaves material uncertainty and nonlinear transient effects
unvalidated. The host physics checks for both layouts passed, including
energy, reciprocity, positive stiffness and dynamic response.

### Detection

The target is the survey's detected mean and its observed range.
The simulation sweep starts the free shaft at 24 evenly spaced angles
over a 60° electrical period in `adc5`. L and q−d use the simulator's
actual HFI injection and FFT estimator. R is an input. The d linkage
is the independent finer static result, also fitted to the survey.
The host detector does not measure R or perform a spinning flux test.

| Quantity | Survey | Phase | Three low-side |
|---|---|---|---|
| R, mΩ | 29.75 (27.46–32.77) | 29.75 | 29.75 |
| L, µH | 108.96 (106.97–113.22) | 108.138 (105.359–111.692) | 108.142 (105.359–111.676) |
| q−d, µH | 32.63 (28.14–38.23) | 31.766 (21.973–45.801) | 31.770 (21.973–45.774) |
| PM, mWb | 24.09 (23.62–24.71) | 24.11 | 24.11 |

**The spread is a limitation.** On each layout 16/24 L values and
only 8/24 q−d values fall inside the published ranges. The pulse scan
reached its last duty step with 3.99–4.24 A mean response, well short
of its nominal current goal. Do not interpret the fitted means as a
validation of this motor's orientation dependence or polarity signal.

## Blind operation

Six simulated assemblies per layout each undergo fresh free-shaft
detection and commissioning, then eight cold starts. The fixed lab
plan covers hold, step, reversal, crawl, launch, roll, loaded shaft
and immediate torque. It uses both directions, up to 100 A and 445
electrical rpm, three gain/noise settings, half-scale configuration
errors (`MOTOR_ERR=.5`) and 0.325 N·m dry friction (`DRAG=.006`).
The nominal scenario uses 30 kHz events. The 40 kHz lab plan also
changes seeds and angles. The 25 kHz run reuses the nominal jobs.
A pass requires commissioning, no abort, ≤15° electrical RMS and
≤120 A peak. The V4 reference uses the same inductance measurements
and default carrier without motor-specific optimization.

Nominal 30 kHz commissioning accepted all six assemblies per layout.
An independent replay of detection and calibration with the same hardware
and noise seeds confirmed the coefficients and modes. Five selected Axis
Six and one Axis on each layout. Elapsed time was 2.81–4.16 simulated
seconds, with no domain exit. The nominal all-trial median / p90 RMS
was 1.93° / 5.55° for phase and 1.96° / 5.56° for low-side sensing.
The corresponding maximum currents were 103.1 A and 103.4 A.

| Test | Phase passes / 48 | Low-side passes / 48 | V4 phase / low-side passes |
|---|---:|---:|---:|
| 30 kHz | 48 | 48 | 11 / 8 |
| 25 kHz | 48 | 47 | 11 / 10 |
| 40 kHz | 48 | 48 | 10 / 10 |
| 30 kHz, 0.70 × J | 48 | 48 | 11 / 6 |
| 30 kHz, 1.30 × J | 48 | 48 | 11 / 8 |
| 30 kHz, static magnetics | 48 | 46 | 5 / 6 |

There were no calibration refusals or aborts. All three new-method
failures were full-command low-side holds in Axis mode.

* At 25 kHz, bench seed 38413010 (86.568° initial electrical angle) gave
  15.183° RMS. Direct replay showed −1.34° initial error, 16.88° peak,
  tracking status and no domain exit. The same job at 30 kHz selected
  Axis Six and gave 3.80° RMS.
* Removing eddy currents gave 16.743° RMS on adc10 seed 38412110 and
  15.048° on bench seed 38413010. This control also changes the
  detected inductances and calibration result.

These trials reuse one fitted geometry. No physical Mk1, dynamometer,
balancing loop, rider load or production inverter was tested.

## Reproduction

From `tests/hfi_lab`, with `b` an absolute build path, run the following.
Only the last pair of targets needs macOS Accelerate and the shared hub
AC solver (`qs205/ac.h`, or pass `SUPERFLUX_AC_DIR` for its directory).

```sh
b="$PWD/../../build/hfi_lab/superflux-native"
make -j2 BUILD="$b" both
"$b/lab" check
"$b/lab_low" check
make BUILD="$b" superflux
s="$b/superflux"
awk '{$4="0.83333333333333337"; print}' "$s/nominal.plan" >"$s/slow.plan"
for x in lab lab_low; do
    env -i PATH="$PATH" J=1 MOTOR_ERR=.5 DRAG=.006 "$b/$x" study \
        <"$s/slow.plan" >"$s/$x-slow.csv"
    awk -v count=48 -v stock=v4 -f summary.awk "$s/$x-slow.csv"
done
make -j2 BUILD="$b" superflux-maps superflux-verify
```

The map target compares regenerated coefficients byte-for-byte on the
generating toolchain. The verification target uses the checked-in maps
and fresh independent field points. Full field regeneration takes much
longer than running the native model.
