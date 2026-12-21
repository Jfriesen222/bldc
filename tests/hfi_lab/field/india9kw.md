# Unidentified 9 kW motor (`india9kw`)

The supplied VESC `MCConfiguration` v4 has empty brand and model fields. The description “9 kW, from India” is external to the file. Neither the rotor design nor a continuous rating is known. Source XML SHA-256 is `52fdfa09368a8dcf21bb99520479ac48d275cc75e0a8b6f199b4561b2a49da1a`.

## Configured values

* The [plant entry](../cases.c) uses 4.6 mΩ per phase, 17.372 mWb peak PM linkage and five pole pairs (10 poles, encoder ratio 5). The small-signal torque constant is 1.5 × 5 × 0.017372 = 0.13029 N·m per peak q-axis amp.
* Mean inductance is 69.12 µH and Lq−Ld is 20.06 µH, giving controller axes 59.09 and 79.15 µH. Assuming [standard detection](../../../motor/mcpwm_foc.c), divide both by 0.9 for nominal plant axes 65.656 and 87.944 µH. A saved configuration cannot establish the test conditions or rule out manual edits.
* The file selects encoder feedback and 30 kHz zero-vector events. Its gains agree with these constants at Kp/L = Ki/R = 10,000 s⁻¹. The lab uses its own controller settings for HFI. It does not replay the file’s current gains, MTPA, 200 A field weakening or protection logic.

## Simulation assumptions

The [five-pair Sting scenario](README.md) supplies the magnetic coefficients and 0.0037 kg·m² free rotor inertia. It has comparable phase resistance. Saturation, slotting, magnet harmonics and the 90 µs rotor lag are assumptions. The configured 14.03 gear ratio and 0.46 m wheel diameter give no vehicle mass or reflected inertia. The model omits the drivetrain.

Assume 72 V within the 18–94 V input limits and 0.40293 A/count on a 12-bit ADC (3.3 V at 2 mV/A). The XML’s three-cell battery field conflicts with the input range. The +500 A motor limit sets the reference current. At 500 A the nominal copper loss alone would be 1,725 W. The [400 W wizard scenario](../RANGE.md) gives 240.77 A and 300.96 A at +25%. Symmetric lab commands can exceed the configured −150 A braking limit. The lab does not enforce the +150/−120 A input limits or 650 A absolute trip point.

The separate [commissioned test](../commissioned.mk) measures resistance again. The generic bridge adds 1.8 mΩ, and switching errors also affect that measurement. At 30 kHz the three simulated assemblies per layout returned 7.679–7.684 mΩ before correction, giving wizard limits of 186.29–186.35 A. The XML’s 0.12 µs voltage compensation does not specify the hardware dead time.

## Replay

From `tests/hfi_lab`, use a fresh absolute build directory per variant.

```sh
base="$PWD/../../build/hfi_lab/india9kw"
sh field/india9kw.sh "$base/nominal"
CC='cc -DFIELD_IRON=.25' sh field/india9kw.sh "$base/weak"
CC='cc -DFIELD_IRON=1.5' sh field/india9kw.sh "$base/strong"
CC='cc -DFIELD_CROSS=0' sh field/india9kw.sh "$base/no-cross"
```

[The replay](india9kw.sh) checks both shunt layouts and writes results under each build’s `india9kw/`. With the e68526d2 controller, a 230 A request at 3,000 mechanical rpm with ideal encoder feedback produced 28.915 and 28.900 N·m (9.084 and 9.079 kW converted) for phase and low-side shunts. This imposed-speed check excludes shaft losses and thermal limits.

The 30 kHz HFI margin plan uses a 10 kHz inductance probe. At its last duty step the mean current increment reached 18.65–18.70 A, below the 46.13 A target. Six assemblies per layout recovered 69.745–70.045 µH mean and 19.595–21.370 µH gap. All commissioned. Only the 75.24 A holds passed, 6/48 starts per layout.

The peak instantaneous axis displacement at 150.48 A was 4.9°, 55.1° and 68.9° for iron multipliers of 0.25, 1 and 1.5. Setting the multiplier to zero blocked all 96 starts at calibration. Halving or doubling inertia (`J=.5` or `J=2`) preserved the nominal pass counts. Changing only the mixed cubic coefficient B from 0.055 to zero in a separate build gave 65/96 passes. The XML cannot constrain this coefficient. These are sensitivity tests, with no physical HFI measurements.

## Cross-saturation in the full commissioning sequence

Holding the XML values and board seeds fixed, vary only the mixed cubic term in the magnetic energy. A zero multiplier removes that term while retaining the d-axis saturation and fourth-order terms. All six calibrations on each curve succeeded. A successful calibration alone is a poor predictor of loaded HFI performance here.

| Multiplier | Half wizard current, passes / 42 | Wizard current, passes / 42 | Lost tracks at wizard current |
|---|---:|---:|---:|
| 0 | 42 | 40 | 0 |
| 0.25 | 42 | 26 | 9 |
| 0.5 | 42 | 23 | 11 |
| 0.75 | 42 | 24 | 5 |
| 1 | 41 | 24 | 2 |
| 1.25 | 41 | 24 | 0 |
| 1.5 | 41 | 24 | 0 |

The independent speed test of the fitted flux observer passed 72/72 on each curve. It starts near the correct angle and does not exercise the low-speed HFI handover. No measurements constrain the multiplier for this motor. In particular, zero losses of lock at 1.5 still leave 18 drives outside the accuracy or current limits.

For an exact replay from `tests/hfi_lab`, build each variant in a separate directory. Generate the whole plan before filtering to keep the board numbers and starting angles fixed.

```sh
for cross in 0 .25 .5 .75 1 1.25 1.5; do
    for low in 0 1; do
        d="$PWD/../../build/hfi_lab/cross-$cross-$low"
        run_cross() {
            make CC="cc -DFIELD_CROSS=$cross" ZV=30000 LOW="$low" BUILD="$d" "$@"
        }
        run_cross "$d/lab" "$d/sensorless"
        "$d/lab" limits >"$d/observer-limits.csv"
        awk -v fixed=30000 -f sensorless.awk "$d/observer-limits.csv" | grep '^india9kw ' >"$d/observer.plan"
        run_cross LEVELS="wizard half plus25 margin" OBS_METHODS="encoder fitted stock matched" commissioned-layout observer-layout
    done
done
```
