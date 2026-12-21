# QSJ165A-60 V3

`qsj165` represents a 72 V geared, inner-rotor IPM motor. Its electrical inputs come from a supplied VESC configuration. The saturation curves are estimates. **Identical configured inductances can give very different startup results.** At 50 A one magnetic model accepted every calibration and another refused them all.

## Identification and evidence

* The supplied name “QSJ165Av3”, ten poles and 2.37 reduction agree with the [QSJ165A-60 V3 listing](https://www.cnqsmotor.com/product/qs-12-kw-motor-qsj165a-60-v3-max-20000w-qs-165-motor-with-gearbox/). The [specification](https://ae01.alicdn.com/kf/S7c2a4c495c894033af5c2fe1a6c4ee2d0.jpg) gives 60 mm magnets, five pole pairs, 72 V, 2,280 rated and 3,165 maximum output rpm, 170 N·m peak output torque, air cooling and 750 mm, 35 mm² phase leads. The 15–15.5 kg mass includes the housing and gearbox.
* QS lists 12 kW rated and 20 kW maximum. Its [drawing](https://ae01.alicdn.com/kf/S2debc4fa4232453da9b47816aa218d77H.jpg) says QSJ165A-60-10KW and shows 240 mm overall length, a 91.5 mm finned section and 19.8/15.9 mm spline diameters. The [catalogue, page 16](https://ae-pic-a1.aliexpress-media.com/kf/S68b5c8c63cb145b298ebe6df91e16535o.pdf#page=16) lists 10/16 kW with the same speeds. A [10 kW V3 listing](https://www.qsmotor.com/product/10kw-165-v3-mid-drive-motor-for-dirt-bike-motorcycle-go-kart-atv-small-vehicle-etc/) gives V magnets, a 187 × 242 mm envelope, 19 and 45 teeth and 1,900–2,500 output rpm. Winding revisions and duty conditions remain unresolved.
* The [QS dynamometer report](https://ae01.alicdn.com/kf/Sc1e59925fda9427a93ad2a67f58eabaeY.png) attached to the exact listing identifies the motor only as “165”. At 403.51 Hz and 2,044.6 output rpm the implied ratio is 60 × 403.51 / (5 × 2044.6) = 2.36825. This independently supports 45/19. The reported 70.07 N·m corresponds to about 15 kW. Its DC test limit of 240 A comes from the listing.

## Configuration and operating points

The supplied `MCConfiguration` v4 has empty motor brand and model fields. XML SHA-256 is `251654d1ad2f114f20918b01fcc357c3eea53d23410f858ca8ee16e758046c06`. These are configured values, with no record of test temperature, wiring, detection procedure or manual edits.

* Use 1.7 mΩ per phase, 14.879 mWb peak PM linkage and 30 kHz zero-vector rate. The [FOC convention](../../../motor/foc_math.c) gives Ld/Lq = 19.5 ∓ 9.01/2 = 14.995/24.005 µH. Assuming [standard detection](../../../motor/mcpwm_foc.c), undo the 0.9 multiplier on both axes for 16.661/26.672 µH nominal DC tangents. [New detection](../detect.c) runs through the switched bridge and the frequency-dependent motor. A 10 kHz wizard probe at 12 angles on each shunt layout returned mean axes of 15.278/24.259 µH. Finite pulse width, saturation, losses and sampling affect this estimate.
* The file selects ordinary sensorless control. Use the ten-pole field and QS data over the unused encoder ratio of seven. The 72 V bus is within the configured 20–112 V input window. The three-cell metadata conflicts with that window. The lab uses its own PI, dead time and HFI settings. The synthetic 12-bit ADC starts at 0.252 A/count and the wizard can widen its range.
* Use a symmetric 50 A base limit within the configured +50/−60 A motor limits. The 400 W wizard scenario gives 396.06 A peak and the +25% sweep gives 495.07 A. These stress tests exceed the configured drive range. The lab does not enforce the XML's +250/−200 A battery limits, 500 A absolute trip, thermal limits or field-weakening settings.

At small current, 1.5 × 5 × 0.014879 = 0.11159 N·m per peak q-axis amp. Ideal linear SVM gives 74.11 rotor rpm/V, or 2,253 output rpm at 72 V. Even 2,280 output rpm is slightly above that ideal limit. Higher speeds require different voltage, flux or modulation assumptions.

## Magnetic and mechanical assumptions

The [plant](../plant.c) transfers the shape of three [QS138 90H finite-element energy maps](../QS138.md). Their 12 slots and V magnets supply plausible spatial harmonics and cross saturation. The 165's turns, winding connection, slot count, rotor dimensions and steel curve remain unknown. Use the [reported 165 mm stator](https://faste.com.au/qs165-motor/) and assume 60 mm active length. Relative to the modelled 115 × 90 mm donor, the active volume factor is V = (165/115)² × 60/90 = 1.3724.

For each donor, average its no-current d linkage ψ₀ and differential inductances Ld₀ and Lq₀ over one slot period. Set d = √(Ld₀/(V Ld)) and q = √(Lq₀/(V Lq)). The energy as a function of rotor-frame linkage and electrical angle is

    H(λd, λq, θ) = V H₀(ψ₀ + d (λd − ψ), q λq, θ).

The chain rule scales the two currents by Vd and Vq and the explicit angle derivative by V. Torque uses the transformed currents and actual linkage. The source map's validity checks still apply. The [two passive relaxation modes](../relaxation.c) come from a different QS138 winding. Their transfer and the volume scaling are hypotheses. No HFI result entered the transformation.

| `QSJ165_MAP` | Donor | Peak cogging N·m | Mean Ldd / Lqq / Ldq at 400 A, µH | Mean rotor torque at 400 A, N·m |
|---|---|---:|---:|---:|
| `nominal` | `qs138_90` | 0.056 | 12.95 / 16.27 / −1.75 | 43.81 |
| `bias` | `qs138_90_bias` | 0.186 | 14.09 / 19.87 / −3.19 | 42.59 |
| `light` | `qs138_90_light` | 0.053 | 13.99 / 15.93 / −0.55 | 44.69 |

The [gearbox](../gearbox.h) transmits both torque signs. A 48 mm radius, 60 mm long cylinder at 7,400 kg/m³ gives 0.00370 kg·m². Assume 0.0038 including shaft and pinion and another 0.0005/(45/19)² kg·m² for the reflected output. Assume 0.003 rad half-backlash and 3,200 N·m/rad stiffness on the input shaft. At 5,400 motor rpm the hypothesized 0.30 N·m breakaway, 70% sliding friction and combined 0.001 N·m·s/rad viscous drag give 0.775 N·m. This uses the configured 7 A no-load current as a rough q-axis scale. Its actual speed and current convention are unknown. The shaft and launch cases use a motor-side dynamometer without a vehicle.

[The dynamometer check](verify.c) interprets the QS row as 46.582 V line-to-line RMS and 202.49 A line RMS. Their product times √3 and the 0.9807 power factor reproduces 16.02 kW AC input. At fixed current magnitude the check solves for the negative d component matching fundamental voltage. The nominal map gives −94.94/270.17 A d/q and 73.19 N·m after reduction and estimated drag, 4.5% above the reported 70.07.

The check then applies a balanced sinusoidal voltage at that load angle and imposed speed for 48 electrical cycles. During the final eight cycles it averages 202.50 A RMS, 0.9941 power factor, 16.24 kW input and 73.19 N·m estimated output. The calculation uses the measured current to infer the load angle, so the current match is a consistency check. It omits additional iron, PWM and load-dependent gearbox losses. A separate abrupt entry to that speed with zero initial bridge voltage left the map before scoring. Neither calculation validates high-speed startup or HFI performance on hardware.

## Reproduction

From the repository root run

```sh
make -C tests/hfi_lab -j2 qsj165-verify
make -C tests/hfi_lab -j2 qsj165
```

The first target checks the configured values, full DC tensor at 360 angles, forward and reverse torque through 400 A, energy and angular momentum during gear contact and inductance recovery on both shunt layouts. The second also runs the [paired plan](../study.awk) at 30 kHz with six assemblies per layout. Each assembly gets a fresh detection, a free-shaft calibration and eight independent starts. Results go to `build/hfi_lab/native/qsj165`. A pass requires no refusal or abort, RMS angle error at most 15 electrical degrees and peak current at most 120% of the command limit.

| Magnetic assumption | Limit | Phase, new / V4 | Low-side, new / V4 |
|---|---:|---:|---:|
| Nominal | 50 A | 47 / 45 | 48 / 45 |
| Stronger bias | 50 A | 48 / 48 | 48 / 48 |
| Lighter bias | 50 A | 0 / 25 | 0 / 25 |
| Nominal | 396 A | 48 / 48 | 48 / 47 |
| Stronger bias | 396 A | 48 / 41 | 48 / 42 |
| Lighter bias | 396 A | 48 / 31 | 48 / 31 |

Each entry counts passes out of 48 on the `e68526d2` controller. The nominal phase-shunt crawl at seed 38403013 aborted during acquisition. With light bias at 50 A every calibration returned `HFI_CAL_AMBIGUOUS`, blocking all starts. V4 uses the detected axes and default carrier without separate tuning. Changing to the wizard also changes probe timing, loop gains and ADC range. The paired results cannot isolate the effect of current alone.

Repeating the nominal plan with finer integration (`SUB=4 SLICES=16`) gave the same counts for both layouts and limits. Repeating with `J=.65` or `J=1.5` to vary rotor inertia changed the nominal 50 A phase-shunt result from 47 to 48 passes for the new controller. To reproduce the inertia check after the targets above, run from `tests/hfi_lab`

```sh
b=../../build/hfi_lab/native
for scale in .65 1.5; do
    env -i PATH="$PATH" J="$scale" "$b/lab" study <"$b/qsj165/study.plan" >"$b/qsj165/inertia-$scale.csv"
    awk -v count=48 -v stock=v4 -f summary.awk "$b/qsj165/inertia-$scale.csv"
done
```

## Isolating the current limit

The light-bias case was run again with the same wizard probe and current-loop settings. Varying only the simulated limit from 50 to 300 A kept the detected axes identical on every assembly. The 396 A point widens the ADC range as well. These are simulation scenarios. Several exceed the XML limits.

| Limit in A | Phase passes / 48 | Low-side passes / 48 |
|---|---:|---:|
| 50, 75, 100, 150, 160 | 0 | 0 |
| 175 | 4 | 10 |
| 190 | 25 | 32 |
| 200 | 43 | 48 |
| 225, 250, 275, 300, 396 | 48 | 48 |

An ambiguous calibration blocks all eight starts on that assembly. The transition depends on the assumed magnet bias and inverter. It cannot define a recommended motor current. To repeat after `make qsj165`, run from `tests/hfi_lab`

```sh
b=../../build/hfi_lab/native
for amps in 50 75 100 150 160 175 190 200 225 250 275 300 396; do
    scale=$(awk -v a="$amps" 'BEGIN {printf "%.10f",a / sqrt(400/1.5/.0017)}')
    for exe in lab lab_low; do
        file="$b/qsj165/light-$exe-$amps.csv"
        env -i PATH="$PATH" WIZARD="$scale" QSJ165_MAP=light "$b/$exe" margin <"$b/qsj165/study.plan" >"$file"
        awk -F, 'NR>1 {p+=$32} END {print FILENAME,p,NR-1}' "$file"
    done
done
```
