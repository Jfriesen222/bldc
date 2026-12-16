# Bafang BBSHD mid-drive

Two 12-slot, 8-pole interior-magnet field models and four mechanical/electrical combinations test the stock V4 and experimental HFI controller. All operate on simulated three-shunt bridges. The motor has no Hall sensor input here. No rider commands, hardware, vehicle logs or per-motor estimator parameters are used. These are reconstruction hypotheses for the BBSHD family, not an identification of a particular serial number.

## Constraints

* [Justin Lemire-Elmore, Grin bench comparison, posts 4–5](https://endless-sphere.com/sphere/threads/2019-motor-simulator-mid-drives-and-other-updates.100461/) gives 3.27 crank rpm/V unloaded, 0.086 Ω winding resistance and eight embedded magnets 2.5 mm thick. Interpret that resistance as terminal-pair DC resistance, or 43 mΩ equivalent wye. With full linear SVPWM and 21.9 motor turns per chainring turn, 3.27 rpm/V implies 19.25 mWb phase-peak linkage. Modulation, waveform harmonics and drag can bias this conversion.
* A [VESC user report](https://endless-sphere.com/sphere/threads/bbshd-vesc-settings.125185/) gives about 44 mΩ, 260 µH and 19.5 mWb from the wizard. The recommended 17.5 mWb is an observer adjustment. [Phaserunner discussion](https://endless-sphere.com/sphere/threads/grin-phase-runner-ca3-and-bbshd.91775/page-2) corroborates four pairs and 21.9. The Endless Sphere material was available through indexed excerpts. No raw waveforms, test current, reference frequency, error bars or full dynamometer records were available for these values.
* The [Luna BBSHD Dire Wolf firmware preset](https://github.com/vedderb/bldc/blob/b14bf29fcb22cfb62d734576251ac67a03088ed3/hwconf/luna/bbshd/mcconf_luna_bbshd.h) sets 32.6 mΩ, 123.74 µH, a 30 µH difference and 20.798 mWb. Those are controller defaults with unknown measurement conditions. The alternate tests a lower-R, lower-L hypothesis. Neither geometry is forced to reproduce this much smaller saliency. In particular a 30 µH gap programmed for control is insufficient evidence for a 30 µH standstill incremental gap.
* [Teardown including exposed pinion, rotor and pedal pawls](https://erowbike.com/motors.html), [bare rotor and bearing dimensions](https://california-ebike.com/products/bafang-motor-rotor-for-bbshd), [stator](https://www.greenbikekit.com/bbshd-48v-1000w-motor-core-stator-winding-for-replacement.html), [rotor revisions](https://www.greenbikekit.com/bafang-bbshd-rotor.html) and [winding discussion, post 12](https://endless-sphere.com/sphere/threads/rewinding-bbshd-for-72v.107582/) support flat bars near the rotor OD, a slotted laminated core and a repeating ABC tooth winding. The visible magnet length across a pole is roughly 0.32 rotor diameters and the stack is roughly 0.85–0.92 diameters long. Estimates from oblique photos, including the bearing as a scale reference, are approximate. The semi-closed teeth, bridges and air pockets are especially uncertain. [Gearbox teardown](https://electricbike.com/forum/forum/knowledge-base/motors-and-kits/bbshd/36670-bbshd-teardown-maintenance-and-greasing) and [one-way bearing discussion](https://endless-sphere.com/sphere/threads/bbshd-nylon-gear-to-the-pinion-shaft.112427/) place the clutch in the nylon reduction gear. Pedal pawls are a separate freewheel.
* [Area 13's Foxbat test](https://area13ebikes.com/foxbatDyno/) reports 1.37 kW at 291 rpm and 38.04 lb·ft at 243 rpm on the first-gear dynamometer plot. These are downstream readings. Without the tested gearing, shaft speed conversion, efficiency and phase current they cannot identify motor torque per amp. The often quoted [160 rpm at 48 V](https://www.senopower.com/products/bafang-8fun-bbs01-bbs02-bbshd-mid-drive-central-motor-only) is a catalog cross-check only.

## Reconstruction

The following are assumed dimensions in mm, apart from the reported 2.5 mm magnet thickness. The 7-turn case jointly brackets geometry, winding and steel uncertainty. It is not an identified product revision.

| Quantity | bbshd | bbshd_7t |
| --- | ---: | ---: |
| Rotor OD × stack | 57 × 48 | 57 × 52 |
| Stator OD / heel radius | 94 / 41 | 94 / 41 |
| Tooth width, tip, mouth | 8.5, 1, 1.8 | 9, 0.8, 1.5 |
| Gap / outer corner bridge | 0.45 / 0.60 | 0.60 / 0.45 |
| Magnet width / remanence T | 18 / 1.24 | 18.4 / 1.35 |
| Sheet thickness | 0.35 | 0.50 |
| Effective series turns per tooth | 8 | 7 |
| Assumed strands per turn × diameter | 10 × 0.50 | 12 × 0.50 |
| End leakage µH | 8 | 6.125 |
| R per phase mΩ | 43 | 32.6 |
| Rotor and primary inertia kg·m² | 0.00036 | 0.00039 |

Four coils per phase at twice stack length plus 54 mm end turns per turn and 58 MS/m copper give 42.15 and 32.37 mΩ before leads. Bare copper occupies about 29% and 32% of gross slot area. The turn counts constrain flux and inductance, while strand bundles constrain DC resistance. Actual winding connection, wire gauge, lead resistance, lamination grade and permanent magnet temperature are unknown. The model assumes balanced equivalent wye and omits circulating delta current, axial leakage beyond lumped end turns, skew, the four inner rotor lightening holes and small fastener holes. Those holes can introduce harmonics excluded by the imposed symmetry.

The generator uses the [IPM solver](../qs138/ipm.cpp) with a periodic quarter cross-section, a 0.4 mm central reference radius, M-19 and 95% stacking factor. It resolves two oppositely magnetized bars and three teeth. A 60° electrical period follows from the 12/8 symmetry including polarity reversal. Each 13 × 24 × 25 fixed-linkage fit uses 10,512 free unknowns per solve. Quantities come from a single periodic energy, including cogging and load-dependent cross terms. The alternate 23,760-unknown current-driven mesh compares the fit to incremental inductance and central mid-gap Maxwell stress. All flux and torque here use phase-peak d/q normalization.

At each training bias the complex incremental solve uses isolated magnet conductivity 0.67 MS/m and 3 MS/m sheets on both rotor and stator. There is no solid conductive rim. The optional winding permeability follows [Meeker, equations 8, 9, 14 and 19](https://www.femm.info/dmeeker/pdf/FEMTEC2011_DCM.pdf#page=6) for transverse proximity effect. Set Ω = ω μ₀ σ r²/2 for strand radius r. The low-frequency imaginary reluctivity approaches fill × ω σ r²/4, also obtained by integrating the squared transverse coordinate over a round wire. The wire check tests this limit and repeats the same field solve with proximity disabled. The existing eight passive branches fit the combined response over angle and bias. This excludes strand skin correction to series resistance, bundle circulation, end-turn proximity, irreversible hysteresis and thermal feedback. No measured BBSHD impedance spectrum was available.

## Mechanical boundary conditions

* The 57 × 48 mm solid cylinder estimate at 7500 kg/m³ gives 0.000373 kg·m². The small reduction allows for lightening holes partly offset by shaft and reflected nylon inertia. The 52 mm variant scales with length.
* For detection and calibration the nominal chain is removed. The motor still spins the primary, and positive drive also spins the chainring and secondary through an overrunning clutch. The pedals can remain still. A 0.0024 kg·m² secondary and ring estimate (0.30 kg near 55 mm plus 0.21 kg near 84 mm) reflects to 5.0e-6 kg·m². Motor static and sliding torques are 0.080 and 0.056 N·m with 0.00015 N·m·s/rad viscous drag. Output drag is 0.020 N·m referred to the input. With 94% transfer efficiency these imply about 53 W total running drag near 388 rad/s. This is a sensitivity assumption, not a measured BBSHD drag curve.
* [gearbox.h](../gearbox.h) integrates compression, capped free travel and output velocity in motor coordinates. A 0.045 rad effective lash is about 0.12° at the ring. The assumed 120 N·m/rad contact gives about 0.15° ring deflection at 7 N·m input. Relative motion in overrun cannot accumulate arbitrary windup. The backward Euler update checks a stationary output before solving for positive motion. A nonnegative unilateral reaction lets the motor spin backward without pulling the chainring backward. It combines the two tooth contacts and roller clutch into one compliance and omits individual tooth impacts and ratchet indexing.
* `bbshd_drag` uses the nominal field but 0.18 N·m breakaway, 0.05 N·m output drag and 0.10 rad clearance. `bbshd_wheel` adds a lifted wheel of 2 kg equivalent rim mass at 0.34 m, 42/34 gearing and 0.8 rad extra lash, about 2.6° freehub take-up. Referred inertia increases by 0.000736 kg·m². Chain compliance reduces effective stiffness to 18 N·m/rad. These brackets are correlated with the nominal machine.
* Launch replaces the free fixture with a taut chain, 100 kg bicycle plus rider, 2 kg equivalent rotating mass, level ground and rolling coefficient 0.006. The conversion is 0.34 × 42 / (34 × 21.9) m/rad. At reverse motor demand the chainring overruns. The shaft profile retains the lab viscous brake directly on the rotor. Hold, step, immediate, prescribed reversal, crawl and roll impose rotor motion as in the other labs. They test the estimator, not whether the bicycle can back-drive its disconnected motor.

## Field and mechanics checks

| Field result | bbshd | bbshd_7t |
| --- | ---: | ---: |
| Mean PM linkage mWb | 19.356 | 19.699 |
| Implied crank rpm/V | 3.251 | 3.195 |
| Standstill mean incremental Ld / Lq µH | 223 / 441 | 157 / 277 |
| Mean Ld / Lq at 60 A q µH | 131 / 138 | 111 / 132 |
| Ld > Lq samples at ±60 A | 16/38 | 10/38 |
| Sampled peak cogging N·m | 0.292 | 0.356 |
| Mean rotor torque at 60 A q N·m | 6.713 | 7.022 |
| Chainring torque before speed drag N·m | 138 | 145 |
| 15 kHz no-load Ld µH | 183 − j31 | 124 − j26 |
| 15 kHz no-load Lq µH | 398 − j49 | 245 − j35 |
| Wire proximity increment to Rd / Rq mΩ | 69 / 71 | 61 / 62 |

Static means use the fine mesh, reflection and both q signs. Chainring torque uses 21.9 × 0.94. Output here is a low-speed estimate at a specified phase current. AC means use six interleaved angles. The last row uses −ω ΔIm(L) at 15 kHz, 15° electrical and zero current. It compares the same model with and without strand proximity, excluding the much larger eddy contributions already present in sheets and magnets.

The independent current-driven grid spans 19 angles and 13 current pairs per motor. Nominal and alternate RMS interpolation plus discretization errors are 0.321 / 0.302 A, 0.038 / 0.039 N·m, and 2.31 / 1.49, 2.37 / 1.14, 1.31 / 0.57 µH in Ld, Lq and Ldq respectively. The clutch test checks energy, take-up, positive drive, coast and reverse overrun. Peak reflected speeds changed by at most 0.23% at 16× finer resolution.

AC training uses 245 operating points × 15 frequencies including DC. Validation compares the native time-domain voltage-to-current matrix at 64 steps/cycle against the complex field solution on the training mesh. The 270 tests per motor use 2.5° to 27.5° in 5° steps, nine current pairs and 375, 3750, 7500, 15000 and 30000 Hz. Relative matrix RMS errors are 1.63% / 1.38%. No-load Lq − Ld RMS errors are 2.55 / 1.96 µH. The polarity cue Ld(−5 A) − Ld(+5 A) agrees in sign in all 30 cases per motor, with RMS errors 5.32 / 2.47 µH. At 15 kHz this cue averages 23.86 / 11.79 µH in the field solve and 21.04 / 10.76 µH in the reduced model. Treat small polarity signals as less certain than overall admittance. These are numerical comparisons within a reconstruction. The actual air gap, steel, saturation curve, magnet strength and cogging would need separate measurements.

## Native campaign

The simulated bridge uses 52 V, 60 A phase peak, 0.08058 A/count and three simultaneous current channels. Each layout and zero-vector rate gets six matched assemblies from [the shared plan](../study.awk), two directions per environment (`adc5`, `adc10`, `bench`). Different initial angles separate inductance detection, free commissioning and eight independent starts. [Detection](../detect.c) uses real injection and FFT with 0.9 scaling, a 30 kHz zero-vector cap and deterministic polling. It covers the inductance stage only. Resistance and PM linkage start from approximate values. `MOTOR_ERR=.5` applies the lab's seeded parameter errors. No true angle or per-motor observer tuning is provided.

Across 24 jobs per winding, detected d/q means were 210 / 388 µH nominal and 147 / 242 µH alternate, at mean detector currents of only 1.13 and 1.68 A. The 299 µH nominal midpoint exceeds the reported wizard value by 15%. The 195 µH alternate midpoint still exceeds Luna's preset by 57%. Neither provides a close match to the preset gap. This limits claims about real-world ease of acquisition.

The frozen lab scored passes at RMS electrical angle ≤15°, peak current ≤1.2 pu and no abort. Each cell gives new / untuned V4 passes out of 48 and successful free calibrations out of six in parentheses. Each refused calibration costs eight planned starts. A completed calibration can still have the wrong sign.

| Model | Phase 30 kHz | Low 30 kHz | Phase 40 kHz | Low 40 kHz |
| --- | ---: | ---: | ---: | ---: |
| bbshd | 28/43 (4) | 25/40 (4) | 17/34 (4) | 23/33 (5) |
| bbshd_7t | 42/43 (6) | 42/40 (6) | 42/41 (6) | 42/38 (6) |
| bbshd_drag | 28/43 (4) | 24/40 (4) | 17/33 (3) | 15/31 (3) |
| bbshd_wheel | 28/43 (4) | 25/40 (4) | 17/33 (4) | 22/32 (4) |

Overall 437/768 new and 607/768 V4 passed. The models share boards and three share identical fields, so the totals cannot estimate a fleet success rate. Per profile, each out of 96, the paired counts were hold 25/56, step 56/77, reversal 52/88, crawl 68/82, launch 32/42, rolling 68/94, shaft 68/88 and immediate 68/80.

* 25 of 96 calibrations returned `HFI_CAL_WEAK` (200 missed starts). For example, at 30 kHz phase board 38411000 initially estimates within 1.7°, moves 24.3° during the first impulse and rescan, and returns inconclusive on that scan.
* Three accepted inverted calibrations account for 21 wrong-pole starts and three inconclusive rolling acquisitions. On 40 kHz phase board 38512100 detection at 108.788° gives 216.16 / 386.13 µH. Calibration at 182.098° first tracks at −179.04° with rotor −177.77°. After opposite impulses the estimates advance to −177.35° and −165.10°, while the rotor advances to −173.74° and −156.90°. The estimated changes have the same sign. `motion_sign` computes (1.69° − 12.25°)/2 = −5.28° and accepts inversion because the magnitude exceeds 0.048 rad and disagreement 13.94° is below 0.48 rad. Tilt measurement begins with 171.8° error. Re-detection at SUB/SLICES 4/16 and 8/32 still led to inversion on both layouts. Moving the calibration start by ±1° instead produced refusals.
* Five holds exceeded 90° error after a correct start. For example phase trial 38511110 starts at −2.55° error. At 60 ms it is still within 0.1° at −48 A true q, then reaches −45° at 70 ms and +169° at 100 ms, producing +57.7 A q against a −60 A request. Nearby at 5° electrical the fine field solution has 204 / 459 µH at rest and 141 / 129 µH at −60 A. That change is consistent with collapse and reversal of the saliency cue. Replaying the same settings at SUB/SLICES 8/32 still gives 153° RMS on phase and 174° on low.
* Another 66 completed trials missed the RMS bound without a scored excursion beyond 90° (38 holds, 16 reversals, 12 steps). All 36 remaining aborts reached `HFI_OUT_OF_RANGE` during negative motor launches at 7342–9216 peak ERPM. The clutch disconnects the road load in this direction. These are free-spin range tests.
* Replaying all 292 post-commission failures across both controllers matched scored RMS within 0.001°. The V4 failures comprise 72 with wrong initial sign, 44 crossing 90° in the scored window after an initially correct sign and 45 other RMS misses. Failure categories describe observations. None of these replays exceeded the map or failed solely on the current bound.

## Reproduction

From `tests/hfi_lab` on macOS with Accelerate, run the following in order. Native studies use the supplied maps. The last two targets run fresh field solves and compare regenerated tables byte for byte.

```sh
BUILD="$PWD/out/builds"
make -j2 BUILD="$BUILD" both
"$BUILD/lab" check
"$BUILD/lab_low" check
make -j2 BUILD="$BUILD" bbshd
make -j2 BUILD="$BUILD" bbshd-replay
make -j2 BUILD="$BUILD" bbshd-verify
make -j2 BUILD="$BUILD" bbshd-maps
```

A single paired campaign needs only `both`. Replace `lab` by `lab_low` for low-side sensing. Select row 2 for the hold loss, or row 1 at 30000 for the weak example.

```sh
awk -v motors=bbshd -v hz=40000 -f study.awk | sed -n '4p' |
    env -i PATH="$PATH" MOTOR_ERR=.5 "$BUILD/lab" study
```

After the study and replay targets, use the saved compact native inputs to inspect each stage. The first two commands replay board 38512100. The last traces the hold failure on board 38511100.

```sh
p="$BUILD/bbshd/bbshd-40000-lab"
sed -n '4p' "$p-detect.plan" | env -i PATH="$PATH" MOTOR_ERR=.5 "$BUILD/lab" detect
sed -n '4p' "$p-cal.plan" | env -i PATH="$PATH" MOTOR_ERR=.5 "$BUILD/lab" caltrace
awk '$2=="new" && $5==38511110' "$p-replay.plan" |
    env -i PATH="$PATH" MOTOR_ERR=.5 "$BUILD/lab" trace
```
