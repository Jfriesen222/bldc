# Bafang G310 rear geared hub

Host-only reconstruction. Both simulated bridges use three shunts. No Hall input, physical drive, vendor CAD, measured high-frequency spectrum or motor-specific estimator tuning. Treat the variants as correlated hypotheses about one motor family.

## Physical constraints

* [Grin's G310/G311 overview](https://ebikes.ca/product-info/grin-kits/bafang-g310-g311.html) and [G310 drawing](https://ebikes.ca/documents/MG310.pdf) give an 11:1 double-stage reduction, eight rotor pole pairs and 88 electrical cycles per driven wheel revolution. The 6-pulse speedometer is separate. Grin quotes 30 N·m rated, recommends limiting peak torque to about 40 N·m and lists the standard 10T and fast 8T at 8.5 and 10.5 wheel rpm/V.
* [Grin standard 26-inch build](https://ebikes.ca/mg310-26.html) lists 124 mΩ, 210 µH, 0.666 N·m hysteresis and 0.015 N·m·s/rad eddy loss. [Fast winding](https://ebikes.ca/ebike-parts/hub-motor-stuff/motors/mg310-fst.html) lists 98 mΩ, 10.6 rpm/V and the same drag. The store labels resistance “Phase Resistance”. I interpret these values as line-to-line using [Grin's simulator input definitions](https://ebikes.ca/resources/web-tools/simulator.html). This convention and the test frequency remain uncertain. The model uses 62 and 49 mΩ phase-to-neutral including leads. Six coils per phase, a 62 mm mean turn and 6 or 7 parallel 0.50 mm diameter copper strands imply about 54 and 37 mΩ per phase before leads at room temperature.
* [Justin's teardown comparisons](https://endless-sphere.com/sphere/threads/2019-motor-simulator-mid-drives-and-other-updates.100461/) indicate a 59 mm × roughly 15 mm surface-magnet rotor, with the same lamination geometry and magnet layout as the wider BBS02. [Replacement stator](https://www.greenbikekit.com/bafang-8fun-bbs-kits-with-spare-parts/8fun-bbs01-bbs0b-bbshd-maintenance-repair-related-parts/bbs01-bbs02-kit-core-stator-rotor-for-replacement.html) and [rotor](https://www.greenbikekit.com/bafang-bbs01-bbs02-motor-core.html) photos support the inferred 18 slots, 16 magnets and high pole coverage. [Commuter build](https://endless-sphere.com/sphere/threads/commuter-with-g310-vesc-and-diebiems.104324/) reports 12S and an FSESC 4.20. Forum material was available as indexed excerpts. This supports a nominal 44.4 V bus only. No electrical constants, board calibration or HFI performance are inferred from that build.

## Field and drivetrain

The nonlinear 2-D field solve spans 180 mechanical degrees with a periodic seam, double-layer tooth coils and individual glued PMs. M-19 steel, 95% stack fill, 3.5 mm magnets covering 32/36 of each pitch, 0.55 mm air gap, 5.4 mm teeth, 1.23 T remanence, 15 µH leakage and 0.35 mm sheets are estimates constrained by the no-load flux and winding inductance. Sinusoidal peak line voltage gives wheel Kv = 60/(2π√3 × 88 × ψ). The 8T uses the same energy spline with flux ×0.8 and current ÷0.8, preserving ampere-turns, energy and torque. Independent current-driven solutions test this scaling. AC fits are separate.

Magnet conductivity is 0.67 MS/m. Rotor and stator use laminated steel at 3 MS/m, with no solid rim. The optional [round-wire transverse proximity approximation](https://www.femm.info/dmeeker/pdf/FEMTEC2011_DCM.pdf#page=6) uses slot area from the mesh. Eight passive relaxation branches fit the complex response over 175 bias and angle combinations. Verification compares against 270 unseen angle/bias/frequency combinations per model, including polarity response to ±5 A d-axis bias. Exclusions include skew, end-region eddy currents, winding skin resistance, path-dependent hysteresis, thermal feedback and wear.

The 0.00014 kg·m² shaft estimate is close to a 0.30 kg cylinder at 29.5 mm radius plus pinion and planet allowance. A lifted 26-inch wheel uses 0.130 kg·m² (roughly 1.2 kg at 0.33 m), reflected through 11². The one-way contact has 0.05 rad shaft clearance, 100 N·m/rad stiffness, 0.015 N·m·s/rad damping and 94% efficiency. It can transmit positive torque while the wheel coasts independently after disengagement. The 0.08 N·m breakaway torque drops to 70% when sliding. Bearing drag makes the total sliding loss equivalent to 0.666 N·m at the wheel. The lab's 0.00015 N·m·s/rad setup drag is 21% above 0.015/11². These are lumped assumptions. Planet spin, axial thrust, variable clutch clearance and wheel rollback are unresolved.

`g310_bare` reduces the lifted load to a 0.002 kg·m² hub shell. `g310_drag` raises breakaway to 0.14 N·m, referred output drag to 0.010 N·m and clearance to 0.15 rad. Detection and commissioning use free dynamics. Launch starts with wheel, rider, bicycle and rolling resistance. The shaft dynamometer applies viscous load and reverses commanded torque. Hold and prescribed reversal are rotor bench stimuli. A reverse rotor command cannot propel the wheel backwards here.

## Reproduction

From `tests/hfi_lab`, with `BUILD` set to an absolute scratch directory, run the following in order.

```sh
make -j1 BUILD="$BUILD" both
"$BUILD/lab" check
"$BUILD/lab_low" check
make -j1 BUILD="$BUILD" g310-maps g310-verify
make -j1 BUILD="$BUILD" g310
make -j1 BUILD="$BUILD" g310-replay
```

Only regeneration and FE verification require macOS Accelerate. The binary spline and eight-branch spectra support ordinary host runs. The paired study uses six assemblies per winding or fixture, shunt type and timer frequency. It repeats the free-rotor Ld/Lq scan and calibration on the same board and runs eight independent starts per method. The experimental method and stock V4 receive measured inductances and the usual MOTOR_ERR=.5 perturbations. True R and nominal PM flux underpin the controller priors. The study does not model a complete VESC Tool setup wizard. A refusal scores eight failures. Success requires no abort, ≤15° RMS electrical error and ≤1.2 times the 32 A (10T) or 40 A (8T) peak-phase trial command. A matched diagnostic rerun records detection and calibration outputs. Failed operating trials replay separately to check the domain and classify the observed failure.

## Numerical results

| Independent check | Standard 10T | Fast 8T |
| --- | ---: | ---: |
| Fine mesh mean PM flux, mWb | 7.3229 | 5.8583 |
| Fine mesh Kv, wheel rpm/V | 8.555 | 10.694 |
| Mean DC Ld/Lq, µH | 96.70 / 112.66 | 61.89 / 72.10 |
| Mean DC Ld/Lq at ±32 A q, µH | 90.78 / 92.94 | 59.04 / 61.59 |
| Ld > Lq at ±32 A q | 15/38 | 12/38 |
| Current RMS error, A | 0.1165 | 0.1242 |
| Torque RMS error, N·m | 0.0066 | 0.0055 |
| Ld/Lq/Ldq RMS errors, µH | 0.683 / 0.407 / 0.127 | 0.426 / 0.272 / 0.082 |
| Held-out AC matrix relative RMS error | 0.39% | 0.37% |
| No-load Lq−Ld / d-bias RMS errors, µH | 0.32 / 0.20 | 0.21 / 0.18 |

The 7,800 fixed-flux solves (36,288 nodes) had maximum reciprocity error 2.64e−19 H. Independent current-driven checks used 247 points per winding on 82,080 nodes with mid-gap Maxwell stress. At zero current the 10T mean line inductance is 209.36 µH. The real differential Ld/Lq at 15 kHz is 92.16/108.59 µH averaged over six held-out angles. Real Ld(−5 A) − Ld(+5 A) falls from 19.22 µH at 375 Hz to 14.82 µH at 30 kHz. Peak sampled cogging was 4.7 mN·m.

The reduced model reproduces 124/98 mΩ in a direct line voltage test and 8.560/10.700 wheel rpm/V from no-load linkage. At 32/40 A, shaft torque averages 2.731 N·m for either winding, approximately 27.61 N·m at the wheel after low-speed drag and gearing. These checks establish internal consistency. Hardware accuracy remains unverified. The clutch remained passive through impulse, coast and reversal and peak output speed differed by less than 0.6% between 60 and 960 ksteps/s. Both lab binaries passed gradient, energy and reciprocity checks.

## Blind starts

Passes per 48 paired trials, experimental / frozen stock V4. All 96 free-shaft calibrations returned code zero, mode 5. Total absolute rotor travel was 86.82–87.57 electrical radians over 4.117–4.137 s, with 1,247–1,388 peak ERPM. The diagnostic scan measured 87.49–94.00 / 103.49–107.73 µH for the nominal 10T and 56.37–60.36 / 66.70–69.42 µH for the 8T. The scan is pulsed, filtered and scaled, so these differ from static FE values.

| Model | 30 kHz phase | 30 kHz low | 40 kHz phase | 40 kHz low |
| --- | ---: | ---: | ---: | ---: |
| g310 | 41 / 1 | 41 / 1 | 40 / 4 | 40 / 0 |
| g310_8t | 41 / 1 | 41 / 1 | 40 / 4 | 40 / 0 |
| g310_drag | 41 / 0 | 41 / 0 | 40 / 4 | 40 / 0 |
| g310_bare | 41 / 1 | 41 / 1 | 40 / 4 | 40 / 0 |

The experimental method passed 648/768 versus V4's 22/768. Experimental step, prescribed reversal, crawl, rolling start, dynamic shaft reversal and immediate start each passed 96/96. Full-current hold passed 24/96. The 72 failed holds remained in tracking at 17.81–52.44° RMS error. The static saliency gap narrows and can change sign at this load. The replay does not isolate a single cause.

Forward launches passed 48/48. All 48 reverse launches aborted with HFI_OUT_OF_RANGE at peak speeds of 5,857–6,011 ERPM. The clutch allows the rotor to accelerate backwards unloaded. This test has no normal high-speed observer handoff. V4 passed 12 rolling, 6 launch and 4 immediate starts. All 866 failed trials reproduced their RMS scores within 0.001° and none left the field maps. Results are conditional on these assumed geometries and fixtures.
