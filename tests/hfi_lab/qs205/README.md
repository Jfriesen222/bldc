# QS205 50H V3 direct-drive spoke hub

This is a constrained reconstruction of the older 3 kW spoke motor. The nominal winding is 30 parallel strands × 4 turns per tooth. Two field variants change the iron and magnet geometry at 4T. Two other cases change the turns and terminal resistance at fixed geometry. All five primary models share the same controller, a simulated 72 V inverter and a 150 A phase-peak trial ceiling. That ceiling is a test condition, not a power or thermal rating.

## Evidence and unresolved identification

* [QS Motor's product page](https://www.cnqsmotor.com/product/qs-motor-205-hub-motor-3000w-50h-v3-electric-bike-motor/) distinguishes V3 and V3TI. The [drawing, page 3](https://ae-pic-a1.aliexpress-media.com/kf/S68b5c8c63cb145b298ebe6df91e16535o.pdf#page=3) confirms 50 mm magnetic length and 16 pole pairs. The [manufacturer's V3 winding table](https://endless-sphere.com/sphere/threads/qsmotor-0-5-12kw-electric-hub-motor-mid-drive-motor-manufacture-china.65972/page-38) lists 72 V speeds, resistance and some inductances. It gives 12.75 kg for the complete motor. The axle and stator stay still.
* [DE-5000 tests on two bare stators, post 88](https://endless-sphere.com/sphere/threads/qs205-3000w-vs-qs205-5000w.119451/page-4) report 186.3–188.2 µH and 44–53 mΩ line to line on the apparent 30×4T and 96.9–98.5 µH and 23 mΩ on the apparent 40×3T, measured through approximately metre-long leads. The markings were hard to read. Frequency, drive level and temperature are uncertain. An [earlier report](https://endless-sphere.com/sphere/threads/choosing-affordable-test-equipment-lcr-meters-etc.105637/) calls a bare stator with roughly 98 µH a 5T. That disagrees with the winding trend and later readings, so it does not constrain the 5T model.
* A [related single-shaft teardown](https://endless-sphere.com/sphere/threads/identifying-a-qs205-wind-by-eye.115680/) counts 36 slots. The [205 mm stator interpretation](https://endless-sphere.com/sphere/threads/hubmonster-teardown.99531/page-6) and these slot data are weaker evidence than the pole count. The spoke-hole count alone cannot establish the slot count.
* A [reported 11.1 rpm/V, 38.6 mΩ measurement](https://endless-sphere.com/sphere/threads/mxus-coming-out-with-a-5k-turbo-motor-55mm-magnets.85582/page-9) points back to [post 478](https://endless-sphere.com/sphere/threads/motor-comparison-spreadsheet.65757/page-20), which describes a Cromotor on a trapezoidal drive with comparable 30×4T winding and 0.35 mm sheets. Treat this as context only.
* The [VESC QS205 discussion](https://vesc-project.com/node/1360) and [5T report](https://vesc-project.com/node/4997) establish use and startup issues. Neither supplies a complete matching VESC detection. The [duty sweep sometimes returned for this search](https://vesc-project.com/node/3048) concerns a QS120. I found no reliable assembled, identified QS205 V3 measurement of signed Lq−Ld, linkage, HFI-frequency losses, polarity contrast or cogging versus angle.

| Winding | Listed rpm/V | Listed mΩ | Listed µH | Model phase mΩ | Ideal linkage interval, mWb |
|---|---:|---:|---:|---:|---:|
| 40×3T | 15.42 | 16.6 | 106 | 11.50 | 22.35–24.64 |
| 30×4T | 11.39 | 48.5 | absent | 24.25 | 30.25–33.36 |
| 24×5T | 9.03 | 64.9 | 330 | 32.45 | 38.16–42.08 |

I interpret catalog R and L as line-to-line quantities given the 4T resistance agreement and the [owner's interpretation](https://endless-sphere.com/sphere/threads/choosing-affordable-test-equipment-lcr-meters-etc.105637/). The simulated wye phase resistance is half the corresponding value. The 3T case uses the measured resistance with leads in preference to the lower catalog value. With sinusoidal EMF, the ideal peak phase fundamental of a bus-limited drive ranges from Vdc/√3 under linear SVPWM to 2 Vdc/π in six-step. Divide those ratios by 16 × 2π × Kv/60 to estimate phase linkage. These are consistency checks, not bounds on a real controller's duty, timing advance or voltage drop.

## Physical assumptions

| Reconstructed geometry | qs205_4t | qs205_wide | qs205_thin |
|---|---:|---:|---:|
| Tooth width, mm | 9 | 10.5 | 8.5 |
| Slot bottom radius, mm | 83 | 84 | 81 |
| Gross slot area, mm² | 128.9 | 97.5 | 149.7 |
| Air gap, mm | 0.65 | 0.8 | 0.5 |
| Magnetic thickness, mm | 3 | 3 | 3.5 |
| Pole coverage | 8/9 | 5/6 | 8/9 |
| Effective remanence, T | 1.20 | 1.14 | 1.26 |
| Steel rim radial depth, mm | 6 | 7 | 5.5 |

The 4T nominal geometry was selected using the approximate winding-speed linkage and **bare-stator** inductance before running detection. The other geometries deliberately change distributed saturation while retaining a plausible no-load speed. They are correlated uncertainty cases, not a statistical distribution. Tooth tips are 0.9 mm at the slot mouth and flare another 1.2 mm. The mouth spans 3.35 mm at the surface. The inner yoke is 7 mm. The implied slot fill is plausible for 240 wire cross sections per slot, e.g. 47 mm² total copper at an assumed 0.5 mm strand diameter.

[mesh.h](mesh.h) builds a 90° mechanical sector with nine tooth coils, eight surface magnets and periodic boundaries. Each coil uses the nearest signed phase belt to its electrical centre. The PM vector is uniform in each arc, alternating inward and outward with recoil permeability 1.055. The outer and inner yoke boundaries have zero axial potential. The `bare` calculation replaces the rotor and gap with 200 mm of external air. Both iron regions use the [shared solver's](../qs138/ipm.cpp) isotropic M-19 approximation at 95% fill. This static approximation for the solid rim is a material uncertainty. Each phase adds 4 µH end leakage at 4T. Axial end fields, skew, eccentricity, strand proximity losses, irreversible minor loops, magnet temperature and manufacturing scatter are omitted.

The nonlinear field solution uses 30,528 free scalar potentials and 62,208 triangles per quadrant at mesh 2. The fixed-flux solver computes one normalized energy on 13 angles × 24 d × 25 q, preserving flux cross-coupling and the cogging term. A shift of three teeth advances 480 electrical degrees and permutes phases, yielding 120° periodicity. Reversing every pole and winding excitation gives 180° periodicity by even iron energy. Their common repeat is 60° electrical. The ideal cogging order is lcm(36,32) = 288 mechanical or 18 electrical, three cycles in the repeat. The spline has eight samples per fundamental cogging cycle. Diagonal ties are resolved consistently to avoid spurious rotor-position energy. The independent Maxwell torque uses centered derivatives on a mid-gap circle with the external-rotor sign.

The 3T and 5T cases assume unchanged copper distribution and geometry. For turns ratio k = N/4, Hk(ψ,θ) = H4(ψ/k,θ), ik = i4/k, Lk = k²L4 at equal ampere-turns, and torque at equal ampere-turns is invariant. The energy spline is shared. The relaxation map's flux scale is multiplied by k and each inverse-inductance square root is divided by k. Independent current-driven solves use the new turns and k² leakage directly.

Mechanical inertia is **0.25 kg·m²**, representing an unloaded direct-drive wheel. The nominal magnet and rim annuli at assumed densities 7500 and 7850 kg/m³ contribute 0.0265 kg·m². Allow roughly 0.0135 for covers and rotating hardware, then 3.5 kg of rim, spokes and tire at 0.245 m effective radius gives another 0.210 kg·m². The gear ratio is one. The free wheel excludes vehicle translation, which would add M r² under no slip. The plant converts mechanical speed and torque acceleration with 16 pole pairs. The common smoothed drag law contributes 0.006 of nominal peak torque and commissioning has no shaft lock.

## Frequency dependence

[ac.h](ac.h) linearizes each element around a converged current-driven solution. The laminated stator transforms both eigenvalues of the differential permeability using the conducting-sheet tanh(z)/z solution, with insulation in parallel. Sheet thickness is assumed 0.35 mm and conductivity 3 MS/m. Each isolated PM (0.67 MS/m) and the solid continuous steel rim (5.8 MS/m) has an independent electric potential gradient enforcing zero net axial current. The graded rim mesh places the first nominal layer 42 µm from the inner surface. Sources and the related material assumptions are discussed in [MODEL.md](../MODEL.md#what-happens-at-injection-frequency).

The complex symmetric solve uses Re(K)+Im(K) as a positive definite preconditioner and checks reciprocity and nonnegative loss. The AC model assumes locked-rotor small signals at each bias. It omits finite-length eddy-current paths and electrical contact between magnets and shell. It does not identify actual reversible permeability in a biased, hysteretic tooth.

[acfit.c](../acfit.c) fits eight passive modes to 147 operating points per geometry, seven angles and 21 current pairs, using DC and 13 frequencies from 80 Hz to 500 kHz. The time-domain [relaxation model](../relaxation.c) evaluates bias and angle derivatives as well as losses. Very high frequency points constrain a fit tail, with reduced weight. Independent verification uses six other angles and nine current vectors per angle, including d = ±5 A at zero q. [admittance.c](admittance.c) compares both columns of the existing simulated sinusoidal voltage injection against (R I + jωL)⁻¹, including the complex off-diagonal. It separately estimates Lq−Ld and Ldd(−5 A)−Ldd(+5 A). Small polarity contrast can be unreliable even at low aggregate admittance error.

## Reproduction

Run from `tests/hfi_lab`. Set B to an absolute output directory. The first commands use the supplied maps. They require only the ordinary native lab toolchain.

```sh
make -j2 BUILD="$B" both
"$B/lab" check
"$B/lab_low" check
make -j2 BUILD="$B" qs205
make -j1 BUILD="$B" qs205-diag
```

The campaign uses the existing [plan](../study.awk) once per motor and carrier, deliberately holding angles, board seeds and disturbances fixed across the family. Both compared algorithms see the same simulated assembly. A standalone diagnostic replay repeats detection and calibration with the same persistent board seed, noise seeds and detected L values. The working directory for CSV results is `$B/qs205`.

Offline regeneration and numerical verification require macOS Accelerate. The first command compares freshly packed maps and spectra byte for byte with the supplied files. Floating-point library differences can affect reproducibility across platforms.

```sh
make -j2 BUILD="$B" qs205-maps
make -j2 BUILD="$B" qs205-verify
for m in qs205_4t qs205_wide qs205_thin qs205_3t qs205_5t
do
    VECLIB_MAXIMUM_THREADS=1 "$B/qs205/hub" "$m" bare
done
for n in 1 2 3 4
do
    VECLIB_MAXIMUM_THREADS=1 "$B/qs205/hub" qs205_4t spot "$n"
done
```

## Numerical checks

Native Apple Silicon, mesh 2 unless stated otherwise. The three base grids contained 23,400 fixed-flux solutions. Every incremental 2×2 matrix was positive definite. Maximum solve reciprocity error was 2.31 × 10⁻¹⁹ H or less. Both native lab physics checks passed, including the static controls. Across the five dynamic models, the energy residual magnitude was below 9 nJ on that check.

| Model | Bare L–L µH | Unloaded linkage mWb | DC Ld/Lq µH | 15 kHz Ld/Lq µH | Detected Ld µH | Detected Lq µH |
|---|---:|---:|---:|---:|---:|---:|
| 3T | 105.67 | 24.20 | 42.17 / 53.08 | 34.14 / 44.96 | 37.68–40.25 | 45.94–47.94 |
| 4T | 187.86 | 32.27 | 74.97 / 94.37 | 60.69 / 79.93 | 66.76–71.38 | 81.31–85.46 |
| 5T | 293.53 | 40.34 | 117.15 / 147.45 | 94.83 / 124.89 | 103.77–111.11 | 126.42–133.03 |
| Wide | 200.68 | 30.47 | 119.96 / 120.52 | 91.23 / 104.31 | 105.34–106.09 | 108.28–109.21 |
| Thin | 189.49 | 33.56 | 56.27 / 78.61 | 48.01 / 67.45 | 50.28–53.09 | 67.57–71.19 |

The first four columns of values use current-driven field solves at zero bias and zero electrical degrees. AC columns use real differential inductance. Detector ranges come from 24 replay runs per model, with matched seeds across models and layouts. The nominal 4T bare value was a design target. The 3T prediction is about 8% above the bare measurements. A catalog comparison to 5T is ambiguous because the measurement configuration is unavailable. Do not use these values as VESC settings.

At zero angle, nominal DC Ldd changes from 112.49 µH at −100 A through 74.97 at zero to 54.43 at +100 A, with zero q bias. Repeating the nominal 15 kHz zero-bias calculation at mesh 4 (123,264 free potentials) gave 60.89 / 79.62 µH. At DC the wide-tooth Lq−Ld changes sign over one repeat. At 15 kHz it remains positive in the six unloaded verification samples. This is a strong dependence on the assumed material physics.

| Mesh-2 current-driven check | Current RMS A | Ldd / Lqq / Ldq RMS µH | Torque RMS N·m | AC admittance RMS / max | Polarity RMS µH |
|---|---:|---:|---:|---:|---:|
| 3T | 0.0249 | 0.116 / 0.043 / 0.042 | 0.044 | shared scaling | — |
| 4T | 0.0195 | 0.219 / 0.069 / 0.070 | 0.050 | 0.428% / 0.912% | 0.150 |
| 5T | 0.0142 | 0.317 / 0.102 / 0.115 | 0.056 | shared scaling | — |
| Wide | 0.0171 | 0.362 / 0.068 / 0.079 | 0.032 | 0.510% / 1.087% | 0.226 |
| Thin | 0.0161 | 0.102 / 0.054 / 0.060 | 0.099 | 0.377% / 0.745% | 0.198 |

Each static row includes 143 points. The AC error is the matrix Frobenius norm of simulated minus reference admittance divided by reference norm at 270 points per geometry (375, 3750, 7500, 15000 and 30000 Hz). All 90 polarity comparisons agreed in sign. The largest Lq−Ld error was 2.02 µH on the wide model. Torque agreement at high load does not establish small cogging accuracy. On the 13 unloaded nominal samples, the peak absolute mid-gap torque was 0.091 N·m and the packed energy derivative gave 0.138 N·m at the reference linkages.

## Blind study

All five primary cases with diffusion passed **48/48 per layout and carrier**, with zero refusals or aborts in 960 starts. Free-shaft calibration succeeded on 120 simulated assemblies, with no field domain exits. The same board and angle plans are repeated across variants, so these are correlated results. Each cell below gives the new method's p90 RMS angle error in electrical degrees followed by stock V4 passes out of 48. Stock V4 uses the common defaults and measured L, with no separate training set.

| Variant | 30 kHz phase | 30 kHz low-side | 40 kHz phase | 40 kHz low-side |
|---|---:|---:|---:|---:|
| 3T | 2.11° / 45 | 1.76° / 19 | 2.49° / 41 | 1.87° / 29 |
| 4T | 2.58° / 27 | 2.25° / 13 | 2.62° / 28 | 1.74° / 16 |
| 5T | 2.72° / 20 | 3.06° / 12 | 2.99° / 25 | 8.18° / 15 |
| Wide | 4.71° / 27 | 5.07° / 5 | 4.50° / 20 | 5.18° / 8 |
| Thin | 1.58° / 44 | 1.49° / 37 | 1.86° / 38 | 1.37° / 38 |

The worst new-method RMS errors were 7.47° phase and 10.88° low-side. Peak currents were 1.038 and 1.039 pu. V4 passed 315/480 phase and 192/480 low-side. Each pass requires RMS ≤15°, peak ≤1.2 pu, and no refusal or abort. The study includes adc5, adc10 and bench, two assemblies per environment, with hold, step, reverse, crawl, launch, roll, shaft and immediate. Some trajectories prescribe motion. Detection and calibration are free-shaft. The laboratory settings are MOTOR_ERR=0.5 and DRAG=0.006 with unit voltage multiplier and 0.3 gain. The detector caps its rate at 30 kHz. Plan frequencies are the lab's f_zv setting.

The laboratory estimates both inductances and calibrates the estimator with no true angle input. **It supplies perturbed R and PM linkage estimates.** The duty search reached its final step at 0.34171875 on all 120 primary runs. Reported mean current ranged from 2.4% to 6.7% of the ceiling. The detector sorts the axes via harmonic magnitude and includes its 0.9 multiplier. Its result cannot independently confirm the signed saliency. The nominal measured Lq−Ld range was 10.48–18.36 µH. The separate replay reproduced the calibration code, mode and coefficients of every primary study assembly. Worst total travel during calibration was 0.964 mechanical turns, worst peak speed 85.74 mechanical rpm and longest elapsed time 6.015 s.

The nominal 30 kHz inertia sensitivity also passed 48/48 on each layout at both 0.040 and 0.430 kg·m². Phase / low-side p90 RMS values were 2.49° / 2.17° with the bare hub and 6.63° / 6.81° with the heavy wheel. Reproduce after generating the nominal plan.

```sh
for j in .16 1.72
do
    for exe in lab lab_low
    do
        out="$B/qs205/inertia-$j-$exe.csv"
        env -i PATH="$PATH" MOTOR_ERR=0.5 DRAG=0.006 J="$j" "$B/$exe" study \
            <"$B/qs205/qs205_4t-30000.plan" >"$out"
        awk -v count=48 -v stock=v4 -f summary.awk "$out"
    done
done
```

## Removing AC diffusion

The `qs205_4t_dc` and `qs205_wide_dc` controls use the same nonlinear field tables and terminal resistance with all eddy-current branches removed. Both are included by default in the study and diagnostic targets. This is an extreme sensitivity test. It does not establish the actual amount of screening in a hub.

| Static control | 30 kHz phase | 30 kHz low-side | 40 kHz phase | 40 kHz low-side |
|---|---:|---:|---:|---:|
| Nominal new / V4 passes of 48 | 48 / 0 | 48 / 3 | 48 / 3 | 48 / 2 |
| Wide new / V4 passes of 48 | 0 / 0 | 10 / 2 | 0 / 0 | 13 / 0 |
| Wide new refused / aborted starts | 0 / 6 | 0 / 0 | 0 / 29 | 8 / 2 |

**Wide static failed despite successful calibration on 23 of 24 assemblies.** The one weak-signal refusal was the 40 kHz low-side adc10 assembly with board seed 38512100. All accepted wide static runs selected the curvature mode. The full AC wide model selected the axis mode on all 24 assemblies. Wide static had only 0.68–2.57 µH detected Lq−Ld. The 37 aborts were 15 HFI_NO_ROOM and 22 HFI_OUT_OF_RANGE, with no exits from the magnetic map. The 124 other misses exceeded 15° RMS without aborting. In a phase-shunt example at 30 kHz (adc5, hold, seed 38411010), initial error was 2.43° but loaded RMS was 49.70°. The result depends on tracking under load as well as initial pole resolution.

For detailed replay after `qs205` and `qs205-diag`, use the same board identifiers, calibration results and L estimates. The following example replays the 30 kHz phase case. The 39th output column is the HFI status and the 44th flags domain exits. Substitute 40000 and/or lab_low for the other cases.

```sh
path="$B/qs205/qs205_wide_dc-30000"
exe=lab
awk -F, '
    FILENAME ~ /-detect.csv$/ && FNR>1 {d[FNR-1]=$8; q[FNR-1]=$9}
    FILENAME ~ /-cal.csv$/ && FNR>1 {cal[FNR-1]=$6" "$7" "$8" "$9; skip[FNR-1]=$5}
    FILENAME ~ /[0-9].plan$/ && !skip[FNR] {
        split($0,x," ")
        split("hold step reverse crawl launch roll shaft immediate",p," ")
        for (j=1; j<=8; j++) {
            i=3*j+4
            print x[1],"new",p[j],x[2],x[3]+9+j,x[i],x[i+1],x[i+2],"1 .3",x[4],cal[FNR], \
                d[FNR],q[FNR],"0 0 0 0",x[3],"0 16"
        }
    }' "$path-$exe-detect.csv" "$path-$exe-cal.csv" "$path.plan" >"$path-$exe-detail.plan"
env -i PATH="$PATH" MOTOR_ERR=0.5 DRAG=0.006 "$B/$exe" \
    <"$path-$exe-detail.plan" >"$path-$exe-detail.csv"
```

## Limits of these checks

Mesh-2 interpolation is only one source of error. On a finer nominal mesh with interleaved angles (25 angles × 11 current pairs) the packed solution had 0.615 A vector current RMS error, 0.585 / 0.275 / 0.105 µH Ldd / Lqq / Ldq RMS error and 0.125 N·m torque RMS error. Fine-mesh unloaded Maxwell torque peaked at 0.137 N·m. To repeat, use the following commands after the offline checks.

```sh
VECLIB_MAXIMUM_THREADS=1 "$B/qs205/hub" qs205_4t validate 4 >"$B/qs205/mesh4.csv"
"$B/qs138/verify" qs205_4t <"$B/qs205/mesh4.csv" >"$B/qs205/mesh4-errors.csv"
```

All results are native simulations. The highest-value missing measurements are a winding-identified assembled speed/EMF trace, four-terminal impedance versus rotor angle and DC bias at several frequencies, signed pulse contrasts and a free spin-down test with the actual wheel. Without them, the difference between the AC and static controls limits any inference about real hardware.
