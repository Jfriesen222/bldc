# Traction and high-saliency maps

Nine nonlinear test cases, seven design families. The first three share a
stator envelope and several modelling assumptions. All tests run in the native
simulator. Neither the current limits nor these motor parameters qualify any
controller, inverter or physical motor for operation.

Run from `tests/hfi_lab`. The native C simulator reads `traction/traction.bin`
directly. No downloads or Node installation are needed for tests.

```sh
sh traction/verify.sh
sh traction/run.sh ../../build/hfi_lab/traction-results
```

The second command runs phase and low-side builds serially. See `summary.csv`
and the per-layout CSVs in the output directory. For a single HFI assembly with
detection, commissioning and eight starts, use the following after building.

```sh
awk -v motors=model3_21 -v hz=30000 -v shared=1 -f study.awk | sed -n '5p' |
    env -i PATH="$PATH" MOTOR_ERR=.5 SUB=1 SLICES=3 DRAG=.006 WIZARD=1.25 \
    ../../build/hfi_lab/native/lab margin
```

## Motor and current guide

All currents in A phase peak, d along the open-circuit fundamental PM flux,
positive q for positive torque. R in mΩ per equivalent phase. L in µH is the
**zero-current incremental** inductance in the exported surface, before any
detector correction. Flux is phase-peak linkage in mWb. For a controller
storing mean L and difference, use (Ld+Lq)/2 and Lq−Ld respectively. Use the
actual detector outputs in closed-loop tests.

| Case | DC V | Pole pairs | R | Ld / Lq | PM | Base A | Peak test A | Map ±A per axis |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| model3_21 |400|3|16.78|228 / 1057|115.5|800|800|1200|
| model3_3d6 |320|3|6.23|147 / 608|75.6|1030|1030|1545|
| icem24 |550|3|20.53|446 / 2018|137.4|600|700|1050|
| thor |310|2|262.53|4303 / 34507|133.2|22|50|66.11|
| peic_v12 |400|2|86.61|1013 / 4701|161.8|40|160|161.68|
| bmw_i3 |300|6|5.30|79 / 272|43.6|565.7|565.7|600|
| ornl_ipm |650|4|66|1072 / 5502|121.0|60.81|250|250|
| prius04 |500|4|65|1911 / 5004|174.8|250|250|250|
| upb52 |300|8|22|265 / 463|57.1|155.56|350|350|

Base defines an instantaneous copper-loss budget 1.5 R I². The margin sweep
uses 1.25 × base, including the deliberate BMW and Prius requests beyond map
support. Peak tests use the separate peak column at nominal rate without the
wizard, with the stock V4 comparison using the same measured L. HFI reference
current can be **lower** than the command limit due to available pulse
voltage. The simulator uses 16 and 21.33 kHz zero-vector rates (8 and
10.67 kHz PWM), 12-bit ADC range ±2 × peak, and the industrial inverter with
1 µs dead time and assumed on-resistance min(35 mΩ, 2 V / peak). These are
simulation assumptions. A map exit invalidates that drive. Count it even when
an encoder also fails the same request.

## Evidence and assumptions

* **Five SyR-e magnetic models.** Reduced from
  [these motor examples](https://github.com/SyR-e/syre_public/tree/dcb2ceda3751e1356f56110cf29268bca655e492/motorExamples)
  and the [historical ICEM24 example](https://github.com/SyR-e/syre_public/blob/67c17040a4f8073a21d02b2d3fd80bba1bf106e3/motorExamples/ICEM24.mat).
  See the [source license](SyR-e-LICENSE.txt) and [2/3 transform](https://github.com/SyR-e/syre_public/blob/dcb2ceda3751e1356f56110cf29268bca655e492/mfiles/abc2dq.m).
  The input is `motorModel.FluxMap_dq`, a dense computational grid.
  R, base, peak, bus, inertia and poles use `motorModel.data` fields
  `Rs, i0, Imax, Vdc, J, p`. No manufacturer identification or independent
  high-frequency measurements are implied.
  * TeslaModel3, Tesla3D6 and ICEM24 have 54 slots, 225 mm stator OD,
    134 mm stack, 74.95 mm air-gap radius and a 0.7 mm gap. The
    [baseline drawing and Table 7.1](https://webthesis.biblio.polito.it/29169/1/tesi.pdf#page=67)
    corroborate the geometry. The files differ in series turns (21, 15,
    27), inertia and magnetic solution. Winding/PM temperatures are 120/80 °C.
  * THOR is a [ferrite-assisted reluctance design](https://iris.polito.it/retrieve/handle/11583/2940061/e384c434-4e6e-d4b2-e053-9f05fe0a1d67/2021127108.pdf#page=3),
    36 slots, 170 mm OD, 120 mm stack, 72 turns, 130/20 °C.
    Its SR convention places PM flux along negative q. Rotate current and
    flux together as (d,q) = (−q_source, d_source).
  * PEIC_PM_V12 is an [asymmetric twelve-phase IPM](https://github.com/SyR-e/syre_public/releases),
    48 slots, 158.6 mm OD, 105 mm stack, 38 turns per set, 120/20 °C.
    Represent the balanced fundamental only. For four identical sets in
    their respective dq frames, I = 4 I_set, R = R_set / 4, flux unchanged.
    This preserves total torque and copper loss. There are no circulating
    modes or twelve-phase drive electronics in this test.
* **BMW i3.** [Gierczyński and Grzesiak, 2021](https://doi.org/10.3390/en14092343),
  [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). Transcribed
  and fitted Tables A4–A6, a 7 × 7 finite-element grid with d ≤ 0 and
  q ≥ 0. The 72-slot machine has 5.3 mΩ phase resistance, 565.7 A maximum
  and 159.2 V phase limit. Both current settings use peak as a stress test.
  Assume 300 V DC, J = 0.028 kg m² and weak continuation priors at positive d.
  The paper's constant model at load has different L values.
* **ORNL baseline IPM.** [FY 2011 report](https://info.ornl.gov/sites/publications/files/Pub31483.pdf#page=98),
  Tables 1–4 and Fig. 2. The 48-slot motor has 160.4 mm rotor OD and 50.8 mm
  stack. Use 43 A RMS at the 5000 rpm test point as base and 177 A RMS as
  peak, rounded to 250 A phase peak. Model 652.4 V as 650 V, assume
  J = 0.012 kg m². Eight **estimated secants** paired with measured torque
  constrain an inferred maximum-torque-per-ampere locus. With g = Lq−Ld use
  d = (PM−√(PM²+8g²I²))/(4g). Weak saturating priors with 170 µH leakage
  supply the missing directions. This does not identify a full flux map.
* **Prius 2004.** [ORNL/TM-2007/247, Table 3.2](https://www.osti.gov/servlets/purl/921783#page=29)
  provides 161 measured locked-rotor torques. [DC connection](https://info.ornl.gov/sites/publications/Files/Pub57343.pdf#page=10)
  gives phase currents (I, −I/2, −I/2). [Burress, §§4.1–4.2](https://web.eecs.utk.edu/~tolbert/publications/tim_burress_thesis.pdf#page=83)
  gives 65 mΩ phase R, 1.916/5 mH static L and a power-invariant constant
  of 0.214, converted to 0.214 √(2/3) Wb. Terminal A to parallel B/C gives
  1.5 × phase L. Phase-pair R is twice phase R. Torque constrains only the
  angular derivative of coenergy, so a weak radial prior remains necessary.
  Use the 250 A table endpoint for both current tests and assume J = 0.023 kg m².
* **UPB 52 kW.** [Kirgsn, Electric Motor Temperature v3](https://www.kaggle.com/datasets/wkirgsn/electric-motor-temperature)
  and [Kirchgässner, Wallscheid and Böcker, Table I](https://arxiv.org/pdf/2103.16323#page=5).
  The adapted UPB data and coefficient block are available under
  [CC BY-SA 4.0](https://creativecommons.org/licenses/by-sa/4.0/).
  Interpret nominal 110 A as RMS. Use 350 A near the largest logged vector,
  assume 300 V DC, J = 0.025 kg m², 22 mΩ at 60 °C, copper coefficient
  0.0039/K and a 1.35 V vector drop. Infer flux from steady voltage balance
  above 1000 rpm, PM 35–65 °C, consecutive changes below 5 rpm and 1 A.
  Group by 10 A bins with ≥30 samples. Positive d and large pure q are
  poorly constrained. The dataset describes torque as derived from currents
  and voltages, so its residual is a consistency check. The logs are 2 Hz and
  cannot resolve carrier response.

## Verification and regeneration

Fit a q-even cubic tensor-product B-spline for coenergy W. Its gradient gives
flux, its Hessian gives the reciprocal incremental inductance matrix, and
torque is 1.5 p (Ψd iq − Ψq id). The generator enforces positive definiteness
on every cell's 16 Bernstein control matrices after float32 rounding.
Nonnegative Bernstein weights give the lower bound in `fit.csv`. The C test
checks inversion, energy, reciprocity, boundaries and free-shaft power balance.

`fit.csv` reports RMS vector flux and torque residuals per source point or
bin. The held sets are interleaved SyR-e grid nodes, alternate BMW grid
intersections, 75/150 A rings for ORNL and Prius, and entire UPB profiles
with ID divisible by four. UPB held 93,209 samples in 54 bins and gave
0.869 mWb and 2.17 Nm RMS. The other holds mainly test interpolation.
The export refits all samples. The coefficient file stores little-endian
float32 blocks indexed by `table.h`, like the native host used for testing.

`direct.csv` differentiates the source SyR-e arrays over ±5% of peak and
retains both cross terms. `tilt.csv` uses the fitted Hessian with the low-L
axis angle ½ atan2(−2Ldq,Lqq−Ldd). Near equal eigenvalues, this angle is
poorly conditioned. `polarity.csv` compares Ψd(+I,0)+Ψd(−I,0)−2Ψd(0,0)
and Ψd(0,I)−Ψd(0,0). The latter even changes sign under fitting at 140 A
on ICEM24. Treat absolute HFI polarity and acquisition rates as uncertain.
These maps omit iron-loss dynamics, slot harmonics and hysteresis.

For optional regeneration use a separate empty working directory, Node 20+
and curl/unzip. Input SHA-256 checks pin the source editions. If the Kaggle
download requests authentication, place the v3 `measures_v2.csv` directly in
the input directory. No original MAT files, PDFs or recordings are supplied.

```sh
work=$(mktemp -d)
sh traction/fetch.sh "$work/in"
mkdir "$work/out"
node traction/generate.mjs "$work/in" "$work/out"
for f in traction.bin table.h types.inc cases.inc fit.csv polarity.csv tilt.csv direct.csv
do
    cmp "traction/$f" "$work/out/$f"
done
```
