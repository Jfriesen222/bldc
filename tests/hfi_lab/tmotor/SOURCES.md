# T-Motor evidence and conventions

All seven are external rotors with 36 slots and 42 poles (21 pairs). Numbers below identify specific windings. The computed maps are engineering estimates. A model name does not imply that its inductance, startup behaviour or loss matches a production motor.

## Electrical and mechanical inputs

Model links point to specifications and bench data. Resistance links point to the Chinese specifications, where 相间内阻 means between phases. The U15 II page says only 电阻. Treating that value as line-to-line is an inference.

| Motor | rpm/V label | OD mm | g | Line mΩ | Lab V | Phase-peak base A | Wizard W |
|---|---:|---:|---:|---:|---:|---:|---:|
| [U8](https://eprints.soton.ac.uk/433170/1/US_Journal_Submission_2_V4.pdf#page=9) | 100 | 86.8 | 240¹ | [183.93](https://dspace.lib.ntua.gr/xmlui/bitstream/handle/123456789/64420/Hardware_and_Software_Design_of_a_Motion_Control_System_for_Three_Degrees_of_Freedom_Legs.pdf?isAllowed=y&sequence=1#page=48) | 22.2 | 30 | 50 |
| [U8 Lite](https://store.tmotor.com/product/u8-lite-kv100-u-efficiency.html) | 100 | 87.1 | 238 | [170 ± 5](https://store.tmotor.com/cn/product/u8-lite-kv100-u-efficiency.html) | 48 | 34 | 50 |
| [P80 III Pin](https://store.tmotor.com/product/P80-v3-pin-kv100-p-type.html) | 100 | 91.6 | 649 | [45–51](https://store.tmotor.com/cn/product/P80-v3-pin-kv100-p-type.html) | 48 | 75 | 120 |
| [MN1018](https://store.tmotor.com/product/mn1018-motor-navigator-type.html) | 72 | 121 | 1020 | [38](https://store.tmotor.com/cn/product/mn1018-motor-navigator-type.html) | 88.8 | 115 | 120 |
| [U15 II](https://store.tmotor.com/product/u15-v2-motor-u-power-kv80.html) | 80 | 147.5 | 1740 | [17](https://store.tmotor.com/cn/product/u15-v2-motor-u-power-kv80.html) | 60 | 180 | 400 |
| [MN1330](https://store.tmotor.com/product/mn1330-multirotor-uav-motor.html) | 40 | 150 | 2750 | [19.5](https://store.tmotor.com/cn/product/mn1330-multirotor-uav-motor.html) | 92 | 230 | 400 |
| [U15XXL](https://store.tmotor.com/product/u15xxl-manned-aircraft-combo.html) | 29 | 151.5 | 5130 | [20](https://store.tmotor.com/cn/product/u15xxl-manned-aircraft-combo.html) | 96 | 280 | 400 |

¹ U8 excludes leads, others include them. The original U8 is distinct from the U8 II and the Lite.

The [VESC Tool outrunner choices](https://github.com/vedderb/vesc_tool/blob/070b1dbb48cd8ba26acae3cbf0bb217c8129bc3c/mobile/SetupWizardFoc.qml#L336-L339) give 50 W around 200 g, 120 W around 750 g and 400 W around 2 kg. Choose the nearest class by mass, retaining the largest for heavier motors. Only the loss budget comes from that preset. The simulation uses the actual pole count.

- [Sotiriou, NTUA thesis](https://dspace.lib.ntua.gr/xmlui/bitstream/handle/123456789/64420/Hardware_and_Software_Design_of_a_Motion_Control_System_for_Three_Degrees_of_Freedom_Legs.pdf?isAllowed=y&sequence=1#page=50), §2.7.1, Tables 2.1, 2.3, 2.4 and Eqs. 2.33–34. The U8 and Lite lead means are (182, 184.4, 185.4) and (163.6, 171.8, 174.2) mΩ. Average the U8 measurements, use the consistent vendor value for Lite and use the midpoint for P80. The thesis identifies delta windings. We use the balanced terminal equivalent with R = R(line)/2, even for delta. The individual delta branch has three times this resistance. Zero-sequence circulation is omitted.
- That study's four-wire HM8018 angle sweep with no DC bias reports 100.9–129.0 and 50.6–84.8 µH between terminals, 42 oscillations per turn. The indicated d/q ordering gives first estimates of 50.45/64.5 and 25.3/42.4 µH in the balanced model. The frequency and absolute d-axis registration remain uncertain. [rating.c](rating.c) also projects the model back to a two-lead test, including the cross term.
- U8 and Lite generator tests give 95.4252 and 100.3892 rpm per peak line volt. For the other five assume the nameplate Kv means the same. For sinusoidal peak phase quantities, ψ = 30/(π√3 × 21 × Kv) Wb and Kt = 1.5 × 21 × ψ N·m/A. Thus Kt per peak phase amp is √3/2 times the direct reciprocal-Kv estimate in thesis Table 2.5. ESC commutation, waveform and bus utilization can shift the relation to catalogue Kv.
- [Lee, Pan and Rouse](https://par.nsf.gov/servlets/purl/10297861), §§II–III, measured J = 1.21×10⁻⁴ kg·m² on a U8 KV100 platform including a modified housing. We use that proxy. The paper describes RMS-equivalent current and reports 0.141 N·m/A at low load. Interpreting that as RMS line current gives 0.100 N·m/peak A, above the 0.087 inferred here. [Alternative Metrics, Table 1 and §6.1](https://deepblue.lib.umich.edu/bitstream/2027.42/171763/1/main.pdf#page=8) gives a 40.8 mm gap radius, 8 mm stack, 0.279 Ω delta branch and about 16 turns for U8. These are cross-checks. The fitted effective turns below need not agree with a physical winding count.
- [Vedder's 2021 report, post 27](https://vesc-project.com/comment/8339#comment-8339) describes a U15 driving a large prop up to 250 phase A. [His 2022 firmware test](https://www.youtube.com/watch?v=VGnYwuCFPi8) discusses inductance adjustment. Neither supplies an identified nonlinear map for these windings.

## Field geometry

[model.cpp](model.cpp) contains the exact dimensions in mm and effective winding parameters. Public T-Motor 3D models are available from the [U series](https://uav-en.tmotor.com/download/43.html), [Lite and P](https://uav-en.tmotor.com/download/44.html), [MN1330](https://uav-en.tmotor.com/download/46.html) and [MN1018](https://uav-en.tmotor.com/download/47.html) catalogues. These are simplified assembly exports. Vertex and face coordinates can constrain the active section without resolving the winding, iron grade, material boundaries or production revisions.

| STEP file and SHA-256 prefix | Local features used |
|---|---|
| [U8 Lite](https://cn.tmotor.com/uploadfile/downloads/tmotor-u8lite-motor-3d-model.step) `4c7f36f0b5a2` | #188378, y axis. Bore 29.25, slot floor 31.75, tooth radius 40.5, stack 8. Tooth width 2 × 38.98 sin(5° − 3.089°) ≈ 2.6. Mouth 1.5 opening to a 2.12 chamfer. Magnet #173365, z axis, 40.803–42.25 radius, 8.5 long and about 6.78–7.03° of 8.57° pitch. Both U8 cases share a simplified section. |
| [P80 III](https://cn.tmotor.com/uploadfile/downloads/tmotor-p80iii-motor-3d-model.step) `750842b6368b` | #21477, x axis at y,z ≈ 0.064. Bore 29, floor 31.509, tip 41.614, stack 18, tooth 2.4. #2218 is a 2 × 5 × 18 block. #40616 has radii 43.901 and 45.801. Approximate flat magnets by arcs and infer a 0.28 gap. Ignore axial offset between separate parts. |
| [MN1330](https://cn.tmotor.com/uploadfile/downloads/tmotor-mn1330-motor-3d-model.step) `adb5568ae22e` | #72855, z axis. Bore 50, floor 53, radius 68.8, stack 30, tooth 4.5, mouth ≈ 4.2. Magnet #32322 spans radii 69.2–72.5, roughly 8.5 wide and 31 long. #77788 reaches 75. |
| [U15XXL](https://cn.tmotor.com/uploadfile/downloads/tmotor-u15xxl-motor-3d-model.step) `d3321aa0bcd2` | #4435 and #4434, x axis near y = 127.818. Faces #8339 and #7345 give radii 68.8 and 69.35 with axial spans 48 and 55. Assume magnetic split at 73.2 with ring to 75.75. Borrow tooth and yoke dimensions from MN1330. |
| [MN1018](https://cn.tmotor.com/uploadfile/downloads/tmotor-mn1018-motor-3d-model.step) `98eb8c815683`, [U15 II](https://cn.tmotor.com/uploadfile/downloads/tmotor-u15ii-motor-3d-model.step) `82b912e780e7` | Insufficient internal detail. Estimate sections between the P80 and MN1330 geometries, constrained by OD, mass, Kv and available axial space. These two have the least constrained inductances. |

Run `node tmotor/cad.mjs path/to/model.step` on any of the first four downloads for a local coordinate audit. No CAD files are needed for generation. Cylinders, solids and face IDs refer to these exports only.

Effective series turns per tooth, magnet remanence and leakage are model inputs. For the U8 family choose these to approach the two measured no-bias inductances and Kv. For the other five choose winding strength primarily for Kv and assume 0.8–1 µH leakage. The same data used for fitting cannot validate the model.

A packing check uses N effective turns per tooth, stator tip R, slot floor F and stack h in mm. For semicircular ends of one slot pitch, mean phase path length ℓ ≈ 12N(2h + π²(R+F)/36)/1000 m. With copper resistivity 0.01724 Ω·mm²/m, A ≈ 0.01724ℓ/Rphase. Gross fill 2NA/slot area is about 35%, 29%, 27%, 23%, 22%, 30%, 32% in table order. Leads, parallel paths and end routing are unknown. For the six remaining inertias use J ≈ 0.30 m R² in SI, extrapolating U8. As a check, annuli for rim and magnet arcs alone give 0.18–0.23 m R² using assumed densities 7850 and 7500 kg/m³. Hub, shaft and bell faces carry additional inertia.

## Propeller inputs

[U8 test stand, Tables 3–4 and Fig. 20](https://eprints.soton.ac.uk/433170/1/US_Journal_Submission_2_V4.pdf#page=9) gives 6S, 28×8.4 UL, 55 g, Pout = 19.256 (rpm/1000)^2.9946 W. [prop.h](prop.h) uses 0.18388 N·m at 1000 rpm for its quadratic approximation. That study's handheld Kv reading of 105 also illustrates the spread across sources.

The other entries use the motor links above at 100% throttle. Power is approximately V × A, so these currents are DC input. The 50% torque column checks a quadratic fit fixed **only** at the endpoint.

| Motor | Prop and g | V / A DC | rpm / N·m | 50% rpm | 50% N·m reported / computed |
|---|---|---|---|---:|---:|
| U8 Lite | [G28×9.2](https://store.tmotor.com/product/g28x9_2-prop-2pcs-1pair-glossy-carbon-fiber.html) 85 | 48 / 29.30 | 3709 / 2.73 | 2268 | 1.08 / 1.02 |
| P80 III | [G32×11](https://store.tmotor.com/product/g32x11prop-2pcs-1pair-glossy-carbon-fiber.html) 107 | 46.96 / 58.51 | 3545 / 5.98 | 1982 | 1.80 / 1.87 |
| MN1018 | [G36×11.5](https://store.tmotor.com/product/g36x11_5-prop-2pcs-1pair-glossy-carbon-fiber.html) 193 | 87.26 / 78.93 | 4174 / 13.20 | 2721 | 5.41 / 5.61 |
| U15 II | [G40×13.1](https://store.tmotor.com/product/g40x13_1-prop-2pcs-1pair-glossy-carbon-fiber.html) 237 | 60 / 143 | 3546 / 18 | 2079 | 5.8 / 6.19 |
| MN1330 | [NS52×20](https://store.tmotor.com/product/ns52x20-manned-aircraft-carbon-fiber.html) 430 | 91.9 / 177.03 | 2744 / 46.25 | 1575 | 13.43 / 15.24 |
| U15XXL | [62×24](https://store.tmotor.com/product/u15xxl-manned-aircraft-combo.html) 920 | 96 / 209.09 | 2203 / 76.97 | 1296 | 24.10 / 26.64 |

Treat each integrated two-blade weight as one complete propeller. The English single-blade label is ambiguous. [Urdaneta et al.](https://fupubco.com/fuen/article/download/70/50#page=8) also budget 85 g per G28×9.2. Approximate Jprop = m r²/3 for a uniform radial mass distribution. The largest extrapolation here is the low-speed reversal. Airflow, stand interference and reverse thrust can change drag. The vendor endpoints are short tests, and some published continuous ratings are far lower, e.g. MN1330 lists 3400 W for 180 s and a 16.27 kW test endpoint.

As a scale check on bare-shaft friction, use the idle voltage and nameplate Kv to approximate no-load speed. For the six catalogue motors in order, the lab's viscous and dry terms would consume 8.5, 5.5, 6.8, 10.4, 25.0 and 14.7 W there. Reported idle inputs are 12.6, 16, 16.5, 38, 68 and 33 W, which also include electrical and speed-dependent losses. These single points cannot identify breakaway torque.
