# Motor range and current limits

Run `make -C tests/hfi_lab -j2 margin` to simulate both phase shunts and three low-side shunts. The resulting files are in `build/hfi_lab/native`. Each row in `limits.csv` includes the phase resistance, selected motor-class loss, original reference current, wizard current and test ceiling.

| Drive | Model | Cases |
|---|---|---|
| Bicycle hub | [Bafang G310](g310/README.md) | Freewheel, drivetrain drag, bare rotor and fewer turns |
| Direct-drive bike hub | [QS205 50H](qs205/README.md) | Winding, slot opening and high-frequency response |
| Scooter | [Ninebot G30](g30/README.md) | Three magnetic geometries, each with and without dispersion |
| Balance wheel | [SuperFlux](superflux/README.md) | Frequency-dependent and magnetostatic variants |
| Mid-drive | [Bafang BBSHD](bbshd/README.md) | Gear friction, connected wheel and winding |
| Geared IPM | [QSJ165A-60 V3](qsj165/README.md) | Five pole pairs, VESC settings, alternative saturation maps and two-way gear contact |
| Marine | [Flipsky 65161](foil/README.md) | Axial length, sleeve and winding assumptions |
| RC | [2200 Kv inrunner](rc/README.md) | Supply, resistance and geometry |
| Multirotors | [T-Motor](tmotor/README.md) | Seven 42-pole outrunners from U8 to U15XXL, including propeller starts |
| High voltage | [Traction maps](traction/README.md) | Nine scenarios based on seven designs, including three related traction IPMs |
| Field measurements | [Nine electrical scenarios](field/README.md) | VESC terminal data, alternative windings and an ironless control |
| Unknown 9 kW | [VESC configuration](field/india9kw.md) | Five pole pairs with assumed saturation, rotor inertia and inverter |
| Traction | [QS138](QS138.md), [hairpin](hairpin/README.md) | Saturation, rotor geometry and high-frequency resistance |
| Skateboard and other motors | [Field and analytical models](MODEL.md) | Winding connections, magnet strength, hysteresis, saliency and negative controls |

The family pages give the evidence behind the model and the assumptions needed to fill gaps. Several cases share magnetic geometry. Treat them as sensitivity tests. They do not represent independent measurements of production motors.

## What the sweep measures

The wizard in [conf_general.c](../../conf_general.c) computes the peak phase current as `sqrt(loss_W / (1.5 * R_phase))`. The user chooses a loss class. [cases.c](cases.c) records the choices for these tests. Multiplying that current by 1.25 increases copper loss by 56.25% at constant resistance. For example, 120 W and 13.35 mΩ give a 77.4 A limit and a 96.8 A stress point. The measured 6374 winding is 23.315 mΩ, giving 58.6 A and 73.2 A. The separate 100 A skateboard reversal study goes further.

* The margin suite uses nominal resistance for the load scale so two controllers see the same requested torque current. It assumes an adequately sized controller, scales the ADC range for high-current drives and omits any board-specific clamp. These are simulation loads.
* The controller gets a perturbed resistance and magnet flux. The inductance probe uses the wizard's 10 kHz zero-vector rate and the last step of the nominal resistance test. Current-loop gains use a 1 ms time constant.
* [study.awk](study.awk) pairs supply, angles, direction and noise across methods. At each of two frequencies, three noise settings and two signs, one simulated free rotor is commissioned. [campaign.c](campaign.c) then starts eight times from other electrical angles. Holds use 25%, 50%, 80%, 90% and 100% of the stress point. A step, reversal and immediate load also command 100%.
* `margin-phase.csv` and `margin-low.csv` retain refused calibrations. Passing requires a completed run, at most 15° electrical RMS error, at most 120% peak current, correct polarity and valid ADC samples. Inspect `outside` before interpreting a failure. A measured map ending at 26 A cannot validate overshoot past that point.
* The three negative controls have no reliable way to distinguish north from south. A calibration refusal is expected. They remain in the raw files.

## Reproducing the field models

The [finite element solver](fem/solver.h) and [AC reduction](fem/ac.h) are shared by the geometry-specific generators. They are offline tools. A normal test build uses the checked-in data without solving the mesh or installing a scripting environment. The `check` target exercises energy balance and flux derivatives. The family-specific verification targets compare against separate field solves. The 90H surfaces cover test currents up to 500 A. The dispersive part of a model can be less certain at high bias than its static response.
