# PMSM field-oriented control in Simulink

Models, scripts and tests built from `PMSM_FOC_Design_Guide.md`. It is meant for teaching and presenting, for building on, and for generating embedded C code for the controller and for a discrete-time plant (hardware testing).

Requires MATLAB R2025b with Simulink, Simulink Test, Embedded Coder and Simulink Coder. Open the project first: `openProject('PMSM_FOC.prj')`. That puts every folder on the path and sends build files to `work/`.

## Start here

| To do this | Do this |
|---|---|
| Follow the guide with live results | open `live/PMSM_FOC_Walkthrough.m` (outputs are embedded) |
| See the models | `open_system('PMSM_FOC_Top')`, then dive into `Controller` and `PlantWrapper` |
| Run a scenario | `out = pmsm_run('Mode',struct('INV_MODEL',2),'StopTime',0.05)` |
| Plot a teaching scenario | `pmsm_demo("speedStep")` (also `frames`, `operatingLimits`, `currentStep`, `angleError`, `delayComp`, `fieldWeakening`, `inverterLevels`, `sampling`) |
| Check against the guide | `pmsm_verify` (table of expected vs measured) or `runtests('PMSM_FOC_Tests')` |
| Generate embedded code | `pmsm_codegen` (controller and plant, single precision, SIL checks) |

## Layout

```
models/PMSM_FOC_Top.slx          stimulus + Controller + PlantWrapper (model references)
models/PMSM_Controller.slx       the code you would run on the processor, step Ts = 100 us
models/PMSM_PlantWrapper.slx     inverter, transforms, dq motor, sensors, step Tp = 5 us
models/PMSM_FOC_Lib.slx          Clarke, Park and the shared building blocks (library)
data/PMSM_FOC.sldd               parameters, buses, lookup tables, variant selectors, float type fp_t
scripts/                         pmsm_default_params, pmsm_build_dictionary, pmsm_run, pmsm_demo,
                                 pmsm_verify, pmsm_codegen, pmsm_plant_replay, pmsm_annotate_models, ...
ref/pmsm_ref_sim.m               independent pure-MATLAB simulation of the guide's check (golden reference)
tests/PMSM_FOC_Tests.m           unit tests (tags: fast, closedloop, slow, codegen)
tests/features/*.feature         Gherkin tests for Clarke and Park (run with the model_test tool)
live/PMSM_FOC_Walkthrough.m      Live Script
work/                            derived files (cache, generated code), safe to delete
```

## How the guide maps onto the models

* **Boundary (Section 13):** only duty cycles, sampled phase currents, angle and speed cross between Controller and PlantWrapper. Each side has its own transform blocks; the controller uses the estimated angle, the plant the true one.
* **Variants (Section 15, 16):** chosen by dictionary variables, never by editing a model.

| Variable | Values |
|---|---|
| `INV_MODEL` | 0 average, 1 average with dead time and drops, 2 carrier PWM with switches |
| `PLANT_FORM` | 0 continuous states on ode4 (reference), 1 discrete-time step for code generation |
| `PLANT_INTEG` | discrete plant: 0 RK4, 1 forward Euler |
| `PLANT_MECH` | 0 free mechanics, 1 forced speed (locked rotor = forced at 0) |
| `CUR_REF_MODE` | 0 id* = 0, 1 MTPA table, 2 MTPA + field weakening B, 3 field-weakening table A, 4 test stimulus |
| `ANGLE_SRC` | 0 encoder angle direct, 1 PLL angle |
| `SENS_AAF`, `SENS_NOISE`, `INV_DELAY` | anti-alias filter, current noise, inverter step delay (debug) |

* **Parameters:** `Plant`, `Inv`, `Sens`, `Sup`, `Ctl`, `Scn` are struct parameters. The controller has its own copy of the motor data (`Ctl.Ld`, ...) so mismatch can be studied. `pmsm_run('Param',struct('Ctl',struct('Ld',0.6e-3)))` overrides fields without touching files.
* **Colour code in the models:** blue abc, green alpha-beta, orange dq, yellow angle/speed, red limits, grey sensors. Equations are annotated inside each block (`pmsm_annotate_models` re-applies them).

## Verification (guide Section 19)

`pmsm_verify` reproduces tests T1 to T12 plus block-level checks (U1 to U4: modulator, voltage limit, current limit, PLL) and extras (E1 to E3: plant forms, a 30-combination variant matrix, sensors). The Simulink closed loop also matches the independent MATLAB simulation to 1e-14 A.

Where the model differs from the guide's published numbers, and why:

* **T7, T9:** the guide's Python check used the exact rotor speed. The model uses the PLL speed estimate (Section 16.7), so the load-step speed dip is 16.3 instead of 15.7 rad/s and T9's residual currents are about 0.3 A off. The tolerances say so.
* **T8** uses a free rotor (a locked rotor gives -5.2 A, the guide says -6.17 A).
* **Level 2 inverter:** with Tp = 0.5 us the PWM resolves the duty in 1 % steps (1.3 V at 260 V). Against Kpd = 1.57 V/A this leaves a small limit cycle of about 0.4 A in the current loop. Real PWM timers resolve much finer; reduce `Tp` to see it shrink.

## Embedded code

`pmsm_codegen` switches `fp_t` to single, builds `PMSM_Controller` and `PMSM_PlantWrapper` with the ERT target (generic 32-bit MCU, no dynamic memory) and verifies them by software-in-the-loop:

* controller: 681 lines of C, SIL equals the model to single-precision round-off (max duty difference 8e-7);
* plant: 580 lines of C, no continuous states, 100 us sensor sampling as a sub-rate of the 5 us base step, SIL agrees to about 5e-6 of range.

Notes:

* Single precision requires the discrete plant (`PLANT_FORM = 1`); continuous states need double. The builder selects it for you.
* On macOS the Coder toolchain needs a full Xcode as the developer directory. `pmsm_setup_toolchain` points `DEVELOPER_DIR` at an installed `Xcode*.app` for the MATLAB session only.
* `pmsm_codegen('Tunable',true)` exports the parameter structs as globals. Gains that are expressions of other parameters (for example `Ctl.kv/sqrt(3)`) are inlined, which is why the diagnostic `ParameterTunabilityLossMsg` is a warning in these models.
* No MCU support package or Fixed-Point Designer is installed here, so there is no PIL and no fixed-point conversion. Add the hardware settings of your target in `configureErt` inside `pmsm_codegen`.
* The plant runs 4 RK4 stages at 200 kHz (or one Euler stage). `PLANT_INTEG = 1` is within 0.025 A of the reference over the full speed-and-load scenario.

## Known limits and ideas

* Constant inductances, sinusoidal back-EMF, no iron loss (guide Appendix C). Saturation maps, cogging and harmonics are extension points inside the motor variants.
* Sensorless control replaces the `AngleSpeed` block only.
* The Gherkin tool cannot test blocks whose ports use the `fp_t` alias, so only Clarke and Park have feature files; the controller subsystems are tested by `pmsm_verify` (U1 to U4).
