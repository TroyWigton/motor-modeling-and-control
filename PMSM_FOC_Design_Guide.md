# Closed-Loop Field-Oriented Control of a Permanent-Magnet Synchronous Motor (PMSM)
## Instructional and Design Guide for a Simulink Implementation

**Scope:** a three-phase permanent-magnet synchronous motor (PMSM) controlled by field-oriented control (FOC), simulated in closed loop with a controller subsystem, a plant wrapper, and a switchable inverter model (average model first, detailed variants later).

**How this document is organized**

| Part | Sections | Purpose |
|---|---|---|
| I. Instructional | 1 to 12 | Teaches the concepts: frames, Clarke and Park transforms, torque, field weakening, the inverter, modulation, sampling, and sensorless and direct torque control |
| II. Design specification | 13 to 20 | Defines the architecture, ports, equations, algorithms, tuning, Simulink setup, and test plan |
| III. Reference | 21, 22, Appendices | Variable glossary, reference parameter set, derivations, and code |

**Verification status.** The equations, tuning rules, and example numbers in this guide were checked with an independent closed-loop Python simulation (average inverter with one-step delay, fourth-order Runge-Kutta plant at 5 µs, controller at 100 µs). Section 19 lists the expected results you should reproduce in Simulink. Where something is a starting value that you still need to tune, the text says so.

---

## Contents

  - [Acronyms used in this document](#acronyms-used-in-this-document)
- [Part I. Instructional](#part-i-instructional)
  - [1. The big picture](#1-the-big-picture)
  - [2. Coordinate frames: abc, αβ, and dq](#2-coordinate-frames-abc-αβ-and-dq)
  - [3. The three phase currents and the Clarke transform](#3-the-three-phase-currents-and-the-clarke-transform)
  - [4. The Park transform](#4-the-park-transform)
  - [5. Worked numerical example](#5-worked-numerical-example)
  - [6. The motor model](#6-the-motor-model)
  - [7. What `id` and `iq` do: torque and maximum torque per ampere (MTPA)](#7-what-id-and-iq-do-torque-and-maximum-torque-per-ampere-mtpa)
  - [8. Voltage and current limits, and field weakening](#8-voltage-and-current-limits-and-field-weakening)
  - [9. The inverter, duty cycle, and pulse-width modulation (PWM)](#9-the-inverter-duty-cycle-and-pulse-width-modulation-pwm)
  - [10. The modulator: from voltage commands to duty cycles](#10-the-modulator-from-voltage-commands-to-duty-cycles)
  - [11. Sampling, delay, and angle compensation](#11-sampling-delay-and-angle-compensation)
  - [12. Sensorless control and direct torque control (conceptual)](#12-sensorless-control-and-direct-torque-control-conceptual)
- [Part II. Design specification](#part-ii-design-specification)
  - [13. System architecture](#13-system-architecture)
  - [14. Plant wrapper specification](#14-plant-wrapper-specification)
  - [15. Inverter variants (switchable)](#15-inverter-variants-switchable)
  - [16. Controller specification](#16-controller-specification)
  - [17. Tuning](#17-tuning)
  - [18. Simulink build guide](#18-simulink-build-guide)
  - [19. Verification plan and expected results](#19-verification-plan-and-expected-results)
  - [20. Pitfalls checklist](#20-pitfalls-checklist)
- [Part III. Reference](#part-iii-reference)
  - [21. Variable and term glossary](#21-variable-and-term-glossary)
  - [22. Reference parameter set](#22-reference-parameter-set)
  - [Appendix A. Derivations](#appendix-a-derivations)
  - [Appendix B. Code](#appendix-b-code)
  - [Appendix C. Assumptions and limits of validity](#appendix-c-assumptions-and-limits-of-validity)

---

## Acronyms used in this document

Each acronym is also spelled out where it first appears in Part I, Part II, and Part III. This table keeps the full forms in one place near the top. A longer glossary is in Section 21.8.

| Acronym | Full form | Meaning in this guide |
|---|---|---|
| ADC | Analog-to-digital converter | Converts a sensor signal into a number the controller can use |
| DC | Direct current | A constant (non-alternating) quantity; also the supply that feeds the inverter |
| DTC | Direct torque control | Controls stator flux and torque directly, without current regulators |
| EMF | Electromotive force | "Back-EMF" is the voltage the spinning magnets induce in the windings |
| FOC | Field-oriented control | Control in the rotor-fixed dq frame |
| FW | Field weakening | Negative `id` to lower the flux and allow higher speed at the voltage limit |
| HFI | High-frequency injection | A sensorless method for standstill and low speed |
| IPM | Interior permanent magnet | Magnets buried in the rotor; `Lq > Ld` |
| MTPA | Maximum torque per ampere | The `id`, `iq` split that gives a torque with the least current |
| MTPV | Maximum torque per volt | The best operating point when the voltage limit dominates |
| PI | Proportional-integral | A feedback regulator: a gain times the error plus a gain times the accumulated error |
| PLL | Phase-locked loop | Tracks the rotor angle and produces a smooth speed estimate |
| PM | Phase margin | A measure of how close a feedback loop is to instability |
| PMSM | Permanent-magnet synchronous motor | The motor type in this guide |
| PPR | Pulses per revolution | The resolution of the angle encoder |
| PWM | Pulse-width modulation | Switching the inverter on and off, with the on-time fraction (duty cycle) setting the average voltage |
| SI | International System of Units | Volts, amperes, ohms, and so on |
| SPM | Surface permanent magnet | Magnets on the rotor surface; `Ld ≈ Lq` |
| SVPWM | Space-vector pulse-width modulation | A modulation method equivalent to min-max common-mode injection |
| dq | Direct-quadrature | The two rotor-fixed axes: d along the magnet flux, q 90° ahead of it |

---

## Conventions used throughout

| Item | Convention |
|---|---|
| Transform scaling | Amplitude-invariant (scale factor 2/3). The space vector length equals the peak phase current. |
| Electrical angle `θe` | Measured from the phase-a axis (which is the α axis) to the d axis, counter-clockwise positive. |
| Phase sequence | a, then b, then c, counter-clockwise, 120° apart. |
| q axis | Leads the d axis by +90° electrical. |
| Signs | Positive current flows into the winding. Positive `Te` accelerates the rotor in the +θ direction. Positive load torque `TL` opposes rotation. |
| Electrical vs mechanical | `θe = p · θm` and `ωe = p · ωm`, where `p` is the number of pole pairs. |
| Units | International System of Units (SI) throughout: volts, amperes, ohms, henries, webers, N·m, kg·m², radians, seconds. |
| Notation | `*` means a command or reference. A hat (`^`) means an estimate or measured value. `_meas` means a measured value after sensor effects. |

---

# Part I. Instructional

## 1. The big picture

A permanent-magnet synchronous motor (PMSM) has three stator windings (phases a, b, c) and a rotor with permanent magnets. A power converter called an inverter applies voltages to the three windings. The currents that result create torque by interacting with the rotor magnetic field.

Field-oriented control makes the motor easy to regulate by describing the three-phase currents in a coordinate system that rotates with the rotor. This is called the dq frame: the **d (direct) axis** points along the rotor's magnet flux, and the **q (quadrature) axis** is 90° ahead of it. Section 2 explains frames in detail. In that system:

- One component of current (`iq`) produces torque directly.
- The other component (`id`) controls the magnetic flux, and, in motors with rotor saliency, adds some extra torque.
- In steady operation both are constant (direct current, DC) values, so ordinary proportional-integral (PI) regulators (feedback controllers) can track them without steady-state error.

The complete loop works like this:

```mermaid
flowchart TD
    cmd(["speed command"]) --> spd["speed loop"]
    spd -->|"torque command,<br/>then id*, iq*<br/>(current commands)"| reg["current regulators<br/>(PI + decoupling)"]
    reg -->|"vd*, vq*<br/>(voltage commands)"| ipark["inverse Park"]
    ipark -->|"voltage commands in<br/>the stationary frame"| mod["modulator"]
    mod -->|"duty cycles"| inv["inverter"]
    inv -->|"phase voltages"| motor["motor"]

    motor -->|"measured wire currents<br/>ia, ib, ic"| clarke["Clarke"]
    clarke --> park["Park"]
    park --> reg

    motor -. "speed" .-> spd
```

Every box in that picture is defined in this document, along with the equations to implement it.

---

## 2. Coordinate frames: abc, αβ, and dq

A **frame** (reference frame) is a coordinate system: a set of axes used to describe a vector. The same current can be written in different frames without changing the physics, just as "3 m east and 4 m north" and "5 m ahead and 0 m to the right" can describe the same location from two different viewpoints.

| Frame | Axes | Fixed or rotating | What its values look like in steady operation |
|---|---|---|---|
| **abc** | Three axes, 120° apart, one along each physical winding | Fixed to the stator | Three sine waves, 120° apart. These are the quantities you can measure on the wires. |
| **αβ** (alpha-beta) | Two perpendicular axes, α aligned with phase a | Fixed to the stator | Two sine waves, 90° apart. They are the horizontal and vertical parts of one rotating arrow. |
| **dq** (direct-quadrature) | d along the rotor magnet axis; q 90° ahead of d | Rotates with the rotor at `ωe` | Two constant (DC) values |

The names "direct" and "quadrature" describe the axes: the **d (direct) axis** lies along the magnet flux, and the **q (quadrature) axis** is a quarter turn (90°) away from it.

![Stator phase axes a, b and c fixed in space. A rotor with a north-south magnet turns counter-clockwise at electrical angle θe from the phase-a axis. The d axis points along the magnet's north pole and the q axis is 90° ahead of it. A 10 A current vector sits 110° from d, giving id = −3.42 A and iq = 9.40 A.](figures/dq_geometry.png)

*The d axis points along the magnet's north pole and turns with the rotor; `θe` is measured from the phase-a axis to d. The current shown has `id < 0` and a larger `iq`, as in an IPM motor near MTPA. In an SPM motor with `id* = 0`, the current lies on q.*

Changing frames does not change the physics, only how it is described. What the rotation does change is the equations. When you describe a motor in a rotating frame, extra cross-coupling terms (`ωe·Lq·iq` and `ωe·(Ld·id + λm)`) appear. They arise because the axes are spinning, not because anything else has been added to the motor.

---

## 3. The three phase currents and the Clarke transform

### 3.1 Three currents, only two numbers of information

For a balanced three-phase motor driven at electrical angle `θ`:

```
ia = I · cos(θ)
ib = I · cos(θ − 120°)
ic = I · cos(θ − 240°)
```

where `I` is the peak current. These always satisfy:

```
ia + ib + ic = 0
```

In a three-wire star-connected motor, current leaving through one phase must return through the other two. So if two currents are known, the third follows, and three numbers carry only two numbers of information. The Clarke transform removes the redundancy.

### 3.2 The space vector idea

Each winding produces magnetic effect along its own axis: the a axis at 0°, the b axis at 120°, the c axis at 240°. Combine the three currents into one arrow, the **space vector**, using complex numbers (where `j` is the square root of −1, and multiplying by `e^(jφ)` rotates a point by angle `φ`):

```
i_space = (2/3) · ( ia·e^(j0°) + ib·e^(j120°) + ic·e^(j240°) )
```

For the balanced currents above, this equals `I · e^(jθ)`. In other words, it is an arrow of constant length `I` that rotates at the electrical frequency. The factor 2/3 is chosen so that the arrow length equals the peak phase current (derivation in Appendix A.1).

### 3.3 The transform equations

Split the arrow into its horizontal (α) and vertical (β) parts:

```
iα = (2/3) · ( ia − ½·ib − ½·ic )
iβ = (1/√3) · ( ib − ic )
i0 = (1/3) · ( ia + ib + ic )
```

In matrix form:

```
[ iα ]         [ 1    −1/2     −1/2   ] [ ia ]
[ iβ ]  =  2/3 [ 0    √3/2    −√3/2   ] [ ib ]
[ i0 ]         [ 1/2   1/2      1/2   ] [ ic ]
```

`i0` is the zero-sequence (common-mode) component. For a three-wire star motor it is zero, so you only need two numbers. When `ia + ib + ic = 0`, the equations simplify:

```
iα = ia
iβ = (ia + 2·ib) / √3
```

### 3.4 The inverse Clarke transform

```
ia = iα + i0
ib = −½·iα + (√3/2)·iβ + i0
ic = −½·iα − (√3/2)·iβ + i0
```

### 3.5 Scaling conventions (a common source of errors)

There are two conventions in use. **Do not mix them.**

| Item | Amplitude-invariant (this guide) | Power-invariant |
|---|---|---|
| Scale factor `k` | 2/3 | √(2/3) |
| Vector length for peak current `I` | `I` | `√(3/2) · I` |
| Instantaneous power | `P = 1.5·(vα·iα + vβ·iβ) + 3·v0·i0` | `P = vα·iα + vβ·iβ + v0·i0` |
| Torque equation | `Te = 1.5·p·(λd·iq − λq·id)` | `Te = p·(λd·iq − λq·id)` (with all dq quantities, including `λm`, scaled by `√(3/2)`) |

Check which convention any library block (such as a Clarke block in Simscape Electrical or the Motor Control Blockset) uses before combining it with your own equations.

---

## 4. The Park transform

After Clarke, the current is a vector of constant length spinning at the electrical frequency, and its `iα` and `iβ` components are still sine waves. Regulators struggle with sine-wave targets because the target keeps moving.

The Park transform changes your viewpoint to the rotor. You rotate the axes by the rotor electrical angle `θe`, so the vector appears still.

### 4.1 Derivation

In complex form, rotating the axes forward by `θe` is the same as rotating the vector backward by `θe`:

```
i_dq = i_αβ · e^(−jθe)
     = (iα + j·iβ) · (cos θe − j·sin θe)
     = ( iα·cos θe + iβ·sin θe ) + j·( −iα·sin θe + iβ·cos θe )
```

### 4.2 Park transform (αβ to dq)

```
id =  iα·cos θe + iβ·sin θe
iq = −iα·sin θe + iβ·cos θe
```

```
[ id ]   [  cos θe   sin θe ] [ iα ]
[ iq ] = [ −sin θe   cos θe ] [ iβ ]
```

### 4.3 Inverse Park transform (dq to αβ)

```
iα = id·cos θe − iq·sin θe
iβ = id·sin θe + iq·cos θe
```

### 4.4 The two steps combined (abc directly to dq)

```
id =  (2/3) · [ ia·cos θe + ib·cos(θe − 120°) + ic·cos(θe + 120°) ]
iq = −(2/3) · [ ia·sin θe + ib·sin(θe − 120°) + ic·sin(θe + 120°) ]
```

(Here `cos(θe + 120°)` equals `cos(θe − 240°)`.)

### 4.5 Why it turns sine waves into DC

If the current vector is at angle `θe + φ`, meaning it leads the d axis by an angle `φ`, then:

```
iα = I·cos(θe + φ)
iβ = I·sin(θe + φ)
```

Substituting into the Park equations, the `θe` terms cancel (using the angle-difference identities for cosine and sine), which leaves:

```
id = I·cos φ
iq = I·sin φ
```

As long as the rotor and the current vector rotate together, `φ` is constant, so `id` and `iq` are constants. The angle `φ` is the current angle from the d axis.

### 4.6 What happens when the angle is wrong

If the controller uses an angle `θ̂ = θe + Δ` (an offset `Δ` from the true angle), its measured dq currents are the true ones rotated by `−Δ`:

```
id_meas = id_true·cos Δ + iq_true·sin Δ
iq_meas = −id_true·sin Δ + iq_true·cos Δ
```

Equivalently, the true currents are:

```
id_true = id_meas·cos Δ − iq_meas·sin Δ
iq_true = id_meas·sin Δ + iq_meas·cos Δ
```

So if the controller regulates `id_meas = 0` and `iq_meas = 30 A` with a 10° angle error, the true `id` is `−30·sin 10° = −5.2 A` and the true `iq` is `30·cos 10° = 29.5 A`: torque falls slightly, and an unintended `id` appears. (The numerical check reproduced these relationships to better than 0.01 A, Section 19.)

---

## 5. Worked numerical example

Let `I = 10 A`, rotor angle `θe = 30°`, and the current vector at `50°`, so the current leads the d axis by `φ = 20°`. This first example is a transform check, chosen so that the arithmetic is easy to follow by hand. It is not a typical operating point: in a real drive most of the current lies on the q axis. A realistic point follows in the second example at the end of this section.

**Phase currents**

```
ia = 10·cos(50°)         =  6.428 A
ib = 10·cos(50° − 120°)  =  3.420 A
ic = 10·cos(50° − 240°)  = −9.848 A       (sum = 0)
```

**Clarke**

```
iα = ia                         = 6.428 A
iβ = (ia + 2·ib)/√3 = 13.268/1.732 = 7.660 A
check: 10·cos 50° = 6.428,  10·sin 50° = 7.660
```

**Park** (`θe = 30°`, so `cos = 0.866` and `sin = 0.5`)

```
id =  6.428·0.866 + 7.660·0.5   = 9.397 A     (= 10·cos 20°)
iq = −6.428·0.5   + 7.660·0.866 = 3.420 A     (= 10·sin 20°)
```

Use this as your first unit test for the transform blocks (Section 19, test T1).

**Second example: a realistic operating point**

Keep `I = 10 A` and `θe = 30°`, but put the current vector at `140°`, so the current leads the d axis by `φ = 110°`. This is the kind of point an interior permanent magnet (IPM) motor uses near maximum torque per ampere (MTPA, Section 7): `iq` is the larger component and `id` is negative. A surface permanent magnet (SPM) motor with `id* = 0` would sit at `φ = 90°`, with all of the current on q.

**Phase currents**

```
ia = 10·cos(140°)         = −7.660 A
ib = 10·cos(140° − 120°)  =  9.397 A
ic = 10·cos(140° − 240°)  = −1.736 A       (sum = 0 within rounding)
```

**Clarke**

```
iα = ia                         = −7.660 A
iβ = (ia + 2·ib)/√3 = 11.134/1.732 = 6.428 A
check: 10·cos 140° = −7.660,  10·sin 140° = 6.428
```

**Park** (`θe = 30°`, so `cos = 0.866` and `sin = 0.5`)

```
id = −7.660·0.866 + 6.428·0.5   = −3.420 A     (= 10·cos 110°)
iq =  7.660·0.5   + 6.428·0.866 =  9.397 A     (= 10·sin 110°)
```

Because 110° = 90° + 20°, `id` and `iq` have the same magnitudes as in the first example with their roles swapped, and `id` is negative. This point also checks that negative values pass through the transforms correctly: a negative `iα`, a negative `id`, and a current angle past 90°. Use it as test T1b (Section 19).

---

## 6. The motor model

This is the plant that the controller will regulate. It assumes magnetically linear iron (no saturation), sinusoidal back electromotive force (back-EMF, the voltage induced by the spinning magnet), and no iron losses. Section 14 lists extensions.

### 6.1 Flux linkage

Flux linkage is the amount of magnetic flux linking a winding, in webers. In the dq frame:

```
λd = Ld·id + λm          (d axis: own inductance times current, plus the magnet flux)
λq = Lq·iq               (q axis: the magnets contribute nothing along q)
```

`λm` is the flux the permanent magnets alone produce. `Ld` and `Lq` are the inductances along the d and q axes. In a motor with magnets mounted on the rotor surface (a **surface permanent magnet**, SPM, motor) `Ld ≈ Lq`. In a motor with magnets buried inside the rotor (an **interior permanent magnet**, IPM, motor) `Lq > Ld`, a property called **saliency**.

### 6.2 Electrical equations (voltage to current)

The stator voltage equation in the stationary frame is `v = R·i + dλ/dt`. Transformed into the rotating frame (Appendix A.3), it becomes:

```
vd = R·id + Ld·d(id)/dt − ωe·Lq·iq
vq = R·iq + Lq·d(iq)/dt + ωe·(Ld·id + λm)
```

Solved for the current derivatives, which is the form you integrate in simulation:

```
d(id)/dt = ( vd − R·id + ωe·Lq·iq ) / Ld
d(iq)/dt = ( vq − R·iq − ωe·(Ld·id + λm) ) / Lq
```

The terms with `ωe` are the **cross-coupling** terms, which come from the rotation of the frame, and the term `ωe·λm` is the **back-EMF** (the voltage the magnets induce in the q axis).

### 6.3 Torque

```
Te = 1.5 · p · ( λd·iq − λq·id )
   = 1.5 · p · [ λm·iq + (Ld − Lq)·id·iq ]
         magnet torque ┘   └──── reluctance torque
```

The first form is the cross product of the flux and current vectors. In the second form:

- The **magnet torque** `1.5·p·λm·iq` is proportional to `iq`. The constant `Kt = 1.5·p·λm` is the **torque constant** (N·m per ampere of `iq`).
- The **reluctance torque** `1.5·p·(Ld − Lq)·id·iq` exists only when `Ld ≠ Lq`. In an IPM motor `Ld − Lq` is negative, so a negative `id` produces a positive reluctance torque.

### 6.4 Mechanical equations (torque to speed and angle)

```
J · d(ωm)/dt = Te − TL − B·ωm
d(θm)/dt     = ωm
θe = p·θm  (wrapped to one revolution),     ωe = p·ωm
```

`J` is the rotor inertia (plus attached load), `B` is a viscous friction coefficient, and `TL` is the external load torque (your disturbance input). You can add Coulomb (dry) friction `Tc·tanh(ωm/ω0)` with a small `ω0` for a smooth sign function.

### 6.5 Complete state model

| Item | Content |
|---|---|
| States | `id`, `iq`, `ωm`, `θm` |
| Inputs | `vd`, `vq` (from the controller, via the wrapper), `TL` (disturbance) |
| Outputs | `id`, `iq`, `Te`, `ωm`, `θm` |

**State equations.** With `ωe = p·ωm` and the torque of Section 6.3 substituted, the complete model is:

```
d(id)/dt = ( vd − R·id + p·ωm·Lq·iq ) / Ld
d(iq)/dt = ( vq − R·iq − p·ωm·( Ld·id + λm ) ) / Lq
d(ωm)/dt = ( 1.5·p·[ λm·iq + (Ld − Lq)·id·iq ] − TL − B·ωm ) / J
d(θm)/dt = ωm
```

In vector form this is `dx/dt = f(x, u)` with `x = [id, iq, ωm, θm]` and `u = [vd, vq, TL]`. The outputs are the states and `Te = 1.5·p·[λm·iq + (Ld − Lq)·id·iq]`. The electrical angle `θe = p·θm` does not appear in these equations. It enters only through the wrapper's transforms, which convert the stationary-frame voltages into `vd` and `vq` (Section 13.4). The equilibria of the dq model correspond to sinusoidal steady state in the abc and αβ frames, which is the benefit of the dq description (Section 2).

**What makes the model nonlinear.** Every term is linear in the states except three products of states:

| Term | Appears in | Product of states | Absent when |
|---|---|---|---|
| `p·ωm·Lq·iq` | `d(id)/dt` | `ωm·iq` | `ωm` is constant (locked rotor, forced speed) |
| `p·ωm·Ld·id` | `d(iq)/dt` | `ωm·id` | `ωm` is constant |
| `(Ld − Lq)·id·iq` | the torque, and so `d(ωm)/dt` | `id·iq` | `Ld = Lq` (SPM motor), or `id = 0` |

The back-EMF term `p·ωm·λm` is a constant times a state, so it is linear. Other nonlinearities lie outside these equations: Coulomb friction (Section 6.4), magnetic saturation (Section 14.5), the voltage and current limits (Section 16), and PWM and sampling.

**Conditions that linearize the model.**

1. **Constant speed.** If `ωm` is held constant (locked rotor, forced speed, or a speed that changes slowly compared with the electrical dynamics), the electrical part is linear in `[id, iq]` with a constant offset:

   ```
   d/dt [ id ]   [ −R/Ld        ωe·Lq/Ld ] [ id ]   [ 1/Ld    0   ] [ vd ]   [      0      ]
        [ iq ] = [ −ωe·Ld/Lq    −R/Lq    ] [ iq ] + [  0    1/Lq ] [ vq ] + [ −ωe·λm/Lq ]
   ```

   At standstill (`ωe = 0`) it separates into two first-order lags with time constants `Ld/R` (25 ms) and `Lq/R` (60 ms) in the reference set (the 60 ms lag is test T4). Because this form is linear, an exact discretization is possible while `ωe` is frozen over the step.
2. **SPM motor** (`Ld = Lq`). The torque is linear, `Te = Kt·iq`, so the `id·iq` product disappears. Only the coupling products `ωm·iq` and `ωm·id` remain.
3. **Decoupling control** (Section 16.4). The feedforward terms `−ω̂e·Lq·iq_meas` and `+ω̂e·(Ld·id_meas + λm)` cancel the coupling products and the back-EMF, leaving `1/(L·s + R)` on each axis (Section 17.1). The cancellation is exact only to the extent that the controller's motor data and speed estimate match the plant.
4. **Time-scale separation.** With the current loops closed, the electrical dynamics are much faster than the mechanical ones (`αc/αs` is about 31 in the reference set). The currents track their commands, and the mechanical part reduces to `ωm/Te = 1/(J·s + B)` (Section 17.2).
5. **Small deviations about an operating point**, described next.

**Small-signal model.** Linearize about an operating point `(id0, iq0, ωm0)`. Use the three states `[id, iq, ωm]`, since nothing depends on `θm`. The result is `d(Δx)/dt = A·Δx + Gu·Δu` with `Δu = [Δvd, Δvq, ΔTL]`:

```
A = [ −R/Ld                         p·ωm0·Lq/Ld                      p·Lq·iq0/Ld              ]
    [ −p·ωm0·Ld/Lq                  −R/Lq                            −p·(Ld·id0 + λm)/Lq      ]
    [ 1.5·p·(Ld − Lq)·iq0/J         1.5·p·(λm + (Ld − Lq)·id0)/J     −B/J                     ]

Gu = diag( 1/Ld , 1/Lq , −1/J )
```

(`Gu` is the input matrix, called `B` in control texts; here `B` is the viscous friction.) The operating point must be an equilibrium: set all derivatives in the state equations to zero, which gives the steady-state relationships of Section 6.6 with `Te0 = TL0 + B·ωm0`. The linear model holds only for small deviations, with constant parameters (no saturation) and no limit active. In Simulink, `linearize` on the plant returns the same matrices.

**Simulation.** Integrate the full nonlinear model with a fixed-step Runge-Kutta solver (`ode4`) at 5 µs or smaller, or use an exact discretization only if you freeze `ωe` over a step (condition 1 above).

### 6.6 Steady-state relationships (useful for sanity checks)

With constant speed and constant currents (derivatives zero):

```
vd = R·id − ωe·Lq·iq
vq = R·iq + ωe·(Ld·id + λm)
```

At no load with `id = 0`, a constant `vq` gives a speed of approximately `ωm = vq / (p·λm)`, since the back-EMF `ωe·λm` must nearly equal `vq`.

### 6.7 Motor constants: `Ke`, `Kt`, and the datasheet `Kv`

Two constants summarize what the magnets do at the motor terminals. Both come from the same product `p·λm`.

| Constant | Definition | Units | Meaning |
|---|---|---|---|
| Back-EMF constant `Ke` | `p·λm` | V·s/rad | Peak phase back-EMF per unit mechanical speed: `e_peak = Ke·ωm`. This is the term `ωe·λm` of Section 6.2. |
| Torque constant `Kt` | `1.5·p·λm` | N·m/A | Magnet torque per ampere of `iq` (Section 6.3) |

**Relationship.** `Kt = 1.5·Ke`. The units V·s/rad and N·m/A are the same, so the two constants differ only by the factor 1.5: three phases, each contributing half the product of its peak voltage and peak current (Section 3.5, Appendix A.4). A power balance shows it directly. With `id = 0`, the electrical power is `1.5·e_peak·iq` and the mechanical power is `Te·ωm`. Equating them gives `Te = 1.5·Ke·iq`.

For the reference motor (`p = 4`, `λm = 0.05 Wb`): `Ke = 0.2 V·s/rad` and `Kt = 0.3 N·m/A`.

**Datasheet velocity constant `Kv`.** Datasheets often give a velocity constant `Kv`, the no-load speed per volt in rpm/V. It is the inverse of a back-EMF constant. At no load with `id = 0` the speed is `ωm ≈ vq/(p·λm)` (Section 6.6), and the largest linear phase-voltage amplitude is `Vdc/√3` (Section 8.1). So, neglecting the small resistive drop:

```
ωm,no-load = Vdc / (√3·Ke)            Kv = 60 / (2π·√3·Ke)   (rpm per bus volt)
```

For the reference motor, `Kv ≈ 27.6 rpm/V`, which is about 7,170 rpm at `Vdc = 260 V`. The datasheet `Kv` is unrelated to the dimensionless voltage margin factor `kv` of Sections 8.1 and 16.4.

**Converting datasheet values.** Datasheet conventions differ (phase or line-to-line, peak or RMS, bus or terminal voltage). Convert the datasheet value to the phase-peak `Ke` first, then use `λm = Ke/p`:

| Datasheet quantity | In terms of `Ke` and `Kt` |
|---|---|
| Line-to-line peak back-EMF constant | `√3·Ke` |
| Line-to-line RMS back-EMF constant | `√(3/2)·Ke` |
| Torque per RMS phase current | `√2·Kt` |
| Velocity constant referred to the peak line-to-line EMF | `Kv` above |

**Limits.** These constants describe the magnet torque and back-EMF of the linear, sinusoidal motor of this section. In an IPM motor `Kt·iq` is only the magnet torque; reluctance torque adds to it (Section 6.3). With magnetic saturation `Kt` falls at high current, and `λm`, and with it both constants, falls as the magnets heat (Section 14.5, Appendix C).

---

## 7. What `id` and `iq` do: torque and maximum torque per ampere (MTPA)

### 7.1 Roles

| Quantity | Primary effect | In an SPM motor | In an IPM motor |
|---|---|---|---|
| `iq` | Produces torque (magnet torque) | All the torque | Most of the torque |
| `id` | Changes the flux along the magnet axis (positive adds, negative opposes) | No torque; use only for flux weakening | Produces reluctance torque when negative, in addition to its flux effect |

Write the current vector in polar form with magnitude `Is` and an angle `β` from the d axis:

```
id = Is·cos β
iq = Is·sin β
Is = sqrt( id² + iq² )
```

For an SPM motor, torque is maximized at `β = 90°` (`id = 0`). For an IPM motor, the best angle is beyond 90° (`id < 0`).

### 7.2 Maximum torque per ampere (MTPA)

**MTPA** is the choice of `id` and `iq` that produces a requested torque with the smallest current magnitude. It minimizes copper heating (resistive loss) and inverter loss.

For an IPM motor, define `ΔL = Lq − Ld` (positive). The MTPA current split for a given magnitude `Is` is:

```
id = λm/(4·ΔL) − sqrt( λm²/(16·ΔL²) + Is²/2 )       (always ≤ 0)
iq = sqrt( Is² − id² )
```

Equivalently, as a locus in terms of `iq`:

```
id = λm/(2·ΔL) − sqrt( λm²/(4·ΔL²) + iq² )
```

For SPM (`ΔL = 0`): `id = 0` and `iq = Is`.

**Torque request to currents.** Given a torque command `Te*`:

- SPM: `iq* = Te* / Kt` and `id* = 0`.
- IPM: build a lookup table offline (Appendix B.4): sweep `Is` from 0 to `Imax`, compute the MTPA `(id, iq)` and `Te` for each, then interpolate `Is` as a function of `Te*` (and `id*`, `iq*` as functions of `Is`).

### 7.3 Example values (reference parameter set)

Parameters: `p = 4`, `λm = 0.05 Wb`, `Ld = 0.5 mH`, `Lq = 1.2 mH`. The closed form above was compared with a brute-force search over `β`, and the two agree to two decimal places.

| `Is` (A) | MTPA `id` (A) | MTPA `iq` (A) | Torque (N·m) |
|---|---|---|---|
| 30 | −9.87 | 28.33 | 9.67 |
| 60 | −28.17 | 52.97 | 22.16 |
| 100 | −55.07 | 83.47 | 44.35 |

---

## 8. Voltage and current limits, and field weakening

### 8.1 The two limits

**Current limit.** The motor and inverter can carry only so much current:

```
id² + iq² ≤ Imax²                     (a circle in the id-iq plane)
```

**Voltage limit.** The inverter can deliver only so much voltage. With the modulator in Section 10, the largest linear phase-voltage amplitude is:

```
Vmax = Vdc / √3          (use Vlim = kv · Vdc/√3 with kv ≈ 0.95 to leave headroom for regulation)
vd² + vq² ≤ Vmax²
```

In steady state, neglecting the small resistive term, the voltage limit becomes:

```
( Ld·id + λm )² + ( Lq·iq )²  ≤  ( Vmax / ωe )²          (an ellipse in the id-iq plane)
```

The ellipse is centered at `id = −λm/Ld` and `iq = 0`, with semi-axes `Vmax/(ωe·Ld)` along `id` and `Vmax/(ωe·Lq)` along `iq`. **It shrinks as `1/ωe`.**

The feasible operating region is the overlap of the circle and the ellipse. The controller picks the highest-torque (or lowest-current) point inside it.

### 8.2 Operating regimes

| Regime | Condition | Command |
|---|---|---|
| **Constant torque** | Ellipse large, only the current limit matters | MTPA split of `id`, `iq` |
| **Field weakening** (FW) | The ellipse boundary cuts the MTPA point | Move along the circle to more negative `id` and less `iq`. Torque falls roughly as `1/ωe`, so power stays roughly constant. |
| **Maximum torque per volt** (MTPV) | The ellipse shrinks until it no longer touches the circle (possible when `λm/Ld < Imax`) | Operate on the ellipse where torque per volt is highest |

The ratio `Ich = λm/Ld` is the **characteristic current**. If `Ich ≥ Imax`, the motor can in principle reach very high speed at reduced torque. If `Ich < Imax`, MTPV operation is needed at the highest speeds.

### 8.3 Example numbers (reference parameter set)

With `Vdc = 260 V`, `Vmax = 150.1 V`, `Imax = 100 A`:

| Quantity | Value |
|---|---|
| Characteristic current `Ich = λm/Ld` | 100 A (equal to `Imax`) |
| MTPA point at `Is = 100 A` | `id = −55.07 A`, `iq = 83.47 A`, `Te = 44.35 N·m` |
| Base speed (where the voltage limit first binds at that point, neglecting `R`) | `ωe = 1462 rad/s`, `ωm = 365.6 rad/s` (about 3490 rpm) |
| Power at base speed | about 16.2 kW |
| At 6000 rpm (`ωe = 2513 rad/s`) | `Vmax/ωe = 0.0597 V·s`; ellipse centered at `id = −100 A`, semi-axes 119.5 A (d) and 49.8 A (q) |

### 8.4 Implementing field weakening

There are two practical approaches. Start with Option B, then move to Option A if you need optimal torque in the weakening region.

**Option A: lookup tables (feedforward, optimal).** Generate offline a table `(id*, iq*) = f(Te*, ωe, Vdc)`. For each grid point, search over `(id, iq)` inside the feasible region:

1. Feasible set: `id² + iq² ≤ Imax²` and `(Ld·id + λm)² + (Lq·iq)² ≤ (Vlim/ωe)²`, with `id ≤ 0` and `iq ≥ 0`.
2. For each torque level `Te*`, choose the feasible point with `Te(id, iq) ≥ Te*` and the smallest `‖i‖`. Ties favor the smallest voltage.
3. If no feasible point meets `Te*`, saturate to the maximum torque at that speed.

Appendix B.4 gives MATLAB code. This approach handles MTPA, FW, and MTPV in one table.

**Option B: voltage-feedback regulator (closed loop).** Use the MTPA (or `id* = 0`) as the base, and add a negative `id` correction whenever the commanded voltage approaches the limit:

```
e_fw      = Vlim − sqrt( vd_cmd² + vq_cmd² )         (positive = headroom, negative = over the limit)
id_fw[k+1] = clamp( id_fw[k] + Kfw·Ts·e_fw ,  −Imax , 0 )
id*        = id_mtpa + id_fw
iq*        = min( iq_request ,  sqrt( Imax² − id*² ) )
```

`Kfw` is a gain with units A/(V·s). A starting value is about 50 A/(V·s) (it drives `id` from 0 to −100 A in 0.1 s if the voltage error stays at 20 V), which you must tune. Use `vd_cmd`, `vq_cmd` before the voltage limiter, so the loop can see how far over the limit the regulators want to go.

---

## 9. The inverter, duty cycle, and pulse-width modulation (PWM)

### 9.1 What the inverter hardware does

The inverter has three identical **legs** (half-bridges) connected across the DC supply of voltage `Vdc`. Each leg has a high-side switch (to the positive rail) and a low-side switch (to the negative rail). The midpoint of the leg, called the **pole**, connects to one motor phase.

| High-side switch | Low-side switch | Pole voltage (measured from the negative rail) |
|---|---|---|
| on | off | `Vdc` |
| off | on | `0` |

The two switches are never on at the same time (that would short the supply). To prevent this, real drives insert a short **dead time** `td` between turning one switch off and the other on. So a leg output is always exactly `0` or `Vdc`. It cannot produce a sine wave or any other intermediate voltage directly.

### 9.2 Duty cycle and pulse-width modulation (PWM)

Switching repeats at the PWM frequency `fsw` (for example 10 kHz), with period `Tsw = 1/fsw` (100 µs). The **duty cycle** `d` is the fraction of each period the high-side switch is on, a number from 0 to 1:

```
d = (time the pole is at Vdc) / Tsw
average pole voltage over one period = d · Vdc          (from the negative rail)
                                      = (2d − 1)·Vdc/2   (from the DC-bus midpoint)
```

**How the pulse is made.** A triangle-shaped **carrier** `c(t)` sweeps between 0 and 1 once per period. The high-side switch is on whenever the duty command is greater than the carrier. With a carrier shaped as `c = |2τ − 1|` (where `τ` runs from 0 to 1 over the period), the carrier is at its minimum at the center of the period, so the pulse is centered in the period and its width is exactly `d·Tsw`.

If the controller changes `d` slowly from one period to the next, following a sinusoid, then the average pole voltage follows the same sinusoid.

### 9.3 Pole voltage versus phase voltage

Two different voltages are called "va, vb, vc" in casual use. Keep them distinct.

| Name | Symbol | Defined as | Waveform in real hardware |
|---|---|---|---|
| **Pole voltage** | `vaN, vbN, vcN` | Leg output measured from the negative DC rail | Two levels: 0 or `Vdc` |
| **Phase voltage** | `va, vb, vc` | Voltage across each winding, from the winding terminal to the motor star point `n` | Five levels: `0, ±Vdc/3, ±2Vdc/3` |

The motor windings are joined at a star point `n` with no wire back to the supply, so it floats to the average of the three pole voltages (for a balanced motor with sinusoidal back-EMF):

```
vn = ( vaN + vbN + vcN ) / 3
va = vaN − vn,    vb = vbN − vn,    vc = vcN − vn
```

So the phase voltage is the pole voltage minus the mean of all three pole voltages. This is why the modulator is free to add the same offset to all three duty cycles (Section 10) without changing what the motor sees: the offset cancels in the subtraction.

### 9.4 The average model

Averaging each pole voltage over one PWM period gives `d_x · Vdc`. Averaging the phase voltage gives:

```
va_avg = Vdc · ( da − (da + db + dc)/3 )
vb_avg = Vdc · ( db − (da + db + dc)/3 )
vc_avg = Vdc · ( dc − (da + db + dc)/3 )
```

This is the **Level 0 inverter model** (Section 15). It ignores switching ripple, so it can be simulated with steps of tens of microseconds.

### 9.5 Why the motor current is nearly sinusoidal

The winding behaves as a resistance `R` in series with an inductance `L`, so `di/dt = (v − e − R·i) / L`, where `e` is the back-EMF. The current responds to the integral of voltage. Its electrical time constant `L/R` (about 25 ms for `Ld` and 60 ms for `Lq` in the reference set) is far longer than `Tsw` (100 µs), so the current follows the average voltage and only a small triangular ripple remains. A rough estimate of the ripple size is `Δi ≈ V·Δt / L`: for example a net 100 V across 1.2 mH for 25 µs changes the current by about 2 A.

### 9.6 Where the sinusoid exists

| Location | What you see |
|---|---|
| Average inverter model output | Smooth sinusoid (a staircase at the controller step, which looks smooth at normal resolution). This is a per-period average, not the physical voltage. |
| Real or detailed switching model, leg output (pole) | Two-level pulses at `fsw`. Only the average and the fundamental component are sinusoidal. |
| Real or detailed model, across a winding | Five-level staircase, with a sinusoidal average and fundamental |
| Phase current | Nearly sinusoidal with a small ripple at `fsw` |

The five phase-voltage levels were confirmed by enumerating all eight switch states: the phase voltage in units of `Vdc` is one of `−2/3, −1/3, 0, +1/3, +2/3`.

---

## 10. The modulator: from voltage commands to duty cycles

The modulator takes the voltage commands in the stationary frame (`vα*`, `vβ*`) and produces three duty cycles.

### 10.1 Algorithm

**Step 1: inverse Clarke.** Convert to three phase-voltage commands:

```
va* = vα*
vb* = −½·vα* + (√3/2)·vβ*
vc* = −½·vα* − (√3/2)·vβ*
```

**Step 2: common-mode injection (min-max method).** Add the same offset `vcm` to all three:

```
vcm = −( max(va*, vb*, vc*) + min(va*, vb*, vc*) ) / 2
```

**Step 3: duty cycles.**

```
dx = 0.5 + ( vx* + vcm ) / Vdc          for x = a, b, c
dx = min( max( dx, 0 ), 1 )             (saturate to the valid range)
```

**Why this is correct.** The phase voltage the motor sees is `Vdc·(dx − mean(d))`. The mean of the three `vx*` is zero, so `mean(d) = 0.5 + vcm/Vdc`, and `Vdc·(dx − mean(d)) = vx*`. The injected `vcm` has cancelled exactly (Appendix A.8).

### 10.2 What the injection buys you

Without injection (`vcm = 0`), the duties stay within 0 to 1 only if the phase-voltage amplitude `V` satisfies `V ≤ Vdc/2`. With min-max injection, the duties are in range as long as `max(vx*) − min(vx*) ≤ Vdc`. For three balanced sinusoids of amplitude `V`, this span is at most `√3·V`, so:

```
V ≤ Vdc / √3  ≈ 0.577·Vdc                   (15.5 % more than Vdc/2)
```

Min-max injection is equivalent to centered space-vector pulse-width modulation (SVPWM), and it works for any commanded waveform (not only pure sinusoids). A fixed third-harmonic alternative for sinusoids is to add `−(V/6)·cos(3θ)` to each phase command, which reaches the same limit. The numerical check confirmed that the span of the three sinusoids has a maximum of `√3 · V`.

The **modulation index** is `m = V* / (Vdc/2)`. It is linear up to `m = 1` without injection, and up to `m = 2/√3 ≈ 1.155` with injection.

### 10.3 When the command exceeds the limit

If `√(vd*² + vq*²) > Vlim`, the modulator would saturate the duties and distort the output. The recommended approach for a first build is to limit the voltage command in the dq frame before the inverse Park, so the modulator never saturates (Section 16.4). Overmodulation (voltage up to the six-step limit `2·Vdc/π`) gives about 10 % more fundamental voltage but adds 5th and 7th harmonics (a 6th-harmonic ripple in dq). Treat it as an advanced extension.

---

## 11. Sampling, delay, and angle compensation

### 11.1 PWM-synchronous sampling

In the center-aligned PWM of Section 9.2, the phase-current ripple crosses its cycle average exactly at the carrier peak and valley. Triggering the analog-to-digital converter (ADC) at those instants measures the average current without any filter, and with zero added delay. It is the standard method.

Sampling at both the peak and the valley (double update) doubles the control rate. In the average model there is no ripple, so the sampled current is simply the model current at the sample instant.

### 11.2 Oversampling with a window

An alternative is to sample the ADC `N` times per PWM period (for example 10 to 50) and average over a window exactly one period long:

```
i_meas = (1/N) · Σ i_sample[n]          (n = 1 to N, spanning one full Tsw)
```

Because the window spans a full ripple cycle, the ripple averages out regardless of the switching pattern. It is useful when the ideal sampling instant is corrupted (short pulses at high duty, shunt-resistor sensing, switching-edge noise). The cost is delay: the result is not available until the window ends. Center the window on the instant you assign the measurement to, and account for the extra delay of up to `Tsw/2`.

### 11.3 The delay budget

| Event | Time |
|---|---|
| Currents sampled | `k·Ts` |
| Controller computes the new duty cycles | between `k·Ts` and `(k+1)·Ts` (assume a full step of compute) |
| New duty cycles latched at the next PWM period start | `(k+1)·Ts` |
| Voltage averaged over the period they are applied | `[(k+1)·Ts, (k+2)·Ts)`, with its center at `(k+1.5)·Ts` |

So the delay between measuring and the center of the applied voltage is:

```
Td = 1.5 · Ts
```

(one step of computation plus half a step for the held output). The numerical check measured about 0.2 ms from a current command step to the first visible change in current at `Ts = 100 µs`, consistent with this.

### 11.4 Angle compensation

During `Td`, the rotor keeps turning. The voltage command computed at step `k` takes effect when the rotor is at an angle about `ωe·Td` further on. So the inverse Park transform should use an advanced angle:

```
θ_cmd = θ̂ + 1.5 · ωe · Ts
```

The Park transform of the **measured currents** uses the angle at the sampling instant (no advance), because the measurement and the angle correspond to the same time.

**Check from the numerical test.** At `ωe = 1600 rad/s` (a 13.8° rotation during `Td`), with compensation the true currents were `id = −0.06 A` and `iq = 29.97 A` after 40 ms for a 30 A command. Without compensation they were `id = +1.93 A` and `iq = 32.32 A` at the same time, and the error decays only slowly because the integral gain is small. The effect grows with speed.

---

## 12. Sensorless control and direct torque control (conceptual)

Neither is needed for your first build, but your architecture should leave room for both, and understanding them clarifies the role of `id` and `iq`.

### 12.1 Why the angle matters so much

Everything in `id`/`iq` terms depends on `θ̂`. Section 4.6 showed that an angle error `Δ` rotates the controller's frame relative to the true one: torque falls by roughly `cos Δ` and an unintended `id` (about `−iq·sin Δ`) appears. A sensorless method is a software estimator that produces `θ̂` and `ω̂` from voltages and currents. In the Simulink structure, it replaces the encoder-based angle source (the "Angle + speed" block of the controller) and nothing else needs to change.

### 12.2 Back electromotive force (back-EMF) observers (medium to high speed)

The back-EMF carries the angle. For an SPM motor, in the stationary frame:

```
vα = R·iα + L·d(iα)/dt − ωe·λm·sin θe
vβ = R·iβ + L·d(iβ)/dt + ωe·λm·cos θe
```

An observer (a software model of the motor that corrects itself with measured current; examples are sliding-mode and extended Kalman filters) estimates the last term, and then:

```
θ̂ = atan2( −ê_α , ê_β )
```

followed by a phase-locked loop (PLL, Section 16.7) to smooth `θ̂` and obtain `ω̂`. For IPM motors, use the **extended EMF**, in which the saliency-dependent term is absorbed into one rotating voltage that is aligned with the q axis:

```
e_ex = (Ld − Lq)·( ωe·id − d(iq)/dt ) + ωe·λm
```

Because `e ∝ ωe`, the signal vanishes at standstill. Back-EMF methods work best at high speed, including in field weakening.

### 12.3 High-frequency injection (HFI) for standstill and low speed

Inject a small voltage `Vh·cos(ωh·t)`, much faster than the operating frequency, along the estimated d axis. The motor behaves as a pure inductance at that frequency. With the estimated frame offset by `Δ` from the true frame (derivation in Appendix A.11), the high-frequency q-axis current in the estimated frame is:

```
iq_h ≈ −( Vh / (2·ωh) ) · ( (Lq − Ld) / (Ld·Lq) ) · sin(2Δ) · sin(ωh·t)
```

Multiply by `sin(ωh·t)` and low-pass filter to get an error signal proportional to `sin 2Δ`, and let a tracking loop drive it to zero. This needs saliency (`Lq ≠ Ld`), and heavy loading changes the inductances (saturation and cross-saturation), which distorts the signal. Practical designs blend injection at low speed into an EMF observer at high speed.

### 12.4 Direct torque control (DTC)

DTC replaces the dq current loops with direct control of the stator flux magnitude and the torque, using the same torque equation in the stationary frame:

```
λ̂s_αβ = ∫ ( v_αβ − R·i_αβ ) dt
|λ̂s|   = sqrt( λα² + λβ² )
Te     = 1.5 · p · ( λα·iβ − λβ·iα )
```

A comparator with a hysteresis band picks one of the six active voltage vectors, or a zero vector, from a table indexed by the flux sector, to keep `|λs|` and `Te` near their targets.

**Relation to `id` and `iq`.** `|λs|` is set mostly by `id` (through `λd = λm + Ld·id`), and torque is set mostly by `iq`. DTC controls the same two quantities in a different basis. Field weakening in DTC means lowering the flux target with speed, `|λs|* ≈ Vmax/ωe`, which is the radius of the voltage ellipse in Section 8. The trade-offs: very fast torque response and no current regulators or Park transform, but a variable switching frequency and higher torque ripple (reduced by DTC variants that add a modulator or a predictive model).

---

# Part II. Design specification

## 13. System architecture

### 13.1 The two-column picture

The model has two top-level subsystems that talk only through physical-style signals.

```mermaid
flowchart LR
    w["ω*<br/>speed command"] --> C
    Vdc["Vdc<br/>direct-current<br/>bus voltage"] --> C
    Vdc --> P
    TL["TL<br/>load torque"] --> P

    C["<b>CONTROLLER</b><br/>software,<br/>step Ts<br/>uses ESTIMATED<br/>angle θ̂"]
    P["<b>PLANT WRAPPER</b><br/>inverter,<br/>transforms,<br/>dq motor,<br/>mechanics,<br/>sensors<br/>uses TRUE<br/>angle θe"]

    C -->|"duty_abc (3)"| P
    P -->|"i_abc_meas (3)<br/>θm_meas, ωm"| C
```

**Design rules**

1. **The boundary is in the frame the hardware uses.** Only three-wire quantities (duty cycles out, sampled phase currents in) and scalar measurements (angle, speed) cross it. No dq or αβ signal crosses the boundary. This keeps the controller subsystem identical to the code you would run on a real processor.
2. **Each side has its own copies of the transforms.** The controller uses the estimated or measured angle `θ̂`. The wrapper uses the true angle `θe`. Never share transform blocks or the angle signal between the two sides, or you cannot study angle errors.
3. **Convert on your own side of the boundary.** Outbound: transform to the boundary frame first, then cross. Inbound: cross first, then transform.

### 13.2 Signals that cross the boundary

| From → to | Signal | Symbol | Units | Frame | Rate |
|---|---|---|---|---|---|
| Controller → wrapper | Duty cycles, 3 values | `duty_abc` | 0 to 1 | abc | `Ts` |
| Wrapper → controller | Sampled phase currents, 3 values | `i_abc_meas` | A | abc | `Ts` |
| Wrapper → controller | Measured mechanical angle | `θm_meas` | rad | scalar | `Ts` |
| Wrapper → controller | Measured speed (optional; the controller may derive it) | `ωm_meas` | rad/s | scalar | `Ts` |
| External → controller | Speed command | `ωm*` | rad/s | scalar | any |
| External → wrapper | Load torque | `TL` | N·m | scalar | any |
| External → both | Direct-current (DC) bus voltage | `Vdc` | V | scalar | any |
| Wrapper → outside (debug only) | True `id`, `iq`, `θe`, `Te`, `ωm`, true `i_abc` | various | various | various | any |

The debug signals are for plotting and for test T6 (Section 19). The controller must not use them.

### 13.3 Controller data flow, organized by frame

| Step | Block | Frame change | Inputs | Outputs |
|---|---|---|---|---|
| 1 | Clarke | abc → αβ | `i_abc_meas` | `iα`, `iβ` |
| 2 | Park | αβ → dq (angle `θ̂`) | `iα`, `iβ`, `θ̂` | `id_meas`, `iq_meas` |
| 3 | Speed loop and current references | dq (scalars) | `ωm*`, `ω̂m`, limits | `id*`, `iq*` |
| 4 | Current regulators + decoupling | dq | `id*`, `iq*`, `id_meas`, `iq_meas`, `ω̂e` | `vd*`, `vq*` |
| 5 | Voltage limiter | dq | `vd*`, `vq*`, `Vdc` | `vd_lim`, `vq_lim` |
| 6 | Inverse Park | dq → αβ (angle `θ̂ + 1.5·ω̂e·Ts`) | `vd_lim`, `vq_lim` | `vα*`, `vβ*` |
| 7 | Modulator | αβ → abc | `vα*`, `vβ*`, `Vdc` | `duty_abc` |

### 13.4 Plant wrapper data flow, organized by frame

| Step | Block | Frame change | Inputs | Outputs |
|---|---|---|---|---|
| 1 | Inverter (variant) | duty → phase voltages (abc) | `duty_abc`, `Vdc`, `i_abc` | `v_abc` |
| 2 | Clarke | abc → αβ | `v_abc` | `vα`, `vβ` |
| 3 | Park | αβ → dq (true `θe`) | `vα`, `vβ`, `θe` | `vd`, `vq` |
| 4 | dq motor + mechanics | dq | `vd`, `vq`, `TL` | `id`, `iq`, `Te`, `ωm`, `θm` |
| 5 | Inverse Park | dq → αβ (true `θe`) | `id`, `iq` | `iα`, `iβ` |
| 6 | Inverse Clarke | αβ → abc | `iα`, `iβ` | `i_abc` (true) |
| 7 | Sensors | abc → measured abc | `i_abc`, `θm` | `i_abc_meas`, `θm_meas` |

### 13.5 Simulink hierarchy

| Level | Subsystem | Contents |
|---|---|---|
| 0 | Top model | Inputs `ω*`, `TL`, `Vdc`. Contains `Controller` and `PlantWrapper`, connected by the table in 13.2. Logging. |
| 1 | `Controller` | `Clarke`, `Park`, `AngleSpeed` (angle and speed block), `SpeedLoop`, `CurrentRefs`, `CurrentRegulators`, `VoltageLimit`, `InversePark`, `Modulator` |
| 1 | `PlantWrapper` | `Inverter` (Variant Subsystem), `Clarke`, `Park`, `MotorDQ`, `InversePark`, `InverseClarke`, `Sensors` |
| 2 | Inside blocks | The equations of Sections 6, 9, 10, and 16 |

---

## 14. Plant wrapper specification

### 14.1 Ports

| Port | Direction | Signal | Units | Sample time |
|---|---|---|---|---|
| 1 | In | `duty_abc[3]` | 0 to 1 | `Ts` (discrete) |
| 2 | In | `Vdc` | V | continuous or `Ts` |
| 3 | In | `TL` | N·m | continuous |
| 4 | Out | `i_abc_meas[3]` | A | `Ts` (discrete, sampled at the center of the pulse-width modulation (PWM) period) |
| 5 | Out | `θm_meas` | rad | `Ts` |
| 6 | Out | `ωm_meas` | rad/s | `Ts` |
| 7 | Out | Debug bus: `id`, `iq`, `θe`, `Te`, `ωm`, `i_abc[3]`, `v_abc[3]` | various | continuous |

### 14.2 Motor and mechanics block

Implements the state equations of Sections 6.2 to 6.4 with states `id`, `iq`, `ωm`, `θm`. Inputs are `vd`, `vq` (from the wrapper Park) and `TL`.

Because the wrapper Park transform uses the **instantaneous** `θe`, `vd` and `vq` change continuously as the rotor turns even when `v_abc` is held constant. Compute `vd`, `vq` from `vα`, `vβ` and the current `θe` inside the continuous-time part (at the plant step), not once per controller step. The numerical check did this.

### 14.3 Transform blocks in the wrapper

Same equations as Sections 3 and 4, using the true `θe = p·θm + θ_offset_true`. For the dq plant, `i0 = 0`.

### 14.4 Sensors

**Current sensor and analog-to-digital converter (ADC)** (per phase `x = a, b, c`):

```
i_x_meas = sat( (1 + eg_x)·( i_x + eo_x ) + n_x ,  ±Ifs )
i_x_meas = round( i_x_meas / q ) · q,        q = Ifs / 2^(Nbit − 1)
```

Here `eg_x` is a gain error, `eo_x` an offset, `n_x` white noise, `Ifs` the full-scale current, and `Nbit` the ADC resolution. Sample at `k·Ts`, aligned with the PWM center. An anti-alias filter can be a first-order low-pass with time constant `τf` (adds delay, which must be compensated or kept small compared with `Ts`).

**Position sensor (encoder), where `PPR` is its number of pulses per revolution:**

```
θm_meas = round( θm / Δenc ) · Δenc + θ_err,        Δenc = 2π / (4·PPR)
```

`PPR` is pulses per revolution (a quadrature encoder gives four counts per pulse), and `θ_err` is a mounting or alignment error. The controller sees `θ̂ = p · θm_meas + θ_off_est`.

**Defaults for the first build:** ideal sensors (no gain error, offset, noise, quantization, filter). Add the effects one at a time later.

### 14.5 Optional model extensions (later)

| Extension | How |
|---|---|
| Magnetic saturation | `Ld(id, iq)`, `Lq(id, iq)`, `λm(id, iq)` from lookup tables; use flux-linkage form `d(λd)/dt = vd − R·id + ωe·λq` |
| Cogging torque | Add `Tcog = Σ Tk·sin(k·N·θm + φk)` to the torque |
| Back electromotive force (back-EMF) harmonics | Add 5th and 7th flux harmonics, which produce a 6th-harmonic torque ripple in dq |
| Temperature | `R(T)` and `λm(T)` |
| Abc-domain motor | Replace dq plant by an abc or αβ model with position-dependent inductances. The wrapper's Clarke and Park (and inverses) on the motor side then disappear. The controller is unchanged. |

---

## 15. Inverter variants (switchable)

### 15.1 Interface contract (identical for every variant)

| Port | Direction | Signal | Units |
|---|---|---|---|
| In 1 | `duty_abc[3]` | Commanded duty cycles | 0 to 1 |
| In 2 | `Vdc` | DC bus voltage | V |
| In 3 | `i_abc[3]` | True phase currents (needed for dead-time current direction) | A |
| Out 1 | `v_abc[3]` | Phase voltages across the windings (relative to the star point) | V |
| Out 2 | `diag` | Diagnostic bus (pole voltages, gate states, effective duties) | various |

Every variant must obey this contract so you can switch with no other changes.

### 15.2 Variant selection in Simulink

Use a **Variant Subsystem** block named `Inverter` with three choices, controlled by a workspace variable `INV_MODEL`:

| Variant | Control expression | Description |
|---|---|---|
| `Inv_L0_Average` | `INV_MODEL == 0` | Ideal average model (start here) |
| `Inv_L1_AverageNonideal` | `INV_MODEL == 1` | Average model with dead time, drops, and bus effects |
| `Inv_L2_Switching` | `INV_MODEL == 2` | Carrier-based PWM with switch states and optional dead time |

Set `INV_MODEL` in the initialization script. Because the plant step size depends on the variant, define the solver step from a variable too (Section 18).

### 15.3 Level 0: ideal average model

```
d_x   = min( max( duty_x_delayed, 0 ), 1 )
v_x   = Vdc · ( d_x − (d_a + d_b + d_c)/3 )
```

**Delay.** The duty applied during a step is the one computed in the previous step:

```
duty_x_delayed[k] = duty_x[k − 1]       (a unit delay at Ts, then held constant during the step)
```

This is not optional. Section 11.3 and the angle compensation depend on it. A no-delay version is useful only for debugging the transforms.

### 15.4 Level 1: average model with non-idealities

Start from Level 0, then add (each term switchable by a flag):

**Dead-time voltage error.** Per pole, the average pole voltage is shifted by `−sign(i)·Vdc·td/Tsw` (Appendix A.9). Use a smooth sign `s_x = tanh( i_x / i_th )` with `i_th` about 0.5 to 2 A to avoid chatter near zero current:

```
Δv_xN_dead = − s_x · Vdc · td / Tsw
```

**Conduction drops.** Per pole, with a threshold voltage `Vth` and on-resistance `ron`:

```
Δv_xN_drop = − ( Vth·s_x + ron·i_x )
```

**Phase voltages.** Combine the pole shifts and subtract the mean (the star point):

```
v_xN_avg  = Vdc·d_x + Δv_xN_dead + Δv_xN_drop
v_x       = v_xN_avg − ( v_aN_avg + v_bN_avg + v_cN_avg ) / 3
```

**Bus ripple (optional).** Let `Vdc` vary (a measured or modeled bus) and feed the varying value both to the inverter and to the controller's modulator.

### 15.5 Level 2: switching model

Per leg `x`:

```
carrier:        c(t) = | 2·mod( t/Tsw , 1 ) − 1 |            (peak at period start, valley at center)
latched duty:   d_latch updated at the carrier peak (once per period), equal to the duty delayed by one controller step
high command:   gH = ( d_latch > c(t) )
pole voltage:   vxN = Vdc · gH                                  (ideal switches, no dead time)
```

**Dead time (optional).** Delay each rising edge by `td`: `gH_eff = gH AND delay(gH, td)` and `gL_eff = (NOT gH) AND delay(NOT gH, td)`. While both are off, the pole follows the current direction through the freewheel diodes: `vxN = 0` if `i_x > 0` (current into the motor) and `vxN = Vdc` if `i_x < 0`.

**Phase voltages.**

```
vn  = ( vaN + vbN + vcN ) / 3
v_x = vxN − vn
```

This assumes balanced sinusoidal back-EMF (sum zero), which holds for the dq motor of Section 6.

**Step size.** Resolve the switching edges: `Tp ≤ Tsw/100` (about 1 µs at 10 kHz), preferably 0.5 µs. The motor and mechanics run in the same fixed-step solver.

### 15.6 Level-to-level consistency test

Run the same speed and load profile with Level 0, then Level 1 with all non-ideal flags off, then Level 2 with no dead time. Compare per-period averages of `v_abc` and the speed and torque traces. They should agree closely. Only Level 2 shows PWM-frequency current ripple (Section 19, test T10).

---

## 16. Controller specification

### 16.1 Interface

| Port | Direction | Signal | Units | Sample time |
|---|---|---|---|---|
| In 1 | `ωm*` | Speed command | rad/s | any |
| In 2 | `i_abc_meas[3]` | Sampled phase currents | A | `Ts` |
| In 3 | `θm_meas` | Measured mechanical angle | rad | `Ts` |
| In 4 | `Vdc` | DC bus voltage | V | `Ts` |
| Out 1 | `duty_abc[3]` | Duty cycles | 0 to 1 | `Ts` |
| Out 2 | Debug bus | `id_meas`, `iq_meas`, `id*`, `iq*`, `vd*`, `vq*`, `θ̂`, `ω̂m` | various | `Ts` |

### 16.2 Execution order each step (every `Ts`)

```
 1. Read i_abc_meas, θm_meas, Vdc, ωm*.
 2. Angle and speed:   θ̂ = p·θm_meas + θ_off_est;   ω̂m from the phase-locked loop (PLL, 16.7);  ω̂e = p·ω̂m.
 3. Clarke:            iα, iβ  from i_abc_meas.
 4. Park (angle θ̂):    id_meas, iq_meas.
 5. Every Nw steps (Tw = Nw·Ts): speed loop → Te*  →  (id*, iq*) via the maximum-torque-per-ampere (MTPA) map, the surface-permanent-magnet (SPM) gain, or field weakening (FW) (16.3).
 6. Current proportional-integral (PI) regulators + decoupling → vd*, vq*  (16.4).
 7. Voltage limiter (d-priority) → vd_lim, vq_lim.
 8. Anti-windup (conditional integration) updates.
 9. Inverse Park with angle θ̂ + 1.5·ω̂e·Ts → vα*, vβ*.
10. Modulator (Section 10) → duty_abc.
11. Output duty_abc. (The wrapper applies it from the next step.)
```

### 16.3 Speed loop and current references

**Speed regulator** (runs every `Tw`, typically 1 ms), output in torque units:

```
e_w   = ωm* − ω̂m
Te_u  = Kpw·e_w + Iw                       (unsaturated torque command)
Te*   = clamp( Te_u , −Te_max , +Te_max )   (Te_max = Kt·Imax for SPM, or the torque map limit)
Iw   += Kiw · Tw · e_w     only if not (Te_u ≠ Te* and e_w·(Te_u − Te*) > 0)      (conditional integration)
```

**Torque to currents:**

| Machine | Rule |
|---|---|
| Surface permanent magnet (SPM) | `iq* = Te* / Kt`, `id* = 0` |
| Interior permanent magnet (IPM) | Use the maximum-torque-per-ampere (MTPA) table of Section 7.2: `Is = f(abs(Te*))`, then `(id*, iq*)` along the MTPA locus (sign of `iq*` follows the sign of `Te*`) |
| Any, high speed | Add field weakening (Section 8.4) |

Always apply the current limit: `iq* = clamp( iq*, ±sqrt( Imax² − id*² ) )`.

### 16.4 Current regulators, decoupling, voltage limit, anti-windup

**Regulators with decoupling.** Two PI regulators with decoupling feedforward terms added to cancel the cross-coupling of Section 6.2:

```
ed = id* − id_meas
eq = iq* − iq_meas

vd* = Kpd·ed + Id_int − ω̂e·Lq·iq_meas
vq* = Kpq·eq + Iq_int + ω̂e·( Ld·id_meas + λm )
```

`Id_int` and `Iq_int` are the integrator states.

**Voltage limiter (d-priority).** Keep the command inside the circle of radius `Vlim = kv·Vdc/√3`:

```
vd_lim = clamp( vd* , −Vlim , +Vlim )
vq_max = sqrt( max( Vlim² − vd_lim² , 0 ) )
vq_lim = clamp( vq* , −vq_max , +vq_max )
```

Giving priority to `d` makes the flux (field weakening) command effective before the torque command.

**Anti-windup by conditional integration.** Integrate only when the output is not saturated, or when the error is driving the output back toward the allowed range:

```
if not ( vd_lim ≠ vd*  and  ed·( vd* − vd_lim ) > 0 ):   Id_int += Ki·Ts·ed
if not ( vq_lim ≠ vq*  and  eq·( vq* − vq_lim ) > 0 ):   Iq_int += Ki·Ts·eq
```

Why this and not back-calculation with a large gain: with `Ki = αc·R` (very small because `R` is small), back-calculation drove the integrator far negative during the first voltage saturation and the loop stalled for tens of milliseconds in the numerical check (the current was still 44 A of a 50 A command after 20 ms). Conditional integration did not have the problem.

**Optional integrator clamp:** also limit `Id_int` and `Iq_int` to `±Vlim`.

### 16.5 Field weakening

Use Section 8.4. Option B (voltage feedback) fits into the structure above: it adds `id_fw` to `id*` before step 6, using the unlimited `vd*`, `vq*` of the same step (one step old is fine).

### 16.6 Sampling and angle handling

- The Park input angle is `θ̂` at the sampling instant. The inverse Park angle is advanced by `1.5·ω̂e·Ts` (Section 11.4).
- Wrap angles to `[0, 2π)` or `[−π, π)` after the multiplication by `p` and after the advance. Use `mod(θ, 2π)`.
- Compute `cos` and `sin` once per angle per step and reuse them.

### 16.7 Angle and speed estimator: phase-locked loop (PLL)

A phase-locked loop (PLL) tracks the measured angle and provides a smooth speed estimate without differentiating noise:

```
ε       = wrap( θ_meas_e − θ̂ )                      (θ_meas_e = p·θm_meas; wrap to [−π, π))
ω̂e[k+1] = ω̂e[k] + ωn² · Ts · ε
θ̂[k+1]  = wrap( θ̂[k] + ( ω̂e[k] + 2·ζ·ωn·ε ) · Ts )
ω̂m      = ω̂e / p
```

Starting values: `ωn = 2π·200 rad/s` and `ζ = 0.707`. These are starting values only; the numerical check used the exact angle and speed, so tune these yourself against the quantization and noise of your encoder model.

If you use `θ̂` from this PLL for both the Park and the inverse Park, note that `θ̂` already lags the true angle by the encoder and sample delay; check this with test T6.

### 16.8 Modulator

As in Section 10.1. Inputs `vα*`, `vβ*`, `Vdc`; output `duty_abc`. Use the actual (or measured) `Vdc`.

---

## 17. Tuning

### 17.1 Current loops

After the decoupling of Section 16.4, each axis looks like a first-order plant:

```
Gd(s) = 1 / ( Ld·s + R ),         Gq(s) = 1 / ( Lq·s + R )
```

Choose the regulator zero to cancel the plant pole. Pick a bandwidth `αc` (rad/s):

```
Kpd = αc·Ld        Kpq = αc·Lq        Ki = αc·R        (units: Kp in V/A, Ki in V/(A·s))
```

The loop becomes `αc/s`, and the closed loop is `αc/(s + αc)`, a first-order response with time constant `1/αc`, in the absence of delay (Appendix A.7).

**Delay-aware bandwidth selection.** With the total delay `Td = 1.5·Ts`, the loop is approximately `(αc/s)·e^(−s·Td)`, which has a phase margin (PM) of:

```
PM ≈ 90° − αc · Td · (180/π)
```

| Bandwidth | `αc` | `αc·Td` | Phase margin | Observed small-signal step overshoot (10 A) |
|---|---|---|---|---|
| 500 Hz | 3142 rad/s | 0.471 rad (27°) | about 63° | 2.2 % |
| 1000 Hz | 6283 rad/s | 0.942 rad (54°) | about 36° | 48.9 % |

**Recommendation:** set `αc = 2π·fs/20`, where `fs = 1/Ts` (500 Hz for `Ts = 100 µs`). Do not exceed about `2π·fs/10`.

**Reference values (`Ts = 100 µs`, `αc = 3142 rad/s`, reference motor):**

```
Kpd = 3142 × 0.5e-3   = 1.571 V/A
Kpq = 3142 × 1.2e-3   = 3.770 V/A
Ki  = 3142 × 0.02     = 62.8  V/(A·s)
```

### 17.2 Speed loop

The mechanical plant is `ωm/Te = 1/(J·s + B)`, and `Te = Kt·iq` for an SPM motor (where `Kt = 1.5·p·λm`). With the current loop much faster than the speed loop, choose a speed bandwidth `αs` of about one tenth of `αc` or less:

```
Kpw = αs · J                  (N·m per rad/s)
Kiw = Kpw · αs / 5            (N·m per rad)           (zero at αs/5 for disturbance rejection)
```

For an SPM-style current-command form, divide by `Kt`: `Kpw_i = αs·J/Kt` (A per rad/s).

**Reference values** (`αs = 100 rad/s`, `J = 0.005 kg·m²`, `Kt = 0.3 N·m/A`):

```
Kpw = 100 × 0.005 = 0.5 N·m/(rad/s)          (= 1.667 A/(rad/s))
Kiw = 0.5 × 20    = 10  N·m/rad              (= 33.3 A/rad)
```

### 17.3 Voltage headroom

Set `Vlim = kv·Vdc/√3` with `kv` between 0.95 and 1.0. A value below 1 leaves room for the current regulator to act and for modulator saturation. The numerical check used `kv = 1.0`.

### 17.4 PLL

Starting values are in Section 16.7. Tune by injecting an angle step and a speed ramp, and compare estimate lag against noise amplification.

---

## 18. Simulink build guide

### 18.1 Solver and sample times

| Item | Setting | Notes |
|---|---|---|
| Solver type | Fixed-step | Required for a controller that must be discretized consistently |
| Solver | `ode4` (Runge-Kutta) | Good accuracy for the nonlinear dq model |
| Fixed-step size `Tp` | `5e-6 s` for inverter Levels 0 and 1; `0.5e-6 s` (at most `Tsw/100`) for Level 2 | Define it as a workspace variable so it follows `INV_MODEL` (see 18.5) |
| Controller sample time `Ts` | `100e-6 s` | Atomic subsystem; equals the PWM period for single-update sampling |
| Speed loop `Tw` | `1e-3 s` (10 steps) | Place the speed loop in a sub-rate block inside the controller |
| Sensor sampling | `Ts`, offset 0 | Aligned with the PWM center (carrier peak or valley) |
| PWM period `Tsw` | `100e-6 s` (10 kHz) | Used by Level 1 and Level 2 inverter models |

Rule: `Ts` and `Tw` must be integer multiples of `Tp`.

### 18.2 Rate transitions and algebraic loops

| Crossing | Block | Notes |
|---|---|---|
| Plant (continuous) → controller (discrete `Ts`) | Sensor block with sample time `Ts` (a zero-order hold with the sensor model) | Output is the plant signal at `k·Ts` |
| Controller (`Ts`) → plant (continuous) | Unit Delay (`Ts`) inside the inverter variant, followed by a zero-order hold | The unit delay is the one-step computation delay of Section 11.3 |

With these in place, no algebraic loop should occur: the controller's input is a sampled value, and the plant's input is the held duty from the previous step. If Simulink reports an algebraic loop, a signal is crossing without a delay or a sample.

### 18.3 Inverter variants

1. Create a Variant Subsystem named `Inverter` in `PlantWrapper`.
2. Add three subsystem choices (Section 15.2) with identical ports (Section 15.1).
3. Set the variant control expressions to `INV_MODEL == 0`, `INV_MODEL == 1`, and `INV_MODEL == 2`.
4. Keep the same port names, dimensions (3-element vectors), and data types (double) in all choices.
5. Put the one-step unit delay inside every variant (so all three behave consistently).

### 18.4 Initial conditions and startup

| Item | Value |
|---|---|
| `id(0)`, `iq(0)` | 0 |
| `ωm(0)` | 0 (or the speed of interest) |
| `θm(0)` | 0, with the encoder zero aligned to the d axis (`θ_off = 0`) |
| Controller integrators, PLL | 0, with the PLL initialized to the measured angle to avoid a startup transient |
| Initial duty | 0.5 on all three legs (zero voltage) |

On real hardware, rotor alignment is needed (drive a small `id` with a fixed angle until the rotor settles on the d axis, or calibrate the encoder offset). In the simulation with an ideal encoder aligned to the model, this step is not needed.

### 18.5 Initialization script

Run before the model (in `PreLoadFcn` or a callback). Appendix B.7 gives a complete script. Key points:

```matlab
INV_MODEL = 0;                                  % 0 = average, 1 = non-ideal average, 2 = switching
Tp = (INV_MODEL==2)*0.5e-6 + (INV_MODEL<2)*5e-6; % plant step, referenced by the solver setting
```

In Configuration Parameters, set the fixed-step size to `Tp`.

### 18.6 Signals to log

`id`, `iq` (true), `id_meas`, `iq_meas`, `id*`, `iq*`, `vd*`, `vq*`, `|v|` (voltage magnitude), `duty_abc`, `v_abc`, `i_abc` (true and measured), `ωm`, `ω̂m`, `θe`, `θ̂`, `Te`, `TL`.

### 18.7 Suggested staged build

| Stage | What to build | Pass criterion |
|---|---|---|
| 1 | Transform blocks alone | Tests T1, T1b, T2 and T3 |
| 2 | dq plant only, with a dq controller (no transforms, no inverter) | Current-loop and speed-loop responses match Section 17 |
| 3 | Wrapper transforms and controller transforms, Level 0 inverter with the one-step delay | Test T6 (agreement), then T5 and T7 reproduce the reference numbers |
| 4 | Angle compensation, sensor effects, angle offsets | Tests T8 and T9 |
| 5 | Field weakening and voltage limiting | Test T10 |
| 6 | Level 1 and Level 2 inverters | Tests T11 and T12 |

---

## 19. Verification plan and expected results

The "reference result" entries come from the independent Python simulation with the reference parameter set (Section 22). Your Simulink numbers should match closely (differences of a few percent can come from integration details and the exact timing of the sample and the delay).

| Test | Procedure | Expected result |
|---|---|---|
| **T1** Transform example | Feed `ia = 6.428`, `ib = 3.420`, `ic = −9.848` and `θe = 30°` | `iα = 6.428`, `iβ = 7.660`, `id = 9.397`, `iq = 3.420` (Section 5) |
| **T1b** Transform example at a realistic operating point | Feed `ia = −7.660`, `ib = 9.397`, `ic = −1.736` and `θe = 30°` | `iα = −7.660`, `iβ = 6.428`, `id = −3.420`, `iq = 9.397` (Section 5, second example) |
| **T2** Rotating vector | `I = 10`, `ia = I·cos(θ)`, etc., with `θ` sweeping 0 to 360° and `θe = θ − 20°` | `id = 9.397`, `iq = 3.420` constant for every `θ` |
| **T3** Round trip and power | Random balanced `abc`, forward then inverse; compare power | Round-trip error below 1e-12. Combined Park-Clarke formula equals two-step to machine precision. `P = va·ia + vb·ib + vc·ic` equals `1.5·(vα·iα + vβ·iβ)`. (Reference result: agreement to about 1e-16.) |
| **T4** Plant open loop (analytic) | Locked rotor (`ωm = 0`), `vd = 0`, constant `vq = 1 V` | `iq` rises as a first-order exponential with time constant `Lq/R = 60 ms` to `vq/R = 50 A` |
| **T5** Current step | Locked rotor, `Level 0`, 500 Hz loop, step `iq*` from 0 to 10 A | Response starts about 0.2 ms after the step; 10–90 % rise about 0.3 ms; overshoot about 2.2 %; within ±1 % by about 1 ms. At 1 kHz the overshoot is about 49 %. A 50 A step (voltage saturates) with conditional integration: overshoot about 1.4 %, `iq` of 49.9 A at 20 ms. |
| **T6** Agreement | Ideal sensors, `θ̂ = θe`, no sensor effects | The controller's `id_meas`, `iq_meas` equal the wrapper's true `id`, `iq` at every sample |
| **T7** Speed step and load | `ωm*` steps 0 → 200 rad/s at 10 ms; `TL` steps 0 → 10 N·m at 0.5 s; `αs = 100 rad/s`, current limit 100 A | 10–90 % rise about 30 ms (current-limited); peak speed about 206 rad/s (3 % overshoot); `iq` peak about 100 A; the speed dip after the load step about 15.7 rad/s; final speed 200 rad/s; final `iq = (TL + B·ω)/Kt = 34.0 A`; voltage magnitude peaks at `Vmax = 150.1 V` |
| **T8** Angle error | Constant `iq* = 30 A`, `id* = 0`, controller angle offset `Δ = 10°`, read at 60 ms | Controller measures `id_meas ≈ −1.0 A`, `iq_meas ≈ 29.8 A`; the true currents match `id_true = id_meas·cos Δ − iq_meas·sin Δ ≈ −6.17 A` and `iq_true = id_meas·sin Δ + iq_meas·cos Δ ≈ 29.16 A` |
| **T9** Delay compensation | Rotor forced to 400 rad/s (`ωe = 1600 rad/s`), `iq* = 30 A`; compare with and without the `1.5·ωe·Ts` angle advance, read at 40 ms | With: true `id ≈ −0.06 A`, `iq ≈ 29.97 A`. Without: `id ≈ +1.93 A`, `iq ≈ 32.32 A` |
| **T10** Voltage limit and field weakening (FW) | Increase speed (or load) past the base speed | `‖v‖` stays at or below `Vlim`; `id*` becomes negative; the current magnitude stays at or below `Imax`; no integrator windup (the response recovers promptly when the limit is released). *Qualitative: not part of the reference check.* |
| **T11** Inverter equivalence | Same stimulus at Level 0, Level 1 (flags off), Level 2 (no dead time) | Per-period averages of `v_abc` agree. Speed and torque traces agree closely. Only Level 2 shows PWM-frequency current ripple. *Not part of the reference check.* |
| **T12** Sampling instant | Level 2: sample current at the carrier valley or peak, then at an off-center instant | Valley/peak gives the average current; off-center gives a ripple error. *Not part of the reference check.* |

**Verification coverage.** Verified numerically: the transform identities, the MTPA closed form (compared with a brute-force search), the five phase-voltage levels, the min-max span, the Level 0 loop (tests T5 to T9). **Not yet verified numerically:** the PLL gains, the Option B field-weakening gain, the Option A table-generation code, Levels 1 and 2 of the inverter, and sensor effects. Treat those as starting points.

---

## 20. Pitfalls checklist

| # | Pitfall | What to do |
|---|---|---|
| 1 | Mixing the amplitude-invariant and power-invariant Clarke scaling | Use one convention everywhere; check any library block. The factor 1.5 in the torque equation assumes amplitude-invariant. |
| 2 | Angle conventions differ between plant and controller (direction of rotation, sign of q, zero position) | Define `θe = 0` as the d axis on the a axis; same on both sides |
| 3 | Electrical vs mechanical angle | `θe = p·θm`; wrap after multiplying |
| 4 | Sharing angle or transform blocks between controller and wrapper | Keep two independent sets |
| 5 | Forgetting the one-step delay in the inverter variants | It is part of every variant; remove it only for a debugging run |
| 6 | Not advancing the inverse Park angle | Use `θ̂ + 1.5·ω̂e·Ts` |
| 7 | Current-loop bandwidth too high | `αc ≈ 2π·fs/20`; check the phase margin with the delay |
| 8 | Back-calculation anti-windup with a high gain and tiny `Ki` | Use conditional integration |
| 9 | Letting the modulator saturate | Limit `vd`, `vq` to `Vlim` first (d-priority) |
| 10 | Injecting a third harmonic or min-max offset into the dq plant | The star-point subtraction (Section 9.3) removes it; model the star point |
| 11 | Algebraic loops | Sample the plant outputs and hold the controller outputs; keep the unit delay |
| 12 | Solver step too coarse for Level 2 | `Tp ≤ Tsw/100`; define `Tp` from `INV_MODEL` |
| 13 | Computing `vd`, `vq` once per controller step in the wrapper | Compute them continuously inside the plant step from `vα`, `vβ`, and the instantaneous `θe` |
| 14 | PLL initial angle at 0 when the rotor starts elsewhere | Initialize the PLL to the measured angle |
| 15 | Treating the average model's smooth voltages as the physical voltage | It is the per-period average; the physical voltage is pulses |

---

# Part III. Reference

## 21. Variable and term glossary

Acronyms in these tables are spelled out where they first appear. A complete list is in Section 21.8 and in the quick reference near the top of the document.

### 21.1 Time, sampling, and angles

| Symbol | Name | Units | Meaning |
|---|---|---|---|
| `t` | Time | s | Continuous simulation time |
| `k` | Step index | none | Controller step counter; time is `k·Ts` |
| `Ts` | Controller sample period | s | Period of the current loop and sampling; 100 µs in the reference set. Equals `Tsw` here. |
| `Tw` | Speed-loop period | s | `Nw·Ts` (1 ms in the reference set) |
| `Nw` | Speed-loop divider | none | Number of controller steps per speed-loop update (10 in the reference set) |
| `Tsw`, `fsw` | Pulse-width modulation (PWM) period and frequency | s, Hz | Switching period of the inverter and its inverse (100 µs, 10 kHz) |
| `Tp` | Plant solver step | s | Fixed step of the plant simulation (5 µs for Levels 0 and 1, at most 0.5 µs for Level 2) |
| `Td` | Total delay | s | Time from current sampling to the center of the applied voltage; `1.5·Ts` |
| `θ` | Generic electrical angle | rad | Used in Section 3 as the angle of the rotating current vector |
| `θe` | True electrical rotor angle | rad | Angle from the α axis (phase a) to the d axis; `θe = p·θm` plus any true offset |
| `θm` | Mechanical rotor angle | rad | Physical shaft angle |
| `θ̂` | Estimated electrical angle | rad | The angle the controller uses (from the sensor or an observer) |
| `Δ` | Angle error | rad | `θ̂ − θe` |
| `θ_cmd` | Advanced angle | rad | `θ̂ + 1.5·ω̂e·Ts`, used by the inverse Park transform |
| `θ_off`, `θ_off_est` | Angle offset (true, estimated) | rad | Alignment between the sensor zero and the d axis |
| `p` | Pole pairs | none | Number of magnet pole pairs; electrical angle is `p` times the mechanical angle (4 in the reference set) |
| `ωe`, `ωm` | Electrical and mechanical speed | rad/s | `ωe = p·ωm` |
| `ω̂e`, `ω̂m` | Estimated speeds | rad/s | Controller's speed estimates (from the phase-locked loop, PLL) |
| `φ`, `β` | Current angle from the d axis | rad or degrees | Angle by which the current vector leads the d axis; `id = Is·cos β`, `iq = Is·sin β`. Section 4.5 calls it `φ`, Section 7.1 calls it `β`. |

### 21.2 Currents

| Symbol | Name | Units | Meaning |
|---|---|---|---|
| `ia, ib, ic` | Phase currents | A | Currents in the three windings (abc frame) |
| `I` | Peak phase current | A | Amplitude of the phase-current sinusoids; equals the space-vector length |
| `i0` | Zero-sequence current | A | `(ia + ib + ic)/3`; zero for a three-wire star motor |
| `iα, iβ` | Stationary-frame currents | A | Clarke-transformed currents (horizontal and vertical parts of the space vector) |
| `id, iq` | Direct and quadrature currents | A | Components along the d axis (flux) and the q axis (torque) |
| `Is` | Current magnitude | A | `sqrt(id² + iq²)` |
| `id*, iq*` | Current commands | A | References for the current regulators |
| `id_meas, iq_meas` | Measured dq currents | A | Controller's Clarke and Park transform of the sampled currents |
| `id_mtpa` | Maximum-torque-per-ampere (MTPA) part of the `id` command | A | Section 7.2 |
| `id_fw` | Field-weakening part of the `id` command | A | Section 8.4, Option B; between `−Imax` and 0 |
| `i_abc_meas` | Measured phase currents | A | Sensor output (with gain error, offset, noise, quantization if modeled) |
| `Imax` | Current limit | A | Maximum current magnitude (100 A in the reference set) |
| `Ich` | Characteristic current | A | `λm/Ld`; determines whether very-high-speed operation is possible |
| `Ifs` | Analog-to-digital converter (ADC) full-scale current | A | Sensor saturation limit |
| `i_th` | Smoothing current | A | Threshold for the smooth sign function in the dead-time model |

### 21.3 Voltages and duty cycles

| Symbol | Name | Units | Meaning |
|---|---|---|---|
| `va, vb, vc` | Phase voltages | V | Voltage across each winding, relative to the motor star point |
| `vaN, vbN, vcN` | Pole voltages | V | Inverter leg output relative to the negative direct-current (DC) rail; 0 or `Vdc` in real switching |
| `vn` | Star-point voltage | V | `(vaN + vbN + vcN)/3` relative to the negative rail, for a balanced motor |
| `v0` | Zero-sequence voltage | V | Common-mode part of the three phase voltages |
| `vα, vβ` | Stationary-frame voltages | V | Clarke transform of the phase voltages |
| `vd, vq` | Direct and quadrature voltages | V | Park transform of `vα`, `vβ` |
| `vd*, vq*` | Voltage commands | V | Outputs of the current regulators (before limiting) |
| `vd_lim, vq_lim` | Limited voltage commands | V | After the voltage limiter |
| `vd_cmd, vq_cmd` | Unlimited commands used by field weakening | V | Same as `vd*, vq*` before limiting |
| `Vdc` | DC bus voltage | V | Supply of the inverter (260 V in the reference set) |
| `Vmax` | Maximum linear phase-voltage amplitude | V | `Vdc/√3` (150.1 V) |
| `Vlim` | Voltage limit used in the controller | V | `kv·Vdc/√3` |
| `kv` | Voltage margin factor | none | 0.95 to 1.0 |
| `vcm` | Common-mode offset | V | Offset added to all three phase commands by the modulator |
| `V` | Phase-voltage amplitude | V | Amplitude of the sinusoidal command |
| `m` | Modulation index | none | `V/(Vdc/2)`; linear to 1 (sinusoidal) or 1.155 (with injection) |
| `da, db, dc`, `dx` | Duty cycles | none | Fraction of the PWM period the high-side switch is on (0 to 1) |
| `duty_abc` | Duty-cycle vector | none | Controller output, three duties |

### 21.4 Motor parameters and flux

| Symbol | Name | Units | Meaning |
|---|---|---|---|
| `R` | Stator resistance | Ω | Per-phase winding resistance (0.02 Ω) |
| `Ld, Lq` | d- and q-axis inductance | H | Inductance seen along each axis (0.5 mH, 1.2 mH) |
| `ΔL` | Saliency | H | `Lq − Ld` (positive for an interior permanent magnet, IPM, motor) |
| `λm` | Magnet flux linkage | Wb | Flux linking the stator from the magnets alone (0.05 Wb); `ωe·λm` is the back electromotive force (back-EMF) amplitude |
| `λd, λq` | dq flux linkages | Wb | `λd = Ld·id + λm`, `λq = Lq·iq` |
| `λs` | Stator flux magnitude | Wb | `sqrt(λd² + λq²)`; the controlled flux in direct torque control (DTC) |
| `Ke` | Back-EMF constant | V·s/rad | `p·λm` (0.2 V·s/rad); peak phase back-EMF per unit mechanical speed; `Kt = 1.5·Ke` (Section 6.7) |
| `Kt` | Torque constant | N·m/A | `1.5·p·λm` (0.3 N·m/A); the torque per ampere of `iq` in a motor without saliency |

### 21.5 Mechanical quantities

| Symbol | Name | Units | Meaning |
|---|---|---|---|
| `Te` | Electromagnetic torque | N·m | Torque produced by the motor |
| `Te*` | Torque command | N·m | Output of the speed loop |
| `Te_max` | Torque limit | N·m | `Kt·Imax` for a surface permanent magnet (SPM) motor, or the torque-map limit |
| `TL` | Load torque | N·m | External disturbance torque; positive opposes rotation |
| `J` | Inertia | kg·m² | Rotor plus load (0.005) |
| `B` | Viscous friction | N·m·s/rad | Friction torque `B·ωm` (0.001) |
| `Tc`, `ω0` | Coulomb friction and smoothing speed | N·m, rad/s | Optional dry friction `Tc·tanh(ωm/ω0)` |

### 21.6 Controller and tuning variables

| Symbol | Name | Units | Meaning |
|---|---|---|---|
| `αc` | Current-loop bandwidth | rad/s | `2π·fs/20` (3142 rad/s, 500 Hz) |
| `αs` | Speed-loop bandwidth | rad/s | 100 rad/s |
| `Kpd, Kpq` | Current proportional gains | V/A | `αc·Ld`, `αc·Lq` |
| `Ki` | Current integral gain | V/(A·s) | `αc·R` (same for both axes) |
| `Id_int, Iq_int` | Current-regulator integrators | V | Integral part of the regulator output |
| `ed, eq` | Current errors | A | `id* − id_meas`, `iq* − iq_meas` |
| `Kpw, Kiw` | Speed-loop gains | N·m per rad/s, N·m per rad | `αs·J` and `Kpw·αs/5` |
| `Iw` | Speed-loop integrator | N·m | Integral part of the torque command |
| `e_w` | Speed error | rad/s | `ωm* − ω̂m` |
| `Kfw` | Field-weakening gain | A/(V·s) | Option B integrator gain (starting value 50) |
| `e_fw` | Voltage headroom error | V | `Vlim − sqrt(vd_cmd² + vq_cmd²)` |
| `ωn, ζ` | PLL natural frequency and damping | rad/s, none | Starting values `2π·200` and 0.707 |
| `ε` | PLL error | rad | Wrapped angle difference between the measurement and the estimate |
| `PM` | Phase margin | degrees | Stability margin of the current loop; `90° − αc·Td·180/π` |

### 21.7 Inverter, PWM, and sensors

| Symbol | Name | Units | Meaning |
|---|---|---|---|
| `c(t)` | Carrier | none | Triangle wave between 0 and 1 at `fsw` |
| `gH`, `gL` | Gate commands | logic | High-side and low-side switch commands |
| `d_latch` | Latched duty | none | Duty held for the full PWM period |
| `td` | Dead time | s | Delay between turning one switch off and the other on |
| `s_x` | Smoothed current sign | none | `tanh(i_x/i_th)` |
| `Vth`, `ron` | Switch threshold voltage and on-resistance | V, Ω | Conduction-drop model |
| `INV_MODEL` | Inverter variant selector | none | 0 = average, 1 = non-ideal average, 2 = switching |
| `eg_x`, `eo_x`, `n_x` | Current-sensor gain error, offset, noise | none, A, A | Sensor model |
| `Nbit`, `q` | ADC resolution and step | bits, A | `q = Ifs/2^(Nbit−1)` |
| `PPR`, `Δenc` | Encoder pulses per revolution and angle step | none, rad | `Δenc = 2π/(4·PPR)` |
| `θ_err` | Encoder mounting error | rad | Offset between the encoder zero and the d axis |
| `τf` | Anti-alias filter time constant | s | Optional first-order sensor filter |

### 21.8 Acronyms and terms

| Term | Meaning |
|---|---|
| ADC | Analog-to-digital converter: samples the sensor signals for the controller |
| Back-EMF | Back electromotive force: the voltage the rotating magnets induce in the windings, proportional to speed |
| DC | Direct current: a constant (non-alternating) quantity; also the supply that feeds the inverter |
| DTC | Direct torque control: controls stator flux and torque directly, without current regulators |
| FOC | Field-oriented control: control in the rotor-fixed dq frame |
| FW | Field weakening: negative `id` to lower the flux and permit higher speed at the voltage limit |
| HFI | High-frequency injection: sensorless method for low speed and standstill |
| IPM | Interior permanent magnet: magnets buried in the rotor, with saliency `Lq > Ld` |
| MTPA | Maximum torque per ampere |
| MTPV | Maximum torque per volt |
| PI | Proportional-integral regulator: output is a gain times the error plus a gain times the accumulated error |
| PLL | Phase-locked loop: tracks the angle and yields a smooth speed estimate |
| PM | Phase margin: a measure of how close a feedback loop is to instability; larger is safer |
| PMSM | Permanent-magnet synchronous motor |
| PPR | Pulses per revolution: the number of pulses an encoder produces per shaft revolution |
| PWM | Pulse-width modulation |
| SI | International System of Units: volts, amperes, ohms, henries, webers, N·m, and so on |
| SPM | Surface permanent magnet: magnets on the rotor surface, `Ld ≈ Lq` |
| SVPWM | Space-vector pulse-width modulation: a modulation method equivalent to min-max common-mode injection |
| Pole | Midpoint of an inverter leg, connected to a motor phase |
| Star point | Common connection of the three windings |

---

## 22. Reference parameter set

This is the parameter set behind every number in this guide. It is illustrative of a mid-size traction-type motor; replace it with your motor's data.

### 22.1 Motor, load, and supply

| Parameter | Value | Units |
|---|---|---|
| Pole pairs `p` | 4 | none |
| Magnet flux `λm` | 0.05 | Wb |
| `Ld` | 0.5 | mH |
| `Lq` | 1.2 | mH |
| Resistance `R` | 0.02 | Ω |
| Inertia `J` | 0.005 | kg·m² |
| Viscous friction `B` | 0.001 | N·m·s/rad |
| DC bus `Vdc` | 260 | V |
| Current limit `Imax` | 100 | A |
| Voltage margin `kv` | 1.0 (0.95 for hardware margin) | none |

### 22.2 Timing

| Parameter | Value |
|---|---|
| `Ts` = `Tsw` | 100 µs (10 kHz) |
| `Tw` | 1 ms |
| `Tp` | 5 µs (Levels 0, 1); 0.5 µs (Level 2) |

### 22.3 Derived values

| Quantity | Value |
|---|---|
| Back-EMF constant `Ke = p·λm` | 0.2 V·s/rad |
| Torque constant `Kt = 1.5·p·λm` | 0.3 N·m/A |
| Datasheet-style velocity constant `Kv = 60/(2π·√3·Ke)` | 27.6 rpm per bus volt (about 7,170 rpm at 260 V) |
| `Vmax = Vdc/√3` | 150.1 V |
| Characteristic current `Ich = λm/Ld` | 100 A |
| Time constants `Ld/R`, `Lq/R` | 25 ms, 60 ms |
| MTPA at `Is = 100 A` | `id = −55.07 A`, `iq = 83.47 A`, `Te = 44.35 N·m` |
| Base speed (MTPA at `Imax`, neglecting `R`) | `ωe = 1462 rad/s`; `ωm = 365.6 rad/s` (about 3490 rpm); about 16.2 kW |
| `αc` (500 Hz) | 3142 rad/s |
| `Kpd`, `Kpq`, `Ki` | 1.571 V/A, 3.770 V/A, 62.8 V/(A·s) |
| `αs`, `Kpw`, `Kiw` | 100 rad/s, 0.5 N·m/(rad/s), 10 N·m/rad |
| `Te_max = Kt·Imax` | 30 N·m (SPM-style limit; the IPM maximum torque with MTPA is higher, 44.35 N·m) |

### 22.4 Illustrative non-ideal parameters (Levels 1 and 2, sensors)

| Parameter | Value |
|---|---|
| Dead time `td` | 1 µs |
| Switch threshold `Vth`, on-resistance `ron` | 1 V, 5 mΩ |
| Current sign smoothing `i_th` | 1 A |
| ADC: `Ifs`, `Nbit` | 200 A, 12 bit |
| Encoder `PPR` | 2500 (quadrature, 10,000 counts per revolution) |
| PLL `ωn`, `ζ` | 2π·200 rad/s, 0.707 |
| Field-weakening gain `Kfw` | 50 A/(V·s) (starting value) |

These values are for building the model; none of them was part of the numerical check.

---

## Appendix A. Derivations

### A.1 Why the Clarke scale factor is 2/3

Write each phase current as two rotating exponentials using `cos x = (e^(jx) + e^(−jx))/2`:

```
ia = (I/2)·( e^(jθ)        + e^(−jθ)        )
ib = (I/2)·( e^(j(θ−120°)) + e^(−j(θ−120°)) )
ic = (I/2)·( e^(j(θ−240°)) + e^(−j(θ−240°)) )
```

Let `a = e^(j120°)`. The space-vector sum is `S = ia + a·ib + a²·ic`. Multiplying out:

```
a·ib  = (I/2)·( e^(jθ) + e^(−jθ)·e^(j240°) )
a²·ic = (I/2)·( e^(jθ) + e^(−jθ)·e^(j120°) )
```

The forward-rotating parts are three equal terms, so they add to `(3I/2)·e^(jθ)`. The backward-rotating parts carry the factors `1`, `e^(j240°)`, `e^(j120°)`, three equally spaced unit vectors that sum to zero, so they cancel. Therefore `S = (3I/2)·e^(jθ)`, and a scale factor of `k = 2/3` makes the space-vector length equal `I`.

### A.2 Park transform as a rotation

Rotating the coordinate axes forward by `θe` is equivalent to rotating the vector backward by `θe`, which means multiplying by `e^(−jθe)`. Expanding `(iα + j·iβ)(cos θe − j·sin θe)` and separating real and imaginary parts gives the equations of Section 4.2. The inverse multiplies by `e^(+jθe)`.

### A.3 Voltage equations in the dq frame

The stator voltage equation in the stationary frame, as a complex space vector, is `v_s = R·i_s + dλ_s/dt`. Define the rotating-frame vector `x_dq = x_s·e^(−jθe)`, so `x_s = x_dq·e^(jθe)`. Differentiate:

```
dλ_s/dt = ( dλ_dq/dt + j·ωe·λ_dq ) · e^(jθe)
```

Therefore `v_dq = R·i_dq + dλ_dq/dt + j·ωe·λ_dq`. With `λ_dq = λd + j·λq`:

```
vd = R·id + dλd/dt − ωe·λq
vq = R·iq + dλq/dt + ωe·λd
```

Substituting `λd = Ld·id + λm` and `λq = Lq·iq` (with `λm` constant) gives the equations in Section 6.2. The `ωe` terms exist because the frame rotates.

### A.4 Torque equation

The electrical input power, with zero-sequence current absent and the amplitude-invariant transform, is `Pin = 1.5·( vd·id + vq·iq )`. Substituting the voltage equations:

```
Pin = 1.5·[ R·(id² + iq²)  +  ( id·dλd/dt + iq·dλq/dt )  +  ωe·( λd·iq − λq·id ) ]
          resistive loss     rate of change of stored      mechanical power
                             magnetic energy
```

The last term is the power converted to mechanical form: `Pm = 1.5·ωe·( λd·iq − λq·id )`. Dividing by the mechanical speed `ωm = ωe/p`:

```
Te = Pm/ωm = 1.5·p·( λd·iq − λq·id ) = 1.5·p·[ λm·iq + (Ld − Lq)·id·iq ]
```

### A.5 The voltage ellipse

In steady state (derivatives zero) and neglecting `R`:

```
vd = −ωe·Lq·iq
vq =  ωe·( Ld·id + λm )
vd² + vq² = ωe²·[ (Lq·iq)² + (Ld·id + λm)² ]  ≤  Vmax²
```

This is the ellipse of Section 8.1, centered at `id = −λm/Ld`.

### A.6 MTPA closed form

Maximize `Te ∝ iq·( λm − ΔL·id )` subject to `id² + iq² = Is²`, with `ΔL = Lq − Ld`. Using a Lagrange multiplier `μ`:

```
∂/∂id :  −ΔL·iq = 2μ·id
∂/∂iq :  λm − ΔL·id = 2μ·iq
```

Eliminating `μ`: `−ΔL·iq² = id·( λm − ΔL·id )`. Substituting `iq² = Is² − id²`:

```
2·ΔL·id² − λm·id − ΔL·Is² = 0
id = [ λm − sqrt( λm² + 8·ΔL²·Is² ) ] / ( 4·ΔL )  =  λm/(4·ΔL) − sqrt( λm²/(16·ΔL²) + Is²/2 )
```

(the negative root, since the optimum `id` is non-positive). In terms of `iq`: `id² − (λm/ΔL)·id − iq² = 0`, so `id = λm/(2·ΔL) − sqrt( λm²/(4·ΔL²) + iq² )`. Both forms were confirmed against a brute-force search over the current angle.

### A.7 Current-loop tuning and the delay

After decoupling, each axis is `G(s) = 1/(L·s + R)`. With `C(s) = Kp + Ki/s`, `Kp = αc·L`, `Ki = αc·R`:

```
C(s) = αc·( L·s + R )/s,        C(s)·G(s) = αc/s,        closed loop = αc/( s + αc )
```

With a total delay `Td`, the loop is `(αc/s)·e^(−s·Td)`. The gain crossover is at `ω = αc` (the integrator has unit gain there), and the phase is `−90° − αc·Td·(180/π)`, so `PM = 90° − αc·Td·(180/π)`. With `Td = 1.5·Ts` this gives the table in Section 17.1. The delayed loop does not behave as a clean first-order system: the current ramps at the full-voltage slope until the delayed feedback arrives, which is why the measured 10–90 % rise (about 0.3 ms at 500 Hz) is shorter than the ideal first-order value of 0.70 ms, and why the response overshoots slightly.

Discretization: the integrator uses forward Euler (`Ki·Ts·e` per step) and `Kp` is unchanged. This is accurate while `αc·Ts` is small (here 0.31).

### A.8 Cancellation of the common-mode offset

The phase voltage the motor sees is `vx = Vdc·( dx − mean(d) )`. With `dx = 0.5 + ( vx* + vcm )/Vdc`:

```
mean(d) = 0.5 + ( mean(v*) + vcm )/Vdc = 0.5 + vcm/Vdc          (mean of the three vx* is zero)
vx = Vdc·( vx*/Vdc + vcm/Vdc − vcm/Vdc ) = vx*
```

The offset cancels exactly. For three balanced sinusoids of amplitude `V`, `max − min` of the three values over time reaches `√3·V` (at `θ = 30°`: `+0.866V`, `0`, `−0.866V`), so duties stay in `[0, 1]` for `V ≤ Vdc/√3` when `vcm = −(max + min)/2` is used.

### A.9 Average voltage error from dead time

Each PWM period has two commutations. At each, one switch turns off and the opposite one turns on after `td`. During those intervals, neither switch conducts and the pole voltage follows the sign of the leg current through a freewheeling diode.

- Current into the motor (`i > 0`): the pole sits at 0 during the dead intervals. The high-side switch's turn-on is delayed by `td`, so the high interval is shortened by `td`: the pole's average falls by `Vdc·td/Tsw`.
- Current out of the motor (`i < 0`): the pole sits at `Vdc` during the dead intervals. The high interval is lengthened by `td`: the average rises by `Vdc·td/Tsw`.

So `Δv_xN = −sign(i_x)·Vdc·td/Tsw`. For a phase voltage, subtract the mean of the three pole shifts (Section 15.4).

### A.10 Speed-loop tuning

The mechanical plant is `ωm/Te = 1/(J·s + B)`. With the current loop much faster, take `Te ≈ Te*`. Choose `Kpw = αs·J` and `Kiw = Kpw·αs/5`, so `C(s) = αs·J·( s + αs/5 )/s`. The loop is:

```
L(s) = αs·( s + αs/5 ) / ( s·( s + B/J ) )
```

Near the crossover (`ω ≈ αs`) this behaves as `αs/s`, with `B/J` very small (0.2 rad/s here). At `ω = αs` the phase is `+atan(5) − 90° − atan(αs·J/B) ≈ +78.7° − 90° − 89.9° ≈ −101°`, a phase margin of about 79°. The current loop's lag at that frequency (about 2° at `αs/αc ≈ 0.03`) reduces it slightly. The zero at `αs/5` is there for load-disturbance rejection: a step in `TL` is rejected with zero steady-state speed error, and the steady-state `iq` settles at `(TL + B·ωm)/Kt`.

### A.11 High-frequency injection signal

Inject `v̂d = Vh·cos(ωh·t)` along the estimated d axis (`v̂q = 0`). Let the estimated frame be ahead of the true frame by `Δ`. At the injection frequency, resistance and back-EMF are negligible, so `vd = Ld·d(id)/dt` and `vq = Lq·d(iq)/dt`. Rotating the injected voltage into the true frame:

```
vd = Vh·cos(ωh·t)·cos Δ,        vq = Vh·cos(ωh·t)·sin Δ
id = ( Vh·cos Δ/(Ld·ωh) )·sin(ωh·t),        iq = ( Vh·sin Δ/(Lq·ωh) )·sin(ωh·t)
```

Rotating the currents back into the estimated frame (`î_q = −id·sin Δ + iq·cos Δ`):

```
î_q = ( Vh/ωh )·sin(ωh·t)·sin Δ·cos Δ·( 1/Lq − 1/Ld )
    = −( Vh/(2·ωh) )·( (Lq − Ld)/(Ld·Lq) )·sin(2Δ)·sin(ωh·t)
```

Demodulating with `sin(ωh·t)` and low-pass filtering gives a signal proportional to `sin 2Δ`, zero at `Δ = 0` and nonzero only if `Lq ≠ Ld`.

---

## Appendix B. Code

These are MATLAB code listings, written for use in MATLAB Function blocks or as plain functions. They follow the equations of this guide. The Python cross-check used the same logic for the transforms, modulator, regulators, and speed loop. The table generation (B.4), the PLL (B.5), and the sensor and variant code have not been run.

### B.1 Transforms

```matlab
function [ialpha, ibeta] = clarke(ia, ib, ic)
%#codegen
ialpha = (2/3)*(ia - 0.5*ib - 0.5*ic);
ibeta  = (ib - ic)/sqrt(3);
end
```

```matlab
function [ia, ib, ic] = inv_clarke(ialpha, ibeta)
%#codegen
ia =  ialpha;
ib = -0.5*ialpha + (sqrt(3)/2)*ibeta;
ic = -0.5*ialpha - (sqrt(3)/2)*ibeta;
end
```

```matlab
function [id, iq] = park(ialpha, ibeta, theta)
%#codegen
c = cos(theta);  s = sin(theta);
id =  ialpha*c + ibeta*s;
iq = -ialpha*s + ibeta*c;
end
```

```matlab
function [ialpha, ibeta] = inv_park(id, iq, theta)
%#codegen
c = cos(theta);  s = sin(theta);
ialpha = id*c - iq*s;
ibeta  = id*s + iq*c;
end
```

### B.2 Modulator (min-max injection)

```matlab
function duty = modulator(valpha, vbeta, Vdc)
%#codegen
va = valpha;
vb = -0.5*valpha + (sqrt(3)/2)*vbeta;
vc = -0.5*valpha - (sqrt(3)/2)*vbeta;
v   = [va; vb; vc];
vcm = -0.5*(max(v) + min(v));
duty = min(max(0.5 + (v + vcm)/Vdc, 0), 1);
end
```

### B.3 Current regulators and speed loop

```matlab
function [vd_lim, vq_lim, vd_cmd, vq_cmd] = current_reg(id_ref, iq_ref, id_m, iq_m, we, Vdc, P)
%#codegen
% P fields: Kpd, Kpq, Ki, Ld, Lq, lambda_m, Ts, kv
persistent Id_int Iq_int
if isempty(Id_int), Id_int = 0; Iq_int = 0; end

ed = id_ref - id_m;
eq = iq_ref - iq_m;

vd_cmd = P.Kpd*ed + Id_int - we*P.Lq*iq_m;
vq_cmd = P.Kpq*eq + Iq_int + we*(P.Ld*id_m + P.lambda_m);

Vlim   = P.kv*Vdc/sqrt(3);
vd_lim = min(max(vd_cmd, -Vlim), Vlim);
vq_max = sqrt(max(Vlim^2 - vd_lim^2, 0));
vq_lim = min(max(vq_cmd, -vq_max), vq_max);

% conditional integration (anti-windup)
if ~(vd_lim ~= vd_cmd && ed*(vd_cmd - vd_lim) > 0), Id_int = Id_int + P.Ki*P.Ts*ed; end
if ~(vq_lim ~= vq_cmd && eq*(vq_cmd - vq_lim) > 0), Iq_int = Iq_int + P.Ki*P.Ts*eq; end
end
```

```matlab
function Te_ref = speed_loop(w_ref, w_hat, P)
%#codegen
% Execute once per Tw. P fields: Kpw, Kiw, Tw, Te_max
persistent Iw
if isempty(Iw), Iw = 0; end

e    = w_ref - w_hat;
Te_u = P.Kpw*e + Iw;
Te_ref = min(max(Te_u, -P.Te_max), P.Te_max);

if ~(Te_ref ~= Te_u && e*(Te_u - Te_ref) > 0)
    Iw = Iw + P.Kiw*P.Tw*e;
end
end
```

### B.4 Lookup-table generation (MTPA and field weakening)

```matlab
% ---- MTPA table (IPM): breakpoints are torque ----
Is   = linspace(0, Imax, 201);
dL   = Lq - Ld;
id_m = lambda_m/(4*dL) - sqrt(lambda_m^2/(16*dL^2) + Is.^2/2);
iq_m = sqrt(max(Is.^2 - id_m.^2, 0));
Te_m = 1.5*p*(lambda_m*iq_m + (Ld - Lq).*id_m.*iq_m);
% Runtime: id_ref = interp1(Te_m, id_m, abs(Te_cmd));  iq_ref = sign(Te_cmd)*interp1(Te_m, iq_m, abs(Te_cmd));

% ---- Feasible-region table for field weakening (minimum current) ----
we_grid = linspace(0, we_max, 61);          % electrical speed breakpoints, rad/s
Te_grid = linspace(0, Te_top, 61);          % torque breakpoints, N*m
[id_g, iq_g] = meshgrid(-Imax:0.5:0, 0:0.5:Imax);
inside_I = (id_g.^2 + iq_g.^2) <= Imax^2;
Te_g     = 1.5*p*(lambda_m*iq_g + (Ld - Lq)*id_g.*iq_g);
mag      = id_g.^2 + iq_g.^2;

ID = zeros(numel(Te_grid), numel(we_grid));
IQ = ID;
for j = 1:numel(we_grid)
    r  = Vlim / max(we_grid(j), 1e-3);                     % radius of the voltage ellipse (V*s)
    ok = inside_I & ((Ld*id_g + lambda_m).^2 + (Lq*iq_g).^2 <= r^2);
    for i = 1:numel(Te_grid)
        cand = ok & (Te_g >= Te_grid(i));
        if any(cand(:))
            m = mag;  m(~cand) = inf;
            [~, k] = min(m(:));                            % smallest current that gives the torque
        else
            T = Te_g;  T(~ok) = -inf;
            [~, k] = max(T(:));                            % request unreachable: best available torque
        end
        ID(i,j) = id_g(k);  IQ(i,j) = iq_g(k);
    end
end
% Runtime: id_ref = interp2(we_grid, Te_grid, ID, abs(we), abs(Te_cmd));
%          iq_ref = sign(Te_cmd) * interp2(we_grid, Te_grid, IQ, abs(we), abs(Te_cmd));
```

### B.5 Angle and speed estimator (phase-locked loop, PLL)

```matlab
function [theta_hat, we_hat] = angle_pll(theta_meas_e, P)
%#codegen
% theta_meas_e = p * theta_m_meas (electrical, rad). P fields: wn, zeta, Ts
persistent th we
if isempty(th), th = theta_meas_e; we = 0; end

theta_hat = th;  we_hat = we;                              % estimate for the current sample instant

err = atan2(sin(theta_meas_e - th), cos(theta_meas_e - th));   % wrapped error
we  = we + P.wn^2*P.Ts*err;
th  = mod(th + (we_hat + 2*P.zeta*P.wn*err)*P.Ts, 2*pi);
end
```

### B.6 Plant: motor and mechanics (dq model)

```matlab
function dx = motor_dq(x, valpha, vbeta, TL, P)
%#codegen
% x = [id; iq; wm; thm].  Use inside a MATLAB Function block feeding four Integrator blocks.
id = x(1); iq = x(2); wm = x(3); thm = x(4);
the = P.p*thm;  we = P.p*wm;
c = cos(the);  s = sin(the);
vd =  valpha*c + vbeta*s;                    % wrapper Park, evaluated at the instantaneous angle
vq = -valpha*s + vbeta*c;
Te = 1.5*P.p*(P.lambda_m*iq + (P.Ld - P.Lq)*id*iq);
dx = [ (vd - P.R*id + we*P.Lq*iq) / P.Ld;
       (vq - P.R*iq - we*(P.Ld*id + P.lambda_m)) / P.Lq;
       (Te - TL - P.B*wm) / P.J;
       wm ];
end
```

### B.7 Initialization script

```matlab
% init_params.m  -- run before the model (PreLoadFcn)
P.p = 4;  P.lambda_m = 0.05;  P.Ld = 0.5e-3;  P.Lq = 1.2e-3;  P.R = 0.02;
P.J = 0.005;  P.B = 0.001;
P.Vdc = 260;  P.Imax = 100;  P.kv = 1.0;

P.Ts = 100e-6;  P.Tsw = P.Ts;  P.Nw = 10;  P.Tw = P.Nw*P.Ts;

Kt   = 1.5*P.p*P.lambda_m;                % 0.3 N*m/A
fs   = 1/P.Ts;
ac   = 2*pi*fs/20;                         % 500 Hz current-loop bandwidth
P.Kpd = ac*P.Ld;  P.Kpq = ac*P.Lq;  P.Ki = ac*P.R;

as   = 100;                                % speed-loop bandwidth, rad/s
P.Kpw = as*P.J;  P.Kiw = P.Kpw*as/5;  P.Te_max = Kt*P.Imax;

P.wn = 2*pi*200;  P.zeta = 0.707;          % PLL (starting values)

INV_MODEL = 0;                             % 0 average, 1 non-ideal average, 2 switching
Tp = (INV_MODEL==2)*0.5e-6 + (INV_MODEL<2)*5e-6;   % set Configuration Parameters > Fixed-step size to Tp
```

### B.8 Switching inverter pole voltage (Level 2, per leg)

```matlab
% inside the Level-2 variant, per leg x, evaluated at the plant step
tau   = mod(t/Tsw, 1);
c     = abs(2*tau - 1);                    % carrier: peak at period start, valley at the center
gH    = double(d_latch > c);               % high-side command (before dead time)
vxN   = Vdc*gH;                            % ideal switch
% phase voltages
vn    = (vaN + vbN + vcN)/3;
vx    = vxN - vn;
```

---

## Appendix C. Assumptions and limits of validity

| Assumption | Where it matters | When it breaks |
|---|---|---|
| Magnetically linear iron (constant `Ld`, `Lq`, `λm`) | The plant equations and MTPA closed form | At high current, saturation changes `Ld`, `Lq` and the MTPA locus; use maps (Section 14.5) |
| Sinusoidal back-EMF, balanced windings | The dq model and the star-point average | Back-EMF harmonics produce torque ripple and a nonzero zero-sequence voltage |
| No iron loss | Torque and efficiency | Loss matters at high speed; it shifts the real torque and the field-weakening optimum |
| Three-wire star motor, floating star point | `i0 = 0`, phase voltages from pole voltages | A connected neutral or a delta-wound motor needs the zero-sequence path |
| Average inverter (Level 0) | Control design | Not for studying ripple, dead time, or sampling instants (use Levels 1 and 2) |
| Constant `Vdc` | Voltage limit | A sagging or rippling bus needs the measured `Vdc` in the modulator and limiter |
| One-step (`1.5·Ts`) delay budget | Angle compensation and tuning | A different sampling or update scheme (double update, oversampling window) changes `Td` |

---

*End of document.*
