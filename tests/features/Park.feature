# --- front-matter:toml ---
model = "PMSM_TransformHarness.slx"
component = "PMSM_TransformHarness/Park"
[inputs]
alpha = "alpha"
beta = "beta"
theta = "theta"
[outputs]
d = "d"
q = "q"
# --- end front-matter ---

Feature: Park transform (Guide Section 4)
  Rotates the stationary-frame vector into the rotor frame. Amplitude-invariant convention.

Scenario: Worked example of Section 5 (test T1)
  I = 10 A at 50 degrees, rotor at 30 degrees, so the current leads the d axis by 20 degrees.
  Given inputs
    * alpha = const(6.428)
    * beta = const(7.660)
    * theta = const(0.5235988)
  When simulate for 1ms in Normal mode
  Then outputs
    * Id: d == [9.396 .. 9.398]
    * Iq: q == [3.419 .. 3.421]

Scenario: Realistic operating point of Section 5 (test T1b)
  I = 10 A at 140 degrees, rotor at 30 degrees, so the current leads the d axis by 110 degrees (negative id).
  Given inputs
    * alpha = const(-7.660)
    * beta = const(6.428)
    * theta = const(0.5235988)
  When simulate for 1ms in Normal mode
  Then outputs
    * Id: d == [-3.421 .. -3.419]
    * Iq: q == [9.396 .. 9.398]

Scenario: Rotor angle zero leaves the vector unchanged
  Given inputs
    * alpha = const(10)
    * beta = const(4)
    * theta = const(0)
  When simulate for 1ms in Normal mode
  Then outputs
    * Id: d == [9.999 .. 10.001]
    * Iq: q == [3.999 .. 4.001]

Scenario: A vector aligned with the d axis has no q component
  Given inputs
    * alpha = const(7.0710678)
    * beta = const(7.0710678)
    * theta = const(0.7853982)
  When simulate for 1ms in Normal mode
  Then outputs
    * Id: d == [9.999 .. 10.001]
    * Iq: q == [-0.001 .. 0.001]
