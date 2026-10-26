# --- front-matter:toml ---
model = "PMSM_TransformHarness.slx"
component = "PMSM_TransformHarness/Clarke"
[inputs]
ia = "abc(1)"
ib = "abc(2)"
ic = "abc(3)"
[outputs]
alpha = "alpha"
beta = "beta"
# --- end front-matter ---

Feature: Clarke transform (Guide Section 3)
  Three phase currents to the stationary alpha-beta frame, amplitude-invariant (scale factor 2/3).

Scenario: Worked example of Section 5 (test T1)
  Given inputs
    * ia = const(6.428)
    * ib = const(3.420)
    * ic = const(-9.848)
  When simulate for 1ms in Normal mode
  Then outputs
    * Alpha: alpha == [6.427 .. 6.429]
    * Beta: beta == [7.659 .. 7.661]

Scenario: Realistic operating point of Section 5 (test T1b)
  Given inputs
    * ia = const(-7.660)
    * ib = const(9.397)
    * ic = const(-1.736)
  When simulate for 1ms in Normal mode
  Then outputs
    * Alpha: alpha == [-7.661 .. -7.659]
    * Beta: beta == [6.427 .. 6.429]

Scenario: Balanced currents at angle zero lie on the alpha axis
  Given inputs
    * ia = const(10)
    * ib = const(-5)
    * ic = const(-5)
  When simulate for 1ms in Normal mode
  Then outputs
    * Alpha: alpha == [9.999 .. 10.001]
    * Beta: beta == [-0.001 .. 0.001]
