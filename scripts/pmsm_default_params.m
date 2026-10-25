function P = pmsm_default_params(opts)
%PMSM_DEFAULT_PARAMS Reference parameter set of the PMSM FOC design guide (Section 22).
%   P = pmsm_default_params() returns a struct of plain doubles, grouped by who
%   uses them:
%
%     P.Plant   true motor and mechanics            (PlantWrapper)
%     P.Inv     inverter non-idealities             (PlantWrapper, Levels 1 and 2)
%     P.Sens    current sensor / ADC / encoder      (PlantWrapper)
%     P.Sup     supply and limits                   (both sides)
%     P.Ctl     controller copies of motor data + tuning  (Controller)
%     P.Scn     stimulus of the Top model sources   (Top)
%     P.Tim     sample times                        (all)
%     P.Mode    variant selectors and test hooks    (all)
%
%   The controller keeps its own copy of the motor data (P.Ctl.Ld, ...) so that
%   parameter mismatch between controller and plant can be studied.
%
%   Name-value options:
%     'CurrentLoopRatio'  fs/(alpha_c/2pi), default 20 (Section 17.1)
%     'SpeedBandwidth'    alpha_s in rad/s, default 100 (Section 17.2)
%
%   See also pmsm_build_tables, pmsm_build_dictionary.
arguments
    opts.CurrentLoopRatio (1,1) double = 20
    opts.SpeedBandwidth (1,1) double = 100
end

%% Motor, load, and supply (Section 22.1)
Plant.p            = 4;          % pole pairs
Plant.lambda_m     = 0.05;       % magnet flux linkage, Wb
Plant.Ld           = 0.5e-3;     % H
Plant.Lq           = 1.2e-3;     % H
Plant.R            = 0.02;       % ohm
Plant.J            = 0.005;      % kg*m^2
Plant.B            = 0.001;      % N*m*s/rad
Plant.Tc           = 0;          % Coulomb friction, N*m (0 = off)
Plant.w0           = 1;          % Coulomb smoothing speed, rad/s
Plant.theta_off_true = 0;        % true rotor offset between sensor zero and d axis, rad (electrical)
Plant.w_forced     = 0;          % speed used when the mechanics are forced (locked rotor = 0), rad/s
Plant.wm0          = 0;          % initial mechanical speed, rad/s

Sup.Vdc            = 260;        % V (nominal; the live Vdc is an input)
Sup.Imax           = 100;        % A
Sup.kv             = 1.0;        % voltage margin factor (0.95 for hardware margin)

%% Timing (Section 22.2)
Tim.Ts             = 100e-6;     % controller step = PWM period
Tim.Tsw            = Tim.Ts;
Tim.Nw             = 10;
Tim.Tw             = Tim.Nw*Tim.Ts;
Tim.Tp             = 5e-6;       % plant step for INV_MODEL 0 and 1 (0.5e-6 for 2)

%% Controller copies and tuning (Sections 16, 17)
Ctl.p              = Plant.p;
Ctl.lambda_m       = Plant.lambda_m;
Ctl.Ld             = Plant.Ld;
Ctl.Lq             = Plant.Lq;
Ctl.R              = Plant.R;
Ctl.Kt             = 1.5*Ctl.p*Ctl.lambda_m;            % 0.3 N*m/A
fs                 = 1/Tim.Ts;
alpha_c            = 2*pi*fs/opts.CurrentLoopRatio;     % 3142 rad/s (500 Hz)
Ctl.alpha_c        = alpha_c;
Ctl.Kpd            = alpha_c*Ctl.Ld;                    % 1.571 V/A
Ctl.Kpq            = alpha_c*Ctl.Lq;                    % 3.770 V/A
Ctl.Ki             = alpha_c*Ctl.R;                     % 62.8 V/(A*s)
Ctl.alpha_s        = opts.SpeedBandwidth;
Ctl.Kpw            = Ctl.alpha_s*Plant.J;               % 0.5 N*m/(rad/s)
Ctl.Kiw            = Ctl.Kpw*Ctl.alpha_s/5;             % 10 N*m/rad
Ctl.Te_max         = Ctl.Kt*Sup.Imax;                   % 30 N*m (SPM-style limit)
Ctl.wn             = 2*pi*200;                          % PLL natural frequency
Ctl.zeta           = 0.707;                             % PLL damping
Ctl.theta_off_est  = 0;                                 % estimated encoder offset, rad (electrical)
Ctl.k_delay        = 1.5;                               % angle advance in units of omega_e*Ts (Section 11.4)
Ctl.Kfw            = 50;                                % field-weakening gain, A/(V*s)
Ctl.Imax           = Sup.Imax;
Ctl.kv             = Sup.kv;
% Test stimulus (CUR_REF_MODE = 4): id*, iq* steps
Ctl.test_t         = 1e-3;       % step time, s
Ctl.test_id0       = 0;   Ctl.test_id1 = 0;
Ctl.test_iq0       = 0;   Ctl.test_iq1 = 10;

%% Inverter non-idealities (Section 22.4)
Inv.Tsw            = Tim.Tsw;
Inv.td             = 1e-6;       % dead time, s
Inv.Vth            = 1;          % V
Inv.ron            = 5e-3;       % ohm
Inv.i_th           = 1;          % smoothing current, A
Inv.dead_en        = 1;          % Level 1 flag: dead-time voltage error
Inv.drop_en        = 1;          % Level 1 flag: conduction drops
Inv.deadtime_en    = 0;          % Level 2 flag: dead time in the switching model

%% Sensors (Section 14.4, 22.4); defaults = ideal
Sens.eg            = [0 0 0];    % gain errors
Sens.eo            = [0 0 0];    % offsets, A
Sens.noise_std     = 0;          % A (rms)
Sens.Ifs           = 200;        % A
Sens.Nbit          = 12;
Sens.adc_en        = 0;          % 1 = saturate and quantize
Sens.PPR           = 2500;
Sens.enc_en        = 0;          % 1 = quantize the angle
Sens.theta_err     = 0;          % mounting error, rad (mechanical)
Sens.tau_f         = 0;          % anti-alias time constant, s (used when SENS_AAF = 1)

%% Scenario stimulus (Top model sources)
Scn.wm_t   = 0.01;   Scn.wm0  = 0;    Scn.wm1  = 200;     % speed command step, rad/s
Scn.TL_t   = 0.5;    Scn.TL0  = 0;    Scn.TL1  = 10;      % load torque step, N*m
Scn.Vdc_t  = 1.0;    Scn.Vdc0 = Sup.Vdc;  Scn.Vdc1 = Sup.Vdc;   % DC bus step, V

%% Variant selectors and test hooks
Mode.INV_MODEL     = 0;          % 0 average, 1 non-ideal average, 2 switching
Mode.PLANT_FORM    = 0;          % 0 continuous (ode4), 1 discrete-time (codegen)
Mode.PLANT_INTEG   = 0;          % discrete plant only: 0 RK4, 1 forward Euler (cheaper on an embedded target)
Mode.PLANT_MECH    = 0;          % 0 free mechanics, 1 forced speed (locked rotor = forced at 0)
Mode.CUR_REF_MODE  = 0;          % 0 SPM (id*=0), 1 MTPA, 2 MTPA + FW option B, 3 FW option A table,
                                 % 4 test stimulus (direct id*, iq* steps; the speed loop is ignored)
Mode.ANGLE_SRC     = 0;          % 0 encoder angle direct, 1 PLL angle
Mode.INV_DELAY     = 1;          % 1 one-step delay in the inverter (0 only for debugging)
Mode.SENS_AAF      = 0;          % 0 no anti-alias filter, 1 first-order low-pass (Sens.tau_f)
Mode.SENS_NOISE    = 0;          % 0 no current noise, 1 white noise of rms Sens.noise_std (needs a double-precision RNG)

P = struct('Plant',Plant,'Inv',Inv,'Sens',Sens,'Sup',Sup,'Ctl',Ctl,'Scn',Scn,'Tim',Tim,'Mode',Mode);
end
