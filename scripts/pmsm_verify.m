function T = pmsm_verify(ids, opts)
%PMSM_VERIFY Run the guide's verification plan (Section 19) and return expected-vs-measured rows.
%   T = pmsm_verify()                 runs T1 to T12, the block-level checks U1 to U4 and the extras E1 to E3
%   T = pmsm_verify("T5")             runs one test
%   T = pmsm_verify(["T7","T8"])      runs a selection
%   pmsm_verify('Verbose',false)      no printout
%
%   The table T has the columns
%     ID, Check, Expected, Measured, Tolerance, Unit, Pass, Source
%   Source says where the expected number comes from: the guide's Section 19 reference result
%   ("guide"), an analytic formula ("analytic"), the independent MATLAB simulation ("ref"), or a
%   qualitative requirement of the guide ("limit").
%
%   Tolerances are chosen where the Simulink model legitimately differs from the guide's check:
%   the guide's Python check used the exact rotor speed, the model uses the phase-locked loop (PLL)
%   estimate, which shifts speed-dependent numbers by a few percent (see T7 and T9).
%
%   Requires the project on the path and the dictionary in double precision.
arguments
    ids (1,:) string = ["T1","T1b","T2","T3","T4","T5","T6","T7","T8","T9","T10","T11","T12","U1","U2","U3","U4","E1","E2","E3"]
    opts.Verbose (1,1) logical = true
end
warning('off','Simulink:Commands:SetParamLinkChangeWarn');
rows = cell(0,8);
for id = ids
    switch id
        case "T1",  r = t1();
        case "T1b", r = t1b();
        case "T2",  r = t2();
        case "T3",  r = t3();
        case "T4",  r = t4();
        case "T5",  r = t5();
        case "T6",  r = t6();
        case "T7",  r = t7();
        case "T8",  r = t8();
        case "T9",  r = t9();
        case "T10", r = t10();
        case "T11", r = t11();
        case "T12", r = t12();
        case "U1",  r = u1();
        case "U2",  r = u2();
        case "U3",  r = u3();
        case "U4",  r = u4();
        case "E1",  r = e1();
        case "E2",  r = e2();
        case "E3",  r = e3();
        otherwise, error('pmsm_verify:unknownId','Unknown test %s', id);
    end
    rows = [rows; flattenRows(r)]; %#ok<AGROW>
end
T = cell2table(rows, 'VariableNames', {'ID','Check','Expected','Measured','Tolerance','Unit','Pass','Source'});
T.ID = string(T.ID); T.Check = string(T.Check); T.Unit = string(T.Unit); T.Source = string(T.Source);
if opts.Verbose
    for k = 1:height(T)
        fprintf('%-4s %-62s exp %10.4g  got %10.4g  (tol %.3g %s)  %s  [%s]\n', T.ID(k), T.Check(k), T.Expected(k), T.Measured(k), ...
            T.Tolerance(k), T.Unit(k), ternary(T.Pass(k),'PASS','FAIL'), T.Source(k));
    end
    fprintf('%d of %d checks passed\n', sum(T.Pass), height(T));
end
end

%% ----------------------------------------------------------------------------------------------
function X = rowsN3(ts)
% Samples of a 3-element signal as an N-by-3 matrix, whatever layout the logger used.
d = double(ts.Data);  N = numel(ts.Time);
if ndims(d) == 3, d = reshape(d, size(d,1), []).'; elseif size(d,1) ~= N, d = d.'; end
X = d;
end

function out = flattenRows(R)
% The test functions return cell arrays of row cells (possibly nested); stack them into n-by-8.
out = cell(0,8);
for k = 1:numel(R)
    c = R{k};
    if iscell(c) && numel(c) == 8 && isstring(c{1}) && isscalar(c{1})
        out(end+1,:) = c; %#ok<AGROW>
    elseif iscell(c)
        out = [out; flattenRows(c)]; %#ok<AGROW>
    end
end
end

function r = row(id, check, expected, measured, tol, unit, source)
r = {id, check, expected, measured, tol, unit, abs(measured - expected) <= tol, source};
end
function r = rowLE(id, check, limit, measured, unit, source)   % pass if measured <= limit
r = {id, check, limit, measured, 0, unit, measured <= limit, source};
end
function r = rowGE(id, check, limit, measured, unit, source)   % pass if measured >= limit
r = {id, check, limit, measured, 0, unit, measured >= limit, source};
end
function s = ternary(c, a, b), if c, s = a; else, s = b; end, end

function v = sig(out, name)       % logged signal values of a Top-model line
el = out.logsout.get(name);  if isa(el,'Simulink.SimulationData.Dataset'), el = el{1}; end
v = el.Values;
end
function [pd, cd] = dbg(out), pd = sig(out,'plant_dbg'); cd = sig(out,'ctl_dbg'); end

%% ---- Stage 1: transforms (harness model built from the library blocks) --------------------------
function y = harness(u)
% u = [t ia ib ic theta]; returns struct with alpha, beta, d, q, abc_rt
m = 'PMSM_TransformHarness';  load_system(m);
in = Simulink.SimulationInput(m);
dt = u(2,1) - u(1,1);
in = in.setModelParameter('SolverType','Fixed-step','Solver','FixedStepDiscrete','FixedStep',num2str(dt,'%.12g'), ...
    'StopTime',num2str(u(end,1),'%.12g'),'LoadExternalInput','on','ExternalInput','u_ext', ...
    'SaveOutput','on','OutputSaveName','yout','SaveFormat','Dataset');
in = in.setVariable('u_ext', u);
o = sim(in);  Y = o.yout;
y.alpha = squeeze(Y{1}.Values.Data);  y.beta = squeeze(Y{2}.Values.Data);
y.d = squeeze(Y{3}.Values.Data);      y.q = squeeze(Y{4}.Values.Data);
y.abc = rowsN3(Y{5}.Values);
end

function R = t1()
ia = 6.428; ib = 3.420; ic = -9.848;  th = deg2rad(30);
y = harness([0 ia ib ic th; 1e-3 ia ib ic th]);
e = 1e-3;
R = { row("T1","Clarke  i_alpha (Section 5)", 6.428, y.alpha(1), e, "A", "guide");
      row("T1","Clarke  i_beta  (Section 5)", 7.660, y.beta(1),  e, "A", "guide");
      row("T1","Park    i_d     (Section 5)", 9.397, y.d(1),     e, "A", "guide");
      row("T1","Park    i_q     (Section 5)", 3.420, y.q(1),     e, "A", "guide") };
end

function R = t1b()
% Second example of Section 5: I = 10 A at 140 degrees, theta_e = 30 degrees (negative id)
ia = -7.660; ib = 9.397; ic = -1.736;  th = deg2rad(30);
y = harness([0 ia ib ic th; 1e-3 ia ib ic th]);
e = 1e-3;
R = { row("T1b","Clarke  i_alpha (Section 5, realistic point)", -7.660, y.alpha(1), e, "A", "guide");
      row("T1b","Clarke  i_beta  (Section 5, realistic point)",  6.428, y.beta(1),  e, "A", "guide");
      row("T1b","Park    i_d     (Section 5, realistic point)", -3.420, y.d(1),     e, "A", "guide");
      row("T1b","Park    i_q     (Section 5, realistic point)",  9.397, y.q(1),     e, "A", "guide") };
end

function R = t2()
n = 3601;  t = (0:n-1).'*1e-4;  th = linspace(0, 2*pi, n).';  I = 10;
u = [t, I*cos(th), I*cos(th-2*pi/3), I*cos(th-4*pi/3), th - deg2rad(20)];
y = harness(u);
R = { row("T2","Rotating vector: max |i_d - I cos(20 deg)| over 0..360 deg", 0, max(abs(y.d - I*cosd(20))), 1e-9, "A", "analytic");
      row("T2","Rotating vector: max |i_q - I sin(20 deg)| over 0..360 deg", 0, max(abs(y.q - I*sind(20))), 1e-9, "A", "analytic") };
end

function R = t3()
rng(7);  n = 2000;  t = (0:n-1).'*1e-4;
I = 1 + 99*rand(n,1);  ph = 2*pi*rand(n,1);  th = 2*pi*rand(n,1);
iabc = [I.*cos(ph), I.*cos(ph-2*pi/3), I.*cos(ph-4*pi/3)];
y  = harness([t iabc th]);
rt = max(abs(y.abc(:) - iabc(:)));
% combined abc -> dq (Section 4.4) vs the two-step blocks
d4 = (2/3)*(iabc(:,1).*cos(th) + iabc(:,2).*cos(th-2*pi/3) + iabc(:,3).*cos(th+2*pi/3));
q4 = -(2/3)*(iabc(:,1).*sin(th) + iabc(:,2).*sin(th-2*pi/3) + iabc(:,3).*sin(th+2*pi/3));
comb = max([max(abs(d4 - y.d)), max(abs(q4 - y.q))]);
% power invariance: P = va ia + vb ib + vc ic = 1.5 (v_alpha i_alpha + v_beta i_beta)
V = 1 + 300*rand(n,1);  pv = 2*pi*rand(n,1);
vabc = [V.*cos(pv), V.*cos(pv-2*pi/3), V.*cos(pv-4*pi/3)];
yv = harness([t vabc th]);
P3 = sum(vabc.*iabc, 2);  Pab = 1.5*(yv.alpha.*y.alpha + yv.beta.*y.beta);
pw = max(abs(P3 - Pab))/max(abs(P3));
R = { row("T3","Round trip abc -> dq -> abc, max error",           0, rt,   1e-12, "A",   "guide");
      row("T3","Combined Park-Clarke formula vs two-step blocks",  0, comb, 1e-12, "A",   "guide");
      row("T3","Power invariance P = 1.5 (v_a i_a + v_b i_b), rel. error", 0, pw, 1e-12, "-", "guide") };
end

%% ---- Stage 2 and 3: plant and closed loop --------------------------------------------------------
function R = t4()
m = 'PMSM_PlantWrapper';  load_system(m);
Vdc = 260;  v = [0; sqrt(3)/2; -sqrt(3)/2];  d = 0.5 + v/Vdc;       % v_alpha = 0, v_beta = 1 V
in = Simulink.SimulationInput(m);
ext = sprintf('[0 %.15g %.15g %.15g %g 0; 0.3 %.15g %.15g %.15g %g 0]', d, Vdc, d, Vdc);
in = in.setModelParameter('LoadExternalInput','on','ExternalInput',ext,'StopTime','0.3','SaveOutput','on','SaveFormat','Dataset','OutputSaveName','yout');
in = in.setVariable('PLANT_MECH',1);
o = sim(in);  pd = o.yout.getElement(4).Values;
t = pd.id.Time; iq = pd.iq.Data;
tau = 1.2e-3/0.02;
R = { row("T4","Locked rotor, vq = 1 V: iq(tau = Lq/R = 60 ms)", 50*(1-exp(-1)), iq(find(t>=tau,1)), 0.15, "A", "analytic");
      row("T4","Locked rotor, vq = 1 V: iq(300 ms)",             50*(1-exp(-0.3/tau)), iq(end), 0.1, "A", "analytic") };
end

function R = t5()
P = pmsm_default_params();
step = @(A,T) pmsm_run('Mode',struct('CUR_REF_MODE',4,'PLANT_MECH',1),'Param',struct('Ctl',struct('test_iq1',A,'test_t',1e-3)),'StopTime',T);
m10 = metrics(sig(step(10,0.02),'plant_dbg'), 10);
o50 = step(50,0.02);  m50 = metrics(sig(o50,'plant_dbg'), 50);
% 1 kHz current loop: alpha_c = 2*pi*1000 (guide Section 17.1)
ac = 2*pi*1000;
o1k = pmsm_run('Mode',struct('CUR_REF_MODE',4,'PLANT_MECH',1), ...
    'Param',struct('Ctl',struct('test_iq1',10,'test_t',1e-3,'Kpd',ac*P.Plant.Ld,'Kpq',ac*P.Plant.Lq,'Ki',ac*P.Plant.R)),'StopTime',0.02);
m1k = metrics(sig(o1k,'plant_dbg'), 10);
% independent MATLAB reference
pd = sig(step(10,0.02),'plant_dbg');
r = pmsm_ref_sim(P, struct('Tstop',0.02,'mode',"current",'mech',"forced",'w_forced',0,'iq_ref',@(t) 10*(t>=1e-3)));
dev = max(abs(pd.iq.Data - interp1(r.tp, r.iq, pd.iq.Time)));
R = { row("T5","10 A step, 500 Hz loop: overshoot",             2.2, m10.overshoot, 0.3, "%",  "guide");
      row("T5","10 A step: 10-90 % rise time",                  0.3, m10.rise*1e3,  0.05,"ms", "guide");
      rowLE("T5","10 A step: within +-1 % by (guide ~0.93 ms)", 1.1, m10.settle*1e3,     "ms", "guide");
      row("T5","50 A step (voltage saturates): overshoot",      1.4, m50.overshoot, 0.3, "%",  "guide");
      row("T5","50 A step: iq at 20 ms",                        49.9, m50.final,    0.05,"A",  "guide");
      row("T5","1 kHz loop, 10 A step: overshoot (phase margin 36 deg)", 48.9, m1k.overshoot, 1.5, "%", "guide");
      row("T5","Simulink vs independent MATLAB simulation, max |iq error|", 0, dev, 1e-9, "A", "ref") };
end
function m = metrics(pd, A)
t = pd.iq.Time - 1e-3;  y = pd.iq.Data;
i10 = find(y >= 0.1*A & t >= 0, 1);  i90 = find(y >= 0.9*A & t >= 0, 1);
m.overshoot = (max(y)-A)/A*100;  m.rise = t(i90) - t(i10);
m.settle = t(find(abs(y-A) > 0.01*A & t >= 0, 1, 'last'));  m.final = y(end);
end

function R = t6()
out = pmsm_run('StopTime',0.3);                       % full speed loop, free rotor, PLL speed
[pd, cd] = dbg(out);
idt = interp1(pd.id.Time, pd.id.Data, cd.id_meas.Time);  iqt = interp1(pd.iq.Time, pd.iq.Data, cd.iq_meas.Time);
R = { row("T6","Ideal sensors: controller id_meas equals true id at every sample", 0, max(abs(cd.id_meas.Data - idt)), 1e-9, "A", "guide");
      row("T6","Ideal sensors: controller iq_meas equals true iq at every sample", 0, max(abs(cd.iq_meas.Data - iqt)), 1e-9, "A", "guide") };
end

function R = t7()
out = pmsm_run('StopTime',1.0);
[pd, cd] = dbg(out);
t = pd.wm.Time;  w = pd.wm.Data;  pre = t < 0.5;
t10 = t(find(w >= 20,1));  t90 = t(find(w >= 180,1));
vmag = hypot(cd.vd_lim.Data, cd.vq_lim.Data);
R = { row("T7","Speed step 0 -> 200 rad/s: 10-90 % rise time (current limited)", 30, (t90-t10)*1e3, 2, "ms", "guide");
      row("T7","Peak speed (3 % overshoot)",                   206, max(w(pre)),     1.0, "rad/s", "guide");
      row("T7","Peak iq (current limit)",                      100, max(pd.iq.Data), 1.0, "A", "guide");
      row("T7","Voltage magnitude peaks at Vmax = Vdc/sqrt(3)", 150.1, max(vmag),    0.2, "V", "guide");
      row("T7","Speed dip after the 10 N*m load step (PLL speed estimate, guide used exact speed)", 15.7, 200 - min(w(t > 0.5)), 1.0, "rad/s", "guide");
      row("T7","Final speed",                                  200, w(end),          0.05,"rad/s", "guide");
      row("T7","Final iq = (TL + B*w)/Kt",                     34.0, pd.iq.Data(end), 0.1, "A", "guide") };
end

%% ---- Stage 4: angle error, delay compensation ----------------------------------------------------
function R = t8()
D = deg2rad(10);
out = pmsm_run('Mode',struct('CUR_REF_MODE',4),'Param',struct('Ctl',struct('test_t',0,'test_iq1',30,'theta_off_est',D)),'StopTime',0.06);
[pd, cd] = dbg(out);
im = cd.id_meas.Data(end);  qm = cd.iq_meas.Data(end);
R = { row("T8","10 deg angle error: controller id_meas at 60 ms", -1.0, im, 0.1, "A", "guide");
      row("T8","10 deg angle error: controller iq_meas at 60 ms", 29.8, qm, 0.1, "A", "guide");
      row("T8","True id = id_meas cos(D) - iq_meas sin(D)", -6.17, im*cos(D) - qm*sin(D), 0.1, "A", "guide");
      row("T8","True iq = id_meas sin(D) + iq_meas cos(D)", 29.16, im*sin(D) + qm*cos(D), 0.1, "A", "guide");
      row("T8","Rotation identity: simulated true id equals the formula", im*cos(D) - qm*sin(D), pd.id.Data(end), 1e-6, "A", "analytic") };
end

function R = t9()
run = @(kd) pmsm_run('Mode',struct('CUR_REF_MODE',4,'PLANT_MECH',1), ...
    'Param',struct('Ctl',struct('test_t',0,'test_iq1',30,'k_delay',kd),'Plant',struct('w_forced',400)),'StopTime',0.04);
w  = sig(run(1.5),'plant_dbg');   wo = sig(run(0),'plant_dbg');
R = { row("T9","400 rad/s, WITH 1.5*we*Ts angle advance: true id", -0.06, w.id.Data(end),  0.4, "A", "guide");
      row("T9","400 rad/s, WITH advance: true iq",                 29.97, w.iq.Data(end),  0.4, "A", "guide");
      row("T9","400 rad/s, WITHOUT advance: true id",              1.93,  wo.id.Data(end), 0.3, "A", "guide");
      row("T9","400 rad/s, WITHOUT advance: true iq",              32.32, wo.iq.Data(end), 0.4, "A", "guide");
      rowGE("T9","Compensation reduces the iq error by at least 4x", 4, abs(wo.iq.Data(end)-30)/abs(w.iq.Data(end)-30), "-", "guide") };
end

%% ---- Stage 5: voltage limit and field weakening -----------------------------------------------------
function R = t10()
Vmax = 260/sqrt(3);  Imax = 100;
scn = struct('wm1',1000,'wm_t',0.01,'TL_t',0.0,'TL1',5);
R = {};
for mode = [2 3]
    name = {'MTPA + FW option B (voltage feedback)','FW option A (feasible-region table)'};
    out = pmsm_run('Mode',struct('CUR_REF_MODE',mode),'Param',struct('Scn',scn),'StopTime',1.0);
    [pd, cd] = dbg(out);
    R = [R; ... %#ok<AGROW>
      {rowLE("T10",sprintf('%s: |v| stays at or below Vlim', name{mode-1}), Vmax*1.0005, max(hypot(cd.vd_lim.Data,cd.vq_lim.Data)), "V", "limit");
       rowLE("T10",sprintf('%s: |i| stays at or below 1.03*Imax', name{mode-1}), 1.03*Imax, max(hypot(pd.id.Data,pd.iq.Data)), "A", "limit");
       row("T10",sprintf('%s: reaches 1000 rad/s above the voltage-limited speed', name{mode-1}), 1000, pd.wm.Data(end), 2, "rad/s", "limit");
       rowLE("T10",sprintf('%s: id* is negative (field weakening active)', name{mode-1}), -10, cd.id_ref.Data(end), "A", "limit")}];
end
% without field weakening (SPM, id* = 0) the voltage limit caps the speed
o0 = pmsm_run('Mode',struct('CUR_REF_MODE',0),'Param',struct('Scn',scn),'StopTime',1.0);
R = [R; {rowLE("T10","Without field weakening the speed is capped by the voltage limit (< 750 rad/s)", 750, sig(o0,'plant_dbg').wm.Data(end), "rad/s", "limit")}];
% no windup: drive into the limit, then release the command and check a prompt recovery
rel = pmsm_run('Mode',struct('CUR_REF_MODE',2),'Param',struct('Scn',struct('wm0',1000,'wm1',300,'wm_t',0.6,'TL_t',0,'TL1',5)),'StopTime',1.0);
[pd, cd] = dbg(rel);  t = pd.wm.Time;
R = [R; {row("T10","Limit released (command 1000 -> 300 rad/s): speed within 1 % of 300 after 0.4 s", 300, pd.wm.Data(find(t>=1.0,1)), 3, "rad/s", "limit");
         rowGE("T10","Limit released: field-weakening id_fw has relaxed to above -10 A", -10, cd.id_fw.Data(end), "A", "limit")}];
end

%% ---- Stage 6: inverter levels, sampling instant ------------------------------------------------------
function R = t11()
T = 0.05;
o0  = pmsm_run('Mode',struct('INV_MODEL',0),'StopTime',T);
o1  = pmsm_run('Mode',struct('INV_MODEL',1),'Param',struct('Inv',struct('dead_en',0,'drop_en',0)),'StopTime',T);
o2  = pmsm_run('Mode',struct('INV_MODEL',2),'StopTime',T);
p0 = sig(o0,'plant_dbg'); p1 = sig(o1,'plant_dbg'); p2 = sig(o2,'plant_dbg');
% per-period averages of the phase voltage (Level 0 holds the average value over each period)
n0 = 20;  n2 = 200;                                   % samples per PWM period at Tp = 5 us and 0.5 us
v2 = rowsN3(p2.v_abc);  np = floor(size(v2,1)/n2);
v2avg = squeeze(mean(reshape(v2(1:np*n2,:), n2, np, 3), 1));
v0 = rowsN3(p0.v_abc);  v0p = v0(1:n0:end,:);
nn = min(np, size(v0p,1)) - 1;
dv = max(max(abs(v2avg(1:nn,:) - v0p(1:nn,:))));
lvl = unique(round(v2(:)/260*3));
% PWM-frequency current ripple on a spinning rotor: deviation from the moving average over one PWM period
s0 = spinRun(0);  s2 = spinRun(2);
rip0 = rippleAmplitude(rowsN3(sig(s0,'plant_dbg').i_abc), n0);
rip2 = rippleAmplitude(rowsN3(sig(s2,'plant_dbg').i_abc), n2);
R = { row("T11","Level 1 with all flags off equals Level 0: max |wm difference|", 0, max(abs(p1.wm.Data - p0.wm.Data)), 1e-9, "rad/s", "guide");
      row("T11","Level 2 (no dead time) vs Level 0: speed after 50 ms",  p0.wm.Data(end), p2.wm.Data(end), 0.5, "rad/s", "guide");
      row("T11","Level 2 vs Level 0: max difference of per-period average phase voltage (PWM resolves 1 % of Vdc per leg)", 0, dv, 0.02*260, "V", "guide");
      row("T11","Level 2 phase voltage takes exactly 5 levels (units of Vdc/3)", 5, numel(lvl), 0, "-", "guide");
      rowGE("T11","Level 2 shows PWM-frequency current ripple (peak-to-peak about the moving average)", 0.3, rip2, "A", "guide");
      rowLE("T11","Level 0 current shows at least 5x less ripple than Level 2 (deviation from the moving average)", rip2/5, rip0, "A", "guide") };
end

function o = spinRun(inv)
% rotor forced to 300 rad/s, 30 A on the q axis: large phase voltage, so the PWM ripple is substantial
o = pmsm_run('Mode',struct('INV_MODEL',inv,'CUR_REF_MODE',4,'PLANT_MECH',1), ...
    'Param',struct('Ctl',struct('test_t',0,'test_iq1',30),'Plant',struct('w_forced',300)),'StopTime',0.01);
end

function a = rippleAmplitude(i, n)
% peak-to-peak of (i - centred moving average over one PWM period) in the last 10 periods, worst phase
r = i - movmean(i, n, 1);
a = 0;
for ph = 1:3, x = r(end-11*n:end-n, ph); a = max(a, max(x) - min(x)); end
end

function R = t12()
% Level 2, spinning rotor: sample the true phase current at different instants of the PWM period and compare
% with the average over one period centred on that instant (what a "PWM-synchronous" ADC reading should give).
o = spinRun(2);  pd = sig(o,'plant_dbg');  i = rowsN3(pd.i_abc);
n = 200;  ref = movmean(i, n, 1);  np = floor(size(i,1)/n);
K = np-12:np-3;                                       % settled periods, away from the end of the record
at = struct('peak',1, 'quarter',n/4+1, 'valley',n/2+1);
err = struct('peak',0,'quarter',0,'valley',0);
for f = fieldnames(at).'
    for k = K, j = (k-1)*n + at.(f{1});  err.(f{1}) = max(err.(f{1}), max(abs(i(j,:) - ref(j,:)))); end
end
rip = rippleAmplitude(i, n);
R = { rowLE("T12","Sample at the carrier peak:   |sample - centred period average| within 10 % of the ripple", 0.10*rip, err.peak,   "A", "guide");
      rowLE("T12","Sample at the carrier valley: |sample - centred period average| within 10 % of the ripple", 0.10*rip, err.valley, "A", "guide");
      rowGE("T12","Sample a quarter period off-centre: error is at least 25 % of the ripple", 0.25*rip, err.quarter, "A", "guide") };
end

%% ---- Block-level checks of controller subsystems (throw-away harness model) ---------------------------
function y = runUnit(path, U, stop, vars)
% Simulate one subsystem on its own. U = [t v1 v2 ...] rows are fed to its inports (external input);
% y is a cell array with one N-by-width matrix per outport.
mdl = 'pmsm_unit_tmp';
if bdIsLoaded(mdl), close_system(mdl, 0); end
new_system(mdl);
c = onCleanup(@() close_system(mdl, 0));
set_param(mdl,'DataDictionary','PMSM_FOC.sldd','SolverType','Fixed-step','Solver','FixedStepDiscrete', ...
    'FixedStep','Ts','StopTime',num2str(stop,'%.12g'));
add_block(path, [mdl '/UUT'], 'Position', [200 100 300 200]);
ph = get_param([mdl '/UUT'],'PortHandles');
for k = 1:numel(ph.Inport)
    b = add_block('built-in/Inport',  sprintf('%s/in%d',  mdl, k), 'Port', num2str(k), 'SampleTime','Ts', 'Position',[50 20+40*k 80 34+40*k]);
    pb = get_param(b,'PortHandles');  add_line(mdl, pb.Outport, ph.Inport(k));
end
for k = 1:numel(ph.Outport)
    b = add_block('built-in/Outport', sprintf('%s/out%d', mdl, k), 'Port', num2str(k), 'Position',[400 20+40*k 430 34+40*k]);
    pb = get_param(b,'PortHandles');  add_line(mdl, ph.Outport(k), pb.Inport);
end
in = Simulink.SimulationInput(mdl);
in = in.setModelParameter('LoadExternalInput','on','ExternalInput','u_ext','SaveOutput','on','OutputSaveName','yout','SaveFormat','Dataset');
in = in.setVariable('u_ext', U);
if nargin > 3
    for f = fieldnames(vars).', in = in.setVariable(f{1}, vars.(f{1})); end
end
o = sim(in);  Y = o.yout;  y = cell(1, Y.numElements);
for k = 1:Y.numElements
    d = double(Y{k}.Values.Data);  N = numel(Y{k}.Values.Time);
    if ndims(d) == 3, d = reshape(d, size(d,1), []).'; elseif size(d,1) ~= N, d = d.'; end
    y{k} = d;
end
end

function R = u1()
% modulator: min-max common-mode injection (Section 10)
const = @(a,b,c) [0 a b c; 5e-4 a b c];
d0 = runUnit('PMSM_Controller/Modulator', const(0,0,260), 3e-4);
d1 = runUnit('PMSM_Controller/Modulator', const(100,0,260), 3e-4);
d2 = runUnit('PMSM_Controller/Modulator', const(200,0,260), 3e-4);
% reconstruction (Appendix A.8): Vdc*(d - mean(d)) equals the commanded phase voltages for every angle
n = 3601;  t = (0:n-1).'*1e-4;  th = linspace(0, 2*pi, n).';  V = 0.99*260/sqrt(3);
ds = runUnit('PMSM_Controller/Modulator', [t V*cos(th) V*sin(th) 260*ones(n,1)], t(end));
d = ds{1};  vrec = 260*(d - mean(d,2));
vref = [V*cos(th), V*(-0.5*cos(th) + sqrt(3)/2*sin(th)), V*(-0.5*cos(th) - sqrt(3)/2*sin(th))];
R = { row("U1","Modulator: zero voltage gives 50 % duty on every leg", 0.5, max(abs(d0{1}(end,:) - 0.5)) + 0.5, 1e-9, "-", "analytic");
      row("U1","Modulator: 100 V along alpha, leg a duty (0.5 + 75/260)", 0.5 + 75/260, d1{1}(end,1), 1e-9, "-", "analytic");
      row("U1","Modulator: 100 V along alpha, leg b duty (0.5 - 75/260)", 0.5 - 75/260, d1{1}(end,2), 1e-9, "-", "analytic");
      row("U1","Modulator: 200 V command saturates the duties to [1 0 0]", 0, max(abs(d2{1}(end,:) - [1 0 0])), 1e-12, "-", "analytic");
      row("U1","Modulator: common-mode offset cancels, max |Vdc(d - mean d) - v*| over 360 deg at 99 % of Vdc/sqrt(3)", 0, max(abs(vrec(:) - vref(:))), 1e-9, "V", "guide");
      rowLE("U1","Modulator: duties stay inside [0, 1] without saturating at 99 % of Vdc/sqrt(3) (max duty)", 1, max(d(:)), "-", "guide");
      rowGE("U1","Modulator: ... and the minimum duty", 0, min(d(:)), "-", "guide") };
end

function R = u2()
% voltage limiter with d priority (Section 16.4); Vlim = Vdc/sqrt(3) = 150.1 V
Vl = 260/sqrt(3);
c = @(a,b) [0 a b 260; 5e-4 a b 260];
in1 = runUnit('PMSM_Controller/VoltageLimit', c(50,80),   3e-4);
in2 = runUnit('PMSM_Controller/VoltageLimit', c(100,200), 3e-4);
in3 = runUnit('PMSM_Controller/VoltageLimit', c(300,50),  3e-4);
R = { row("U2","Voltage limit: command inside the circle passes (vd)", 50, in1{1}(end), 1e-9, "V", "analytic");
      row("U2","Voltage limit: command inside the circle passes (vq)", 80, in1{2}(end), 1e-9, "V", "analytic");
      row("U2","Voltage limit: d keeps its value when it fits (vd = 100 V)", 100, in2{1}(end), 1e-9, "V", "analytic");
      row("U2","Voltage limit: q takes what is left, sqrt(Vlim^2 - 100^2)", sqrt(Vl^2 - 100^2), in2{2}(end), 1e-9, "V", "analytic");
      row("U2","Voltage limit: d beyond the limit is clipped to Vlim", Vl, in3{1}(end), 1e-9, "V", "analytic");
      row("U2","Voltage limit: ... and leaves no room for q", 0, in3{2}(end), 1e-9, "V", "analytic") };
end

function R = u3()
% circular current limit (library block, Section 16.3), Imax = 100 A
c = @(id,iq) [0 id iq; 5e-4 id iq];
a = runUnit('PMSM_FOC_Lib/CurrentLimit', c(0,150),   3e-4);
b = runUnit('PMSM_FOC_Lib/CurrentLimit', c(-60,150), 3e-4);
n = runUnit('PMSM_FOC_Lib/CurrentLimit', c(-60,-150),3e-4);
p = runUnit('PMSM_FOC_Lib/CurrentLimit', c(-60,50),  3e-4);
R = { row("U3","Current limit: id = 0, request 150 A is clipped to Imax", 100, a{1}(end), 1e-9, "A", "analytic");
      row("U3","Current limit: id = -60 A leaves sqrt(100^2 - 60^2) = 80 A for iq", 80, b{1}(end), 1e-9, "A", "analytic");
      row("U3","Current limit: negative torque request is clipped symmetrically", -80, n{1}(end), 1e-9, "A", "analytic");
      row("U3","Current limit: a request inside the circle passes", 50, p{1}(end), 1e-9, "A", "analytic") };
end

function R = u4()
% angle and speed block: encoder angle, PLL speed estimate (Section 16.7)
p = 4;  w = 100;  th0 = 0.3;                                  % rotor at 100 rad/s mechanical = 400 rad/s electrical
t = (0:200).'*1e-4;  tm = th0 + w*t;                          % 20 ms ramp, mechanical angle
y = runUnit('PMSM_Controller/AngleSpeed', [t tm], t(end), struct('ANGLE_SRC', 1));      % PLL angle selected
th_hat = y{1};  we_hat = y{2};  wm_hat = y{3};
the = mod(p*tm, 2*pi);
wrapd = @(a) atan2(sin(a), cos(a));
yd = runUnit('PMSM_Controller/AngleSpeed', [t tm], t(end), struct('ANGLE_SRC', 0));     % encoder angle direct
R = { row("U4","PLL starts on the measured angle (pitfall 14): initial angle error", 0, abs(wrapd(th_hat(1) - the(1))), 1e-6, "rad", "guide");
      row("U4","PLL speed estimate converges to the true electrical speed (400 rad/s)", p*w, we_hat(end), 0.01, "rad/s", "guide");
      row("U4","PLL mechanical speed output = electrical / p", w, wm_hat(end), 0.0025, "rad/s", "guide");
      row("U4","PLL angle error after 20 ms of constant speed", 0, abs(wrapd(th_hat(end) - the(end))), 1e-3, "rad", "guide");
      row("U4","ANGLE_SRC = 0 passes the encoder angle straight through", 0, max(abs(wrapd(yd{1} - the))), 1e-9, "rad", "guide") };
end

%% ---- Extras: plant forms, variants, sensors ---------------------------------------------------------
function R = e1()
oc = pmsm_run('Mode',struct('PLANT_FORM',0),'StopTime',0.6);
od = pmsm_run('Mode',struct('PLANT_FORM',1),'StopTime',0.6);
oe = pmsm_run('Mode',struct('PLANT_FORM',1,'PLANT_INTEG',1),'StopTime',0.6);
c = sig(oc,'plant_dbg'); d = sig(od,'plant_dbg'); e = sig(oe,'plant_dbg');
R = { row("E1","Discrete RK4 plant vs continuous ode4 plant: max |wm difference|", 0, max(abs(d.wm.Data - c.wm.Data)), 1e-8, "rad/s", "ref");
      row("E1","Discrete RK4 plant vs continuous ode4 plant: max |iq difference|", 0, max(abs(d.iq.Data - c.iq.Data)), 1e-8, "A", "ref");
      row("E1","Forward-Euler plant at Tp = 5 us vs ode4: max |iq difference|",     0, max(abs(e.iq.Data - c.iq.Data)), 0.1,  "A", "ref") };
end

function R = e2()
% every inverter level x plant form x current-reference mode compiles and runs without error
bad = 0;  n = 0;  msg = "";
for inv = 0:2
  for pf = 0:1
    for cr = 0:4
        n = n + 1;
        try
            stop = ternary(inv == 2, 0.0005, 0.005);
            o = pmsm_run('Mode',struct('INV_MODEL',inv,'PLANT_FORM',pf,'CUR_REF_MODE',cr),'StopTime',stop);
            pd = sig(o,'plant_dbg');
            if ~all(isfinite(double(pd.iq.Data(:)))), error('non-finite'); end
        catch ex
            bad = bad + 1;  msg = msg + sprintf('[INV=%d PF=%d CR=%d: %s] ', inv, pf, cr, ex.message(1:min(60,end)));
        end
    end
  end
end
R = { rowLE("E2",sprintf('Variant matrix (%d combinations of inverter x plant form x current reference) runs clean %s', n, msg), 0, bad, "failures", "limit") };
end

function R = e3()
% sensors: ADC quantisation, encoder quantisation, gain/offset errors, noise
base = pmsm_run('Mode',struct('CUR_REF_MODE',4,'PLANT_MECH',1),'Param',struct('Ctl',struct('test_t',0,'test_iq1',30)),'StopTime',0.03);
adc  = pmsm_run('Mode',struct('CUR_REF_MODE',4,'PLANT_MECH',1),'Param',struct('Ctl',struct('test_t',0,'test_iq1',30),'Sens',struct('adc_en',1)),'StopTime',0.03);
off  = pmsm_run('Mode',struct('CUR_REF_MODE',4,'PLANT_MECH',1),'Param',struct('Ctl',struct('test_t',0,'test_iq1',30),'Sens',struct('eo',[0.5 0.5 0.5])),'StopTime',0.03);
q = 200/2^11;
cb = sig(base,'ctl_dbg'); ca = sig(adc,'ctl_dbg'); co = sig(off,'ctl_dbg'); pb = sig(base,'plant_dbg'); po = sig(off,'plant_dbg');
% a common offset on all three phases is a zero-sequence error: it must not change the dq currents
R = { rowLE("E3","12-bit ADC: iq_meas error stays within two LSB (LSB = 200 A / 2^11; three phases add)", 2*q, max(abs(ca.iq_meas.Data - cb.iq_meas.Data)), "A", "limit");
      rowLE("E3","Equal offset on all phases is zero-sequence: dq measurement unchanged", 1e-9, max(abs(co.iq_meas.Data - cb.iq_meas.Data)), "A", "limit");
      rowLE("E3","... and the true current is unchanged too", 1e-6, max(abs(po.iq.Data - pb.iq.Data)), "A", "limit") };
end
