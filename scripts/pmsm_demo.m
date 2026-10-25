function d = pmsm_demo(name, opts)
%PMSM_DEMO Run one teaching scenario of the PMSM FOC model and plot it.
%   d = pmsm_demo("currentStep")      plots into the current figure (tiled layout) and returns the data.
%
%   Scenarios (guide section in brackets)
%     "frames"          abc waveforms become two constants in the dq frame        [3, 4, 5]
%     "operatingLimits" current circle, voltage ellipses, MTPA locus, field weakening [7, 8]
%     "currentStep"     iq step at 500 Hz and at 1 kHz bandwidth, locked rotor    [17.1, T5]
%     "angleError"      10 degree angle offset: measured vs true dq currents      [4.6, T8]
%     "delayComp"       1.5*we*Ts angle advance at 400 rad/s                      [11.4, T9]
%     "speedStep"       speed step and load step                                  [17.2, T7]
%     "fieldWeakening"  speed above the voltage limit, without and with FW        [8.4, T10]
%     "inverterLevels"  Level 0 average vs Level 2 switching, voltages and ripple [15, T11]
%     "sampling"        current ripple and the ADC sampling instants              [11.1, T12]
%
%   Name-value option 'Plot' (default true) turns the figure off, for batch use.
arguments
    name (1,1) string
    opts.Plot (1,1) logical = true
end
warning('off','Simulink:Commands:SetParamLinkChangeWarn');
switch name
    case "frames",          d = frames(opts.Plot);
    case "operatingLimits", d = operatingLimits(opts.Plot);
    case "currentStep",     d = currentStep(opts.Plot);
    case "angleError",      d = angleError(opts.Plot);
    case "delayComp",       d = delayComp(opts.Plot);
    case "speedStep",       d = speedStep(opts.Plot);
    case "fieldWeakening",  d = fieldWeakening(opts.Plot);
    case "inverterLevels",  d = inverterLevels(opts.Plot);
    case "sampling",        d = sampling(opts.Plot);
    otherwise, error('pmsm_demo:unknown','Unknown scenario "%s"', name);
end
end

%% ------------------------------------------------------------------------------------------------
function v = sig(out, name)
el = out.logsout.get(name);  if isa(el,'Simulink.SimulationData.Dataset'), el = el{1}; end
v = el.Values;
end

function X = rowsN3(ts)
d = double(ts.Data);  N = numel(ts.Time);
if ndims(d) == 3, d = reshape(d, size(d,1), []).'; elseif size(d,1) ~= N, d = d.'; end
X = d;
end

function d = frames(doPlot)
% rotating current vector through the model's own Clarke and Park blocks (PMSM_TransformHarness)
m = 'PMSM_TransformHarness';  load_system(m);
n = 721;  t = (0:n-1).'*1e-4;  th = linspace(0, 2*pi, n).';  I = 10;  phi = deg2rad(20);
u = [t, I*cos(th), I*cos(th-2*pi/3), I*cos(th-4*pi/3), th - phi];     % rotor angle = vector angle - 20 deg
in = Simulink.SimulationInput(m);
in = in.setModelParameter('SolverType','Fixed-step','Solver','FixedStepDiscrete','FixedStep','1e-4','StopTime',num2str(t(end)), ...
    'LoadExternalInput','on','ExternalInput','u_ext','SaveOutput','on','OutputSaveName','yout','SaveFormat','Dataset');
o = sim(in.setVariable('u_ext', u));  Y = o.yout;
d = struct('theta_deg', rad2deg(th), 'iabc', u(:,2:4), 'alpha', squeeze(Y{1}.Values.Data), 'beta', squeeze(Y{2}.Values.Data), ...
    'id', squeeze(Y{3}.Values.Data), 'iq', squeeze(Y{4}.Values.Data));
if doPlot
    tl = tiledlayout(3,1,'TileSpacing','compact');
    nexttile; plot(d.theta_deg, d.iabc); grid on; ylabel('A'); title('abc: three sine waves (what you can measure on the wires)'); legend('i_a','i_b','i_c','Location','eastoutside');
    nexttile; plot(d.theta_deg, [d.alpha d.beta]); grid on; ylabel('A'); title('\alpha\beta: two sine waves, 90° apart (Clarke)'); legend('i_\alpha','i_\beta','Location','eastoutside');
    nexttile; plot(d.theta_deg, [d.id d.iq]); grid on; ylabel('A'); xlabel('electrical angle of the current vector (deg)'); title('dq: two constants (Park, vector 20° ahead of d)'); legend('i_d','i_q','Location','eastoutside');
    title(tl, 'Frames: the same current seen from three viewpoints');
end
end

function d = operatingLimits(doPlot)
P = pmsm_default_params();  M = P.Plant;  Imax = P.Sup.Imax;  Vmax = P.Sup.kv*P.Sup.Vdc/sqrt(3);
dL = M.Lq - M.Ld;  Is = linspace(0, Imax, 200);
idm = M.lambda_m/(4*dL) - sqrt(M.lambda_m^2/(16*dL^2) + Is.^2/2);  iqm = sqrt(Is.^2 - idm.^2);
ang = linspace(0, pi, 200);
d.mtpa = [idm; iqm];  d.base = struct('we', 1462, 'wm_rpm', 3490);
if doPlot
    ph = linspace(0, pi/2, 100);
    plot(-Imax*cos(ph), Imax*sin(ph), 'w', 'LineWidth', 1.8, 'DisplayName', 'current limit I_{max}'); hold on
    for wm = [250 365.6 500 628]              % mechanical speeds, rad/s
        we = M.p*wm;  r = Vmax/we;
        plot(-M.lambda_m/M.Ld + r/M.Ld*cos(ang), r/M.Lq*sin(ang), 'LineWidth', 1.2, 'DisplayName', sprintf('voltage limit at %.0f rad/s (%.0f rpm)', wm, wm*30/pi));
    end
    plot(idm, iqm, 'r', 'LineWidth', 2, 'DisplayName', 'MTPA locus');
    plot(idm(end), iqm(end), 'ro', 'MarkerFaceColor', 'r', 'DisplayName', 'MTPA at I_{max} (base speed 365.6 rad/s)');
    hold off; grid on; axis equal; xlim([-130 10]); ylim([0 130]);
    xlabel('i_d (A)'); ylabel('i_q (A)');
    title('Operating region: inside the current circle and inside the voltage ellipse (shrinks as 1/\omega_e)');
    legend('Location','southwest');
end
end

function d = currentStep(doPlot)
P = pmsm_default_params();  ac = 2*pi*1000;
mk = @(extra) pmsm_run('Mode',struct('CUR_REF_MODE',4,'PLANT_MECH',1),'Param',extra,'StopTime',0.004);
o5 = mk(struct('Ctl',struct('test_iq1',10,'test_t',1e-3)));
o10 = mk(struct('Ctl',struct('test_iq1',10,'test_t',1e-3,'Kpd',ac*P.Plant.Ld,'Kpq',ac*P.Plant.Lq,'Ki',ac*P.Plant.R)));
a = sig(o5,'plant_dbg');  b = sig(o10,'plant_dbg');
d = struct('t_ms', (a.iq.Time-1e-3)*1e3, 'iq500', a.iq.Data, 'iq1000', b.iq.Data);
if doPlot
    plot(d.t_ms, d.iq500, 'LineWidth', 1.6); hold on; plot(d.t_ms, d.iq1000, 'LineWidth', 1.6); yline(10,'k:');
    hold off; grid on; xlim([-0.5 3]); xlabel('time after the step (ms)'); ylabel('i_q (A)');
    legend(sprintf('500 Hz loop (phase margin ~63°, overshoot %.1f%%)', (max(d.iq500)-10)*10), sprintf('1 kHz loop (phase margin ~36°, overshoot %.0f%%)', (max(d.iq1000)-10)*10), 'command', 'Location','southeast');
    title('10 A current step, locked rotor: the 1.5 T_s delay limits the bandwidth');
end
end

function d = angleError(doPlot)
D = deg2rad(10);
o = pmsm_run('Mode',struct('CUR_REF_MODE',4),'Param',struct('Ctl',struct('test_t',0,'test_iq1',30,'theta_off_est',D)),'StopTime',0.06);
p = sig(o,'plant_dbg');  c = sig(o,'ctl_dbg');
d = struct('t_ms', p.id.Time*1e3, 'id_true', p.id.Data, 'iq_true', p.iq.Data, 'tc_ms', c.id_meas.Time*1e3, 'id_meas', c.id_meas.Data, 'iq_meas', c.iq_meas.Data);
if doPlot
    tl = tiledlayout(2,1,'TileSpacing','compact');
    nexttile; plot(d.t_ms, d.id_true, 'LineWidth', 1.6); hold on; plot(d.tc_ms, d.id_meas, 'LineWidth', 1.6); hold off; grid on; ylabel('i_d (A)'); legend('true','controller (rotated by -10°)','Location','best');
    nexttile; plot(d.t_ms, d.iq_true, 'LineWidth', 1.6); hold on; plot(d.tc_ms, d.iq_meas, 'LineWidth', 1.6); hold off; grid on; ylabel('i_q (A)'); xlabel('time (ms)');
    title(tl, 'A 10° angle error: the controller regulates id = 0, the motor sees id = -iq sin(\Delta)');
end
end

function d = delayComp(doPlot)
mk = @(kd) pmsm_run('Mode',struct('CUR_REF_MODE',4,'PLANT_MECH',1),'Param',struct('Ctl',struct('test_t',0,'test_iq1',30,'k_delay',kd),'Plant',struct('w_forced',400)),'StopTime',0.04);
a = sig(mk(1.5),'plant_dbg');  b = sig(mk(0),'plant_dbg');
d = struct('t_ms', a.id.Time*1e3, 'id_with', a.id.Data, 'iq_with', a.iq.Data, 'id_without', b.id.Data, 'iq_without', b.iq.Data);
if doPlot
    tl = tiledlayout(2,1,'TileSpacing','compact');
    nexttile; plot(d.t_ms, d.id_with, 'LineWidth', 1.6); hold on; plot(d.t_ms, d.id_without, 'LineWidth', 1.6); hold off; grid on; ylabel('true i_d (A)'); legend('with 1.5 \omega_e T_s advance','without','Location','best');
    nexttile; plot(d.t_ms, d.iq_with, 'LineWidth', 1.6); hold on; plot(d.t_ms, d.iq_without, 'LineWidth', 1.6); yline(30,'k:'); hold off; grid on; ylabel('true i_q (A)'); xlabel('time (ms)');
    title(tl, 'Rotor at 400 rad/s (\omega_e = 1600 rad/s): 13.8° of rotation during the 1.5 T_s delay');
end
end

function d = speedStep(doPlot)
o = pmsm_run('StopTime',1.0);
p = sig(o,'plant_dbg');  c = sig(o,'ctl_dbg');
d = struct('t', p.wm.Time, 'wm', p.wm.Data, 'iq', p.iq.Data, 'tc', c.vd_lim.Time, 'vmag', hypot(c.vd_lim.Data, c.vq_lim.Data), 'wm_hat', c.wm_hat.Data);
if doPlot
    tl = tiledlayout(3,1,'TileSpacing','compact');
    nexttile; plot(d.t, d.wm, 'LineWidth', 1.6); hold on; plot(d.tc, d.wm_hat, '--'); yline(200,'k:'); hold off; grid on; ylabel('\omega_m (rad/s)'); legend('true','PLL estimate','Location','southeast');
    nexttile; plot(d.t, d.iq, 'LineWidth', 1.6); yline(100,'r:'); grid on; ylabel('i_q (A)');
    nexttile; plot(d.tc, d.vmag, 'LineWidth', 1.6); yline(260/sqrt(3),'r:'); grid on; ylabel('|v| (V)'); xlabel('time (s)');
    title(tl, 'Speed step at 10 ms (current limited), 10 N·m load at 0.5 s');
end
end

function d = fieldWeakening(doPlot)
scn = struct('wm1',1000,'wm_t',0.01,'TL_t',0.0,'TL1',5);
a = pmsm_run('Mode',struct('CUR_REF_MODE',0),'Param',struct('Scn',scn),'StopTime',1.0);
b = pmsm_run('Mode',struct('CUR_REF_MODE',2),'Param',struct('Scn',scn),'StopTime',1.0);
pa = sig(a,'plant_dbg'); pb = sig(b,'plant_dbg'); cb = sig(b,'ctl_dbg'); ca = sig(a,'ctl_dbg');
d = struct('t', pa.wm.Time, 'wm_noFW', pa.wm.Data, 'wm_FW', pb.wm.Data, 'tc', cb.id_ref.Time, 'idref_noFW', ca.id_ref.Data, 'idref_FW', cb.id_ref.Data, ...
    'vmag_FW', hypot(cb.vd_lim.Data, cb.vq_lim.Data));
if doPlot
    tl = tiledlayout(3,1,'TileSpacing','compact');
    nexttile; plot(d.t, d.wm_noFW, 'LineWidth', 1.6); hold on; plot(d.t, d.wm_FW, 'LineWidth', 1.6); yline(1000,'k:'); hold off; grid on; ylabel('\omega_m (rad/s)'); legend('id* = 0 (no field weakening)','MTPA + field weakening B','Location','southeast');
    nexttile; plot(d.tc, d.idref_noFW, 'LineWidth', 1.6); hold on; plot(d.tc, d.idref_FW, 'LineWidth', 1.6); hold off; grid on; ylabel('i_d^* (A)');
    nexttile; plot(d.tc, d.vmag_FW, 'LineWidth', 1.6); yline(260/sqrt(3),'r:'); grid on; ylabel('|v| (V)'); xlabel('time (s)');
    title(tl, 'Command 1000 rad/s with 5 N·m load: the voltage limit caps the speed unless i_d goes negative');
end
end

function d = inverterLevels(doPlot)
% rotor forced to 300 rad/s, 30 A: average model vs switching model
mk = @(inv) pmsm_run('Mode',struct('INV_MODEL',inv,'CUR_REF_MODE',4,'PLANT_MECH',1), ...
    'Param',struct('Ctl',struct('test_t',0,'test_iq1',30),'Plant',struct('w_forced',300)),'StopTime',0.01);
a = sig(mk(0),'plant_dbg');  b = sig(mk(2),'plant_dbg');
d = struct('t0', a.id.Time, 'va0', rowsN3(a.v_abc), 'ia0', rowsN3(a.i_abc), 't2', b.id.Time, 'va2', rowsN3(b.v_abc), 'ia2', rowsN3(b.i_abc), ...
    'pole2', rowsN3(b.inv.vpole));
if doPlot
    w = [0.0090 0.0094];
    tl = tiledlayout(2,1,'TileSpacing','compact');
    nexttile; plot(d.t2*1e3, d.pole2(:,1), 'Color', [0.7 0.7 0.7]); hold on; plot(d.t2*1e3, d.va2(:,1), 'LineWidth', 1.2); plot(d.t0*1e3, d.va0(:,1), 'LineWidth', 2); hold off; grid on;
    xlim(w*1e3); ylabel('phase a voltage (V)'); legend('Level 2 pole voltage (0 or Vdc)','Level 2 phase voltage (steps of Vdc/3)','Level 0 average','Location','eastoutside');
    nexttile; plot(d.t2*1e3, d.ia2(:,1), 'LineWidth', 1.2); hold on; plot(d.t0*1e3, d.ia0(:,1), 'LineWidth', 2); hold off; grid on; xlim(w*1e3);
    ylabel('phase a current (A)'); xlabel('time (ms)'); legend('Level 2 (switching)','Level 0 (average)','Location','eastoutside');
    title(tl, 'Same controller, two inverter models: only Level 2 shows PWM pulses and current ripple');
end
end

function d = sampling(doPlot)
o = pmsm_run('Mode',struct('INV_MODEL',2,'CUR_REF_MODE',4,'PLANT_MECH',1), ...
    'Param',struct('Ctl',struct('test_t',0,'test_iq1',30),'Plant',struct('w_forced',300)),'StopTime',0.01);
p = sig(o,'plant_dbg');  i = rowsN3(p.i_abc);  t = p.id.Time;  n = 200;
ref = movmean(i, n, 1);
k0 = floor(numel(t)/n) - 5;  rng_ = (k0*n+1):((k0+3)*n+1);                        % three PWM periods near the end
d = struct('t_us', (t(rng_) - t(rng_(1)))*1e6, 'i', i(rng_,2), 'avg', ref(rng_,2), 'n', n);
if doPlot
    plot(d.t_us, d.i, 'LineWidth', 1.4); hold on; plot(d.t_us, d.avg, 'k--', 'LineWidth', 1.2);
    pk = 1:n:numel(d.t_us);  va = pk(1:end-1) + n/2;  qu = pk(1:end-1) + n/4;
    plot(d.t_us(pk), d.i(pk), 'go', 'MarkerFaceColor', 'g'); plot(d.t_us(va), d.i(va), 'ms', 'MarkerFaceColor', 'm'); plot(d.t_us(qu), d.i(qu), 'r^', 'MarkerFaceColor', 'r');
    hold off; grid on; xlabel('time (µs)'); ylabel('phase b current (A)');
    legend('current','average over one PWM period','sample at carrier peak','sample at carrier valley','sample a quarter period off-centre','Location','eastoutside');
    title('PWM-synchronous sampling reads the average; an arbitrary instant reads the ripple');
end
end
