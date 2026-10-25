function out = pmsm_ref_sim(P, scn)
%PMSM_REF_SIM Independent MATLAB reference of the guide's closed loop (Level 0 inverter).
%   out = pmsm_ref_sim(P, scn) replicates the numerical cross-check the design guide
%   describes: average inverter with a one-step delay, fourth-order Runge-Kutta
%   plant at Tp, controller at Ts. It uses no Simulink, so it serves as a golden
%   reference for the Simulink models and for the tests T4 to T9.
%
%   P    parameter struct from pmsm_default_params
%   scn  scenario struct (all fields optional):
%        Tstop        stop time, s                          (0.1)
%        mode         "speed" | "current"                   ("speed")
%        mech         "free" | "forced"                     ("free")
%        w_forced     forced mechanical speed, rad/s        (0)
%        wm_ref       @(t) speed command, rad/s             (0)
%        id_ref,iq_ref @(t) current commands in current mode (0)
%        TL           @(t) load torque, N*m                 (0)
%        Vdc          bus voltage, V                        (P.Sup.Vdc)
%        id0, iq0, wm0  initial state                       (0)
%        theta_off_est controller angle offset, rad         (P.Ctl.theta_off_est)
%        k_delay      angle-advance factor (1.5, 0 = off)   (P.Ctl.k_delay)
%
%   out has per-Tp plant logs (tp, id, iq, wm, Te) and per-Ts controller logs
%   (ts, id_meas, iq_meas, id_ref, iq_ref, vd_cmd, vq_cmd, vmag, id_true, iq_true).
arguments
    P (1,1) struct
    scn (1,1) struct = struct()
end
def = struct('Tstop',0.1,'mode',"speed",'mech',"free",'w_forced',0, ...
    'wm_ref',@(t) 0,'id_ref',@(t) 0,'iq_ref',@(t) 0,'TL',@(t) 0, ...
    'Vdc',P.Sup.Vdc,'id0',0,'iq0',0,'wm0',0, ...
    'theta_off_est',P.Ctl.theta_off_est,'k_delay',P.Ctl.k_delay);
f = fieldnames(def);
for n = 1:numel(f)
    if ~isfield(scn,f{n}), scn.(f{n}) = def.(f{n}); end
end

M = P.Plant;  C = P.Ctl;  Ts = P.Tim.Ts;  Tp = P.Tim.Tp;
nsub = round(Ts/Tp);  Nw = P.Tim.Nw;  Tw = P.Tim.Tw;
N = round(scn.Tstop/Ts);
forced = scn.mech == "forced";
s3 = sqrt(3);

x = [scn.id0; scn.iq0; scn.wm0; 0];            % [id; iq; wm; thm]
if forced, x(3) = scn.w_forced; end
dutyApplied = [0.5; 0.5; 0.5];                 % initial duty, zero voltage
Id_int = 0;  Iq_int = 0;  Iw = 0;
id_ref = 0;  iq_ref = 0;

% logs
tp  = zeros(N*nsub+1,1);  lid = tp;  liq = tp;  lwm = tp;  lTe = tp;
ts  = zeros(N,1);  idm = ts;  iqm = ts;  idr = ts;  iqr = ts;
vdc_ = ts; vqc_ = ts; vmag = ts; idt = ts; iqt = ts; wmt = ts; Tet = ts;
duty_log = zeros(N,3);

ip = 0;
for k = 0:N-1
    t = k*Ts;
    % ---- log fine plant data at the step start
    % ---- sample (ideal sensors, at k*Ts)
    the  = M.p*x(4) + M.theta_off_true;
    ce = cos(the); se = sin(the);
    ial = x(1)*ce - x(2)*se;   ibe = x(1)*se + x(2)*ce;       % true alpha-beta current
    ia = ial; ib = -0.5*ial + (s3/2)*ibe; ic = -0.5*ial - (s3/2)*ibe;
    th_hat = mod(M.p*x(4) + scn.theta_off_est, 2*pi);
    wm_hat = x(3);   we_hat = M.p*wm_hat;                     % exact speed (guide's check)

    % ---- controller (steps 3 to 11 of Section 16.2)
    ialm = (2/3)*(ia - 0.5*ib - 0.5*ic);  ibem = (ib - ic)/s3;
    cA = cos(th_hat); sA = sin(th_hat);
    id_m =  ialm*cA + ibem*sA;
    iq_m = -ialm*sA + ibem*cA;

    if scn.mode == "speed"
        if mod(k,Nw) == 0
            e   = scn.wm_ref(t) - wm_hat;
            Te_u = C.Kpw*e + Iw;
            Te_r = min(max(Te_u, -C.Te_max), C.Te_max);
            if ~(Te_r ~= Te_u && e*(Te_u - Te_r) > 0), Iw = Iw + C.Kiw*Tw*e; end
            id_ref = 0;
            iq_ref = Te_r/C.Kt;
            iqlim  = sqrt(max(C.Imax^2 - id_ref^2, 0));
            iq_ref = min(max(iq_ref, -iqlim), iqlim);
        end
    else
        id_ref = scn.id_ref(t);  iq_ref = scn.iq_ref(t);
    end

    ed = id_ref - id_m;  eq = iq_ref - iq_m;
    vd_cmd = C.Kpd*ed + Id_int - we_hat*C.Lq*iq_m;
    vq_cmd = C.Kpq*eq + Iq_int + we_hat*(C.Ld*id_m + C.lambda_m);
    Vlim   = C.kv*scn.Vdc/s3;
    vd_lim = min(max(vd_cmd, -Vlim), Vlim);
    vq_max = sqrt(max(Vlim^2 - vd_lim^2, 0));
    vq_lim = min(max(vq_cmd, -vq_max), vq_max);
    if ~(vd_lim ~= vd_cmd && ed*(vd_cmd - vd_lim) > 0), Id_int = Id_int + C.Ki*Ts*ed; end
    if ~(vq_lim ~= vq_cmd && eq*(vq_cmd - vq_lim) > 0), Iq_int = Iq_int + C.Ki*Ts*eq; end

    th_cmd = th_hat + scn.k_delay*we_hat*Ts;
    cc = cos(th_cmd); sc = sin(th_cmd);
    va_ = vd_lim*cc - vq_lim*sc;  vb_ = vd_lim*sc + vq_lim*cc;       % valpha, vbeta
    vabc = [va_; -0.5*va_ + (s3/2)*vb_; -0.5*va_ - (s3/2)*vb_];
    vcm  = -0.5*(max(vabc) + min(vabc));
    dutyNew = min(max(0.5 + (vabc + vcm)/scn.Vdc, 0), 1);

    % ---- log controller step
    ts(k+1) = t;  idm(k+1) = id_m;  iqm(k+1) = iq_m;  idr(k+1) = id_ref;  iqr(k+1) = iq_ref;
    vdc_(k+1) = vd_cmd;  vqc_(k+1) = vq_cmd;  vmag(k+1) = hypot(vd_lim, vq_lim);
    idt(k+1) = x(1);  iqt(k+1) = x(2);  wmt(k+1) = x(3);
    Tet(k+1) = 1.5*M.p*(M.lambda_m*x(2) + (M.Ld - M.Lq)*x(1)*x(2));
    duty_log(k+1,:) = dutyNew.';

    % ---- plant: integrate over [k*Ts, (k+1)*Ts) with the delayed (held) duty
    d  = dutyApplied;
    vv = scn.Vdc*(d - mean(d));
    val = (2/3)*(vv(1) - 0.5*vv(2) - 0.5*vv(3));  vbe = (vv(2) - vv(3))/s3;
    for j = 1:nsub
        ip = ip + 1;
        tp(ip) = t + (j-1)*Tp;  lid(ip) = x(1);  liq(ip) = x(2);  lwm(ip) = x(3);
        lTe(ip) = 1.5*M.p*(M.lambda_m*x(2) + (M.Ld - M.Lq)*x(1)*x(2));
        TLt = scn.TL(tp(ip));
        k1 = dq(x,            val, vbe, TLt);
        k2 = dq(x + 0.5*Tp*k1, val, vbe, TLt);
        k3 = dq(x + 0.5*Tp*k2, val, vbe, TLt);
        k4 = dq(x + Tp*k3,     val, vbe, TLt);
        x  = x + (Tp/6)*(k1 + 2*k2 + 2*k3 + k4);
        if forced, x(3) = scn.w_forced; end
    end
    dutyApplied = dutyNew;
end
ip = ip + 1;
tp(ip) = N*Ts;  lid(ip) = x(1);  liq(ip) = x(2);  lwm(ip) = x(3);
lTe(ip) = 1.5*M.p*(M.lambda_m*x(2) + (M.Ld - M.Lq)*x(1)*x(2));

out.tp = tp(1:ip);  out.id = lid(1:ip);  out.iq = liq(1:ip);  out.wm = lwm(1:ip);  out.Te = lTe(1:ip);
out.ts = ts;  out.id_meas = idm;  out.iq_meas = iqm;  out.id_ref = idr;  out.iq_ref = iqr;
out.vd_cmd = vdc_;  out.vq_cmd = vqc_;  out.vmag = vmag;
out.id_true = idt;  out.iq_true = iqt;  out.wm_ts = wmt;  out.Te_ts = Tet;  out.duty = duty_log;
out.xend = x;

    function dx = dq(xx, valpha, vbeta, TL)
        the_ = M.p*xx(4) + M.theta_off_true;
        c_ = cos(the_);  s_ = sin(the_);
        vd =  valpha*c_ + vbeta*s_;
        vq = -valpha*s_ + vbeta*c_;
        we = M.p*xx(3);
        Te = 1.5*M.p*(M.lambda_m*xx(2) + (M.Ld - M.Lq)*xx(1)*xx(2));
        if forced, dw = 0; else, dw = (Te - TL - M.B*xx(3) - M.Tc*tanh(xx(3)/M.w0))/M.J; end
        dx = [ (vd - M.R*xx(1) + we*M.Lq*xx(2))/M.Ld;
               (vq - M.R*xx(2) - we*(M.Ld*xx(1) + M.lambda_m))/M.Lq;
               dw;
               xx(3) ];
    end
end
