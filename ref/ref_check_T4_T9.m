%REF_CHECK_T4_T9 Compare the MATLAB reference simulation with the guide's Section 19 numbers.
%   Run from anywhere; adds the scripts folder to the path.
here = fileparts(mfilename('fullpath'));
addpath(fullfile(here,'..','scripts'));
P = pmsm_default_params();

%% T4: open-loop locked rotor, vq = 1 V  (analytic, no controller) -- done in closed form here
tau = P.Plant.Lq/P.Plant.R;  fprintf('T4  tau = Lq/R = %.1f ms, final iq = %.1f A\n', tau*1e3, 1/P.Plant.R);

%% T5: current step, locked rotor, 500 Hz loop
for iqstep = [10 50]
    scn = struct('Tstop',0.02,'mode',"current",'mech',"forced",'w_forced',0, ...
        'iq_ref',@(t) iqstep*(t>=1e-3));
    o = pmsm_ref_sim(P, scn);
    t = o.tp - 1e-3;  y = o.iq;
    i0 = find(abs(y) > 0.001*iqstep & t>=0, 1);
    t10 = t(find(y >= 0.1*iqstep & t>=0, 1));  t90 = t(find(y >= 0.9*iqstep & t>=0, 1));
    os = (max(y) - iqstep)/iqstep*100;
    tset = t(find(abs(y - iqstep) > 0.01*iqstep & t>=0, 1, 'last'));
    fprintf('T5  step %2d A: start %.2f ms, rise10-90 %.2f ms, overshoot %.2f %%, +-1%% by %.2f ms, iq(20ms)=%.2f A\n', ...
        iqstep, t(i0)*1e3, (t90-t10)*1e3, os, tset*1e3, y(end));
end

%% T7: speed step and load
scn = struct('Tstop',1.0,'mode',"speed",'mech',"free", ...
    'wm_ref',@(t) 200*(t>=0.01),'TL',@(t) 10*(t>=0.5));
o = pmsm_ref_sim(P, scn);
y = o.wm;  t = o.tp;
t10 = t(find(y>=20,1));  t90 = t(find(y>=180,1));
mask = t<0.5;
fprintf('T7  rise10-90 %.1f ms, peak speed %.1f rad/s (%.1f %%), iq peak %.1f A, |v| peak %.1f V\n', ...
    (t90-t10)*1e3, max(y(mask)), (max(y(mask))-200)/2, max(o.iq), max(o.vmag));
dip = 200 - min(y(t>0.5));
fprintf('T7  speed dip after load step %.1f rad/s, final speed %.2f rad/s, final iq %.2f A\n', dip, y(end), o.iq(end));

%% T8: angle error 10 deg, iq*=30 A, read at 60 ms (locked vs free rotor)
for mech = ["forced" "free"]
    scn = struct('Tstop',0.06,'mode',"current",'mech',mech,'w_forced',0, ...
        'iq_ref',@(t) 30,'theta_off_est',deg2rad(10));
    o = pmsm_ref_sim(P, scn);
    D = deg2rad(10);
    idm = o.id_meas(end); iqm = o.iq_meas(end);
    fprintf('T8  %-6s: id_meas %.2f iq_meas %.2f -> id_true %.2f iq_true %.2f (sim true %.2f %.2f)\n', mech, idm, iqm, ...
        idm*cos(D)-iqm*sin(D), idm*sin(D)+iqm*cos(D), o.id(end), o.iq(end));
end

%% T9: delay compensation at 400 rad/s forced
for kd = [1.5 0]
    scn = struct('Tstop',0.04,'mode',"current",'mech',"forced",'w_forced',400, ...
        'iq_ref',@(t) 30,'k_delay',kd);
    o = pmsm_ref_sim(P, scn);
    fprintf('T9  k_delay=%.1f: true id %.2f A, iq %.2f A at 40 ms\n', kd, o.id(end), o.iq(end));
end
