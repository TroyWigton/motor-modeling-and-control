function pmsm_annotate_models()
%PMSM_ANNOTATE_MODELS Colour-code the blocks by reference frame and add the governing equations.
%   Idempotent: re-running replaces the annotations it created (tagged 'pmsm_doc'). Presentation
%   only, no dynamics change. Colour code (also shown as a legend in each model):
%       blue   abc   three-wire quantities (wires, duty cycles)
%       green  alpha-beta stationary frame
%       orange dq    rotor frame
%       yellow angle and speed estimation
%       red    limits and anti-windup
%       grey   sensors
warning('off','Simulink:Commands:SetParamLinkChangeWarn');
C.abc  = '[0.80,0.90,1.00]';   C.ab  = '[0.82,0.95,0.82]';   C.dq  = '[1.00,0.88,0.70]';
C.ang  = '[1.00,0.97,0.68]';   C.lim = '[1.00,0.84,0.84]';   C.sen = '[0.90,0.90,0.90]';
legend = ['Colour code:  blue = abc (wires, duty cycles)   |   green = ' char(945) char(946) ' (stationary frame)   |   orange = dq (rotor frame)   |   ' ...
          'yellow = angle / speed   |   red = limits, anti-windup   |   grey = sensors'];

%% Library blocks: colour and equation notes
L = 'PMSM_FOC_Lib';  load_system(L);  set_param(L,'Lock','off');
col(L,'Clarke',C.ab);  col(L,'InvClarke',C.abc);  col(L,'Park',C.dq);  col(L,'InvPark',C.ab);
col(L,'CondIntegrator',C.lim);  col(L,'CurrentLimit',C.lim);  col(L,'OneStepDelay',C.abc);
note([L '/Clarke'],     ['Clarke transform, amplitude-invariant (Guide 3.3):' newline ...
    'i' char(945) ' = 2/3 (ia - 0.5 ib - 0.5 ic)' newline 'i' char(946) ' = (ib - ic)/' char(8730) '3     (zero-sequence i0 = 0 for a three-wire star)']);
note([L '/InvClarke'],  ['Inverse Clarke (Guide 3.4):' newline 'ia = i' char(945) ',   ib = -0.5 i' char(945) ' + ' char(8730) '3/2 i' char(946) ',   ic = -0.5 i' char(945) ' - ' char(8730) '3/2 i' char(946)]);
note([L '/Park'],       ['Park transform (Guide 4.2), theta = rotor electrical angle:' newline 'd =  ' char(945) ' cos' char(952) ' + ' char(946) ' sin' char(952) newline 'q = -' char(945) ' sin' char(952) ' + ' char(946) ' cos' char(952) '     (sine and cosine are computed once and reused)']);
note([L '/InvPark'],    ['Inverse Park (Guide 4.3):' newline char(945) ' = d cos' char(952) ' - q sin' char(952) newline char(946) ' = d sin' char(952) ' + q cos' char(952)]);
note([L '/CondIntegrator'], ['Conditional integration (Guide 16.4):' newline 'I[k+1] = I[k] + K dt err   unless the limiter is active (u_lim ~= u_cmd)' newline 'AND the error pushes the output further into the limit  [err (u_cmd - u_lim) > 0]']);
note([L '/CurrentLimit'], ['Circular current limit (Guide 16.3):' newline 'iq_ref = clamp(iq_req, +-sqrt(Imax^2 - id_ref^2))']);
note([L '/OneStepDelay'], ['Computation and update delay (Guide 11.3, 15.3): the duty applied in step k was computed in step k-1.' newline 'Delay_Off exists for debugging only (INV_DELAY = 0).']);
save_system(L);

%% Controller
M = 'PMSM_Controller';  load_system(M);
col(M,'Clarke',C.ab);  col(M,'Park',C.dq);  col(M,'AngleSpeed',C.ang);  col(M,'SpeedLoop',C.dq);
col(M,'CurrentRefs',C.dq);  col(M,'CurrentRegulators',C.dq);  col(M,'VoltageLimit',C.lim);
col(M,'AngleAdvance',C.ang);  col(M,'InversePark',C.ab);  col(M,'Modulator',C.abc);
note(M, ['PMSM FOC controller (Guide Section 16). One step per Ts = 100 us, 1.5 Ts total delay.' newline ...
    '1 Clarke -> 2 Park (theta_hat) -> 3 speed loop + current references -> 4 current PI + decoupling -> 5 voltage limiter (d priority) ->' newline ...
    '6 inverse Park (theta_hat + 1.5 we Ts) -> 7 min-max modulator -> duty_abc.   Speed loop runs every Tw = 10 Ts (enabled subsystem).' newline legend]);
note([M '/AngleSpeed'], ['theta_meas_e = mod(p theta_m + offset, 2pi);  ' char(969) 'e from the PLL (Guide 16.7):' newline ...
    char(949) ' = wrap(theta_meas_e - th);  we += wn^2 Ts ' char(949) ';  th += (we + 2 ' char(950) ' wn ' char(949) ') Ts' newline 'ANGLE_SRC: 0 = encoder angle direct (default), 1 = PLL angle']);
note([M '/SpeedLoop'], ['Speed regulator every Tw (Guide 16.3), output in torque units:' newline 'Te_u = Kpw e + Iw,   Te* = clamp(Te_u, +-Te_lim),   Iw += Kiw Tw e  (conditional integration)']);
note([M '/CurrentRegulators'], ['PI regulators with decoupling (Guide 16.4):' newline 'vd* = Kpd ed + Id_int - ' char(969) 'e Lq iq' newline 'vq* = Kpq eq + Iq_int + ' char(969) 'e (Ld id + ' char(955) 'm)' newline 'Kpd = ' char(945) 'c Ld,  Kpq = ' char(945) 'c Lq,  Ki = ' char(945) 'c R   (Guide 17.1)']);
note([M '/VoltageLimit'], ['Voltage limiter, d priority (Guide 16.4):' newline 'Vlim = kv Vdc/' char(8730) '3;   vd_lim = clamp(vd*, +-Vlim);   vq_lim = clamp(vq*, +-sqrt(Vlim^2 - vd_lim^2))']);
note([M '/AngleAdvance'], ['Delay compensation (Guide 11.4): theta_cmd = theta_hat + 1.5 ' char(969) 'e Ts   (used by the inverse Park only)']);
note([M '/Modulator'], ['Min-max modulator = centred SVPWM (Guide 10.1):' newline 'v* = inverse Clarke(v' char(945) '*, v' char(946) '*);  vcm = -(max + min)/2;  d = clamp(0.5 + (v* + vcm)/Vdc, 0, 1)' newline 'linear up to |v*| = Vdc/' char(8730) '3  (15.5 % more than Vdc/2)']);
note([M '/CurrentRefs'], ['Current references, selected by CUR_REF_MODE:' newline '0 SPM (id* = 0, iq* = Te*/Kt)   1 MTPA table   2 MTPA + field weakening B (voltage feedback)' newline '3 field weakening table A (feasible region)   4 test stimulus (direct id*, iq* steps)']);
save_system(M);

%% Plant wrapper
W = 'PMSM_PlantWrapper';  load_system(W);
col(W,'Inverter',C.abc);  col(W,'ClarkeV',C.ab);  col(W,'Motor',C.dq);  col(W,'InvClarkeI',C.abc);  col(W,'Sensors',C.sen);
note(W, ['Plant wrapper (Guide Section 14): inverter -> Clarke -> motor (Park, dq model, inverse Park) -> inverse Clarke -> sensors.' newline ...
    'Uses the TRUE rotor angle; the controller never sees dq or alpha-beta signals from here (only duty cycles, sampled currents, angle).' newline legend]);
note([W '/Motor'], ['Variant PLANT_FORM:  0 = continuous states on ode4 (reference, double precision);  1 = discrete-time RK4/Euler step at Tp (code generation).' newline ...
    'Both implement Guide 6.2-6.4:  d(id)/dt = (vd - R id + ' char(969) 'e Lq iq)/Ld,   d(iq)/dt = (vq - R iq - ' char(969) 'e (Ld id + ' char(955) 'm))/Lq,   J d(' char(969) 'm)/dt = Te - TL - B ' char(969) 'm']);
note([W '/Inverter'], ['Variant INV_MODEL (Guide 15):  0 = ideal average model   1 = average with dead time and conduction drops   2 = carrier PWM with switch states.' newline ...
    'Every variant has the one-step delay and the same ports.  Phase voltage = pole voltage - star-point voltage (Guide 9.3).']);
note([W '/Sensors'], ['Current sensor and ADC, encoder (Guide 14.4). Defaults are ideal; effects are switched on through Sens.* and SENS_AAF / SENS_NOISE.' newline ...
    'i_meas = sat((1+eg)(i + eo) + n, +-Ifs) rounded to q = Ifs/2^(Nbit-1);  theta_meas = round(theta/(2pi/(4 PPR))) 2pi/(4 PPR) + theta_err']);
save_system(W);

%% Top
T = 'PMSM_FOC_Top';  load_system(T);
col(T,'Controller','[0.88,0.92,1.00]');  col(T,'PlantWrapper','[0.88,0.97,0.88]');
note(T, ['Closed-loop PMSM field-oriented control (design guide: PMSM_FOC_Design_Guide.md).' newline ...
    'Stimulus sources (speed command, load torque, DC bus) are parameterised by Scn.*; variants and test hooks by INV_MODEL, PLANT_FORM, CUR_REF_MODE, ...  (data/PMSM_FOC.sldd).' newline ...
    'Run scenarios without editing the model:  out = pmsm_run(''Mode'',struct(...),''Param'',struct(...)).   ' legend]);
save_system(T, 'SaveDirtyReferencedModels','on');
end

function col(sys, name, rgb)
set_param([sys '/' name], 'BackgroundColor', rgb);
end

function note(path, txt)
% Place an annotation above the contents of a system (path may be a model or a subsystem). Tagged for replacement.
old = find_system(path, 'SearchDepth', 1, 'FindAll', 'on', 'Type', 'annotation', 'Tag', 'pmsm_doc');
for k = 1:numel(old), delete(old(k)); end
kids = find_system(path, 'SearchDepth', 1, 'Type', 'block');
kids = kids(~strcmp(kids, path));
pos = zeros(numel(kids), 4);
for k = 1:numel(kids), pos(k,:) = get_param(kids{k}, 'Position'); end
if isempty(pos), x = 20; y = 20; else, x = min(pos(:,1)); y = min(pos(:,2)) - 110; end
a = Simulink.Annotation(path, txt);
a.Position = [x, y];  a.Tag = 'pmsm_doc';  a.FontSize = 11;
a.BackgroundColor = '[1.00,1.00,0.92]';  a.DropShadow = 'off';
end
