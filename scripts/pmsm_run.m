function [out, in] = pmsm_run(opts)
%PMSM_RUN Simulate PMSM_FOC_Top with scenario overrides, without touching the model.
%   [out, in] = pmsm_run('Mode',struct('INV_MODEL',2), 'Param',struct('Ctl',struct('theta_off_est',0.17)), ...)
%
%   Name-value options
%     'Model'     top model name                          ('PMSM_FOC_Top')
%     'StopTime'  stop time in s                          (model value)
%     'Mode'      struct of variant selectors / hooks, e.g. struct('PLANT_MECH',1,'CUR_REF_MODE',4)
%     'Param'     struct of struct-parameter field overrides, e.g.
%                 struct('Ctl',struct('k_delay',0),'Scn',struct('wm1',300))
%     'Tp'        plant step in s. Default follows INV_MODEL: 0.5 us for 2, else 5 us.
%     'BlockParam' cell {blockPath, param, value, ...}, e.g.
%                 {'PMSM_FOC_Top/Controller','SimulationMode','Software-in-the-loop (SIL)'}
%
%   Overrides are applied with Simulink.SimulationInput, so the dictionary and the model files
%   stay unchanged. out is a Simulink.SimulationOutput; use out.logsout.
arguments
    opts.Model (1,1) string = "PMSM_FOC_Top"
    opts.StopTime (1,1) double = NaN
    opts.Mode (1,1) struct = struct()
    opts.Param (1,1) struct = struct()
    opts.Tp (1,1) double = NaN
    opts.BlockParam (1,:) cell = {}
end
mdl = char(opts.Model);
load_system(mdl);
in = Simulink.SimulationInput(mdl);

% variant selectors and hooks
modes = opts.Mode;
for f = fieldnames(modes).'
    in = in.setVariable(f{1}, modes.(f{1}));
end

% struct-parameter field overrides: copy the dictionary Simulink.Parameter, edit fields, set it back
ddName = get_param(mdl,'DataDictionary');
dd = Simulink.data.dictionary.open(ddName);
sec = getSection(dd,'Design Data');
floatType = getValue(find(sec,'Name','fp_t')).BaseType;      % overrides are rounded to the run-time type
for g = fieldnames(opts.Param).'
    e = find(sec,'Name',g{1});
    prm = getValue(e);
    fields = opts.Param.(g{1});
    for f = fieldnames(fields).'
        if ~isfield(prm.Value, f{1})
            error('pmsm_run:badField','%s has no field %s', g{1}, f{1});
        end
        prm.Value.(f{1}) = double(cast(reshape(fields.(f{1}), size(prm.Value.(f{1}))), floatType));
    end
    in = in.setVariable(g{1}, prm);
end
close(dd);

% plant step follows the inverter level unless given
Tp = opts.Tp;
if isnan(Tp)
    if isfield(modes,'INV_MODEL') && modes.INV_MODEL == 2, Tp = 0.5e-6; else, Tp = 5e-6; end
end
in = in.setVariable('Tp', Tp);
if ~isnan(opts.StopTime), in = in.setModelParameter('StopTime', num2str(opts.StopTime,'%.10g')); end
% block parameter overrides given as {blockPath, paramName, value, ...}, e.g. SIL on the Controller
for k = 1:3:numel(opts.BlockParam)
    in = in.setBlockParameter(opts.BlockParam{k}, opts.BlockParam{k+1}, opts.BlockParam{k+2});
end

out = sim(in);
end
