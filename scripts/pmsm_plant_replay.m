function res = pmsm_plant_replay(opts)
%PMSM_PLANT_REPLAY Replay logged closed-loop inputs through the standalone plant wrapper.
%   res = pmsm_plant_replay('Mode',struct('PLANT_FORM',1), 'StopTime',0.1, 'SIL',true)
%
%   1. Runs PMSM_FOC_Top once (normal mode) and logs the plant inputs duty_abc, Vdc, TL.
%   2. Simulates PMSM_PlantWrapper standalone with those inputs, in normal mode and again in
%      the requested mode (default software-in-the-loop, i.e. the generated C code).
%   3. Returns the largest differences of the plant outputs.
%
%   This is the open-loop equivalence test for the plant code (a plant block in SIL inside the
%   closed loop is conservatively treated as direct feedthrough, which creates an algebraic loop).
arguments
    opts.Mode (1,1) struct = struct('PLANT_FORM',1)
    opts.Param (1,1) struct = struct()
    opts.StopTime (1,1) double = 0.1
    opts.SIL (1,1) logical = true
end
wrapper = 'PMSM_PlantWrapper';

% 1) closed-loop run for realistic plant inputs
o = pmsm_run('Mode',opts.Mode,'Param',opts.Param,'StopTime',opts.StopTime);
duty = firstSignal(o.logsout, 'duty_abc');  vdc = firstSignal(o.logsout, 'Vdc');  tl = firstSignal(o.logsout, 'TL');
if size(duty.Data,1) ~= numel(duty.Time) || ndims(duty.Data) > 2
    dutyData = reshape(duty.Data, 3, []).';
else
    dutyData = duty.Data;
end
ds = Simulink.SimulationData.Dataset;          % data keep the model's float class (single or double)
ds = ds.addElement(setinterp(timeseries(dutyData,     duty.Time)), 'duty_abc');
ds = ds.addElement(setinterp(timeseries(vdc.Data(:),  vdc.Time)),  'Vdc');
ds = ds.addElement(setinterp(timeseries(tl.Data(:),   tl.Time)),   'TL');

% 2) standalone plant, normal and SIL
load_system(wrapper);
base = Simulink.SimulationInput(wrapper);
base = base.setModelParameter('StopTime', num2str(opts.StopTime,'%.10g'), 'LoadExternalInput','on', 'ExternalInput','ds', ...
    'SaveOutput','on', 'OutputSaveName','yout', 'SaveFormat','Dataset', 'SolverMode','SingleTasking');
base = base.setVariable('ds', ds);
for f = fieldnames(opts.Mode).'
    base = base.setVariable(f{1}, opts.Mode.(f{1}));
end
base = base.setVariable('Tp', 5e-6);
refRun = sim(base);
if opts.SIL
    silIn = base.setModelParameter('SimulationMode','software-in-the-loop (sil)');
    txt = evalc('tstRun = sim(silIn);'); %#ok<NASGU>
else
    tstRun = refRun;
end

% 3) compare every output
res = struct('Name',{},'MaxAbsDiff',{},'MaxAbs',{});
yr = refRun.yout; yt = tstRun.yout;
for k = 1:yr.numElements
    a = yr{k}.Values;  b = yt{k}.Values;
    if isstruct(a)
        names = fieldnames(a);
        for n = 1:numel(names)
            if isa(a.(names{n}),'timeseries') && ~isstruct(a.(names{n}))
                res(end+1) = cmp(['dbg.' names{n}], a.(names{n}), b.(names{n})); %#ok<AGROW>
            end
        end
    else
        res(end+1) = cmp(sprintf('out%d',k), a, b); %#ok<AGROW>
    end
end
end

function v = firstSignal(logs, name)
% logsout.get returns a Dataset when several lines carry the same name; take the first one.
el = logs.get(name);
if isa(el, 'Simulink.SimulationData.Dataset'), el = el{1}; end
v = el.Values;
end

function t = setinterp(t)
t.DataInfo.Interpolation = tsdata.interpolation('zoh');
end

function r = cmp(name, a, b)
da = double(a.Data); db = double(b.Data);
r = struct('Name',name,'MaxAbsDiff',max(abs(da(:)-db(:))),'MaxAbs',max(abs(da(:))));
end
