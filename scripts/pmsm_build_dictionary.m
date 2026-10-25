function ddFile = pmsm_build_dictionary(P, T, opts)
%PMSM_BUILD_DICTIONARY (Re)create data/PMSM_FOC.sldd from the parameter set.
%   ddFile = pmsm_build_dictionary() builds the dictionary with defaults.
%   ddFile = pmsm_build_dictionary(P, T) uses the given parameter struct (from
%   pmsm_default_params) and lookup tables (from pmsm_build_tables).
%
%   The dictionary holds
%     fp_t           alias type for every floating-point signal and parameter.
%                    'double' for simulation, 'single' for typical MCU code.
%     *_t            bus objects (parameter structs and debug buses)
%     Plant, Inv, Sens, Sup, Ctl   struct parameters (Simulink.Parameter, bus typed)
%     Ts, Tw, Tsw, Tp, Nw          timing
%     INV_MODEL, PLANT_FORM, ...   variant selectors (Section 15.2)
%     MTPA_*, FW_*                 lookup tables
%
%   Name-value options: 'FloatType' ('double' | 'single'), default 'double'.
%                       'Tunable'   true exports the parameter structs as tunable globals (codegen).
arguments
    P (1,1) struct = pmsm_default_params()
    T (1,1) struct = struct()
    opts.FloatType (1,1) string {mustBeMember(opts.FloatType,["double","single"])} = "double"
    opts.Tunable (1,1) logical = false
end
root   = fileparts(fileparts(mfilename('fullpath')));
ddFile = fullfile(root,'data','PMSM_FOC.sldd');
if isempty(fieldnames(T)), T = pmsm_build_tables(P); end

% Update in place when the dictionary exists (models stay attached), else create it.
if isfile(ddFile)
    dd = Simulink.data.dictionary.open(ddFile);
else
    dd = Simulink.data.dictionary.create(ddFile);
end
sec = getSection(dd,'Design Data');

% The continuous plant (PLANT_FORM = 0) needs double-precision states; single precision is only
% meaningful with the discrete-time plant, so select it.
if opts.FloatType == "single" && P.Mode.PLANT_FORM == 0
    P.Mode.PLANT_FORM = 1;
end

%% Float alias
fp = Simulink.AliasType;  fp.BaseType = char(opts.FloatType);  fp.HeaderFile = '';
putEntry(sec,'fp_t',fp);

%% Bus objects for the parameter structs
groups = {'Plant','PlantParams_t'; 'Inv','InvParams_t'; 'Sens','SensParams_t'; ...
          'Sup','SupParams_t';     'Ctl','CtlParams_t'; 'Scn','ScnParams_t'};
for g = 1:size(groups,1)
    S = P.(groups{g,1});
    putEntry(sec, groups{g,2}, structToBus(S));
    prm = Simulink.Parameter;
    prm.Value    = coerceStruct(S, opts.FloatType);
    prm.DataType = ['Bus: ' groups{g,2}];
    if opts.Tunable && ismember(groups{g,1}, {'Plant','Inv','Sens','Sup','Ctl'})
        prm.CoderInfo.StorageClass = 'ExportedGlobal';       % gains stay adjustable on the target
    end
    putEntry(sec, groups{g,1}, prm);
end

%% Debug buses
putEntry(sec,'InvDiag_t', makeBus({'vpole','duty_eff','gate_h'}, {3,3,3}));
putEntry(sec,'CtlDebug_t', makeBus({'id_meas','iq_meas','id_ref','iq_ref','vd_cmd','vq_cmd', ...
    'vd_lim','vq_lim','Te_ref','id_fw','theta_hat','wm_hat'}, num2cell(ones(1,12))));
pd = makeBus({'id','iq','theta_e','Te','wm','i_abc','v_abc','inv'}, {1,1,1,1,1,3,3,1});
pd.Elements(8).DataType = 'Bus: InvDiag_t';
putEntry(sec,'PlantDebug_t', pd);

%% Timing
addScalar(sec,'Ts',  P.Tim.Ts,  'double');
addScalar(sec,'Tsw', P.Tim.Tsw, 'double');
addScalar(sec,'Tw',  P.Tim.Tw,  'double');
addScalar(sec,'Tp',  P.Tim.Tp,  'double');
addScalar(sec,'Nw',  P.Tim.Nw,  'double');

%% Variant selectors and test hooks
for f = fieldnames(P.Mode).'
    addScalar(sec, f{1}, P.Mode.(f{1}), 'double');
end

%% Tables
for f = {'MTPA_Te_bp','MTPA_id','MTPA_iq','FW_Te_bp','FW_we_bp','FW_ID','FW_IQ'}
    prm = Simulink.Parameter;  prm.Value = double(cast(T.(f{1}), char(opts.FloatType)));  prm.DataType = 'fp_t';
    putEntry(sec, f{1}, prm);
end

saveChanges(dd);
close(dd);
end

function putEntry(sec, name, val)
e = find(sec,'Name',name);
if isempty(e), addEntry(sec, name, val); else, setValue(e, val); end
end

function addScalar(sec, name, val, dtype)
prm = Simulink.Parameter;  prm.Value = val;  prm.DataType = dtype;
putEntry(sec, name, prm);
end

function bus = structToBus(S)
names = fieldnames(S);
dims  = cellfun(@(n) numel(S.(n)), names, 'UniformOutput', false);
bus   = makeBus(names, dims);
end

function bus = makeBus(names, dims)
els = repmat(Simulink.BusElement, 1, numel(names));
for k = 1:numel(names)
    els(k) = Simulink.BusElement;
    els(k).Name       = names{k};
    els(k).DataType   = 'fp_t';
    els(k).Dimensions = dims{k};
end
bus = Simulink.Bus;
bus.Elements = els;
end

function S = coerceStruct(S, floatType)
% Vector fields as columns so that they match the bus element dimensions [n 1]. Values are
% rounded to the run-time float type up front so Simulink reports no precision loss.
for f = fieldnames(S).'
    if numel(S.(f{1})) > 1, S.(f{1}) = S.(f{1})(:); end
    S.(f{1}) = double(cast(S.(f{1}), char(floatType)));
end
end
