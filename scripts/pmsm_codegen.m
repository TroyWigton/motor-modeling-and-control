function r = pmsm_codegen(opts)
%PMSM_CODEGEN Build embedded C code for the controller and/or the discrete-time plant.
%   r = pmsm_codegen()                          controller and plant, single precision, with SIL checks
%   r = pmsm_codegen('Target',"controller")     controller only
%   r = pmsm_codegen('SIL',false)               generate and compile only
%   r = pmsm_codegen('Tunable',true)            parameter structs as tunable exported globals
%
%   What it does
%     1. Switches the data dictionary to the requested float type (fp_t). 'single' also selects
%        the discrete-time plant, because continuous-state plants need double precision.
%     2. Builds PMSM_Controller and/or PMSM_PlantWrapper with the ERT target (slbuild).
%     3. Software-in-the-loop checks:
%          controller: generated C inside the closed loop vs the Simulink model
%          plant:      logged closed-loop inputs replayed through the generated C (pmsm_plant_replay)
%     4. Restores the dictionary to double precision.
%
%   Output r has fields BuildFolder, Files (name, lines), SIL (max differences) per target.
%   Generated code goes to work/codegen, the report to <build folder>/html/index.html.
arguments
    opts.Target (1,1) string {mustBeMember(opts.Target,["controller","plant","both"])} = "both"
    opts.FloatType (1,1) string {mustBeMember(opts.FloatType,["single","double"])} = "single"
    opts.SIL (1,1) logical = true
    opts.Tunable (1,1) logical = false
    opts.StopTime (1,1) double = 0.1
end
root = fileparts(fileparts(mfilename('fullpath')));
pmsm_setup_toolchain();
Simulink.fileGenControl('set','CacheFolder',fullfile(root,'work','cache'), ...
    'CodeGenFolder',fullfile(root,'work','codegen'),'createDir',true);

restore = onCleanup(@() pmsm_build_dictionary('FloatType','double'));
pmsm_build_dictionary('FloatType', char(opts.FloatType), 'Tunable', opts.Tunable);
mode = struct('PLANT_FORM', 1);

targets = ["controller","plant"];
if opts.Target ~= "both", targets = opts.Target; end
models  = struct('controller','PMSM_Controller','plant','PMSM_PlantWrapper');
r = struct();
for t = targets
    mdl = models.(t);
    configureErt(mdl);
    load_system(mdl);
    evalc('slbuild(mdl);');                                  % build log is long; the report keeps it
    folder = fullfile(root,'work','codegen',[mdl '_ert_rtw']);
    files  = [dir(fullfile(folder,'*.c')); dir(fullfile(folder,'*.h'))];
    info   = arrayfun(@(f) struct('Name',f.name,'Lines',countLines(fullfile(f.folder,f.name))), files);
    r.(t).BuildFolder = folder;
    r.(t).Files = info;
    fprintf('%-10s built: %s (%d files, %d lines of C in %s.c)\n', t, mdl, numel(info), ...
        info(strcmp({info.Name},[mdl '.c'])).Lines, mdl);
end

if opts.SIL
    if any(targets == "controller")
        n = pmsm_run('Mode',mode,'StopTime',opts.StopTime);
        evalc("s = pmsm_run('Mode',mode,'StopTime',opts.StopTime,'BlockParam',{'PMSM_FOC_Top/Controller','SimulationMode','Software-in-the-loop (SIL)'});");
        r.controller.SIL = compareDebug(n.logsout.get('ctl_dbg').Values, s.logsout.get('ctl_dbg').Values, ...
            {'id_meas','iq_meas','vd_cmd','vq_cmd','theta_hat','wm_hat','Te_ref'});
        dn = n.logsout.get('duty_abc').Values.Data(:);  ds = s.logsout.get('duty_abc').Values.Data(:);
        r.controller.SIL(end+1) = struct('Name','duty_abc','MaxAbsDiff',max(abs(double(dn)-double(ds))),'MaxAbs',max(abs(double(dn))));
        printSIL('controller', r.controller.SIL);
    end
    if any(targets == "plant")
        r.plant.SIL = pmsm_plant_replay('Mode',mode,'StopTime',opts.StopTime,'SIL',true);
        printSIL('plant', r.plant.SIL);
    end
end
end

function configureErt(mdl)
% Embedded Coder settings for a generic 32-bit float MCU, buildable and SIL-able on the host.
load_system(mdl);
set_param(mdl,'SystemTargetFile','ert.tlc','TargetLang','C','GenerateReport','on', ...
    'CodeInterfacePackaging','Nonreusable function','MaxIdLength',63, ...
    'ProdEqTarget','on','ProdHWDeviceType','ARM Compatible->ARM Cortex-M', ...
    'PortableWordSizes','on','InstructionSetExtensions','None');
save_system(mdl);
end

function n = countLines(f)
txt = fileread(f);  n = numel(strfind(txt, newline));
end

function res = compareDebug(a, b, names)
res = struct('Name',{},'MaxAbsDiff',{},'MaxAbs',{});
for k = 1:numel(names)
    x = double(a.(names{k}).Data);  y = double(b.(names{k}).Data);
    res(end+1) = struct('Name',names{k},'MaxAbsDiff',max(abs(x(:)-y(:))),'MaxAbs',max(abs(x(:)))); %#ok<AGROW>
end
end

function printSIL(label, res)
fprintf('SIL %s (generated C vs Simulink model):\n', label);
for k = 1:numel(res)
    fprintf('   %-12s max diff %.2e  (signal range %.3g, relative %.1e)\n', res(k).Name, res(k).MaxAbsDiff, res(k).MaxAbs, res(k).MaxAbsDiff/max(res(k).MaxAbs,eps));
end
end
