function pmsm_setup_toolchain()
%PMSM_SETUP_TOOLCHAIN Make the C toolchain usable for Embedded Coder builds on macOS.
%   MATLAB's Coder toolchain ("Xcode with Clang | gmake") needs a full Xcode as the active developer
%   directory, while the MEX toolchain is happy with the Command Line Tools. If the active
%   directory is not a supported Xcode, this points DEVELOPER_DIR (for this MATLAB session only)
%   at an Xcode*.app found in /Applications. Nothing system-wide is changed. No-op elsewhere.
if ~ismac, return; end
cmd = ['perl ' fullfile(matlabroot,'rtw','c','tools','macsdkver.pl')];
[status, ~] = system(cmd);
if status == 0, return; end
apps = dir('/Applications/Xcode*.app');
for k = numel(apps):-1:1
    devDir = fullfile(apps(k).folder, apps(k).name, 'Contents', 'Developer');
    old = getenv('DEVELOPER_DIR');
    setenv('DEVELOPER_DIR', devDir);
    if system(cmd) == 0
        fprintf('pmsm_setup_toolchain: using %s for this session\n', devDir);
        return;
    end
    setenv('DEVELOPER_DIR', old);
end
warning('pmsm:toolchain', ['No supported Xcode found for the Embedded Coder toolchain. Code generation ' ...
    'still works; compiling and SIL need a supported Xcode (see "mex -setup" and xcode-select).']);
end
