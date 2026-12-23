%% Save the last test run from the Simulink Data Inspector
% Run right after an identification or validation test (Run, not by section).
% Signals logged in the model: counts (encoder), duty_cmd (applied duty), vbus (supply voltage).

%% Choose the dataset
dataset = 'id';               % 'id' = identification, 'val' = validation, 'video' = filmed run

%% Module paths (derived from this script's location)
script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir), script_dir = pwd; end
root    = fileparts(script_dir);                 % motor_identification folder
dir_dat = fullfile(root, 'data');

switch dataset
    case 'id',    file_name = 'motor_id_data.mat';
    case 'val',   file_name = 'motor_val_data.mat';
    case 'video', file_name = 'motor_video_data.mat';
    otherwise,    error('dataset must be ''id'', ''val'' or ''video''');
end

%% Read the last run
runIDs = Simulink.sdi.getAllRunIDs;
r = Simulink.sdi.getRun(runIDs(end));
for k = 1:r.SignalCount
    s = r.getSignalByIndex(k);
    switch lower(s.Name)
        case 'counts',   tsC = s.Values;
        case 'duty_cmd', tsD = s.Values;
        case 'vbus',     tsV = s.Values;
    end
end

%% Align all signals on the encoder time base
tk     = tsC.Time.';
counts = double(squeeze(tsC.Data)).';
duty   = interp1(tsD.Time, double(squeeze(tsD.Data)), tsC.Time, 'previous', 0).';
vbus   = interp1(tsV.Time, double(squeeze(tsV.Data)), tsC.Time, 'previous', 0).';
Ts     = 0.005;

%% Check and save
fprintf('Sample period min/max: %.4f / %.4f s (expected %.4f)\n', min(diff(tk)), max(diff(tk)), Ts);
save(fullfile(dir_dat, file_name), 'tk', 'counts', 'duty', 'vbus', 'Ts');
fprintf('Data saved to data/%s (%d samples)\n', file_name, numel(tk));