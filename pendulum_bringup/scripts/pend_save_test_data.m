%% pend_save_test_data.m  -  Save the last test of pend_hw.slx from the Simulink Data Inspector
% Run right after a test on the board (Run, not by section), or after opening a saved
% Data Inspector session (.mldatx) of an earlier test.
% Signals logged in pend_hw (all at 100 Hz through Rate Transition blocks):
%   tel             = [x; v; theta; omega; d; v_ref; mode]  (EKF estimates and decisions)
%   V_log           = voltage requested by the controller [V]
%   duty_log        = duty applied to the PWM [%]
%   vbus_log        = supply voltage [V]
%   counts_log      = raw counts of the motor encoder
%   pend_counts_log = raw counts of the pendulum encoder
%   cmd_log         = effective mode command (0 / 1 / 2)
%   stop_log        = safety stop flag
% Saved in data/pend_<test_name>.mat, with the controller settings of the session (if
% pend_params.m was run, i.e. the model was built or updated in this session).

%% Test name (used for the file name) and test date
test_name = 'swingup_nofilter';    % e.g. 'swingup_lqr15Hz', 'swingup_nofilter', 'catch_by_hand'
test_date = '';                   % date of the test, if saved later (e.g. '2026-12-04'); '' = today

%% Module paths (derived from this script's location)
script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir), script_dir = pwd; end
root    = fileparts(script_dir);                 % pendulum_bringup folder
dir_dat = fullfile(root, 'data');
if ~exist(dir_dat, 'dir'), mkdir(dir_dat); end
file_name = ['pend_' test_name '.mat'];

%% Read the last run (variable not called "run", to avoid hiding the run() function)
sdi_run = Simulink.sdi.Run.getLatest;
get_ts  = @(name) sdi_run.getSignalsByName(name);

s = get_ts('tel');  tsT = s(1).Values;
t = tsT.Time.';
D = double(squeeze(tsT.Data));
if size(D,1) ~= 7, D = D.'; end                  % rows = components, columns = samples
x = D(1,:);  v = D(2,:);  th = D(3,:);  om = D(4,:);  d = D(5,:);  v_ref = D(6,:);  mode = D(7,:);

%% Align the other signals on the telemetry time base
align = @(name) interp1(get_ts(name).Values.Time, ...
                        double(squeeze(get_ts(name).Values.Data)), tsT.Time, 'previous', 0).';
V           = align('V_log');
duty        = align('duty_log');
vbus        = align('vbus_log');
counts      = align('counts_log');
pend_counts = align('pend_counts_log');
cmd         = align('cmd_log');
stop        = align('stop_log');
Ts = 0.01;                                       % s  logging period

%% Test information and controller settings (if pend_params was run in this session)
if isempty(test_date), test_date = char(datetime('now', 'Format', 'yyyy-MM-dd')); end
info = struct('test_name', test_name, 'test_date', test_date, ...
              'saved', char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm')));
names = {'wc_vel', 'f_lqr', 'sig_th', 'q_om', 'q_d', 'K_lqr'};
for i = 1:numel(names)
    if evalin('base', sprintf('exist(''%s'', ''var'')', names{i}))
        info.(names{i}) = evalin('base', names{i});
    end
end

%% Check and save
fprintf('Sample period min/max: %.4f / %.4f s (expected %.4f)\n', min(diff(t)), max(diff(t)), Ts);
save(fullfile(dir_dat, file_name), 't', 'x', 'v', 'th', 'om', 'd', 'v_ref', 'mode', ...
     'V', 'duty', 'vbus', 'counts', 'pend_counts', 'cmd', 'stop', 'Ts', 'info');
fprintf('Data saved to data/%s (%d samples)\n', file_name, numel(t));
disp(info)