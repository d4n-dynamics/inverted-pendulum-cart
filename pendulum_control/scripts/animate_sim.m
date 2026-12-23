%% animate_sim.m  -  3D animation of the last simulation of pend_pil.slx
% Run right after a simulation (like plot_sim_results.m). Reads from the Simulink Data Inspector:
%   z          = plant state [x; xdot; theta; thetadot; i]
%   telemetry  = controller telemetry [x; v; theta; omega; d; v_ref; mode] (for the phases)
% and calls animate_cart_pendulum.m, which is in the root folder animation/ together with the
% STL files (shared with the animation of the root README). The STL files are simplified visual
% models used only for the animation, not the printed parts (hardware/cad).

%% Settings
t_end      = 6;                   % s   simulated time to animate (Inf = whole run)
speed      = 0.8;                 % playback factor (1 = real time, 0.5 = slowed down)
zoom_cam   = 1.3;                 % camera zoom
save_video = false;               % true: save the animation in docs/videos (no real-time playback)
video_fmt  = 'gif';               % 'gif' (shown directly in the README) or 'mp4'
fps        = 20;                  % frames per second of the saved video
fig_size   = [1000 460];          % pixels of the saved video (smaller -> lighter GIF)

%% Paths (derived from this script's location)
script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir), script_dir = pwd; end
module_dir = fileparts(script_dir);                       % pendulum_control folder
anim_dir   = fullfile(module_dir, '..', 'animation');     % root folder animation
addpath(anim_dir);

%% Read the last run (variable not called "run", to avoid hiding the run() function)
sdi_run = Simulink.sdi.Run.getLatest;
s = sdi_run.getSignalsByName('z');          tsZ = s(1).Values;
t = tsZ.Time(:);
Z = double(squeeze(tsZ.Data));   if size(Z,1) == 5 && size(Z,2) ~= 5, Z = Z.'; end   % N x 5
s = sdi_run.getSignalsByName('telemetry');  tsT = s(1).Values;
T = double(squeeze(tsT.Data));   if size(T,1) == 7 && size(T,2) ~= 7, T = T.'; end   % N x 7
mode = interp1(tsT.Time, T(:,7), t, 'previous', 0);

% Time window to animate
keep = t <= t_end;
t = t(keep);  Z = Z(keep, :);  mode = mode(keep);

%% Phases: swing-up until the catch, then balance
k_catch = find(mode > 0.5, 1);
if isempty(k_catch)
    phases = {t(1), t(end), 'swing-up'};
else
    phases = {t(1), t(k_catch), 'swing-up';
              t(k_catch), t(end), 'balance'};
end

%% Video file (optional)
video_file = '';
if save_video
    if evalin('base', 'exist(''true_system'', ''var'')'), sys_name = evalin('base', 'true_system');
    else, sys_name = 'unknown'; end
    dir_vid = fullfile(module_dir, 'docs', 'videos');
    if ~exist(dir_vid, 'dir'), mkdir(dir_vid); end
    video_file = fullfile(dir_vid, sprintf('sim_animation_%s.%s', sys_name, video_fmt));
end

%% Animation
animate_cart_pendulum(t, Z(:,1), Z(:,3), ...
    'speed',    speed, ...
    'zoom',     zoom_cam, ...
    'phases',   phases, ...
    'fps',      fps, ...
    'fig_size', fig_size, ...
    'video',    video_file);
if save_video
    info = dir(video_file);
    fprintf('Video saved in %s (%.1f MB)\n', video_file, info.bytes/1e6);
end