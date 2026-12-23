%% Animation of a test run: live plots + CAD model + camera video
% Left:         applied voltage, measured and simulated speed (param_file parameters)
% Right top:    CAD model of the rig, flag rotated with the SIMULATED (or measured) angle
% Right bottom: camera video of the real motor (placeholder if video_file is empty)
%
% Output: MP4 video in docs/videos/ (to be compressed before uploading to GitHub).

clear; clc; close all

%% Settings
data_file  = 'motor_video_data.mat';   % test data in data/
param_file = 'motor_params_ml.mat';    % 'motor_params.mat' (EKF) or 'motor_params_ml.mat' (ML)
video_file = 'motor_run.mp4';          % camera video in docs/videos/ ('' = placeholder)
t_sync_video = [125.5 591.5];              % [s] times in the camera video: motor starts moving, last command
video_slow   = [];                     % slow-down of the camera video ([] = computed from t_sync_video)
out_file   = 'validation_run_raw.mp4'; % output in docs/videos/
save_video = false;                     % false = preview on screen only

fps     = 30;                          % output frame rate (use the camera frame rate)
t_show  = [0 4];                          % [t1 t2] in s to render only a part (e.g. [0 10] for a test), [] = all
slow    = 4;                           % slow-motion factor (1 = real time, 4 = four times slower)

cad_angle = 'model';                   % 'model' = simulated with the param_file parameters, 'measured' = encoder
shaft_c  = [7 0 0];                    % point on the shaft axis [mm] (from the CAD: x = 7, z = 0)
rot_sign = 1;                          % flip to -1 if the CAD flag turns opposite to the real one
theta0   = 0;                          % [deg] initial angle of the CAD flag, to match the real flag at t = 0
cam_az   = 0;                          % camera azimuth [deg]   (0 = front view)
cam_el   = 0;                          % camera elevation [deg] (0 = front view)

%% Module paths (derived from this script's location)
script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir), script_dir = pwd; end
root    = fileparts(script_dir);                 % motor_identification folder
dir_dat = fullfile(root, 'data');
dir_res = fullfile(root, 'results');
dir_cad = fullfile(root, 'hardware', 'cad');
dir_vid = fullfile(root, 'docs', 'videos');

%% Data and model simulation (same window and model as model_validation.m)
P = load(fullfile(dir_res, param_file));
if isfield(P, 'a_ml'), p_mod = [P.a_ml P.c_ml P.d_ml];    p_lab = 'ML';
else,                  p_mod = [P.a_est P.c_est P.d_est]; p_lab = 'EKF'; end
cpr = P.cpr;  eps_w = P.eps_w;  dir_sign = P.dir_sign;
fprintf('Model parameters from %s: a = %.3f, c = %.2f, d = %.3f\n', param_file, p_mod);
load(fullfile(dir_dat, data_file))               % tk, counts, duty, vbus, Ts

idx     = tk >= 14.5 & tk <= 75.9;
t       = tk(idx);  t = t - t(1);
theta_m = dir_sign * counts(idx) * 2*pi/cpr;  theta_m = theta_m - theta_m(1);
V       = duty(idx)/100 .* vbus(idx);
N       = numel(t);

w_diff   = [0, diff(theta_m) ./ diff(t)];
w_smooth = movmean(w_diff, 9);                   % measured speed, 45 ms moving average

Nsub = 10;  Tp = Ts/Nsub;
WS   = simulate_motor(p_mod(1), p_mod(2), p_mod(3), V, N, Nsub, Tp, eps_w);

theta_s = cumtrapz(t, WS);                       % simulated angle
fprintf('Angle difference model - measured at the end: %.1f rev\n', (theta_s(end) - theta_m(end))/(2*pi));

t_first = t(find(V ~= 0, 1));                    % first non-zero voltage = motor starts
t_last  = t(find(V ~= 0, 1, 'last'));            % last non-zero voltage  = motor stops
if ~isempty(video_file) && isempty(video_slow)
    video_slow = diff(t_sync_video) / (t_last - t_first);   % slow-down of the camera video
    fprintf('Camera video slowed down %.2f times\n', video_slow);
end

%% Frame times
if isempty(t_show), t_show = [t(1) t(end)]; end
tf = t_show(1) : 1/(fps*slow) : t_show(2);       % data time of each frame
nf = numel(tf);
switch cad_angle
    case 'model',    theta_f = interp1(t, theta_s, tf);   % simulated angle at each frame
    case 'measured', theta_f = interp1(t, theta_m, tf);   % encoder angle at each frame
    otherwise,       error('cad_angle must be ''model'' or ''measured''');
end

%% Figure layout (1280 x 720 px)
fig = figure('Color', 'w', 'Units', 'pixels', 'Position', [50 50 1280 720], 'Resize', 'off');

axV = axes(fig, 'Position', [0.06 0.58 0.42 0.36]);
hold(axV, 'on'); grid(axV, 'on'); box(axV, 'on')
hV = plot(axV, NaN, NaN, 'Color', [0 0.45 0.74], 'LineWidth', 1.2);
in_show = t >= t_show(1) & t <= t_show(2);      % axes fitted to the shown interval
xlim(axV, t_show)
ylim(axV, [-1.1 1.1] * max(abs(V(in_show))))
ylabel(axV, 'V [V]'); title(axV, 'Applied voltage')

axW = axes(fig, 'Position', [0.06 0.10 0.42 0.36]);
hold(axW, 'on'); grid(axW, 'on'); box(axW, 'on')
hWm = plot(axW, NaN, NaN, 'Color', [0.5 0.5 0.5], 'LineWidth', 1.5);
hWs = plot(axW, NaN, NaN, 'r', 'LineWidth', 1.2);
xlim(axW, t_show)
ylim(axW, [-1.1 1.1] * max(abs([w_smooth(in_show), WS(in_show)])))
xlabel(axW, 't [s]'); ylabel(axW, '\omega [rad/s]'); title(axW, 'Output-shaft speed')
legend(axW, [hWm hWs], {'measured', ['model (' p_lab ' parameters)']}, 'Location', 'southwest')

% CAD model
ax3 = axes(fig, 'Position', [0.52 0.50 0.46 0.46]);
hold(ax3, 'on'); axis(ax3, 'equal'); axis(ax3, 'off')
add_stl(ax3, fullfile(dir_cad, 'motor_flange.stl'), [0.62 0.71 0.80]);
add_stl(ax3, fullfile(dir_cad, 'dc_motor.stl'),     [0.75 0.75 0.75]);
hgt = hgtransform('Parent', ax3);
add_stl(hgt, fullfile(dir_cad, 'motor_flag.stl'),   [0.91 0.41 0.17]);

xlim(ax3, [-30 45]); ylim(ax3, [-20 55]); zlim(ax3, [-40 40]);
target = [5 15 0];                               % x = up, y = depth (front is -y), z = horizontal
dir_c  = [sind(cam_el), -cosd(cam_el)*cosd(cam_az), cosd(cam_el)*sind(cam_az)];
set(ax3, 'CameraTarget', target, 'CameraPosition', target + 400*dir_c, ...
         'CameraUpVector', [1 0 0], 'CameraViewAngle', 15, 'Projection', 'perspective')
light(ax3, 'Position', target + 400*dir_c + [150 0 100], 'Style', 'infinite');
if strcmp(cad_angle, 'model')
    title(ax3, ['Model (' p_lab ' parameters)'])
else
    title(ax3, 'CAD model (encoder angle)')
end

% Camera video
axC = axes(fig, 'Position', [0.52 0.02 0.46 0.44]);
if ~isempty(video_file) && ~isfile(fullfile(dir_vid, video_file))
    warning('Camera video %s not found in docs/videos: placeholder used.', video_file);
    video_file = '';
end
if isempty(video_file)
    axis(axC, [0 1 0 1]); set(axC, 'Color', [0.15 0.15 0.15], 'XTick', [], 'YTick', [])
    text(axC, 0.5, 0.5, 'camera video', 'Color', 'w', 'FontSize', 14, 'HorizontalAlignment', 'center')
else
    vr  = VideoReader(fullfile(dir_vid, video_file));
    img = readFrame(vr);
    hC  = image(axC, img); axis(axC, 'image'); axis(axC, 'off')
end

hT = annotation(fig, 'textbox', [0.35 0.955 0.30 0.04], 'String', '', 'EdgeColor', 'none', ...
                'HorizontalAlignment', 'center', 'FontSize', 12, 'FontWeight', 'bold');

%% Animation loop
if save_video
    vw = VideoWriter(fullfile(dir_vid, out_file), 'MPEG-4');
    vw.FrameRate = fps;  vw.Quality = 95;
    open(vw)
end

for k = 1:nf
    n = find(t <= tf(k), 1, 'last');             % last data sample up to this frame

    set(hV,  'XData', t(1:n), 'YData', V(1:n))
    set(hWm, 'XData', t(1:n), 'YData', w_smooth(1:n))
    set(hWs, 'XData', t(1:n), 'YData', WS(1:n))

    hgt.Matrix = makehgtform('translate', shaft_c) * ...
                 makehgtform('yrotate', rot_sign*theta_f(k) + deg2rad(theta0)) * ...
                 makehgtform('translate', -shaft_c);

    if ~isempty(video_file)
        tv = t_sync_video(1) + (tf(k) - t_first)*video_slow;   % same instant in the camera video
        while hasFrame(vr) && vr.CurrentTime <= tv
            img = readFrame(vr);
        end
        hC.CData = img;
    end

    if slow > 1
        hT.String = sprintf('t = %5.2f s   (%gx slow motion)', tf(k), slow);
    else
        hT.String = sprintf('t = %5.2f s', tf(k));
    end
    drawnow

    if save_video, writeVideo(vw, getframe(fig)); end
end

if save_video
    close(vw)
    fprintf('Video saved to docs/videos/%s (%d frames)\n', out_file, nf);
end

%% Functions
function add_stl(parent, file, color)
    TR = stlread(file);
    patch('Parent', parent, 'Faces', TR.ConnectivityList, 'Vertices', TR.Points, ...
          'FaceColor', color, 'EdgeColor', 'none', 'FaceLighting', 'flat', ...
          'AmbientStrength', 0.5, 'DiffuseStrength', 0.6, 'SpecularStrength', 0.1);
end

function WS = simulate_motor(a, c, d, V, N, Nsub, Tp, eps_w)
    w = 0;  WS = zeros(1, N);
    for k = 1:N-1
        for j = 1:Nsub
            w = w + Tp*(-a*w + c*V(k) - d*tanh(w/eps_w));
        end
        WS(k+1) = w;
    end
end