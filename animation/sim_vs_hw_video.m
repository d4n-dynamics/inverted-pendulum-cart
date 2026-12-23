%% sim_vs_hw_video.m  -  Swing-up: simulation (CAD model) next to the real machine (camera)
% Left:  CAD model of the machine driven by the nominal simulation of pendulum_control
%        (pend_pil.slx, saved by pendulum_bringup/scripts/pend_sim_vs_hw.m in
%        pendulum_bringup/data/pend_sim_nominal.mat).
% Right: camera video of the swing-up test on the hardware
%        (pendulum_bringup/docs/videos/pendulum_test_raw.mp4, kept locally: too large for the
%        repository).
% Both are shown on the same time axis, from the start of the swing-up, in real time: in the
% simulation the swing-up starts at t = 0; in the raw video it starts at t_video_start (the same
% synchronization as pendulum_bringup/scripts/pend_hw_video.m).
%
% The CAD frames are drawn by animate_cart_pendulum.m (this folder), seen from the front as the
% camera, and written first to a temporary uncompressed AVI file, then combined with the camera
% frames.
% Run with preview = true to check the result on screen, then with preview = false to save the
% GIF in docs/videos of the root folder.

%% Settings
sim_case      = 'nominal';        % simulation file pendulum_bringup/data/pend_sim_<sim_case>.mat
video_raw     = 'pendulum_test_raw.mp4';   % raw video in pendulum_bringup/docs/videos
t_video_start = 9.8;              % s  time in the raw video at which the swing-up starts
                                  %    (the value found with pend_hw_video.m)
t_win         = [-0.2 5.8];       % s  window to show (from the start of the swing-up)
fps           = 11;               % frames per second of the output (lower -> lighter GIF)

% CAD model (left)
cad_size      = [460 330];        % pixels of the CAD frame (about as wide as the camera frame)
cad_zoom      = 1;              % camera zoom of the CAD scene
cad_dy        = 78;                % pixels: moves the CAD frame down (positive) or up (negative),
                                  % to bring the machine to the same height as in the video
cad_view      = [0 5];            % [azimuth elevation] of the CAD scene, deg: front view, as the
                                  % camera ([180 5] if the machine appears mirrored)

% Camera (right): the same processing as in pend_hw_video.m
rot_deg       = 1;                % deg  small rotation of the camera frame, positive = clockwise
crop_px       = [776, 101, 2250, 1450];   % [x y width height] crop of the camera frame (4K video)
downsample    = 5;                % reduce the camera frame by this factor (block average)

% Output
out_name      = 'sim_vs_hw';      % output file docs/videos/<out_name>.gif (root folder)
gif_dither    = true;             % true: smoother shades in the GIF, but a heavier file
preview       = true;             % true: play on screen only, without writing the file

%% Paths (derived from this script's location)
anim_dir = fileparts(mfilename('fullpath'));
if isempty(anim_dir), anim_dir = pwd; end
root     = fileparts(anim_dir);                           % root folder of the repository
bringup  = fullfile(root, 'pendulum_bringup');
sim_file = fullfile(bringup, 'data', ['pend_sim_' sim_case '.mat']);
raw_file = fullfile(bringup, 'docs', 'videos', video_raw);
dir_out  = fullfile(root, 'docs', 'videos');
out_file = fullfile(dir_out, [out_name '.gif']);
addpath(anim_dir);

if ~exist(sim_file, 'file'), error('Simulation not found: %s', sim_file); end
if ~exist(raw_file, 'file'), error('Raw video not found: %s', raw_file); end

%% Simulation (swing-up from t = 0)
S = load(sim_file, 't', 'x', 'th');
t = S.t(:);  x = S.x(:);  th = S.th(:);
keep = t <= t_win(2);
t = t(keep);  x = x(keep);  th = th(keep);
if t_win(1) < t(1)                                        % before the start: hanging, at rest
    t = [t_win(1); t];  x = [x(1); x];  th = [th(1); th];
end

%% CAD frames: drawn once and written to a temporary uncompressed AVI file
tmp_avi = [tempname '.avi'];
animate_cart_pendulum(t, x, th, ...
    'plots',    false, ...
    'speed',    1, ...
    'fps',      fps, ...
    'zoom',     cad_zoom, ...
    'view',     cad_view, ...
    'show_time', false, ...
    'fig_size', cad_size, ...
    'video',    tmp_avi);
close(findall(0, 'Type', 'figure', 'Name', 'Inverted pendulum'));
vr_cad = VideoReader(tmp_avi);
cad_frames = {};
while hasFrame(vr_cad)
    cad_frames{end+1} = readFrame(vr_cad);               %#ok<SAGROW>
end
clear vr_cad
delete(tmp_avi);

%% Camera video
vr = VideoReader(raw_file);
if t_win(1) + t_video_start < 0
    error('The window starts before the beginning of the video: increase t_win(1).');
end
vr.CurrentTime = t_win(1) + t_video_start;
frame_raw = readFrame(vr);

%% Figure: CAD on the left, camera on the right, both at 1:1 pixels
% (the axes have exactly the size of the images, so that MATLAB does not resample them)
img_cad = cad_frames{1};
img_cam = prepare_frame(frame_raw, rot_deg, crop_px, downsample);
[hc, wc, ~] = size(img_cad);
[hv, wv, ~] = size(img_cam);
gap = 20;  top = 34;  pad = 10;                           % pixels
% vertical positions from the bottom of the figure: both centered, then the CAD moved by cad_dy
y_cad = round((max(hc, hv) - hc)/2) - cad_dy;
y_cam = round((max(hc, hv) - hv)/2);
y_min = min(y_cad, y_cam);  y_max = max(y_cad + hc, y_cam + hv);
y_cad = y_cad - y_min + pad;  y_cam = y_cam - y_min + pad;   % nothing below the bottom margin
fig_w = pad + wc + gap + wv + pad;
fig_h = pad + (y_max - y_min) + top;
f = figure('Color', 'w', 'Name', 'Simulation vs hardware', 'Position', [100 100 fig_w fig_h]);

ax_cad = axes(f, 'Units', 'pixels', 'Position', [pad y_cad wc hc]);
h_cad  = image(ax_cad, img_cad);
axis(ax_cad, 'off');  set(ax_cad, 'XLim', [0.5 wc+0.5], 'YLim', [0.5 hc+0.5], 'YDir', 'reverse');
ax_cad.Toolbar.Visible = 'off';  disableDefaultInteractivity(ax_cad);
ax_cam = axes(f, 'Units', 'pixels', 'Position', [pad+wc+gap y_cam wv hv]);
h_cam  = image(ax_cam, img_cam);
axis(ax_cam, 'off');  set(ax_cam, 'XLim', [0.5 wv+0.5], 'YLim', [0.5 hv+0.5], 'YDir', 'reverse');
ax_cam.Toolbar.Visible = 'off';  disableDefaultInteractivity(ax_cam);

% Titles above the two parts
uicontrol(f, 'Style', 'text', 'String', 'Simulation', ...
          'Units', 'pixels', 'Position', [pad fig_h-top+4 wc 24], ...
          'BackgroundColor', 'w', 'FontSize', 12, 'FontWeight', 'bold');
uicontrol(f, 'Style', 'text', 'String', 'Hardware', ...
          'Units', 'pixels', 'Position', [pad+wc+gap fig_h-top+4 wv 24], ...
          'BackgroundColor', 'w', 'FontSize', 12, 'FontWeight', 'bold');

%% Frames
tf = (t_win(1) : 1/fps : t_win(2)).';
nf = min(numel(tf), numel(cad_frames));
gif_frames = cell(nf, 1);
tic
for k = 1:nf
    if ~isvalid(f), break; end                            % figure closed: stop

    h_cad.CData = cad_frames{k};

    % camera frame at the same instant (frames read in order, the last one before the target)
    target = tf(k) + t_video_start;
    while hasFrame(vr) && vr.CurrentTime <= target
        frame_raw = readFrame(vr);
    end
    h_cam.CData = prepare_frame(frame_raw, rot_deg, crop_px, downsample);

    if preview
        drawnow limitrate;
        pause(max(0, (k-1)/fps - toc));                   % keep pace with real time
    else
        drawnow;
        gif_frames{k} = frame2im(getframe(f));
    end
end

%% GIF: one colormap for the whole animation, from frames spread over all of it
if ~preview
    gif_frames = gif_frames(~cellfun(@isempty, gif_frames));
    n_pal  = min(10, numel(gif_frames));
    k_pal  = round(linspace(1, numel(gif_frames), n_pal));
    sample = cat(1, gif_frames{k_pal});                   % frames stacked vertically
    [~, map] = rgb2ind(sample, 254);
    map = [map; 0 0 0; 1 1 1];
    if ~exist(dir_out, 'dir'), mkdir(dir_out); end
    for k = 1:numel(gif_frames)
        if gif_dither
            A = rgb2ind(gif_frames{k}, map, 'dither');
        else
            A = rgb2ind(gif_frames{k}, map, 'nodither');
        end
        if k == 1
            imwrite(A, map, out_file, 'gif', 'LoopCount', Inf, 'DelayTime', 1/fps);
        else
            imwrite(A, map, out_file, 'gif', 'WriteMode', 'append', 'DelayTime', 1/fps);
        end
    end
    info = dir(out_file);
    fprintf('Saved %s (%.1f MB)\n', out_file, info.bytes/1e6);
end

%% ===================== Local function =====================
function img = prepare_frame(img, rot_deg, crop_px, ds)
% Rotation, crop and reduction of the camera frame (as in pend_hw_video.m).
persistent key xs ys sub          % interpolation grid, computed once for given settings
if isempty(crop_px), crop_px = [1, 1, size(img, 2), size(img, 1)]; end
x0 = crop_px(1);  y0 = crop_px(2);  w = crop_px(3);  h = crop_px(4);
if rot_deg == 0
    img = img(y0 : y0 + h - 1, x0 : x0 + w - 1, :);
else
    % small rotation by interpolation (no toolbox needed): each pixel of the cropped area takes
    % the value of the source frame at the point rotated by -rot_deg around the crop center
    % (image coordinates, y downwards: a positive angle turns the content clockwise)
    new_key = [rot_deg, crop_px, size(img, 1), size(img, 2)];
    if isempty(key) || ~isequal(key, new_key)
        a  = deg2rad(rot_deg);
        cx = x0 + (w - 1)/2;   cy = y0 + (h - 1)/2;
        [u, v] = meshgrid((x0 : x0 + w - 1) - cx, (y0 : y0 + h - 1) - cy);
        xs = cx + cos(a)*u + sin(a)*v;                    % source coordinates in the frame
        ys = cy - sin(a)*u + cos(a)*v;
        sub = [max(1, floor(min(xs(:)))), min(size(img, 2), ceil(max(xs(:)))), ...
               max(1, floor(min(ys(:)))), min(size(img, 1), ceil(max(ys(:))))];
        xs = xs - sub(1) + 1;   ys = ys - sub(3) + 1;
        key = new_key;
    end
    src = double(img(sub(3):sub(4), sub(1):sub(2), :));
    out = zeros(h, w, 3);
    for c = 1:3
        out(:, :, c) = interp2(src(:, :, c), xs, ys, 'linear', 0);
    end
    img = uint8(out);
end
if ds > 1
    % mean of blocks of ds x ds pixels (no toolbox needed)
    [h, w, ~] = size(img);
    h2 = floor(h/ds)*ds;  w2 = floor(w/ds)*ds;
    img = double(img(1:h2, 1:w2, :));
    img = reshape(img, ds, h2/ds, ds, w2/ds, 3);
    img = uint8(squeeze(mean(mean(img, 1), 3)));
end
end