%% pend_hw_video.m  -  Video of the swing-up test on the hardware: plots (left) and camera (right)
% Combines the saved test data (data/pend_swingup_lqr15Hz.mat) with the raw camera video of the
% same test (docs/videos/pendulum_test_raw.mp4, kept locally: too large for the repository) and
% saves a GIF (for the README) or an MP4 (whole test, kept locally) in docs/videos.
%
% Synchronization: the start of the swing-up (cart starting to move with the initial push) is
% used as the common event. Read in a video player the time at which the cart starts to move
% in the raw video and write it in t_video_start. Then run with preview = true to check that
% plots and video are in step, adjust t_video_start if needed, and finally run with
% preview = false.
% Time in the plots: from the start of the swing-up (test protocol: swing-up at 15 s, catch at
% about 3 s, balance without disturbances until 15 s, pushes by hand on the tip until 30 s,
% controller off at 35 s).

%% Settings
test_name     = 'swingup_lqr15Hz';     % file data/pend_<test_name>.mat
video_raw     = 'pendulum_test_raw.mp4';   % raw video in docs/videos
t_video_start = 9.8;              % s  time in the raw video at which the cart starts to move
                                  %    (read in a player: about 9 s; 9.8 s after the check in preview)
t_win         = [-0.2 5.8];       % s  window to show (from the start of the swing-up):
                                  %    [-0.2 5.8] for the GIF of the README (swing-up, catch and
                                  %    the first seconds of balance, about 9.9 MB),
                                  %    [-1 36] for the whole test with the pushes (MP4)
fps           = 11;               % frames per second of the output (lower -> lighter GIF)
fig_size      = [900 400];        % pixels of the output (smaller -> lighter GIF)
rot_k         = 0;                % rotate the camera frame by rot_k*90 degrees (if sideways)
rot_deg       = 1;                % deg  small rotation of the camera frame, positive = clockwise
                                  %      (to straighten the rail); done before the crop, around
                                  %      the center of the cropped area
crop_px       = [776, 101, 2250, 1450];  % [x y width height] crop of the camera frame (4K video:
                                         % columns 776-3025, rows 101-1550: from above the tip of
                                         % the upright pendulum to just below the table top; the
                                         % hanging pendulum is partly cut); [] = whole frame
downsample    = 5;                % reduce the camera frame by this factor (averaging blocks of
                                  % pixels); best when the reduced frame is about as wide as it
                                  % is shown (2250/5 = 450 px), so that MATLAB does not resample it
gif_dither    = true;             % true: smoother shades in the GIF, but a heavier file
out_name      = 'pendulum_test';  % output file docs/videos/<out_name>.<out_fmt>:
                                  %   'pendulum_test' (swing-up GIF, whole-test MP4),
                                  %   'pendulum_pushes' (GIF of the pushes, t_win = [19 25])
plot_title    = 'Swing-up and balance';   % title of the plots ('Pushes by hand on the tip')
out_fmt       = 'gif';            % 'gif' (README) or 'mp4' (whole test)
mp4_quality   = 90;               % 0-100, quality of the MP4 (MATLAB default 75)
preview       = true;             % true: play on screen only, without writing the file

% Colors (the same as in the other scripts)
c_x  = [0.00 0.45 0.74];          % cart position: blue
c_th = [0.85 0.33 0.10];          % pendulum angle: orange
c_bg = [0.87 0.87 0.87];          % full traces in the background: light grey

%% Module paths (derived from this script's location)
script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir), script_dir = pwd; end
root     = fileparts(script_dir);                         % pendulum_bringup folder
dir_vid  = fullfile(root, 'docs', 'videos');
raw_file = fullfile(dir_vid, video_raw);
out_file = fullfile(dir_vid, [out_name '.' out_fmt]);

%% Test data (time from the start of the swing-up)
S = load(fullfile(root, 'data', ['pend_' test_name '.mat']), 't', 'x', 'th', 'cmd');
t = S.t(:);  x = S.x(:);  th = S.th(:);  cmd = S.cmd(:);
t = t - t(find(cmd > 1.5, 1));                            % 0 = start of the swing-up
offset = t_video_start;                                   % video time = plot time + offset
in_w = t >= t_win(1) & t <= t_win(2);
tw = t(in_w);  xw = x(in_w);  thw = th(in_w);

%% Camera video
if ~exist(raw_file, 'file')
    error('Raw video not found: %s', raw_file);
end
vr = VideoReader(raw_file);
if t_win(1) + offset < 0
    error('The window starts before the beginning of the video: increase t_win(1).');
end
vr.CurrentTime = t_win(1) + offset;
frame_raw = readFrame(vr);                                % raw frame (not cropped)

%% Figure: plots on the left, camera on the right
f = figure('Color', 'w', 'Name', 'Swing-up test on the hardware', 'Position', [100 100 fig_size]);

ax_x = axes(f, 'Position', [0.07 0.57 0.28 0.35]);  hold(ax_x, 'on');  grid(ax_x, 'on');  box(ax_x, 'on');
plot(ax_x, tw, xw, 'Color', c_bg, 'LineWidth', 1);
l_x = plot(ax_x, tw(1), xw(1), 'Color', c_x, 'LineWidth', 1.4);
xlim(ax_x, t_win);  ylim(ax_x, [min(xw) max(xw)] + 0.15*range(xw)*[-1 1]);
ylabel(ax_x, 'x [m]');
title(ax_x, plot_title);

ax_th = axes(f, 'Position', [0.07 0.12 0.28 0.35]);  hold(ax_th, 'on');  grid(ax_th, 'on');  box(ax_th, 'on');
plot(ax_th, tw, thw, 'Color', c_bg, 'LineWidth', 1);
l_th = plot(ax_th, tw(1), thw(1), 'Color', c_th, 'LineWidth', 1.4);
xlim(ax_th, t_win);  ylim(ax_th, [min(thw) max(thw)] + 0.15*range(thw)*[-1 1]);
yticks(ax_th, [0 pi 2*pi]);  yticklabels(ax_th, {'0', '\pi', '2\pi'});
ylabel(ax_th, '\theta [rad]');  xlabel(ax_th, 't from the start of the swing-up [s]');

% Camera: the axes have exactly the size in pixels of the reduced frame (1:1), so that MATLAB
% does not resample the image again (resampling by dropping pixels makes it look grainy).
% If the figure is not tall enough, it is made taller.
img0 = prepare_frame(frame_raw, rot_k, rot_deg, crop_px, downsample);
[h_px, w_px, ~] = size(img0);
fig_w = fig_size(1);  fig_h = max(fig_size(2), h_px + 10);
f.Position(3:4) = [fig_w fig_h];
x0 = round(0.38*fig_w + (0.61*fig_w - w_px)/2);           % centered in the right part
y0 = round((fig_h - h_px)/2);
ax_cam = axes(f, 'Units', 'pixels', 'Position', [x0 y0 w_px h_px]);
h_img  = image(ax_cam, img0);
axis(ax_cam, 'off');  set(ax_cam, 'XLim', [0.5 w_px+0.5], 'YLim', [0.5 h_px+0.5], 'YDir', 'reverse');

%% Output file (optional)
is_gif = strcmpi(out_fmt, 'gif');
if ~preview && ~is_gif
    vw_out = VideoWriter(out_file, 'MPEG-4');
    vw_out.FrameRate = fps;
    vw_out.Quality   = mp4_quality;
    open(vw_out);
end

%% Frames
tf = (t_win(1) : 1/fps : t_win(2)).';
gif_frames = cell(numel(tf), 1);                          % GIF: frames kept in memory, written at the end
tic
for k = 1:numel(tf)
    if ~isvalid(f), break; end                            % figure closed: stop

    % camera frame at the same instant (frames read in order, the last one before the target)
    target = tf(k) + offset;
    while hasFrame(vr) && vr.CurrentTime <= target
        frame_raw = readFrame(vr);
    end
    h_img.CData = prepare_frame(frame_raw, rot_k, rot_deg, crop_px, downsample);

    % plots up to the current instant
    m = tw <= tf(k);
    set(l_x,  'XData', tw(m), 'YData', xw(m));
    set(l_th, 'XData', tw(m), 'YData', thw(m));

    if preview
        drawnow limitrate;
        pause(max(0, (k-1)/fps - toc));                   % keep pace with real time
    else
        drawnow;
        fr = getframe(f);
        if is_gif
            gif_frames{k} = frame2im(fr);
        else
            writeVideo(vw_out, fr);
        end
    end
end

%% GIF: one colormap for the whole animation, computed from frames spread over all of it
% (plus the plot colors). With gif_dither = true the shades of wall and shadows are smoother,
% at the cost of a heavier file; without dithering they show visible bands
if ~preview && is_gif
    gif_frames = gif_frames(~cellfun(@isempty, gif_frames));
    n_pal  = min(10, numel(gif_frames));
    k_pal  = round(linspace(1, numel(gif_frames), n_pal));
    sample = cat(1, gif_frames{k_pal});                   % frames stacked vertically
    [~, map] = rgb2ind(sample, 251);
    map = [map; c_x; c_th; c_bg; 0 0 0; 1 1 1];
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
end

if ~preview
    if ~is_gif, close(vw_out); end
    info = dir(out_file);
    fprintf('Saved %s (%.1f MB)\n', out_file, info.bytes/1e6);
end

%% ===================== Local function =====================
function img = prepare_frame(img, rot_k, rot_deg, crop_px, ds)
% Rotation, crop and reduction of the camera frame.
persistent key xs ys sub          % interpolation grid, computed once for given settings
if rot_k ~= 0, img = rot90(img, rot_k); end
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
        % only the part of the frame that is needed, to keep the interpolation fast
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