%% cart_pi_video.m  -  Video of the cart velocity PI test: plots (left) and camera (right)
% Combines the saved test data (data/cart_pi_test.mat) with the raw camera video of the same
% test (docs/videos/cart_pi_test_raw.mp4, kept locally: too large for the repository) and
% saves a GIF (or MP4) for the README in docs/videos.
%
% Synchronization: the first step of the reference (cart starting to move) is used as the
% common event. Read in a video player the time at which the cart starts to move in the raw
% video and write it in t_video_step. Then run with preview = true to check that plots and
% video are in step, adjust t_video_step if needed, and finally run with preview = false.

%% Settings
video_raw    = 'cart_pi_test_raw.mp4';  % raw video in docs/videos
t_video_step = 16.7;                 % s  time in the raw video at which the cart starts to move
t_win        = [33.5 42.5];           % s  window of the test to show (data time): whole test
fps          = 15;                % frames per second of the output
fig_size     = [900 320];        % pixels of the output (smaller -> lighter GIF)
rot_k        = 0;                 % rotate the camera frame by rot_k*90 degrees (if sideways)
crop_px      = [1, 1050, 3840, 1111];    % [x y width height] crop of the camera frame (4K video:
                                        % rows 950-2160, full width); [] = whole frame
downsample   = 0;                 % reduce the camera frame by this factor (averaging blocks of
                                  % pixels): less noise, lighter files, faster drawing
out_fmt      = 'gif';             % 'gif' (shown in the README) or 'mp4'
preview      = true;              % true: play on screen only, without writing the file

% Colors (the same as in cart_pi_plot.m)
c_x   = [0.00 0.45 0.74];         % position: blue
c_v   = [0.85 0.33 0.10];         % speed: orange
c_ref = [0.20 0.20 0.20];         % reference: dark grey
c_bg  = [0.87 0.87 0.87];         % full traces in the background: light grey

%% Module paths (derived from this script's location)
script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir), script_dir = pwd; end
root    = fileparts(script_dir);                          % cart_bringup folder
dir_vid = fullfile(root, 'docs', 'videos');
raw_file = fullfile(dir_vid, video_raw);
out_file = fullfile(dir_vid, ['cart_pi_test.' out_fmt]);

%% Test data
S = load(fullfile(root, 'data', 'cart_pi_test.mat'), 't', 'x', 'v', 'v_ref');
t = S.t(:);  x = S.x(:);  v = S.v(:);  v_ref = S.v_ref(:);
t_step = t(find(abs(v_ref) > 1e-6, 1));                   % first step of the reference
offset = t_video_step - t_step;                           % video time = data time + offset
in_w   = t >= t_win(1) & t <= t_win(2);
tw = t(in_w);  xw = 100*x(in_w);  vw = v(in_w);  rw = v_ref(in_w);   % x in cm

%% Camera video
if ~exist(raw_file, 'file')
    error('Raw video not found: %s', raw_file);
end
vr = VideoReader(raw_file);
vr.CurrentTime = max(0, t_win(1) + offset);
frame_raw = readFrame(vr);                                % raw frame (not cropped)

%% Figure: plots on the left, camera on the right
f = figure('Color', 'w', 'Name', 'Cart velocity PI test', 'Position', [100 100 fig_size]);

ax_v = axes(f, 'Position', [0.06 0.55 0.27 0.38]);  hold(ax_v, 'on');  grid(ax_v, 'on');  box(ax_v, 'on');
plot(ax_v, tw, rw, 'Color', c_bg, 'LineWidth', 1);
plot(ax_v, tw, vw, 'Color', c_bg, 'LineWidth', 1);
l_ref = plot(ax_v, tw(1), rw(1), 'Color', c_ref, 'LineWidth', 1.4);
l_v   = plot(ax_v, tw(1), vw(1), 'Color', c_v,   'LineWidth', 1.4);
xlim(ax_v, t_win);  ylim(ax_v, 1.2*max(abs([rw; vw]))*[-1 1]);
ylabel(ax_v, 'v [m/s]');
legend(ax_v, [l_ref l_v], {'v_{ref}', 'v (estimate)'}, 'Location', 'northwest', 'Orientation', 'horizontal', 'FontSize', 6, 'AutoUpdate', 'off');
title(ax_v, 'Cart velocity PI test');

ax_x = axes(f, 'Position', [0.06 0.10 0.27 0.37]);  hold(ax_x, 'on');  grid(ax_x, 'on');  box(ax_x, 'on');
plot(ax_x, tw, xw, 'Color', c_bg, 'LineWidth', 1);
l_x = plot(ax_x, tw(1), xw(1), 'Color', c_x, 'LineWidth', 1.4);
xlim(ax_x, t_win);  ylim(ax_x, [min(xw) max(xw)] + 0.12*range(xw)*[-1 1]);
ylabel(ax_x, 'x [cm]');  xlabel(ax_x, 't [s]');

ax_cam = axes(f, 'Position', [0.36 0.02 0.63 0.96]);
h_img  = image(ax_cam, prepare_frame(frame_raw, rot_k, crop_px, downsample));
axis(ax_cam, 'image', 'off');

%% Output file (optional)
is_gif = strcmpi(out_fmt, 'gif');
if ~preview && ~is_gif
    vw_out = VideoWriter(out_file, 'MPEG-4');
    vw_out.FrameRate = fps;
    open(vw_out);
end

%% Frames
tf = (t_win(1) : 1/fps : t_win(2)).';
tic
for k = 1:numel(tf)
    if ~isvalid(f), break; end                            % figure closed: stop

    % camera frame at the same instant (frames read in order, the last one before the target)
    target = tf(k) + offset;
    while hasFrame(vr) && vr.CurrentTime <= target
        frame_raw = readFrame(vr);
    end
    h_img.CData = prepare_frame(frame_raw, rot_k, crop_px, downsample);

    % plots up to the current instant
    m = tw <= tf(k);
    set(l_ref, 'XData', tw(m), 'YData', rw(m));
    set(l_v,   'XData', tw(m), 'YData', vw(m));
    set(l_x,   'XData', tw(m), 'YData', xw(m));

    if preview
        drawnow limitrate;
        pause(max(0, (k-1)/fps - toc));                   % keep pace with real time
    else
        drawnow;
        fr = getframe(f);
        if is_gif
            im = frame2im(fr);
            if k == 1
                % one colormap for the whole GIF, from the first frame plus the plot colors,
                % and no dithering: the frames change less and the GIF compresses much better
                [~, map] = rgb2ind(im, 250);
                map = [map; c_x; c_v; c_ref; c_bg; 0 0 0; 1 1 1];
            end
            A = rgb2ind(im, map, 'nodither');
            if k == 1
                imwrite(A, map, out_file, 'gif', 'LoopCount', Inf, 'DelayTime', 1/fps);
            else
                imwrite(A, map, out_file, 'gif', 'WriteMode', 'append', 'DelayTime', 1/fps);
            end
        else
            writeVideo(vw_out, fr);
        end
    end
end

if ~preview
    if ~is_gif, close(vw_out); end
    info = dir(out_file);
    fprintf('Saved %s (%.1f MB)\n', out_file, info.bytes/1e6);
end

%% ===================== Local function =====================
function img = prepare_frame(img, rot_k, crop_px, ds)
% Rotation, crop and reduction of the camera frame.
if rot_k ~= 0, img = rot90(img, rot_k); end
if ~isempty(crop_px)
    x0 = crop_px(1);  y0 = crop_px(2);
    img = img(y0 : y0 + crop_px(4) - 1, x0 : x0 + crop_px(3) - 1, :);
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