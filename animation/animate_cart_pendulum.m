function animate_cart_pendulum(t, x, theta, varargin)
%ANIMATE_CART_PENDULUM  3D animation of the inverted pendulum on a cart from STL models,
%   with time plots on the left and the 3D scene on the right.
%
%   animate_cart_pendulum(t, x, theta)
%   animate_cart_pendulum(t, x, theta, 'phases', {0, 2.9, 'swing-up'; 2.9, 15, 'balance'})
%   animate_cart_pendulum(t, x, theta, 'forces', [F1; F2], 'force_names', {'F_1','F_2'})
%
%   t      time [s]
%   x      cart position [m]
%   theta  pendulum angle [rad] (project convention: 0 = up, positive towards +x)
%
%   The STL files are simplified visual models used only for the animation: they do not
%   match the printed parts exactly (those are in hardware/cad).
%
%   Options (name-value):
%     'stl_dir'      folder with the STL files       (default: folder stl next to this file)
%     'pivot'        center of the pivot in the STL coordinates [mm] (default [-322 -77 13.5])
%     'axis'         rotation axis of the pivot     (default [0 -1 0])
%     'rail_dir'     direction of +x along the rail (default [-1 0 0])
%                    +x of the project (side opposite the motor) is -X of the STL files;
%                    the axis is reversed with it, so that theta > 0 still tilts towards +x
%     'x_cad'        cart position x at which the cart is drawn in the STL files [m]
%                    (default []: computed from the pivot and the center of guide_rail.stl,
%                    since x = 0 is the center of the rail; 0 if guide_rail.stl is missing)
%     'theta_offset' offset on the angle [rad]      (default pi: in the STL files the pendulum hangs)
%     'speed'        playback factor                (1 = real time, 0.5 = slowed down)
%     'fps'          frames per second              (default 30)
%     'zoom'         camera zoom                    (default 1.3)
%     'view'         [azimuth elevation] in degrees (default [30 20])
%     'video'        file to save, .mp4, .gif or .avi (default '' = none); .avi is written
%                    uncompressed (large file, no quality loss: used to combine the frames
%                    with other videos, e.g. by sim_vs_hw_video.m)
%     'fig_size'     [width height] of the figure in pixels when saving a video
%                    (default [] = [1410 650] with the plots, [960 650] without)
%     'plots'        show the plots on the left     (default true)
%     'show_time'    show time and phase above the 3D scene (default true)
%     'forces'       external forces [N], one row per force, same length as t (default [] = none)
%     'force_names'  names for the legend           (default {'F_1','F_2',...})
%     'force_label'  y label of the forces plot     (default 'External forces [N]')
%     'phases'       phases of the run, cell N x 3: {t_start, t_end, 'name'; ...}
%                    colored bands in the plots + name of the current phase above the 3D scene;
%                    phases with the same name have the same color (default {})

% ======================== Options ========================
p = inputParser;
addParameter(p, 'stl_dir',      fullfile(fileparts(mfilename('fullpath')), 'stl'));
addParameter(p, 'pivot',        [-322 -77 13.5]);
addParameter(p, 'axis',         [0 -1 0]);
addParameter(p, 'rail_dir',     [-1 0 0]);
addParameter(p, 'x_cad',        []);
addParameter(p, 'theta_offset', pi);
addParameter(p, 'speed',        1);
addParameter(p, 'fps',          30);
addParameter(p, 'zoom',         1.3);
addParameter(p, 'view',         [30 20]);
addParameter(p, 'video',        '');
addParameter(p, 'fig_size',     []);
addParameter(p, 'plots',        true);
addParameter(p, 'forces',       []);
addParameter(p, 'force_names',  {});
addParameter(p, 'force_label',  'External forces [N]');
addParameter(p, 'phases',       {});
addParameter(p, 'show_time',    true);
parse(p, varargin{:});
o = p.Results;

o.pivot    = o.pivot(:).';
o.rail_dir = o.rail_dir(:).' / norm(o.rail_dir);
save_file  = ~isempty(o.video);

% Colors of the plots (the same as plot_sim_results.m)
c_x  = [0.00 0.45 0.74];          % cart position: blue
c_th = [0.85 0.33 0.10];          % pendulum angle: orange

% ============ Resampling on the frames ==================
t = t(:);  x = x(:);  theta = theta(:);
[t, iu] = unique(t);  x = x(iu);  theta = theta(iu);
tf  = (t(1) : o.speed/o.fps : t(end)).';
xf  = interp1(t, x, tf) * 1000;                  % m -> mm
thf = interp1(t, theta, tf) + o.theta_offset;

% ================ Groups of parts ========================
% Files not listed here stay fixed. Bolts: name them 'cart_bolt_*' if they move with the cart.
cart_parts     = {'encoder_mount', 'encoder_pendulum', 'belt_clamp'};
pendulum_parts = {'pendulum', 'pendulum_mass'};

% ================ Plot panels ============================
% Each panel: {data (one column per series), y label, legend names, colors (one row per series)}
panels = {};
if o.plots
    panels{end+1} = {xf / 1000, 'Cart position [m]', {}, c_x};
    panels{end+1} = {rad2deg(thf - o.theta_offset), 'Pendulum angle [deg]', {}, c_th};
    if ~isempty(o.forces)
        F = o.forces;
        if size(F, 1) == numel(iu) && size(F, 2) ~= numel(iu)
            F = F.';                              % one column per force is accepted too
        end
        F  = F(:, iu);
        Ff = interp1(t, F.', tf);                 % one column per force
        names = o.force_names;
        if isempty(names)
            names = arrayfun(@(i) sprintf('F_%d', i), 1:size(Ff, 2), 'UniformOutput', false);
        end
        panels{end+1} = {Ff, o.force_label, names, lines(size(Ff, 2))};
    end
end
nP = numel(panels);

% ================ Phases of the run ======================
nF = size(o.phases, 1);
phase_colors = zeros(nF, 3);
if nF > 0
    palette = [0.85 0.92 1.00;    % light blue
               0.87 0.96 0.87;    % light green
               1.00 0.91 0.80;    % light orange
               0.93 0.88 0.99];   % lilac
    [~, ~, id_name] = unique(o.phases(:, 3), 'stable');
    phase_colors = palette(mod(id_name - 1, size(palette, 1)) + 1, :);
end

% ======================= Scene ===========================
if save_file
    if isempty(o.fig_size), o.fig_size = [960 + 450 * (nP > 0), 650]; end
    fig = figure('Color', 'w', 'Name', 'Inverted pendulum', 'Position', [100 100 o.fig_size]);
else
    fig = figure('Color', 'w', 'Name', 'Inverted pendulum', 'WindowState', 'maximized');
end

if nP > 0
    ax = axes(fig, 'Position', [0.36 0 0.64 1]);   % plots on the left, 3D on the right
else
    ax = axes(fig, 'Position', [0 0 1 1]);
end
hold(ax, 'on');  axis(ax, 'equal', 'off');  view(ax, o.view(1), o.view(2));

h_fixed = hgtransform(ax);
h_cart  = hgtransform(ax);
h_pend  = hgtransform(h_cart);       % the pendulum inherits the translation of the cart

files = dir(fullfile(o.stl_dir, '*.stl'));
if isempty(files)
    error('No STL file found in the folder "%s".', o.stl_dir);
end

V_all = [];  V_pend = [];  h_wood = gobjects(0);
h_parts = gobjects(0);  part_names = {};
for i = 1:numel(files)
    [~, name] = fileparts(files(i).name);
    if any(strcmpi(name, cart_parts)) || startsWith(lower(name), 'cart_')
        parent = h_cart;
    elseif any(strcmpi(name, pendulum_parts))
        parent = h_pend;
    else
        parent = h_fixed;
    end

    TR = stlread(fullfile(files(i).folder, files(i).name));
    hp = patch('Faces', TR.ConnectivityList, 'Vertices', TR.Points, ...
               'FaceColor', part_color(name), 'EdgeColor', 'none', ...
               'FaceLighting', 'gouraud', 'Parent', parent);
    h_parts(end+1) = hp;  part_names{end+1} = name;          %#ok<AGROW>
    if strcmpi(name, 'base')
        h_wood = [hp, add_wood_top(parent, TR.Points)];   %#ok<AGROW>  wood grain on the top face
    end

    V_all = [V_all; TR.Points];                             %#ok<AGROW>
    if parent == h_pend, V_pend = [V_pend; TR.Points]; end  %#ok<AGROW>
end

% Position of the cart in the STL files (x = 0 is the center of the rail)
if isempty(o.x_cad)
    f_rail = fullfile(o.stl_dir, 'guide_rail.stl');
    if exist(f_rail, 'file')
        TRr = stlread(f_rail);
        rail_center = (min(TRr.Points) + max(TRr.Points))/2;
        x_cad_mm = dot(o.pivot - rail_center, o.rail_dir);
    else
        x_cad_mm = 0;
    end
else
    x_cad_mm = 1000*o.x_cad;
end
dxf = xf - x_cad_mm;                             % translation of the cart from the STL position

camlight(ax, 'headlight');  material(ax, 'dull');
light(ax, 'Style', 'infinite', 'Position', [0.3 -0.5 1], ...
      'Color', [0.45 0.45 0.45]);                % soft light from above
for i = 1:numel(h_parts)
    set(h_parts(i), part_finish(part_names{i}));    % metal, white plastic or matte
end
set(h_wood, 'AmbientStrength', 0.55, 'DiffuseStrength', 0.75, ...
            'SpecularStrength', 0.08, 'SpecularExponent', 15);   % brighter, slightly satin wood

% ============ Fixed limits of the scene ==================
% static parts + circle swept by the pendulum + cart travel
if isempty(V_pend)
    R = 0;
else
    R = max(vecnorm(V_pend - o.pivot, 2, 2));
end
ext = [min(V_all); max(V_all);
       o.pivot - R + min(0, min(dxf)) * abs(o.rail_dir);
       o.pivot + R + max(0, max(dxf)) * abs(o.rail_dir)];
marg = 10;  % mm
xlim(ax, [min(ext(:,1)) max(ext(:,1))] + [-marg marg]);
ylim(ax, [min(ext(:,2)) max(ext(:,2))] + [-marg marg]);
zlim(ax, [min(ext(:,3)) max(ext(:,3))] + [-marg marg]);
axis(ax, 'manual');
camzoom(ax, o.zoom);

title_txt = text(ax, 0.02, 0.96, '', 'Units', 'normalized', ...
                 'FontSize', 14, 'FontWeight', 'bold');
if ~o.show_time, title_txt.Visible = 'off'; end

% ============ Plots on the left ==========================
plot_lines = cell(1, nP);  plot_dots = cell(1, nP);
if nP > 0
    left = 0.06;  wid = 0.27;            % left column
    top = 0.94;  bottom = 0.08;  gap = 0.07;
    h = (top - bottom - gap*(nP-1)) / nP;
    for j = 1:nP
        yb = top - j*h - (j-1)*gap;
        a  = axes(fig, 'Position', [left yb wid h]);
        [plot_lines{j}, plot_dots{j}] = prepare_plot(a, tf, panels{j}{1}, panels{j}{2}, ...
                                                     panels{j}{3}, panels{j}{4}, ...
                                                     o.phases, phase_colors, j == 1);
        if j == nP, xlabel(a, 't [s]'); end
    end
end

% ================ Video (optional) =======================
is_gif = false;
if save_file
    [~, ~, ext_file] = fileparts(o.video);
    is_gif = strcmpi(ext_file, '.gif');
    if ~is_gif
        if strcmpi(ext_file, '.avi')
            vw = VideoWriter(o.video, 'Uncompressed AVI');
        else
            vw = VideoWriter(o.video, 'MPEG-4');
        end
        vw.FrameRate = o.fps;
        open(vw);
    end
end

% ===================== Animation =========================
tic
for k = 1:numel(tf)
    if ~isvalid(fig), break; end          % figure closed: stop

    h_cart.Matrix = makehgtform('translate', o.rail_dir * dxf(k));
    h_pend.Matrix = makehgtform('translate', o.pivot) * ...
                    makehgtform('axisrotate', o.axis, thf(k)) * ...
                    makehgtform('translate', -o.pivot);
    phase_name = '';
    for f = 1:nF
        if tf(k) >= o.phases{f, 1} && tf(k) <= o.phases{f, 2}
            phase_name = o.phases{f, 3};
            break
        end
    end
    if isempty(phase_name)
        title_txt.String = sprintf('t = %.2f s', tf(k));
    else
        title_txt.String = sprintf('t = %.2f s  -  %s', tf(k), phase_name);
    end

    for j = 1:nP
        Y = panels{j}{1};
        for s = 1:size(Y, 2)
            set(plot_lines{j}(s), 'XData', tf(1:k), 'YData', Y(1:k, s));
            set(plot_dots{j}(s),  'XData', tf(k),   'YData', Y(k, s));
        end
    end

    if save_file
        drawnow;
        fr = getframe(fig);
        if is_gif
            [A, map] = rgb2ind(frame2im(fr), 256);
            if k == 1
                imwrite(A, map, o.video, 'gif', 'LoopCount', Inf, 'DelayTime', 1/o.fps);
            else
                imwrite(A, map, o.video, 'gif', 'WriteMode', 'append', 'DelayTime', 1/o.fps);
            end
        else
            writeVideo(vw, fr);
        end
    else
        drawnow limitrate;
        pause(max(0, (k-1)/o.fps - toc));  % keep pace with real time
    end
end

if save_file && ~is_gif, close(vw); end
end

% =========================================================
function [l, m] = prepare_plot(a, tt, Y, y_label, names, colors, phases, phase_colors, with_phase_names)
% Colored bands of the phases in the background; for each series (column of Y):
% full trace in light grey, line that advances in time and current point.
hold(a, 'on');  grid(a, 'on');  box(a, 'on');
set(a, 'Layer', 'top');                 % grid above the colored bands

% limits fixed first, so that the bands cover the whole height
xlim(a, [tt(1) tt(end)]);
r = [min(Y(:)) max(Y(:))];
if diff(r) == 0, r = r + [-1 1]; end
ylim(a, r + [-0.08 0.08] * diff(r));
yl = ylim(a);

for f = 1:size(phases, 1)
    t0 = phases{f, 1};  t1 = phases{f, 2};
    patch(a, [t0 t1 t1 t0], yl([1 1 2 2]), phase_colors(f, :), ...
          'EdgeColor', 'none', 'HandleVisibility', 'off');
    if with_phase_names
        text(a, (t0 + t1)/2, yl(2), phases{f, 3}, ...
             'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', ...
             'FontSize', 9, 'Color', [0.35 0.35 0.35]);
    end
end

l = gobjects(1, size(Y, 2));  m = gobjects(1, size(Y, 2));
for s = 1:size(Y, 2)
    plot(a, tt, Y(:, s), 'Color', [0.87 0.87 0.87], 'LineWidth', 1, ...
         'HandleVisibility', 'off');
end
for s = 1:size(Y, 2)
    c = colors(min(s, size(colors, 1)), :);
    l(s) = plot(a, tt(1), Y(1, s), 'Color', c, 'LineWidth', 1.8);
    m(s) = plot(a, tt(1), Y(1, s), 'o', 'Color', c, 'MarkerFaceColor', c, ...
                'MarkerSize', 5, 'HandleVisibility', 'off');
end
ylabel(a, y_label);
if ~isempty(names)
    legend(a, l, names, 'Location', 'best', 'AutoUpdate', 'off');
end
end

% =========================================================
function hs = add_wood_top(parent, P)
% Procedural wood grain (fir) drawn as a texture just above the top face of the base,
% with the grain along the longest side of the board. Fixed seed: same look at every run.
lo = min(P);  hi = max(P);
[~, i_long] = max(hi(1:2) - lo(1:2));            % 1 = grain along X, 2 = along Y
nL = 800;  nW = 200;                              % texture size (along / across the grain)
rs = RandStream('mt19937ar', 'Seed', 7);
w  = linspace(0, 1, nW).';                        % across the grain
smooth = @(n, k) conv(randn(rs, 1, n + 2*k), ones(1, k)/k, 'same');
bend = smooth(nL, 200);  bend = bend(201:end-200);  bend = bend/std(bend);   % slow bending
warp = w + 0.025*sin(2*pi*3*w + 1.3) + 0.012*sin(2*pi*7*w + 0.4);           % irregular spacing
G     = 15*(warp + 0.006*bend);
rings = (0.5 + 0.5*sin(2*pi*G)).^10;              % thin dark lines (late wood)
fine  = conv2(randn(rs, nW, nL), ones(1, 60)/60, 'same');      fine  = fine/std(fine(:));
broad = conv2(randn(rs, nW, nL), ones(15, 200)/3000, 'same');  broad = broad/std(broad(:));
a     = min(max(0.5*rings + 0.05*fine + 0.06*broad + 0.1, 0), 1);   % 0 = light, 1 = dark
light_w = reshape([0.92 0.78 0.56], 1, 1, 3);
dark_w  = reshape([0.66 0.46 0.27], 1, 1, 3);
img = (1 - a).*light_w + a.*dark_w;               % nW x nL x 3
if i_long == 2
    img = permute(img, [2 1 3]);                  % rows along Y = along the grain
end
[X, Y] = meshgrid([lo(1) hi(1)], [lo(2) hi(2)]);
Z = (hi(3) + 0.05)*ones(2);                       % just above the top face
hs = surface(X, Y, Z, 'CData', img, 'FaceColor', 'texturemap', 'EdgeColor', 'none', ...
             'FaceLighting', 'gouraud', 'Parent', parent);
end

% =========================================================
function c = part_color(name)
% Colors by part name; parts not listed are light grey.
name = lower(name);
if contains(name, 'bolt')
    c = [0.62 0.63 0.66];                       % steel bolts
    return
end
switch name
    case 'base'
        c = [0.86 0.69 0.47];                   % wooden base (fir), sides
    case {'motor_flange', 'idler_tensioner', 'idler_tensioner_base', ...
          'encoder_mount', 'belt_clamp'}
        c = [0.96 0.96 0.95];                   % printed parts (white)
    case {'guide_rail', 'pendulum', 'pendulum_mass'}
        c = [0.74 0.75 0.78];                   % steel: rail, threaded rod, end mass
    case {'motor_pulley', 'idler_pulley'}
        c = [0.83 0.85 0.88];                   % aluminium pulleys
    case {'belt', 'encoder_pendulum'}
        c = [0.10 0.10 0.10];                   % black
    case 'dc_motor'
        c = [0.45 0.46 0.48];
    otherwise
        c = [0.88 0.88 0.88];
end
end

% =========================================================
function f = part_finish(name)
% Lighting properties by part name: metal (bright highlights), white plastic, matte.
name = lower(name);
metal   = struct('AmbientStrength', 0.35, 'DiffuseStrength', 0.55, ...
                 'SpecularStrength', 0.9, 'SpecularExponent', 20, ...
                 'SpecularColorReflectance', 0.6);
plastic = struct('AmbientStrength', 0.40, 'DiffuseStrength', 0.60, ...
                 'SpecularStrength', 0.15, 'SpecularExponent', 10, ...
                 'SpecularColorReflectance', 1);
matte   = struct('AmbientStrength', 0.35, 'DiffuseStrength', 0.65, ...
                 'SpecularStrength', 0.05, 'SpecularExponent', 10, ...
                 'SpecularColorReflectance', 1);
if contains(name, 'bolt') || any(strcmp(name, {'guide_rail', 'pendulum', 'pendulum_mass', ...
                                               'motor_pulley', 'idler_pulley', 'dc_motor'}))
    f = metal;
elseif any(strcmp(name, {'motor_flange', 'idler_tensioner', 'idler_tensioner_base', ...
                         'encoder_mount', 'belt_clamp'}))
    f = plastic;
else
    f = matte;
end
end