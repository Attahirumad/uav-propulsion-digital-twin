function H = rig_draw(ax, opts)
%RIG_DRAW Draw the bench rig from ../cad/viz meshes into axes AX.
%   H = rig_draw(ax) returns handles: H.rotor (hgtransform spinning about
%   the motor axis), H.blur (prop disc), H.thrust (arrow), H.parts (patches).
%   opts.guard (true) shows the prop guard, opts.lid (true) the box lid.
if nargin < 2, opts = struct(); end
if ~isfield(opts,'guard'), opts.guard = true; end
if ~isfield(opts,'lid'),   opts.lid   = true; end

here = fileparts(mfilename('fullpath'));
vdir = fullfile(here, '..', 'cad', 'viz');
man  = jsondecode(fileread(fullfile(vdir, 'manifest.json')));
o    = man.axis_origin_mm(:)'; d = man.axis_dir(:)';

hold(ax, 'on');
H.parts = gobjects(0);
H.static = hgtransform(ax);
H.rotor_base = hgtransform(ax);
% local rotor frame (axis +Z) -> world: rotate -90 deg about Y, translate to o
H.rotor_base.Matrix = makehgtform('translate', o) * makehgtform('yrotate', -pi/2);
H.rotor = hgtransform(H.rotor_base);

for k = 1:numel(man.parts)
    p = man.parts(k);
    if ~opts.guard && strcmp(p.group, 'guard'), continue; end
    if ~opts.lid && strcmp(p.name, 'electronics_lid'), continue; end
    TR = stlread(fullfile(vdir, p.file));
    par = H.static; alpha = 1;
    if strcmp(p.group, 'rotor_local'), par = H.rotor; end
    if strcmp(p.group, 'guard'), alpha = 0.55; end
    h = patch(par, 'Faces', TR.ConnectivityList, 'Vertices', TR.Points, ...
        'FaceColor', p.color(:)', 'EdgeColor', 'none', 'FaceAlpha', alpha, ...
        'FaceLighting', 'gouraud', 'AmbientStrength', 0.45, 'DiffuseStrength', 0.7, ...
        'SpecularStrength', 0.35, 'Tag', p.name);
    H.parts(end+1) = h;
end

% translucent "motion blur" disc in the prop plane, opacity follows rpm
th = linspace(0, 2*pi, 90);
r  = 127;
H.blur = patch(H.rotor_base, 'XData', r*cos(th), 'YData', r*sin(th), 'ZData', 46*ones(size(th)), ...
    'FaceColor', [0.55 0.75 1.0], 'EdgeColor', [0.3 0.6 1.0], 'FaceAlpha', 0, 'EdgeAlpha', 0, ...
    'LineWidth', 1, 'Tag', 'prop_blur');

% thrust arrow (along +X from the motor carriage), scaled in update
H.thrust = quiver3(ax, 6, 0, o(3), 0, 0, 0, 0, 'Color', [0.1 0.85 0.4], 'LineWidth', 4, ...
    'MaxHeadSize', 0.8, 'Tag', 'thrust_arrow');
H.axis_origin = o; H.axis_dir = d;

axis(ax, 'equal');
xlim(ax, [-110 135]); ylim(ax, [-160 160]); zlim(ax, [-10 330]);
view(ax, [-35 16]);
camzoom(ax, 1.45);
camlight(ax, 'headlight'); camlight(ax, -60, 30); lighting(ax, 'gouraud');
xlabel(ax, 'X thrust axis (mm)'); ylabel(ax, 'Y (mm)'); zlabel(ax, 'Z (mm)');
end
