function mounting_guide()
%MOUNTING_GUIDE Render the illustrated sensor-mounting guide from the rig CAD.
%   Writes docs/mounting_guide/Sensor_Mounting_Guide.pdf (+ one PNG per page).
%   Pages: overview, load cell, HX711, MPU6050, FC-51, BMP280, wiring, cables.

here = fileparts(mfilename('fullpath'));
out  = fullfile(here, '..', 'docs', 'mounting_guide');
if ~exist(out, 'dir'), mkdir(out); end
pdf = fullfile(out, 'Sensor_Mounting_Guide.pdf');
if exist(pdf, 'file'), delete(pdf); end

C = struct('mpu', [0.15 0.45 0.95], 'fc', [0.00 0.75 0.85], 'bmp', [0.70 0.25 0.85], ...
           'hx', [0.15 0.70 0.30], 'lc', [0.95 0.60 0.10], 'esp', [0.10 0.25 0.60], ...
           'mount', [0.95 0.45 0.10], 'cable', [0.85 0.10 0.10]);

%% 1 Overview ------------------------------------------------------------------
[f, ax, axc, tx] = page('1 / 8   Where every sensor goes');
H = rig_draw(ax, struct('guard', false, 'lid', true));
hl(H, {'mpu6050','fc51','bme280','load_cell','electronics_box','electronics_lid','rotor_marker'}, ...
   {C.mpu, C.fc, C.bmp, C.lc, [], [], [1 1 1]});
spinMarkerUp(H);
set(findobj(H.parts, 'Tag', 'electronics_box'), 'FaceAlpha', 0.30);
set(findobj(H.parts, 'Tag', 'electronics_lid'), 'FaceAlpha', 0.30);
view(ax, [-35 22]); fit(ax, [-70 125 -60 100 0 250]);
callout(ax, [0 27 161],   [30 65 55],   'MPU6050  (vibration)', C.mpu);
callout(ax, [-34 0 215],  [-45 -40 15], 'FC-51  (rpm)', C.fc);
callout(ax, [100 88 72],  [15 10 75],   'BMP280  (air density)', C.bmp);
callout(ax, [6 0 100],    [-15 -95 -5], 'Load cell  (thrust, Saturday)', C.lc);
callout(ax, [60 70 30],   [35 -75 -40], 'Box: ESP32 + HX711', C.esp);
context(axc, 'electronics_box');
steps(tx, {
 'ORDER OF WORK'
 '  1  Load cell between tower and carriage (Sat)'
 '  2  HX711 inside the electronics box'
 '  3  MPU6050 on the carriage wing'
 '  4  FC-51 on the carriage tab + tape on bell'
 '  5  BMP280 on the lid mast'
 '  6  Wire everything to the ESP32 (page 7)'
 '  7  Route cables, re-run sensor_check (page 8)'
 ''
 'YOU NEED'
 '  M4 x 20 (4), M3 x 12 (6) + nuts, hex keys'
 '  reflective tape, zip ties, thin foam tape'
 '  multimeter, the 3 soldered sensors, HX711'
 ''
 'RULES'
 '  USB unplugged while wiring.'
 '  No battery / ESC / motor power today.'
 '  Every sensor uses 3V3, never 5V.'});
save_page(f, out, pdf, 1);

%% 2 Load cell ---------------------------------------------------------------------
[f, ax, axc, tx] = page('2 / 8   Load cell: the only link between motor and frame');
H = rig_draw(ax, struct('guard', false, 'lid', true));
hl(H, {'load_cell','load_cell_tower','motor_carriage'}, {C.lc, [0.55 0.58 0.62], [0.55 0.58 0.62]});
set(findobj(H.parts, 'Tag', 'load_cell_tower'), 'FaceAlpha', 0.45);
set(findobj(H.parts, 'Tag', 'motor_carriage'), 'FaceAlpha', 0.45);
view(ax, [-30 12]); fit(ax, [-40 75 -45 45 40 210]);
quiver3(ax, 6, 0, 175, 45, 0, 0, 0, 'Color', [0.1 0.75 0.3], 'LineWidth', 4, 'MaxHeadSize', 0.6);
text(ax, 55, 0, 182, 'THRUST  +X', 'Color', [0.1 0.6 0.25], 'FontWeight', 'bold', 'FontSize', 12);
for z = [65 80],  bolt(ax, [27 0 z],  [1 0 0]); end
for z = [120 135], bolt(ax, [-13 0 z], [-1 0 0]); end
callout(ax, [27 0 72],   [30 -40 -25], '2 x M4x20 from +X side (bottom end)', [0.2 0.2 0.2]);
callout(ax, [-13 0 128], [-25 -45 10], '2 x M4x20 from -X side (top end)', [0.2 0.2 0.2]);
callout(ax, [6 0 100],   [35 45 0], 'gap: middle of the bar touches NOTHING', C.lc);
context(axc, 'load_cell');
steps(tx, {
 '1  Find the arrow on the load cell. It must'
 '   point along +X (toward the electronics box),'
 '   i.e. the direction the thrust pushes.'
 '2  Bottom end -> tower pad: 2 x M4x20 inserted'
 '   from the +X (box) side. Cable exits DOWN.'
 '3  Top end -> carriage pad: 2 x M4x20 from the'
 '   -X (motor) side.'
 '4  Tighten firmly; do not crush the bar.'
 ''
 'CHECK'
 '  Only the two END pads touch the bar.'
 '  Push the carriage toward +X with one finger:'
 '  it moves a hair and springs back, no rubbing.'
 '  Guard, cables and box never touch the'
 '  carriage (they would steal thrust).'});
save_page(f, out, pdf, 2);

%% 3 HX711 --------------------------------------------------------------------------
[f, ax, axc, tx] = page('3 / 8   HX711 amplifier in the electronics box');
H = rig_draw(ax, struct('guard', false, 'lid', false));
hl(H, {'hx711','load_cell','esp32','electronics_box','load_cell_tower'}, {C.hx, C.lc, C.esp, [], []});
set(findobj(H.parts, 'Tag', 'electronics_box'), 'FaceAlpha', 0.30);
set(findobj(H.parts, 'Tag', 'load_cell_tower'), 'FaceAlpha', 0.30);
view(ax, [-25 38]); fit(ax, [-10 115 -40 100 0 150]);
cable(ax, [6 0 60; 18 0 47; 22 0 20; 22 20 6; 30 38 6; 45 52 8; 70 64 9], C.lc);
callout(ax, [86 64 9], [20 40 40], 'HX711 on its 4 standoffs', C.hx);
callout(ax, [40 64 10], [-30 45 45], 'ESP32 DevKit', C.esp);
callout(ax, [20 0 46], [-35 -35 20], 'cable down through the tower slot', C.lc);
context(axc, 'hx711');
steps(tx, {
 'LOAD CELL -> HX711 (screw terminals / pins)'
 '   red   -> E+      black -> E-'
 '   white -> A-      green -> A+'
 '   (if thrust reads negative: swap A- / A+)'
 ''
 'HX711 -> ESP32'
 '   VCC -> 3V3 rail     GND -> GND rail'
 '   DT  -> GPIO 16      SCK -> GPIO 17'
 ''
 'STEPS'
 '1  Fix the HX711 on the standoffs (M2.5 / glue).'
 '2  Route the load-cell cable down the tower slot'
 '   and along the base channel into the box.'
 '3  Leave a soft loop at the bar: a tight cable'
 '   adds force and corrupts the reading.'
 '4  Set USE_HX711 1 in sensor_check.ino, upload,'
 '   t = tare, then hang a known mass and type'
 '   c<grams> (e.g. c200). Note HX_SCALE.'});
save_page(f, out, pdf, 3);

%% 4 MPU6050 ------------------------------------------------------------------------
[f, ax, axc, tx] = page('4 / 8   MPU6050 on the carriage wing (+Y side)');
H = rig_draw(ax, struct('guard', false, 'lid', true));
hl(H, {'mpu6050','motor_carriage','rotor_bell','load_cell'}, {C.mpu, C.mount, [0.75 0.1 0.1], C.lc});
set(findobj(H.parts, 'Tag', 'load_cell'), 'FaceAlpha', 0.35);
view(ax, [150 14]); fit(ax, [-45 40 -10 75 125 205]);
callout(ax, [0 27.6 166],   [5 30 25],   'GY-521 board, chip facing out (+Y)', C.mpu);
callout(ax, [-10 27.6 161], [-15 30 -28], 'M3 hole',  [0.2 0.2 0.2]);
callout(ax, [5 27.6 161],   [20 30 -28],  'M3 hole (15 mm pitch)', [0.2 0.2 0.2]);
cable(ax, [11 27.6 160; 22 32 150; 25 36 120; 24 40 70], C.cable);
context(axc, 'mpu6050');
steps(tx, {
 '1  Hold the board flat against the wing face,'
 '   pins toward +X (toward the load cell side).'
 '2  Fix with 2 x M3 + nuts, or thin double-sided'
 '   foam tape pressed hard for 30 s.'
 '   A loose board measures its own rattle.'
 '3  Wires (VCC GND SCL SDA) leave toward +X/down.'
 '   Twist SDA+SCL loosely with GND, keep < 30 cm.'
 '4  Tie the wire to the FRAME side with a soft'
 '   loop: never pull on the carriage.'
 ''
 'CHECK (sensor_check)'
 '   0x68 found, |a| = 9.8 m/s2 at rest,'
 '   p-p < 0.5 when nobody touches the rig,'
 '   tapping the carriage raises p-p.'});
save_page(f, out, pdf, 4);

%% 5 FC-51 --------------------------------------------------------------------------
[f, ax, axc, tx] = page('5 / 8   FC-51 above the motor bell + reflective marker');
H = rig_draw(ax, struct('guard', false, 'lid', true));
hl(H, {'fc51','motor_carriage','rotor_bell','rotor_marker'}, {C.fc, C.mount, [0.75 0.1 0.1], [1 1 1]});
set(findobj(H.parts, 'Tag', 'rotor_marker'), 'EdgeColor', [0 0 0]);
spinMarkerUp(H);
view(ax, [-20 8]); fit(ax, [-60 5 -30 30 150 240]);
plot3(ax, [-30 -30], [-9 -9], [189 193], 'k-', 'LineWidth', 3);
callout(ax, [-30 -9 191], [20 -15 12], '3-6 mm gap', [0.8 0.1 0.1]);
callout(ax, [-34 0 218], [10 -35 15], 'FC-51 on the tab, IR pair DOWN', C.fc);
callout(ax, [-36.5 0 217], [-20 -30 20], 'M3 in the slot: slide to set the gap', [0.2 0.2 0.2]);
callout(ax, [-40 0 189.5], [2 -30 -30], 'ONE strip of reflective tape on the bell', [0.3 0.3 0.3]);
context(axc, 'fc51');
steps(tx, {
 '1  Clean the bell, stick ONE strip of reflective'
 '   tape (about 6 x 20 mm) along the bell.'
 '   Matt black tape around it helps.'
 '2  Bolt the FC-51 to the tab with 1 x M3 through'
 '   the slot; IR LEDs point DOWN at the bell.'
 '3  Slide it to a 3-6 mm gap above the bell.'
 '4  Turn the bell slowly by hand: the signal LED'
 '   must light ONLY on the tape.'
 '   Adjust the blue pot if it also sees metal.'
 ''
 'CHECK (sensor_check)'
 '   10 hand turns = 10 edges (not 20!)'
 '   Bell must spin freely - nothing touches it.'});
save_page(f, out, pdf, 5);

%% 6 BMP280 -------------------------------------------------------------------------
[f, ax, axc, tx] = page('6 / 8   BMP280 on the lid mast (clean, still air)');
H = rig_draw(ax, struct('guard', false, 'lid', true));
hl(H, {'bme280','electronics_lid','electronics_box','esc'}, {C.bmp, C.mount, [], [0.1 0.1 0.12]});
set(findobj(H.parts, 'Tag', 'electronics_box'), 'FaceAlpha', 0.35);
view(ax, [-55 22]); fit(ax, [40 120 20 110 0 95]);
callout(ax, [100 89 72], [-30 25 20], 'BMP280 board on the mast', C.bmp);
callout(ax, [100 86 50], [-35 -20 -5], 'mast: wires run down inside', [0.2 0.2 0.2]);
callout(ax, [97 0 8],    [-55 -15 35], 'ESC: heat source, keep away', [0.2 0.2 0.2]);
context(axc, 'bme280');
steps(tx, {
 '1  Fix the BMP280 on the mast plate (M2.5 or a'
 '   dab of hot glue on the board EDGE only -'
 '   never cover the sensor hole).'
 '2  6 wires down the mast into the box:'
 '      VCC -> 3V3     GND -> GND'
 '      SCL -> GPIO 22 SDA -> GPIO 21'
 '      CSB -> 3V3     SDO -> GND   (addr 0x76)'
 '3  It must sit out of the prop wash and away'
 '   from the ESC, ESP32 and battery.'
 ''
 'CHECK (sensor_check)'
 '   chip at 0x76: ID 0x58 = BMP280'
 '   T room temp, p ~ 101 000 Pa, rho 1.10-1.25'
 '   no 179.9 C glitch lines'});
save_page(f, out, pdf, 6);

%% 7 Wiring ---------------------------------------------------------------------------
f = figure('Visible', 'off', 'Color', 'w', 'Position', [0 0 1600 1000]);
ax = axes(f, 'Position', [0.03 0.04 0.94 0.86]); hold(ax, 'on'); axis(ax, 'off'); axis(ax, [0 100 0 62]);
annotation(f, 'textbox', [0.03 0.92 0.9 0.06], 'String', '7 / 8   Wiring: everything shares the 3V3 and GND rails', ...
    'FontSize', 20, 'FontWeight', 'bold', 'EdgeColor', 'none');
wiring(ax);
save_page(f, out, pdf, 7);

%% 8 Cables + final check ----------------------------------------------------------------
[f, ax, axc, tx] = page('8 / 8   Cable routing and the final check');
H = rig_draw(ax, struct('guard', true, 'lid', true));
hl(H, {'mpu6050','fc51','bme280','load_cell','electronics_box','electronics_lid'}, {C.mpu, C.fc, C.bmp, C.lc, [], []});
for g = findobj(H.parts, '-regexp', 'Tag', 'guard_quadrant'), set(g, 'FaceAlpha', 0.08); end
view(ax, [-40 22]); fit(ax, [-100 125 -80 110 0 300]);
cable(ax, [11 27.6 160; 22 32 150; 25 36 120; 24 40 70; 24 45 37], C.cable);                     % MPU
cable(ax, [-34 7 225; -20 12 236; -5 18 230; 10 30 200; 24 42 120; 26 46 37], C.cable);           % FC-51
cable(ax, [6 0 60; 18 0 47; 22 0 20; 22 20 6; 30 38 6], C.lc);                                  % load cell
callout(ax, [-5 18 230], [-60 40 40], 'soft loops at the carriage', C.cable);
callout(ax, [-58 0 175], [-40 -60 60], 'prop disc: NO cables here', [0.8 0.1 0.1]);
context(axc, 'motor_carriage');
steps(tx, {
 'ROUTING'
 '  Sensor cables run BEHIND the carriage (+X),'
 '  down the +Y side, into the box glands.'
 '  Soft loop where they leave the carriage;'
 '  zip-tie them to the frame, not the carriage.'
 '  Keep them away from the 3 thick motor wires.'
 '  Nothing inside the guard / prop disc.'
 ''
 'FINAL CHECK (USB only, no battery)'
 '  [ ] scan: 0x68 + 0x76 (and HX711 ready)'
 '  [ ] MPU |a| ~ 9.8, quiet p-p < 0.5'
 '  [ ] BMP280 steady, rho 1.10-1.25'
 '  [ ] FC-51: 10 turns = 10 edges'
 '  [ ] load cell ~ 0 g, +reading when you push'
 '      the carriage toward +X, back to 0'
 '  [ ] bell spins freely, carriage springs back'
 '  Then: flash esp32_twin_rig.ino (runbook).'});
save_page(f, out, pdf, 8);
fprintf('Saved %s\n', pdf);
end

% =============================================================================== helpers
function [f, ax, axc, tx] = page(ttl)
f = figure('Visible', 'off', 'Color', 'w', 'Position', [0 0 1600 1000]);
annotation(f, 'textbox', [0.02 0.93 0.96 0.06], 'String', ttl, 'FontSize', 20, 'FontWeight', 'bold', 'EdgeColor', 'none');
annotation(f, 'textbox', [0.02 0.005 0.96 0.03], 'String', ...
    'A2217 propulsion digital twin  -  rig CAD: Project/cad (dimensions may differ slightly from your printed parts)', ...
    'FontSize', 9, 'Color', [0.45 0.45 0.45], 'EdgeColor', 'none');
ax  = axes(f, 'Position', [0.01 0.05 0.60 0.87]);
axc = axes(f, 'Position', [0.64 0.62 0.34 0.30]);
tx  = axes(f, 'Position', [0.64 0.04 0.34 0.56]); axis(tx, 'off');
end

function hl(H, names, cols)
% highlight the named parts (own colour if [] given), ghost everything else
for p = H.parts(:)'
    k = find(strcmp(p.Tag, names), 1);
    if isempty(k)
        set(p, 'FaceAlpha', 0.10, 'FaceColor', [0.72 0.75 0.80]);
    else
        set(p, 'FaceAlpha', 1);
        if ~isempty(cols{k}), set(p, 'FaceColor', cols{k}); end
    end
end
set(H.blur, 'FaceAlpha', 0, 'EdgeAlpha', 0); set(H.thrust, 'Visible', 'off');
grid(H.thrust.Parent, 'off'); axis(H.thrust.Parent, 'off');
end

function spinMarkerUp(H)
% rotate the rotor so the reflective marker faces the FC-51 (+Z)
H.rotor.Matrix = makehgtform('zrotate', -pi/2);
end

function fit(ax, b)
axis(ax, 'equal'); xlim(ax, b(1:2)); ylim(ax, b(3:4)); zlim(ax, b(5:6));
ax.CameraViewAngleMode = 'auto';
end

function callout(ax, p, d, txt, col)
q = p + d;
plot3(ax, [p(1) q(1)], [p(2) q(2)], [p(3) q(3)], '-', 'Color', [0.15 0.15 0.15], 'LineWidth', 1.2);
plot3(ax, p(1), p(2), p(3), 'o', 'MarkerSize', 7, 'MarkerFaceColor', col, 'MarkerEdgeColor', 'k');
text(ax, q(1), q(2), q(3), [' ' txt ' '], 'FontSize', 12, 'FontWeight', 'bold', 'Color', [0.1 0.1 0.1], ...
    'BackgroundColor', [1 1 1 ]*0.97, 'EdgeColor', col, 'LineWidth', 1.5, 'Margin', 3);
end

function bolt(ax, p, dir)
plot3(ax, p(1) + [0 10*dir(1)], p(2) + [0 0], p(3) + [0 0], '-', 'Color', [0.3 0.3 0.3], 'LineWidth', 5);
plot3(ax, p(1) + 10*dir(1), p(2), p(3), 'o', 'MarkerSize', 10, 'MarkerFaceColor', [0.4 0.4 0.4], 'MarkerEdgeColor', 'k');
end

function cable(ax, pts, col)
t = linspace(0, 1, size(pts, 1)); tt = linspace(0, 1, 60);
c = interp1(t, pts, tt, 'pchip');
plot3(ax, c(:,1), c(:,2), c(:,3), '-', 'Color', col, 'LineWidth', 3);
end

function context(ax, focus)
% small whole-rig view with the focus part in red
H = rig_draw(ax, struct('guard', true, 'lid', true));
for p = H.parts(:)'
    if strcmp(p.Tag, focus), set(p, 'FaceColor', [0.9 0.1 0.1], 'FaceAlpha', 1);
    else, set(p, 'FaceAlpha', 0.35); end
end
set(H.blur, 'FaceAlpha', 0, 'EdgeAlpha', 0); set(H.thrust, 'Visible', 'off');
axis(ax, 'off'); view(ax, [-40 20]); fit(ax, [-110 125 -150 150 -10 320]);
h = findobj(H.parts, 'Tag', focus);
if ~isempty(h)                                      % ring so small parts are visible
    c = mean(h.Vertices, 1);
    plot3(ax, c(1), c(2), c(3), 'o', 'MarkerSize', 22, 'LineWidth', 3, 'Color', [0.9 0.05 0.05]);
end
title(ax, 'whole rig (red ring = this step)', 'FontSize', 11, 'FontWeight', 'normal');
end

function steps(ax, lines)
text(ax, 0, 1, lines, 'Units', 'normalized', 'VerticalAlignment', 'top', 'FontName', 'Consolas', ...
    'FontSize', 13, 'Interpreter', 'none');
end

function save_page(f, out, pdf, n)
exportgraphics(f, fullfile(out, sprintf('page%d.png', n)), 'Resolution', 110);
exportgraphics(f, pdf, 'Append', true, 'ContentType', 'image', 'Resolution', 150);
close(f);
end

function wiring(ax)
W = struct('v3', [0.85 0.1 0.1], 'gnd', [0.1 0.1 0.1], 'sda', [0.1 0.4 0.9], 'scl', [0.95 0.75 0.1], ...
           'io', [0.1 0.65 0.3], 'dt', [0.95 0.5 0.1], 'sck', [0.6 0.2 0.8]);
blk = @(x, y, w, h, name, col) [rectangle(ax, 'Position', [x y w h], 'Curvature', 0.05, 'FaceColor', col, 'EdgeColor', 'k', 'LineWidth', 1.5), ...
    text(ax, x + w/2, y + h + 1.2, name, 'HorizontalAlignment', 'center', 'FontSize', 14, 'FontWeight', 'bold')];
pin = @(x, y, name, side) text(ax, x + side*0.6, y, name, 'FontSize', 11, 'HorizontalAlignment', ternary(side > 0, 'left', 'right'), 'FontName', 'Consolas');
wire = @(xy, col) plot(ax, xy(:,1), xy(:,2), '-', 'Color', col, 'LineWidth', 2.8);
dot  = @(x, y, col) plot(ax, x, y, 'o', 'MarkerSize', 6, 'MarkerFaceColor', col, 'MarkerEdgeColor', col);

% ESP32
blk(2, 6, 14, 48, 'ESP32 DevKit', [0.85 0.90 1.0]);
ep = struct('v3', 50, 'gnd', 46, 'sda', 40, 'scl', 36, 'io27', 30, 'dt', 24, 'sck', 20);
lbl = {'3V3', 'GND', 'GPIO21 SDA', 'GPIO22 SCL', 'GPIO27', 'GPIO16', 'GPIO17'};
f = fieldnames(ep);
for k = 1:numel(f), pin(16, ep.(f{k}), lbl{k}, -1); dot(16, ep.(f{k}), [0.3 0.3 0.3]); end
text(ax, 9, 9, {'GPIO18 -> ESC (later)', 'GPIO34 -> divider (later)'}, 'HorizontalAlignment', 'center', 'FontSize', 10, 'Color', [0.4 0.4 0.4]);

% breadboard rails
rectangle(ax, 'Position', [24 2 6 56], 'FaceColor', [0.96 0.96 0.96], 'EdgeColor', [0.6 0.6 0.6]);
plot(ax, [26 26], [3 57], '-', 'Color', W.v3, 'LineWidth', 4); plot(ax, [28 28], [3 57], '-', 'Color', W.gnd, 'LineWidth', 4);
text(ax, 26, 59, '+', 'Color', W.v3, 'FontSize', 16, 'FontWeight', 'bold', 'HorizontalAlignment', 'center');
text(ax, 28, 59, '-', 'Color', W.gnd, 'FontSize', 16, 'FontWeight', 'bold', 'HorizontalAlignment', 'center');
text(ax, 27, 0.6, 'breadboard rails', 'HorizontalAlignment', 'center', 'FontSize', 10);
wire([16 50; 26 50], W.v3); wire([16 46; 28 46], W.gnd);
% bus rows for I2C
plot(ax, [34 34], [8 57], ':', 'Color', W.sda, 'LineWidth', 2); plot(ax, [36 36], [8 57], ':', 'Color', W.scl, 'LineWidth', 2);
text(ax, 34, 7, {'row 1', 'SDA'}, 'HorizontalAlignment', 'center', 'FontSize', 9, 'Color', W.sda);
text(ax, 36.6, 7, {'row 2', 'SCL'}, 'HorizontalAlignment', 'left', 'FontSize', 9, 'Color', [0.6 0.45 0]);
wire([16 40; 34 40], W.sda); wire([16 36; 36 36], W.scl);

% sensors: name, y0, pins {name, kind}
S = {
 'MPU6050  (0x68)', 47, {'VCC','v3'; 'GND','gnd'; 'SCL','scl'; 'SDA','sda'}
 'BMP280  (0x76)',  25, {'VCC','v3'; 'GND','gnd'; 'SCL','scl'; 'SDA','sda'; 'CSB','v3'; 'SDO','gnd'}
 'FC-51',           15, {'VCC','v3'; 'GND','gnd'; 'OUT','io27'}
 'HX711',            1, {'VCC','v3'; 'GND','gnd'; 'DT','dt'; 'SCK','sck'}};
for s = 1:size(S, 1)
    p = S{s, 3}; n = size(p, 1); h = 2.2*n + 1; y0 = S{s, 2};
    blk(52, y0, 13, h, S{s, 1}, [0.95 0.95 0.95]);
    for k = 1:n
        y = y0 + h - 1.5 - (k-1)*2.2;
        pin(52, y, p{k, 1}, +1); dot(52, y, [0.3 0.3 0.3]);
        switch p{k, 2}
            case 'v3',  x = 26; col = W.v3;
            case 'gnd', x = 28; col = W.gnd;
            case 'sda', x = 34; col = W.sda;
            case 'scl', x = 36; col = W.scl;
            case 'io27', wire([16 ep.io27; 40 ep.io27; 40 y; 52 y], W.io); continue
            case 'dt',  wire([16 ep.dt; 42 ep.dt; 42 y; 52 y], W.dt); continue
            case 'sck', wire([16 ep.sck; 44 ep.sck; 44 y; 52 y], W.sck); continue
        end
        wire([x y; 52 y], col); dot(x, y, col);
    end
end
% load cell to HX711
blk(78, 3, 14, 10, 'Load cell (5 kg)', [1 0.93 0.8]);
lc = {'E+','red',[0.85 0.1 0.1]; 'E-','black',[0.1 0.1 0.1]; 'A-','white',[0.6 0.6 0.6]; 'A+','green',[0.1 0.6 0.2]};
for k = 1:4
    y = 11.5 - (k-1)*2.4;
    plot(ax, [65 78], [y y], '-', 'Color', lc{k,3}, 'LineWidth', 2.8);
    text(ax, 65.6, y + 0.7, lc{k,1}, 'FontSize', 10, 'FontName', 'Consolas');
    text(ax, 78.6, y, lc{k,2}, 'FontSize', 10);
end

% notes
text(ax, 70, 52, {'RULES', '- every VCC goes to the + rail (3V3), never 5V', ...
    '- every GND goes to the - rail', '- MPU6050 and BMP280 SHARE rows 1 and 2', ...
    '- BMP280: CSB to +, SDO to - (I2C, address 0x76)', '- unplug USB before moving any wire', ...
    '- I2C wires (SDA/SCL) shorter than ~30 cm'}, 'FontSize', 12, 'VerticalAlignment', 'top', ...
    'EdgeColor', [0.7 0.7 0.7], 'BackgroundColor', [0.98 0.98 0.98], 'Margin', 6);
end

function out = ternary(c, a, b)
if c, out = a; else, out = b; end
end
