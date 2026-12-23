function mdl3 = build_3d_model()
%BUILD_3D_MODEL motor_prop_twin_3d.slx = the physics model + a Simscape
% Multibody 3D view of the printed rig. The rotor (bell + 1045 prop) is
% driven by the simulated speed, so Mechanics Explorer shows the rig
% spinning. viz_slow (default 1/40) slows the displayed rotation so 7000
% rpm does not alias into a stationary-looking prop.

here = fileparts(mfilename('fullpath'));
sm   = fullfile(here, '..', 'cad', 'assembly', 'multibody');
build_motor_prop_model();
mdl  = 'motor_prop_twin';
mdl3 = 'motor_prop_twin_3d';
if bdIsLoaded(mdl3), close_system(mdl3, 0); end
f3 = fullfile(here, [mdl3 '.slx']);
if exist(f3, 'file'), delete(f3); end
save_system(mdl, f3);                      % copy, then add the 3D view
load_system('sm_lib'); load_system('nesl_utility');

v = [mdl3 '/3D Rig (Simscape Multibody)'];
add_block('simulink/Ports & Subsystems/Subsystem', v);
delete_line(v, 'In1/1', 'Out1/1'); delete_block([v '/Out1']);
set_param([v '/In1'], 'Name', 'w (rad per s)');
add_line(mdl3, 'Rotor dynamics/1', '3D Rig (Simscape Multibody)/1', 'autorouting', 'smart');

ab = @(lib, name, varargin) add_block(lib, [v '/' name], varargin{:});
ab('sm_lib/Frames and Transforms/World Frame', 'World');
ab('sm_lib/Utilities/Mechanism Configuration', 'Mechanism', 'GravityVector', '[0 0 -9.80665]');
ab('nesl_utility/Solver Configuration', 'Solver');
ab('simulink/Math Operations/Gain', 'display slow-down', 'Gain', 'viz_slow');
ab('simulink/Continuous/Integrator', 'angle', 'InitialCondition', '0');
ab('nesl_utility/Simulink-PS Converter', 'S-PS', 'Unit', 'rad', 'FilteringAndDerivatives', 'filter', ...
   'SimscapeFilterOrder', '2', 'InputFilterTimeConstant', '0.002');
ab('sm_lib/Frames and Transforms/Rigid Transform', 'Motor axis frame', ...
   'RotationMethod', 'StandardAxis', 'RotationStandardAxis', '+Y', 'RotationAngle', '-90', 'RotationAngleUnits', 'deg', ...
   'TranslationMethod', 'Cartesian', 'TranslationCartesianOffset', '[-12 0 175]', 'TranslationCartesianOffsetUnits', 'mm');
ab('sm_lib/Joints/Revolute Joint', 'Motor bearing', 'MotionActuationMode', 'InputMotion', ...
   'TorqueActuationMode', 'ComputedTorque');

bodies = { ...   name               file                     colour              opacity  group
    'Frame + housings', 'sm_frame',          [0.20 0.22 0.26], 1.0, 'static';
    'Tower + carriage', 'sm_tower_carriage', [0.95 0.45 0.10], 1.0, 'static';
    'Prop guard',       'sm_guard',          [0.95 0.45 0.10], 0.5, 'static';
    'Load cell',        'sm_load_cell',      [0.75 0.75 0.78], 1.0, 'static';
    'Electronics',      'sm_electronics',    [0.10 0.30 0.65], 1.0, 'static';
    'Battery 3S',       'sm_battery',        [0.85 0.75 0.10], 1.0, 'static';
    'Motor bell',       'sm_rotor_bell',     [0.75 0.10 0.10], 1.0, 'rotor';
    'Propeller 1045',   'sm_rotor_prop',     [0.10 0.10 0.10], 1.0, 'rotor'};
for k = 1:size(bodies, 1)
    ab('sm_lib/Body Elements/File Solid', bodies{k,1}, ...
       'ExtGeomFileName', fullfile(sm, [bodies{k,2} '.stl']), ...
       'UnitType', 'Custom', 'ExtGeomFileUnits', 'mm', ...
       'InertiaType', 'CalculateFromGeometry', 'BasedOnType', 'Density', 'Density', '1240', ...
       'GraphicType', 'FromGeometry', 'GraphicVisPropType', 'Simple', ...
       'GraphicDiffuseColor', mat2str(bodies{k,3}), 'GraphicOpacity', num2str(bodies{k,4}));
end

% signal path: w -> slow-down -> angle -> physical signal -> joint q
add_line(v, 'w (rad per s)/1', 'display slow-down/1', 'autorouting', 'smart');
add_line(v, 'display slow-down/1', 'angle/1', 'autorouting', 'smart');
add_line(v, 'angle/1', 'S-PS/1', 'autorouting', 'smart');

ph = @(b) get_param([v '/' b], 'PortHandles');
pc = @(a, b) add_line(v, a, b, 'autorouting', 'smart');
W = ph('World');
pc(W.RConn(1), ph('Mechanism').RConn(1));
pc(W.RConn(1), ph('Solver').RConn(1));
pc(W.RConn(1), ph('Motor axis frame').LConn(1));
pc(ph('Motor axis frame').RConn(1), ph('Motor bearing').LConn(1));
pc(ph('S-PS').RConn(1), ph('Motor bearing').LConn(2));
for k = 1:size(bodies, 1)
    S = ph(bodies{k,1});
    R = [S.LConn S.RConn];                 % File Solid exposes a single frame port R
    if strcmp(bodies{k,5}, 'rotor')
        pc(ph('Motor bearing').RConn(1), R(1));
    else
        pc(W.RConn(1), R(1));
    end
end
Simulink.BlockDiagram.arrangeSystem(v);
Simulink.BlockDiagram.arrangeSystem(mdl3);
set_param(mdl3, 'SimMechanicsOpenEditorOnUpdate', 'on');
save_system(mdl3);
fprintf('Saved %s\n', f3);
end
