function mdl = build_motor_prop_model()
%BUILD_MOTOR_PROP_MODEL Programmatically build motor_prop_twin.slx.
% Subsystems: ESC, Motor electrical, Rotor dynamics, Propeller aero.
% Parameters are read from base-workspace scalars (see push_params.m).

mdl  = 'motor_prop_twin';
here = fileparts(mfilename('fullpath'));
if bdIsLoaded(mdl), close_system(mdl, 0); end
slx = fullfile(here, [mdl '.slx']);
if exist(slx, 'file'), delete(slx); end
new_system(mdl);
load_system(mdl);

set_param(mdl, 'Solver','ode23t', 'StopTime','t_stop', 'MaxStep','1e-3', ...
    'RelTol','1e-5', 'SaveOutput','off', 'SaveTime','off', ...
    'ReturnWorkspaceOutputs','on');

%% Top-level inputs
add(mdl,'Throttle u','simulink/Sources/From Workspace', {'VariableName','u_in','Interpolate','off','OutputAfterFinalValue','Holding final value'});
add(mdl,'Throttle limits','simulink/Discontinuities/Saturation', {'UpperLimit','1','LowerLimit','0'});
add(mdl,'Battery Vb','simulink/Sources/Constant', {'Value','Vb'});
add(mdl,'Air density rho','simulink/Sources/Constant', {'Value','rho'});
add(mdl,'Prop health theta(t)','simulink/Sources/From Workspace', ...
    {'VariableName','theta_in','Interpolate','on','OutputAfterFinalValue','Holding final value'});

%% ESC: Vm = u*Vb - u^2*Rb*i ;  i_batt = u*i
esc = sub(mdl,'ESC',{'u','Vb','i'},{'Vm','i_batt'});
add(esc,'mux','simulink/Signal Routing/Mux',{'Inputs','4'});
add(esc,'Rb','simulink/Sources/Constant',{'Value','R_b'});   % Constant keeps R_b tunable
add(esc,'Vm law','simulink/User-Defined Functions/Fcn',{'Expr','u(1)*u(2) - u(1)^2*u(4)*u(3)'});
add(esc,'Battery current','simulink/User-Defined Functions/Fcn',{'Expr','u(1)*u(3)'});
wire(esc,{'u/1','mux/1'; 'Vb/1','mux/2'; 'i/1','mux/3'; 'Rb/1','mux/4'; ...
          'mux/1','Vm law/1'; 'mux/1','Battery current/1'; ...
          'Vm law/1','Vm/1'; 'Battery current/1','i_batt/1'});

%% Motor electrical: L di/dt = Vm - R i - ke w
ele = sub(mdl,'Motor electrical',{'Vm','w'},{'i'});
add(ele,'sum','simulink/Math Operations/Sum',{'Inputs','+--'});
add(ele,'R','simulink/Math Operations/Gain',{'Gain','R_m'});
add(ele,'ke','simulink/Math Operations/Gain',{'Gain','ke'});
add(ele,'inv L','simulink/Math Operations/Gain',{'Gain','1/L_m'});
add(ele,'int i','simulink/Continuous/Integrator', ...
    {'InitialCondition','0','LimitOutput','on','LowerSaturationLimit','0','UpperSaturationLimit','inf'}); % brake disabled: no regen
wire(ele,{'Vm/1','sum/1'; 'R/1','sum/2'; 'ke/1','sum/3'; 'sum/1','inv L/1'; ...
          'inv L/1','int i/1'; 'int i/1','i/1'; 'int i/1','R/1'; 'w/1','ke/1'});

%% Rotor dynamics: J dw/dt = kt i - Q_aero - B w
rot = sub(mdl,'Rotor dynamics',{'i','Q_aero'},{'w'});
add(rot,'kt','simulink/Math Operations/Gain',{'Gain','kt'});
add(rot,'sum','simulink/Math Operations/Sum',{'Inputs','+--'});
add(rot,'B','simulink/Math Operations/Gain',{'Gain','B_v'});
add(rot,'inv J','simulink/Math Operations/Gain',{'Gain','1/J_r'});
add(rot,'int w','simulink/Continuous/Integrator', ...
    {'InitialCondition','0','LimitOutput','on','LowerSaturationLimit','0','UpperSaturationLimit','inf'});
wire(rot,{'i/1','kt/1'; 'kt/1','sum/1'; 'Q_aero/1','sum/2'; 'B/1','sum/3'; ...
          'sum/1','inv J/1'; 'inv J/1','int w/1'; 'int w/1','w/1'; 'int w/1','B/1'});

%% Propeller aero: T = CT rho n^2 D^4, Q = CP/(2pi) rho n^2 D^5 (UIUC tables)
pro = sub(mdl,'Propeller aero',{'w','rho','theta'},{'T','Q_aero'});
add(pro,'rad-s to rpm','simulink/Math Operations/Gain',{'Gain','60/(2*pi)'});
lut = {'BreakpointsForDimension1','rpm_tab','ExtrapMethod','Clip'};
add(pro,'CT(rpm)','simulink/Lookup Tables/1-D Lookup Table',[lut,{'Table','CT_tab'}]);
add(pro,'CP(rpm)','simulink/Lookup Tables/1-D Lookup Table',[lut,{'Table','CP_tab'}]);
add(pro,'mux','simulink/Signal Routing/Mux',{'Inputs','4'});
% Fcn holds the fixed physics; Gains carry the tunable health/geometry factors
add(pro,'CT rho n^2','simulink/User-Defined Functions/Fcn', ...
    {'Expr','u(3)*u(2)*(u(1)/(2*pi))^2'});
add(pro,'CP rho n^2','simulink/User-Defined Functions/Fcn', ...
    {'Expr','u(4)/(2*pi)*u(2)*(u(1)/(2*pi))^2'});
add(pro,'Thrust','simulink/Math Operations/Gain',{'Gain','cT_fac*D_p^4'});
add(pro,'Torque','simulink/Math Operations/Gain',{'Gain','cP_fac*D_p^5'});
add(pro,'theta x T','simulink/Math Operations/Product',{});   % time-varying prop health (fault injection)
add(pro,'theta x Q','simulink/Math Operations/Product',{});
wire(pro,{'w/1','rad-s to rpm/1'; 'rad-s to rpm/1','CT(rpm)/1'; 'rad-s to rpm/1','CP(rpm)/1'; ...
          'w/1','mux/1'; 'rho/1','mux/2'; 'CT(rpm)/1','mux/3'; 'CP(rpm)/1','mux/4'; ...
          'mux/1','CT rho n^2/1'; 'mux/1','CP rho n^2/1'; 'CT rho n^2/1','Thrust/1'; 'CP rho n^2/1','Torque/1'; ...
          'Thrust/1','theta x T/1'; 'theta/1','theta x T/2'; 'Torque/1','theta x Q/1'; 'theta/1','theta x Q/2'; ...
          'theta x T/1','T/1'; 'theta x Q/1','Q_aero/1'});

%% Derived outputs
add(mdl,'rpm','simulink/Math Operations/Gain',{'Gain','60/(2*pi)'});
add(mdl,'P_elec = Vb*i_batt','simulink/Math Operations/Product',{});
add(mdl,'P_aero = Q*w','simulink/Math Operations/Product',{});

%% Top-level wiring
wire(mdl,{'Throttle u/1','Throttle limits/1'; ...
          'Throttle limits/1','ESC/1'; 'Battery Vb/1','ESC/2'; 'Motor electrical/1','ESC/3'; ...
          'ESC/1','Motor electrical/1'; 'Rotor dynamics/1','Motor electrical/2'; ...
          'Motor electrical/1','Rotor dynamics/1'; 'Propeller aero/2','Rotor dynamics/2'; ...
          'Rotor dynamics/1','Propeller aero/1'; 'Air density rho/1','Propeller aero/2'; ...
          'Prop health theta(t)/1','Propeller aero/3'; ...
          'Rotor dynamics/1','rpm/1'; ...
          'Battery Vb/1','P_elec = Vb*i_batt/1'; 'ESC/2','P_elec = Vb*i_batt/2'; ...
          'Propeller aero/2','P_aero = Q*w/1'; 'Rotor dynamics/1','P_aero = Q*w/2'});

%% Logging (out.<name> timeseries)
logs = {'u','Throttle limits/1'; 'w','Rotor dynamics/1'; 'rpm','rpm/1'; ...
        'i_m','Motor electrical/1'; 'i_batt','ESC/2'; 'Vm','ESC/1'; ...
        'T','Propeller aero/1'; 'Q','Propeller aero/2'; ...
        'P_elec','P_elec = Vb*i_batt/1'; 'P_aero','P_aero = Q*w/1'};
for k = 1:size(logs,1)
    blk = ['log ' logs{k,1}];
    add(mdl,blk,'simulink/Sinks/To Workspace',{'VariableName',logs{k,1},'SaveFormat','Timeseries'});
    wire(mdl,{logs{k,2}, [blk '/1']});
end

Simulink.BlockDiagram.arrangeSystem(mdl);
for s = {esc, ele, rot, pro}, Simulink.BlockDiagram.arrangeSystem(s{1}); end
save_system(mdl, fullfile(here, [mdl '.slx']));
end

%% ---- helpers ----
function add(sys, name, lib, prm)
add_block(lib, [sys '/' name], prm{:});
end

function s = sub(parent, name, ins, outs)
s = [parent '/' name];
add_block('simulink/Ports & Subsystems/Subsystem', s);
delete_line(s, 'In1/1', 'Out1/1');
delete_block([s '/In1']); delete_block([s '/Out1']);
for k = 1:numel(ins),  add_block('simulink/Sources/In1', [s '/' ins{k}],  'Port', num2str(k)); end
for k = 1:numel(outs), add_block('simulink/Sinks/Out1',  [s '/' outs{k}], 'Port', num2str(k)); end
end

function wire(sys, pairs)
for k = 1:size(pairs,1)
    add_line(sys, pairs{k,1}, pairs{k,2}, 'autorouting','smart');
end
end
