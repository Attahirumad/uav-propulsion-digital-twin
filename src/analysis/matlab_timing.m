function T = matlab_timing(project_model_dir, out_csv)
%MATLAB_TIMING Step time of the MATLAB twin components on the real laptop
% (answers interim feedback item 4).
%   matlab -batch "cd src/analysis; matlab_timing('../project/model', '../../data/processed/matlab_timing.csv')"
% Times (median and 95th percentile over repeated calls, after warm-up):
%   EKF step (MotorEKF.step), one GP prediction per output, the full TwinCore step
%   (EKF + 4 GP queries + health logic), the physics steady solve (motor_steady, fzero),
%   and one 1.5 s Simulink run of motor_prop_twin with fast restart.
if nargin < 1, project_model_dir = fullfile('..', 'project', 'model'); end
if nargin < 2, out_csv = fullfile('..', '..', 'data', 'processed', 'matlab_timing.csv'); end
here = pwd; cleanup = onCleanup(@() cd(here));
out_csv = char(java.io.File(fullfile(pwd, out_csv)).getCanonicalPath());
cd(project_model_dir);
P = params_A2217_1045();
S = load(fullfile('..', 'doe', 'surrogate.mat'));
rows = {};
    function add(name, t)
        t = t(:) * 1e3;
        rows(end+1, :) = {name, numel(t), median(t), prctile(t, 95), mean(t)}; %#ok<AGROW>
        fprintf('%-34s median %8.3f ms   p95 %8.3f ms\n', name, median(t), prctile(t, 95));
    end

% EKF step
ekf = MotorEKF(P); ekf.reset(3800*2*pi/60); N = 2000; t = zeros(N, 1);
for k = 1:200, ekf.step(0.05, 0.3, 12.4, 1.182, 3800 + 5*randn); end
for k = 1:N, tic; ekf.step(0.05, 0.3, 12.4, 1.182, 3800 + 5*randn); t(k) = toc; end
add('EKF step (MotorEKF)', t);

% GP prediction, one output, one query
z = rand(1, 5); outs = {'rpm', 'i_motor_A', 'thrust_g', 'P_elec_W'};
for j = 1:numel(outs)
    g = S.gpr.(outs{j}); for k = 1:50, predict(g, z); end
    t = zeros(1000, 1);
    for k = 1:1000, zz = rand(1, 5); tic; predict(g, zz); t(k) = toc; end
    add(['GP predict ' outs{j}], t);
end

% Full twin step (EKF + 4 GP queries + vibration/health logic)
tc = TwinCore(P, S); tc.reset();
s = struct('t', 0, 'u', 0.3, 'Vb', 12.4, 'rho', 1.182, 'rpm', 3800, 'vib', 5, 'T_meas', NaN);
for k = 1:300, s.t = k*0.05; s.rpm = 3800 + 5*randn; tc.step(s); end
t = zeros(1000, 1);
for k = 1:1000, s.t = (300 + k)*0.05; s.rpm = 3800 + 5*randn; tic; tc.step(s); t(k) = toc; end
add('TwinCore step (EKF+GP+logic)', t);

% Physics steady solve (what the GP replaces in the loop)
for k = 1:20, motor_steady(P, 0.3, 12.4, 1.182, 1, 1); end
t = zeros(500, 1);
for k = 1:500, uu = 0.15 + 0.7*rand; tic; motor_steady(P, uu, 12.4, 1.182, 1, 1); t(k) = toc; end
add('Physics steady solve (fzero)', t);

% One Simulink run (1.5 s simulated), fast restart
mdl = 'motor_prop_twin'; push_params(P); load_system(mdl);
in = Simulink.SimulationInput(mdl);
in = in.setVariable('u_in', [0 0; 0.05 0.4]).setVariable('t_stop', 1.5).setVariable('Vb', 12.4) ...
       .setVariable('rho', 1.182).setVariable('cT_fac', 1).setVariable('cP_fac', 1).setVariable('R_m', P.R_m);
sim(in, 'ShowProgress', 'off', 'UseFastRestart', 'on');
t = zeros(10, 1);
for k = 1:10, tic; sim(in, 'ShowProgress', 'off', 'UseFastRestart', 'on'); t(k) = toc; end
add('Simulink run, 1.5 s (fast restart)', t);
close_system(mdl, 0);

T = cell2table(rows, 'VariableNames', {'step', 'n', 'median_ms', 'p95_ms', 'mean_ms'});
writetable(T, out_csv);
fprintf('MATLAB %s on %s\n', version, getenv('PROCESSOR_IDENTIFIER'));
end
