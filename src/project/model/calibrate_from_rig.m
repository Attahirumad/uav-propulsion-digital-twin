function R = calibrate_from_rig(prop_csv, opts)
%CALIBRATE_FROM_RIG Fit the motor-propeller model to THIS rig (Module 04c).
%
%   R = calibrate_from_rig('../data/rig_runs/<stamp>_sweep.csv')
%   R = calibrate_from_rig(csv, struct('noprop_csv', '<no-prop sweep>.csv', 'rebuild', true))
%
% Uses the logged sweep (tools/rig_sweep.py) to identify:
%   ke (Kv)      from a no-propeller sweep, if given        (else datasheet)
%   CP(rpm)      scale + slope on the UIUC table, from speed vs throttle and voltage
%   CT(rpm)      scale + slope, from the load cell           (else kept, flagged)
%   J            rotor inertia, from the coast-down curves
%   rpm noise    FC-51 1-sigma in steady holds   -> EKF measurement noise
%   vibration    healthy baseline a0 + a2 (w/1000)^2        -> health index
% Writes data/params_calibrated.json (picked up by params_A2217_1045 automatically)
% and a report in results/calibration/<stamp>/. With opts.rebuild = true it then
% re-runs the DOE, the surrogate fit and the twin scenario tests on the new model.

if nargin < 2, opts = struct(); end
if ~isfield(opts, 'noprop_csv'), opts.noprop_csv = ''; end
if ~isfield(opts, 'rebuild'),    opts.rebuild = false; end
here = fileparts(mfilename('fullpath'));
stamp = string(datetime('now', 'Format', 'yyyyMMdd_HHmmss'));
out = fullfile(here, '..', 'results', 'calibration', stamp);
mkdir(out);

P0 = params_A2217_1045('nominal');
[~, ~, S] = rig_load(prop_csv);
if height(S) < 3, error('Need at least 3 steady throttle steps with rpm in %s', prop_csv); end
L = rig_load(prop_csv);
fprintf('Calibration from %s: %d steady steps, %d samples\n', prop_csv, height(S), height(L));

%% 1) ke from the no-propeller sweep (kt = ke in SI)
ke_fac = 1;
if ~isempty(opts.noprop_csv)
    [~, ~, N] = rig_load(opts.noprop_csv);
    % no load: kt*(u Vb - ke w)/R = B w   ->   w = kt u Vb / (kt ke + R B)
    wpred = @(f) (P0.kt*f).*N.u.*N.Vb ./ ((P0.kt*f).*(P0.ke*f) + P0.R_m*P0.B_v);
    ke_fac = fminbnd(@(f) sum(((wpred(f)*60/(2*pi) - N.rpm)./N.rpm).^2), 0.8, 1.25);
    fprintf('  ke from no-prop sweep: x%.4f  (Kv %.0f rpm/V)\n', ke_fac, P0.Kv/ke_fac);
end

%% Model with corrected tables on an extended rpm grid
grid = 1500:250:9500;
base = @(tab, r) interp1(P0.rpm_tab, tab, min(max(r, P0.rpm_tab(1)), P0.rpm_tab(end)));
mk = @(c, ct) build(P0, grid, base, ke_fac, c, ct);

%% 2) CP: scale + slope from speed vs (throttle, measured terminal voltage)
fit_rpm = @(Pm) arrayfun(@(k) motor_steady(Pm, S.u(k), S.Vb(k), S.rho(k), 1, 1).rpm, (1:height(S))');
cost = @(c) sum(((fit_rpm(mk(c, [1 0])) - S.rpm)./S.rpm).^2);
if height(S) >= 4
    cp = fminsearch(cost, [1 0], optimset('TolX', 1e-5, 'TolFun', 1e-10, 'Display', 'off'));
else
    cp = [fminbnd(@(s) cost([s 0]), 0.5, 1.8) 0];
end
fprintf('  CP correction: scale %.4f, slope %+.4f per 1000 rpm\n', cp(1), cp(2));

%% 3) CT from the load cell
ct = [1 0]; has_T = sum(isfinite(S.T_g)) >= 3;
if has_T
    Tn  = S.T_g/1000*9.80665;
    CTm = Tn ./ (S.rho .* (S.rpm/60).^2 * P0.D_p^4);
    y   = CTm ./ base(P0.CT_tab, S.rpm);
    A   = [ones(height(S),1) (S.rpm - 5000)/1000];
    ok  = isfinite(y);
    ct  = (A(ok,:) \ y(ok))';
    fprintf('  CT correction: scale %.4f, slope %+.4f per 1000 rpm\n', ct(1), ct(2));
else
    fprintf('  CT: no load-cell data -> UIUC table kept (thrust NOT validated)\n');
end
Pc = mk(cp, ct);

%% 4) J from coast-downs (throttle 0, brake disabled: only aero + friction torque)
Jfits = []; coast = {};
ids = unique(L.step_id(L.phase == "coast"));
for k = ids(:)'
    r = L(L.step_id == k, :);
    i0 = find(r.u <= 1e-3 & isfinite(r.rpm), 1);
    if isempty(i0), continue; end
    r = r(i0:end, :); r = r(isfinite(r.rpm) & r.rpm > 1200, :);
    if height(r) < 6, continue; end
    t = r.t_rig_s - r.t_rig_s(1); w0 = r.rpm(1)*2*pi/60;    % rig clock: no network jitter
    % search in units of 1e-5 kg m^2: fminbnd's absolute TolX (1e-4) would otherwise stop at once
    sse = @(j) sum((coast_sim(Pc, j*1e-5, w0, t, mean(r.rho, 'omitnan')) - r.rpm).^2);
    J = fminbnd(sse, 0.5, 50, optimset('TolX', 1e-4))*1e-5;
    Jfits(end+1) = J; coast{end+1} = struct('t', t, 'rpm', r.rpm, 'w0', w0, 'rho', mean(r.rho, 'omitnan'), 'J', J); %#ok<AGROW>
end
if ~isempty(Jfits)
    Pc.J_r = median(Jfits);
    fprintf('  J from %d coast-downs: %.3g kg m^2 (datasheet estimate %.3g)\n', numel(Jfits), Pc.J_r, P0.J_r);
else
    fprintf('  J: no usable coast-down -> estimate kept\n');
end

%% 5) Sensor noise and healthy vibration baseline
Pc.rpm_noise_sd = max(5, median(S.rpm_sd, 'omitnan'));
Pc.vib_coef = [NaN NaN];
if sum(isfinite(S.vib)) >= 3
    wk = S.rpm*2*pi/60/1000;
    Pc.vib_coef = ([ones(height(S),1) wk.^2] \ S.vib)';
end
fprintf('  FC-51 noise %.1f rpm (1 sigma); vibration baseline a0 %.3f, a2 %.3f\n', Pc.rpm_noise_sd, Pc.vib_coef);

%% 6) Before / after
S.rpm_nominal    = arrayfun(@(k) motor_steady(rb0(P0), S.u(k), S.Vb(k), S.rho(k), 1, 1).rpm, (1:height(S))');
S.rpm_calibrated = fit_rpm(Pc);
S.T_nominal_g    = arrayfun(@(k) motor_steady(rb0(P0), S.u(k), S.Vb(k), S.rho(k), 1, 1).T, (1:height(S))')/9.80665*1000;
S.T_calib_g      = arrayfun(@(k) motor_steady(Pc, S.u(k), S.Vb(k), S.rho(k), 1, 1).T, (1:height(S))')/9.80665*1000;
e0 = S.rpm_nominal - S.rpm; e1 = S.rpm_calibrated - S.rpm;
R.rpm_rmse_nominal = sqrt(mean(e0.^2)); R.rpm_rmse_calibrated = sqrt(mean(e1.^2));
R.T_rmse_nominal = NaN; R.T_rmse_calibrated = NaN;
if has_T
    R.T_rmse_nominal = sqrt(mean((S.T_nominal_g - S.T_g).^2, 'omitnan'));
    R.T_rmse_calibrated = sqrt(mean((S.T_calib_g - S.T_g).^2, 'omitnan'));
end
R.ke_fac = ke_fac; R.cp = cp; R.ct = ct; R.J = Pc.J_r; R.J_all = Jfits; R.has_thrust = has_T;
R.rpm_noise_sd = Pc.rpm_noise_sd; R.vib_coef = Pc.vib_coef; R.steps = S; R.out = out;
writetable(S, fullfile(out, 'steady_steps.csv'));

%% 7) Save calibrated parameters
C = struct('rpm_tab', Pc.rpm_tab, 'CT_tab', Pc.CT_tab, 'CP_tab', Pc.CP_tab, 'J_r', Pc.J_r, ...
    'ke', Pc.ke, 'kt', Pc.kt, 'B_v', Pc.B_v, 'rpm_noise_sd', Pc.rpm_noise_sd, 'vib_coef', Pc.vib_coef, ...
    'calibrated_on', char(stamp), 'source_csv', char(prop_csv), 'noprop_csv', char(opts.noprop_csv), ...
    'fit', struct('ke_fac', ke_fac, 'cp_scale_slope', cp, 'ct_scale_slope', ct, 'J_all', Jfits, ...
                  'rpm_rmse_nominal', R.rpm_rmse_nominal, 'rpm_rmse_calibrated', R.rpm_rmse_calibrated, ...
                  'thrust_rmse_nominal_g', R.T_rmse_nominal, 'thrust_rmse_calibrated_g', R.T_rmse_calibrated));
js = jsonencode(C, 'PrettyPrint', true);
dst = fullfile(here, '..', 'data', 'params_calibrated.json');
if exist(dst, 'file'), copyfile(dst, fullfile(out, 'previous_params_calibrated.json')); end
writelines(js, dst); writelines(js, fullfile(out, 'params_calibrated.json'));

%% 8) Figures + report
plots(S, coast, Pc, has_T, out);
report(R, S, prop_csv, opts, out);
fprintf('  rpm RMSE: nominal %.0f -> calibrated %.0f rpm\n', R.rpm_rmse_nominal, R.rpm_rmse_calibrated);
if has_T, fprintf('  thrust RMSE: nominal %.1f -> calibrated %.1f g\n', R.T_rmse_nominal, R.T_rmse_calibrated); end
fprintf('Saved data/params_calibrated.json and %s\n', out);

%% 9) Re-run the digital side on the calibrated model
if opts.rebuild
    for f = {'doe_run.m', 'surrogate_fit.m', 'test_twin_offline.m'}
        fprintf('\n--- re-running %s on the calibrated model ---\n', f{1});
        runScript(fullfile(here, f{1}));
        close all force; bdclose('all');
    end
    export_params_json();
end
end

% ======================================================================
function P = build(P0, grid, base, ke_fac, cp, ct)
% model with tables re-gridded and corrected; R_b = 0 because the logged
% voltage is the battery TERMINAL voltage (sag already included)
P = P0;
P.rpm_tab = grid;
P.CP_tab = base(P0.CP_tab, grid) .* max(0.05, cp(1) + cp(2)*(grid - 5000)/1000);
P.CT_tab = base(P0.CT_tab, grid) .* max(0.05, ct(1) + ct(2)*(grid - 5000)/1000);
P.ke = P0.ke*ke_fac; P.kt = P0.kt*ke_fac;
P.R_b = 0;
end

function P = rb0(P)
P.R_b = 0;
end

function rpm = coast_sim(P, J, w0, t, rho)
if ~isfinite(rho), rho = P.rho; end
f = @(~, w) -(interp1(P.rpm_tab, P.CP_tab, min(max(w*60/(2*pi), P.rpm_tab(1)), P.rpm_tab(end))) ...
             /(2*pi)*rho*(w/(2*pi))^2*P.D_p^5 + P.B_v*w)/J;
sol = ode45(f, [0 max(t(end), 1e-3)], w0);
rpm = deval(sol, t(:)')'*60/(2*pi);
end

function plots(S, coast, Pc, has_T, out)
fig = figure('Visible', 'off', 'Position', [50 50 1300 800]);
tl = tiledlayout(2, 2, 'TileSpacing', 'compact');
nexttile;
errorbar(S.u, S.rpm, 2*S.rpm_sd, 'ko', 'MarkerFaceColor', 'k'); hold on;
[~, o] = sort(S.u);
plot(S.u(o), S.rpm_nominal(o), 'r--', S.u(o), S.rpm_calibrated(o), 'b-', 'LineWidth', 1.4);
xlabel('throttle u'); ylabel('rpm'); grid on; legend('rig \pm2\sigma', 'datasheet model', 'calibrated model', 'Location', 'northwest');
title('Speed vs throttle');
nexttile;
if has_T
    errorbar(S.rpm, S.T_g, 2*S.T_sd, 'ko', 'MarkerFaceColor', 'k'); hold on;
    plot(S.rpm(o), S.T_nominal_g(o), 'r--', S.rpm(o), S.T_calib_g(o), 'b-', 'LineWidth', 1.4);
    legend('load cell \pm2\sigma', 'datasheet model', 'calibrated', 'Location', 'northwest');
else
    plot(S.rpm(o), S.T_calib_g(o), 'b-', 'LineWidth', 1.4); legend('model (no load cell: not validated)');
end
xlabel('rpm'); ylabel('thrust (g)'); grid on; title('Thrust vs speed');
nexttile;
for k = 1:numel(coast)
    c = coast{k}; plot(c.t, c.rpm, 'o', 'MarkerSize', 4); hold on;
    tt = linspace(0, c.t(end), 100)'; plot(tt, coast_sim(Pc, c.J, c.w0, tt, c.rho), '-', 'LineWidth', 1.2);
end
xlabel('time after throttle cut (s)'); ylabel('rpm'); grid on; title(sprintf('Coast-down fits: J = %.3g kg m^2', Pc.J_r));
nexttile;
if all(isfinite(Pc.vib_coef))
    plot(S.rpm, S.vib, 'ko', 'MarkerFaceColor', 'k'); hold on;
    rr = linspace(0, max(S.rpm)*1.1, 50); plot(rr, Pc.vib_coef(1) + Pc.vib_coef(2)*(rr*2*pi/60/1000).^2, 'b-', 'LineWidth', 1.4);
    legend('MPU6050', 'healthy baseline', 'Location', 'northwest');
end
xlabel('rpm'); ylabel('vibration (m/s^2 rms)'); grid on; title('Healthy vibration baseline');
title(tl, 'Calibration of the digital model to the physical rig');
exportgraphics(fig, fullfile(out, 'calibration.png'), 'Resolution', 130);
close(fig);
end

function report(R, S, csv, opts, out)
fid = fopen(fullfile(out, 'CALIBRATION_REPORT.md'), 'w');
fprintf(fid, '# Calibration report\n\nRig data: `%s`\n', csv);
if ~isempty(opts.noprop_csv), fprintf(fid, 'No-prop data: `%s`\n', opts.noprop_csv); end
fprintf(fid, '\n| Parameter | Result |\n|---|---|\n');
fprintf(fid, '| Kv correction | x%.4f |\n| CP scale / slope | %.4f / %+.4f per 1000 rpm |\n', R.ke_fac, R.cp);
if R.has_thrust, fprintf(fid, '| CT scale / slope | %.4f / %+.4f per 1000 rpm |\n', R.ct);
else, fprintf(fid, '| CT | not identified (no load cell) |\n'); end
fprintf(fid, '| Rotor inertia J | %.3g kg m^2 (%d coast-downs) |\n', R.J, numel(R.J_all));
fprintf(fid, '| FC-51 noise | %.1f rpm (1 sigma) |\n', R.rpm_noise_sd);
fprintf(fid, '| Vibration baseline | a0 %.3f, a2 %.3f |\n', R.vib_coef);
fprintf(fid, '\n| Error on %d steady steps | Datasheet model | Calibrated model |\n|---|---|---|\n', height(S));
fprintf(fid, '| Speed RMSE (rpm) | %.0f | %.0f |\n', R.rpm_rmse_nominal, R.rpm_rmse_calibrated);
if R.has_thrust, fprintf(fid, '| Thrust RMSE (g) | %.1f | %.1f |\n', R.T_rmse_nominal, R.T_rmse_calibrated); end
fprintf(fid, '\n![calibration](calibration.png)\n');
fclose(fid);
end

function runScript(f)
run(f);
end
