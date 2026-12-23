function V = validate_against_rig(csvfile, label)
%VALIDATE_AGAINST_RIG Replay a logged rig run through the twin and score it.
%
%   V = validate_against_rig('../data/rig_runs/<stamp>_sweep.csv')
%   V = validate_against_rig(csv, 'fault demo')
%
% The twin sees exactly what it sees live (throttle, voltage, air density,
% rpm, vibration) - NOT the load cell. Its thrust estimate is then compared
% with the load cell, which is the evidence for "the twin predicts what is
% not measured". Also reports the health verdict timeline and throttle limit.
% Writes results/validation/<stamp>_<label>/ (figure, table, report).

if nargin < 2, label = 'validation'; end
here = fileparts(mfilename('fullpath'));
P = params_A2217_1045();
S = load(fullfile(here, '..', 'doe', 'surrogate.mat'));
[L, tel, seg] = rig_load(csvfile);
stamp = string(datetime('now', 'Format', 'yyyyMMdd_HHmmss'));
out = fullfile(here, '..', 'results', 'validation', stamp + "_" + regexprep(label, '\W+', '_'));
mkdir(out);

tw = TwinCore(P, S);
n = height(tel); o = cell(n, 1);
for k = 1:n
    s = table2struct(tel(k, :));
    if ~isfinite(s.Vb), s.Vb = P.Vb; end
    o{k} = tw.step(s);
end
O = struct2table([o{:}]');

% score where the motor is running and the load cell has a value
run = isfinite(tel.T_meas) & tel.u > 0.15 & O.rpm > 1500;
if ismember('phase', L.Properties.VariableNames)
    ph = L.phase; settle = false(n, 1);
    for id = unique(L.step_id(ph == "steady"))'
        idx = find(L.step_id == id & ph == "steady");
        settle(idx(L.wall_s(idx) - L.wall_s(idx(1)) >= 3)) = true;
    end
    steady = run & settle;
else
    steady = run;
end
e = O.T_g(steady) - tel.T_meas(steady);
V.n = sum(steady);
V.thrust_rmse_g = sqrt(mean(e.^2));
V.thrust_bias_g = mean(e);
V.thrust_mape_pct = 100*mean(abs(e)./max(tel.T_meas(steady), 20));
V.coverage_2sigma_pct = 100*mean(abs(e) <= 2*sqrt(O.T_sd_g(steady).^2 + 5^2));   % incl. 5 g load-cell noise
V.final_status = string(O.status(end));
V.final_theta = O.theta(end);
V.first_warning_s = first_time(O, "WARNING");
V.first_anomaly_s = first_time(O, "ANOMALY");
V.params = P.source;
V.out = out;

% per steady step table (when the run came from a sweep)
if ~isempty(seg)
    T = table();
    for id = seg.step_id'
        m = L.step_id == id & steady;
        if ~any(m), continue; end
        T = [T; table(id, mean(tel.u(m)), mean(tel.rpm(m), 'omitnan'), mean(tel.T_meas(m)), mean(O.T_g(m)), ...
            mean(O.T_sd_g(m)), mean(O.i_motor(m)), ...
            'VariableNames', {'step_id','u','rpm','T_loadcell_g','T_twin_g','T_twin_sd_g','I_twin_A'})]; %#ok<AGROW>
    end
    if ~isempty(T)
        T.err_g = T.T_twin_g - T.T_loadcell_g;
        T.err_pct = 100*T.err_g./T.T_loadcell_g;
        writetable(T, fullfile(out, 'steady_steps.csv'));
    end
    V.steps = T;
end

% figure
fig = figure('Visible', 'off', 'Position', [50 50 1300 900]);
tl = tiledlayout(4, 1, 'TileSpacing', 'compact');
nexttile; plot(tel.t, tel.rpm, '.', 'MarkerSize', 4); hold on; plot(tel.t, O.rpm, 'b-', tel.t, O.rpm_exp, 'k--');
ylabel('rpm'); legend('FC-51', 'EKF', 'surrogate (healthy)', 'Location', 'best'); grid on;
nexttile; plot(tel.t, tel.T_meas, '.', 'Color', [0.9 0.5 0.1], 'MarkerSize', 4); hold on;
plot(tel.t, O.T_g, 'b-', 'LineWidth', 1.2);
fill([tel.t; flipud(tel.t)], [O.T_g + 2*O.T_sd_g; flipud(O.T_g - 2*O.T_sd_g)], 'b', 'FaceAlpha', 0.15, 'EdgeColor', 'none');
ylabel('thrust (g)'); legend('load cell (not used by the twin)', 'twin estimate', '\pm2\sigma', 'Location', 'best'); grid on;
title(sprintf('Thrust: RMSE %.1f g, bias %+.1f g, %.0f%% inside 2\\sigma (n = %d)', V.thrust_rmse_g, V.thrust_bias_g, V.coverage_2sigma_pct, V.n));
nexttile; plot(tel.t, O.theta, 'm-'); hold on; yline([0.94 0.88], '--'); ylim([0.7 1.15]); ylabel('prop health \theta'); grid on;
nexttile; st = double(categorical(string(O.status), ["HEALTHY","WARNING","ANOMALY"]));
yyaxis left; stairs(tel.t, st, 'LineWidth', 1.5); yticks(1:3); yticklabels({'HEALTHY','WARNING','ANOMALY'}); ylim([0.5 3.5]);
yyaxis right; plot(tel.t, tel.u, tel.t, O.u_limit); ylabel('throttle / limit'); xlabel('time (s)'); grid on;
title(tl, sprintf('Twin vs physical rig - %s  (%s parameters)', label, P.source));
exportgraphics(fig, fullfile(out, 'validation.png'), 'Resolution', 130);
close(fig);
writetable(O(:, {'t','u','rpm_meas','rpm','rpm_exp','theta','theta_sd','i_motor','T_g','T_sd_g','T_meas_g','vib','vib_index','status','u_limit'}), ...
    fullfile(out, 'twin_replay.csv'));

% report
fid = fopen(fullfile(out, 'VALIDATION_REPORT.md'), 'w');
fprintf(fid, '# Twin validation: %s\n\nRun: `%s`  \nParameters: %s\n\n', label, csvfile, P.source);
fprintf(fid, '| Metric | Value |\n|---|---|\n| Samples scored (steady, motor running) | %d |\n', V.n);
fprintf(fid, '| Thrust RMSE (twin vs load cell) | %.1f g |\n| Thrust bias | %+.1f g |\n| Mean abs error | %.1f %% |\n', ...
    V.thrust_rmse_g, V.thrust_bias_g, V.thrust_mape_pct);
fprintf(fid, '| Inside twin 2-sigma band | %.0f %% |\n| Final health verdict | %s (theta %.3f) |\n', V.coverage_2sigma_pct, V.final_status, V.final_theta);
fprintf(fid, '| First WARNING / ANOMALY | %s / %s |\n', num2s(V.first_warning_s), num2s(V.first_anomaly_s));
if isfield(V, 'steps') && ~isempty(V.steps)
    fprintf(fid, '\n| u | rpm | load cell (g) | twin (g) | error |\n|---|---|---|---|---|\n');
    for k = 1:height(V.steps)
        s = V.steps(k, :);
        fprintf(fid, '| %.2f | %.0f | %.0f | %.0f +- %.0f | %+.1f %% |\n', s.u, s.rpm, s.T_loadcell_g, s.T_twin_g, 2*s.T_twin_sd_g, s.err_pct);
    end
end
fprintf(fid, '\n![validation](validation.png)\n');
fclose(fid);
fprintf('Validation (%s): thrust RMSE %.1f g, bias %+.1f g, %.0f%% inside 2 sigma, n = %d -> %s\n', ...
    label, V.thrust_rmse_g, V.thrust_bias_g, V.coverage_2sigma_pct, V.n, out);
end

function t = first_time(O, s)
i = find(string(O.status) == s, 1);
if isempty(i), t = NaN; else, t = O.t(i); end
end

function s = num2s(x)
if isnan(x), s = '-'; else, s = sprintf('%.1f s', x); end
end
