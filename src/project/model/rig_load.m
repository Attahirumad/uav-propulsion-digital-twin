function [L, tel, seg] = rig_load(csvfile, settle_s)
%RIG_LOAD Read a rig run logged by tools/rig_sweep.py.
%   [L, tel, seg] = rig_load(csvfile)
%   L    raw log table (empty fields -> NaN)
%   tel  telemetry in TwinCore form: t, u, Vb, rho, rpm, vib, T_meas
%   seg  one row per steady step: means/stds after settle_s seconds (default 3)
if nargin < 2, settle_s = 3; end
opts = detectImportOptions(csvfile, 'TextType', 'string');
opts = setvartype(opts, intersect(opts.VariableNames, {'phase','twin'}), 'string');
L = readtable(csvfile, opts);
L = L(~isnan(L.seq), :);
L = sortrows(L, 'wall_s');
if ismember('armed', L.Properties.VariableNames) && ~isnumeric(L.armed)
    L.armed = strcmpi(string(L.armed), "true") | string(L.armed) == "1";
end

L.T_g_raw = L.T_g;
L.T_g = L.T_g - load_baseline(L);                              % remove load cell zero drift

P = params_A2217_1045('nominal');
rho = L.rho; rho(~isfinite(rho)) = P.rho;                      % no BMP280 reading -> nominal
rpm = L.rpm;                                                   % NaN = FC-51 dropout
tel = table(L.t_rig_s - L.t_rig_s(1), L.u, L.vb, rho, rpm, L.vib, L.T_g, ...
    'VariableNames', {'t','u','Vb','rho','rpm','vib','T_meas'});

seg = table();
if ~ismember('phase', L.Properties.VariableNames), return; end
ids = unique(L.step_id(L.phase == "steady"));
for k = ids(:)'
    r = L(L.step_id == k & L.phase == "steady", :);
    t = r.wall_s - r.wall_s(1);
    r = r(t >= settle_s & isfinite(r.rpm) & r.rpm > 0, :);
    if height(r) < 10, continue; end
    tt = r.wall_s - r.wall_s(1);
    p = polyfit(tt, r.rpm, 1);                                 % remove slow drift (battery sag)
    rhom = mean(r.rho, 'omitnan'); if ~isfinite(rhom), rhom = P.rho; end
    seg = [seg; table(k, mean(r.u_target), mean(r.u), mean(r.vb, 'omitnan'), rhom, ...
        mean(r.rpm), std(r.rpm - polyval(p, tt)), mean(r.T_g, 'omitnan'), std(r.T_g, 'omitnan'), ...
        mean(r.vib, 'omitnan'), height(r), ...
        'VariableNames', {'step_id','u_target','u','Vb','rho','rpm','rpm_sd','T_g','T_sd','vib','n'})]; %#ok<AGROW>
end
end

function b = load_baseline(L)
%LOAD_BASELINE Load cell zero drift, from every stretch where the rotor is stopped.
%   Uses the 'zero' phase after the sweep's tare and the end of each coast-down
%   (rotor < 300 rpm or no pulses). Linear interpolation between stretches,
%   held flat before the first and after the last. No stretches -> no correction.
b = zeros(height(L), 1);
if ~ismember('phase', L.Properties.VariableNames) || all(~isfinite(L.T_g)), return; end
stopped = L.u < 0.02 & (~isfinite(L.rpm) | L.rpm < 300) & isfinite(L.T_g);
if ismember('tare_n', L.Properties.VariableNames)              % a tare resets the zero: only use data after the last one
    tn = L.tare_n; tn(~isfinite(tn)) = 0;
    stopped = stopped & tn == max(tn);
end
cand = stopped & ismember(L.phase, ["zero", "coast", "idle"]);
if ~any(cand), return; end
% group consecutive rows into stretches, keep the last 2 s of each
grp = cumsum([1; diff(find(cand)) > 1]);
idx = find(cand);
tb = []; vb = [];
for g = unique(grp)'
    r = idx(grp == g);
    r = r(L.wall_s(r) >= L.wall_s(r(end)) - 2);
    if numel(r) < 5, continue; end
    tb(end+1, 1) = mean(L.wall_s(r)); vb(end+1, 1) = median(L.T_g(r)); %#ok<AGROW>
end
if isempty(tb), return; end
if numel(tb) == 1
    b(:) = vb;
else
    b = interp1(tb, vb, L.wall_s, 'linear');
    b(L.wall_s < tb(1)) = vb(1);
    b(L.wall_s > tb(end)) = vb(end);
end
if ismember('tare_n', L.Properties.VariableNames)              % rows before the last tare keep their own zero
    b(tn ~= max(tn)) = 0;
end
end
