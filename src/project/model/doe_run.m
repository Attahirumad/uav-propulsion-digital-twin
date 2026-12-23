%DOE_RUN Day 3-4: 100-case Latin Hypercube design + 30-case independent
% validation design, run through motor_prop_twin.slx, save traceable tables.
%
% DOE variables (engineering justification in ../docs/DOE_SURROGATE.md):
%   u      throttle command            [0.15 0.85]  usable range under the 18 A rating
%   Vb     battery voltage (V)         [10.5 12.6]  3S: 3.5 V/cell (cut-off) to 4.2 V/cell (full)
%   rho    air density (kg/m^3)        [1.10 1.25]  hot Dhahran summer to cool winter morning
%   theta  propeller health factor     [0.80 1.15]  scales CT and CP (damage / wear / mismatch)
%   Rfac   winding resistance factor   [0.90 1.30]  copper temperature rise (+30 % ~ +75 C)
%
% Outputs per case: steady rpm, motor and battery current, thrust, torque,
% electrical power and the 63 % speed rise time after a throttle step.

clear; close all;
here = fileparts(mfilename('fullpath'));
addpath(here);
outdir = fullfile(here, '..', 'doe');
if ~exist(outdir, 'dir'), mkdir(outdir); end

P = params_A2217_1045();
push_params(P);
mdl = 'motor_prop_twin';
if ~exist(fullfile(here,[mdl '.slx']),'file'), build_motor_prop_model(); end
load_system(fullfile(here,[mdl '.slx']));

vars = {'u','Vb','rho','theta','Rfac'};
lo   = [0.15 10.5 1.10 0.80 0.90];
hi   = [0.85 12.6 1.25 1.15 1.30];
save(fullfile(outdir,'doe_ranges.mat'),'vars','lo','hi');

designs = {'train', 100, 541; 'validation', 30, 2026};
for d = 1:size(designs,1)
    tag = designs{d,1}; n = designs{d,2};
    rng(designs{d,3}, 'twister');
    X = lo + lhsdesign(n, numel(vars), 'criterion','maximin', 'iterations',500) .* (hi - lo);
    D = array2table(X, 'VariableNames', vars);
    D = addvars(D, compose('%s_%03d', upper(tag(1)), (1:n)'), 'Before', 1, 'NewVariableNames','case_id');
    writetable(D, fullfile(outdir, sprintf('doe_%s_design.csv', tag)));

    t_step = 0.05; t_end = 1.5;
    in(1:n) = Simulink.SimulationInput(mdl);
    for k = 1:n
        in(k) = in(k).setVariable('u_in', [0 0; t_step X(k,1)]) ...
                     .setVariable('t_stop', t_end) ...
                     .setVariable('Vb', X(k,2)) ...
                     .setVariable('rho', X(k,3)) ...
                     .setVariable('cT_fac', X(k,4)) ...
                     .setVariable('cP_fac', X(k,4)) ...
                     .setVariable('R_m', P.R_m * X(k,5));
    end
    fprintf('Running %d %s cases...\n', n, tag);
    tic; out = sim(in, 'ShowProgress','off', 'UseFastRestart','on'); fprintf('  done in %.1f s\n', toc);

    Y = nan(n, 8); status = strings(n,1);
    for k = 1:n
        o = out(k);
        if ~isempty(o.ErrorMessage), status(k) = "solver_error"; continue; end
        w = o.w.Data; t = o.w.Time; wf = w(end);
        tail = t > t_end - 0.2;
        settled = (max(w(tail)) - min(w(tail))) < 1e-3*max(wf,1);
        k63 = find(w >= 0.632*wf, 1);
        Y(k,:) = [wf*60/(2*pi), o.i_m.Data(end), o.i_batt.Data(end), ...
                  o.T.Data(end)/9.80665*1000, o.Q.Data(end)*1000, o.P_elec.Data(end), ...
                  t(k63) - t_step, settled];
        if ~settled,                 status(k) = "not_settled";
        elseif Y(k,2) > P.I_max,     status(k) = "over_current";   % kept, flagged
        else,                        status(k) = "ok";
        end
    end
    R = [D, array2table(Y(:,1:7), 'VariableNames', ...
        {'rpm','i_motor_A','i_batt_A','thrust_g','torque_mNm','P_elec_W','t63_s'})];
    R.status = status;
    writetable(R, fullfile(outdir, sprintf('doe_%s_results.csv', tag)));
    fprintf('  status: %s\n', strjoin(compose('%s=%d', unique(status), countcats(categorical(status))), ', '));
    clear in
end

%% Design-space figure (pairwise scatter of the training design)
Dt = readtable(fullfile(outdir,'doe_train_design.csv'));
Dv = readtable(fullfile(outdir,'doe_validation_design.csv'));
fig = figure('Position',[50 50 1000 900],'Visible','off');
tl = tiledlayout(5,5,'TileSpacing','tight');
for r = 1:5
    for c = 1:5
        nexttile;
        if r == c
            histogram(Dt.(vars{r}), 10, 'FaceColor',[0.2 0.5 0.8]);
        else
            plot(Dt.(vars{c}), Dt.(vars{r}), '.', 'MarkerSize',9); hold on;
            plot(Dv.(vars{c}), Dv.(vars{r}), 'rx', 'MarkerSize',4);
        end
        if r == 5, xlabel(vars{c}); end
        if c == 1, ylabel(vars{r}); end
    end
end
title(tl, '100-case LHS training design (blue) + 30-case validation design (red)');
exportgraphics(fig, fullfile(outdir,'doe_design_space.png'), 'Resolution',130);
close_system(mdl, 0);
