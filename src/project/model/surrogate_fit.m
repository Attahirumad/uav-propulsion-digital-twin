%SURROGATE_FIT Day 5: Gaussian-process (Kriging) surrogate per output,
% compared with a quadratic response surface. Trained on the 100-case LHS
% design, tested on the independent 30-case validation design.
% Writes ../doe/surrogate.mat (compact models), metrics and plots.

clear; close all;
here = fileparts(mfilename('fullpath'));
doe  = fullfile(here, '..', 'doe');
load(fullfile(doe,'doe_ranges.mat'), 'vars','lo','hi');

Rt = readtable(fullfile(doe,'doe_train_results.csv'));
Rv = readtable(fullfile(doe,'doe_validation_results.csv'));
Rt = Rt(Rt.status ~= "solver_error" & Rt.status ~= "not_settled", :);   % over_current kept
Rv = Rv(Rv.status ~= "solver_error" & Rv.status ~= "not_settled", :);

outs  = {'rpm','i_motor_A','thrust_g','P_elec_W','t63_s'};
units = {'rpm','A','g','W','s'};
Xt = Rt{:,vars}; Xv = Rv{:,vars};
Zt = (Xt - lo)./(hi - lo);  Zv = (Xv - lo)./(hi - lo);      % unit cube

S = struct('vars',{vars}, 'lo',lo, 'hi',hi, 'outs',{outs}, 'units',{units});
M = table('Size',[0 8], 'VariableTypes',{'string','string','double','double','double','double','double','double'}, ...
    'VariableNames',{'output','model','R2','RMSE','MAE','maxAbsErr','NRMSE_pct','fit_time_s'});

fig = figure('Position',[50 50 1500 600],'Visible','off');
tl = tiledlayout(2, numel(outs), 'TileSpacing','compact');
for j = 1:numel(outs)
    yt = Rt.(outs{j}); yv = Rv.(outs{j});

    tic;
    gp = fitrgp(Zt, yt, 'KernelFunction','ardsquaredexponential', 'BasisFunction','linear', ...
        'Standardize',false, 'FitMethod','exact', 'PredictMethod','exact');
    tg = toc;
    [pg, sg] = predict(gp, Zv);

    tic;
    qs = fitlm(Zt, yt, 'quadratic');
    tq = toc;
    pq = predict(qs, Zv);

    M = [M; metrics(outs{j}, "GPR (ARD SE)", yv, pg, tg); metrics(outs{j}, "Quadratic RSM", yv, pq, tq)]; %#ok<AGROW>
    S.gpr.(outs{j}) = compact(gp);
    S.cv_sigma.(outs{j}) = mean(sg);

    nexttile(j);
    errorbar(yv, pg, 2*sg, 'o', 'MarkerSize',4, 'CapSize',2); hold on;
    plot(yv, pq, 'x', 'MarkerSize',5);
    lims = [min([yv;pg]) max([yv;pg])]; plot(lims, lims, 'k--');
    title(strrep(outs{j},'_','\_')); xlabel(['Simulink (' units{j} ')']); ylabel('surrogate');
    if j == 1, legend('GPR \pm2\sigma','quadratic','y=x','Location','northwest'); end
    grid on;
    nexttile(numel(outs)+j);
    stem(1:numel(yv), pg - yv, 'filled', 'MarkerSize',3); hold on;
    stem(1:numel(yv), pq - yv, 'MarkerSize',3);
    xlabel('validation case'); ylabel(['residual (' units{j} ')']); grid on;
end
title(tl, 'Surrogate validation on 30 unseen LHS cases (trained on 100)');
exportgraphics(fig, fullfile(doe,'surrogate_validation.png'), 'Resolution',130);

S.metrics = M;
S.trained = datestr(now,'yyyy-mm-dd HH:MM');
save(fullfile(doe,'surrogate.mat'), '-struct', 'S');
writetable(M, fullfile(doe,'surrogate_metrics.csv'));
disp(M);

%% Speed check: surrogate vs Simulink per query
tic; for k = 1:200, predict(S.gpr.rpm, rand(1,5)); end; tq = toc/200;
fprintf('GPR query: %.2f ms per prediction\n', 1e3*tq);

function row = metrics(name, model, y, p, t)
e = p - y;
row = table(string(name), model, 1 - sum(e.^2)/sum((y-mean(y)).^2), sqrt(mean(e.^2)), mean(abs(e)), ...
    max(abs(e)), 100*sqrt(mean(e.^2))/(max(y)-min(y)), t, ...
    'VariableNames',{'output','model','R2','RMSE','MAE','maxAbsErr','NRMSE_pct','fit_time_s'});
end
