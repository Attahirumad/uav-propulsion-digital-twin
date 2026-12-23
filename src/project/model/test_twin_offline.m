%TEST_TWIN_OFFLINE Run every virtual-rig scenario through TwinCore and plot
% estimates against the hidden truth. Writes ../results/twin_offline/.
clear; close all;
here = fileparts(mfilename('fullpath')); addpath(here);
outdir = fullfile(here,'..','results','twin_offline');
if ~exist(outdir,'dir'), mkdir(outdir); end
P = params_A2217_1045();
S = load(fullfile(here,'..','doe','surrogate.mat'));
names = {'Nominal','Prop damage','Imbalance','Hot day + low battery','Sensor dropout'};
summary = strings(0,1);
for k = 1:numel(names)
    [tel, truth, sc] = virtual_rig(names{k}, P);
    tw = TwinCore(P, S);
    for r = 1:height(tel)
        s = table2struct(tel(r,:));
        o(r) = tw.step(s); %#ok<SAGROW>
    end
    L = struct2table(o(:)); clear o
    spin = truth.u > 0.2 & [false; diff(truth.u)==0] ;
    eT = L.T_g(spin) - truth.thrust_g(spin); eI = L.i_motor(spin) - truth.i_motor(spin);
    first_anom = L.t(find(L.status=="ANOMALY",1)); if isempty(first_anom), first_anom = NaN; end
    first_warn = L.t(find(L.status~="HEALTHY",1)); if isempty(first_warn), first_warn = NaN; end
    summary(end+1) = sprintf(['%-22s thrust RMSE %5.1f g | current RMSE %4.2f A | final theta %.3f (true %.3f) | ' ...
        'first non-healthy %5.1f s | first anomaly %5.1f s | final limit %.2f'], ...
        names{k}, sqrt(mean(eT.^2)), sqrt(mean(eI.^2)), L.theta(end), truth.theta(end), first_warn, first_anom, L.u_limit(end)); %#ok<SAGROW>

    fig = figure('Position',[50 50 1100 900],'Visible','off');
    tl = tiledlayout(5,1,'TileSpacing','compact');
    nexttile; plot(truth.t, truth.rpm,'k', tel.t, tel.rpm,'.', L.t, L.rpm_exp,'--', L.t, L.rpm,'LineWidth',1);
    ylabel('rpm'); legend('truth','FC-51','surrogate (healthy)','EKF','Location','best'); grid on;
    nexttile; plot(truth.t, truth.thrust_g,'k', L.t, L.T_g,'b', tel.t, tel.T_meas,'.', 'MarkerSize',3); hold on;
    fill([L.t; flipud(L.t)], [L.T_g+2*L.T_sd_g; flipud(L.T_g-2*L.T_sd_g)], 'b','FaceAlpha',0.15,'EdgeColor','none');
    ylabel('thrust (g)'); legend('truth (hidden)','EKF estimate','load cell (validation)','\pm2\sigma','Location','best'); grid on;
    nexttile; plot(truth.t, truth.i_motor,'k', L.t, L.i_motor,'r'); yline(16,'--','16 A'); ylabel('motor current (A)'); grid on;
    legend('truth (hidden)','EKF estimate','Location','best');
    nexttile; plot(truth.t, truth.theta,'k', L.t, L.theta,'m'); hold on;
    fill([L.t; flipud(L.t)], [L.theta+2*L.theta_sd; flipud(L.theta-2*L.theta_sd)], 'm','FaceAlpha',0.15,'EdgeColor','none');
    ylim([0.7 1.15]); ylabel('prop health \theta'); grid on;
    nexttile; st = double(categorical(L.status, ["HEALTHY","WARNING","ANOMALY"]));
    yyaxis left; stairs(L.t, st,'LineWidth',1.5); yticks(1:3); yticklabels({'HEALTHY','WARNING','ANOMALY'}); ylim([0.5 3.5]);
    yyaxis right; plot(L.t, L.u_limit, L.t, L.u); ylabel('throttle / limit'); xlabel('time (s)'); grid on;
    title(tl, sprintf('%s - %s', sc.name, sc.desc));
    exportgraphics(fig, fullfile(outdir, sprintf('twin_%s.png', lower(strrep(strrep(names{k},' ','_'),'+','')))), 'Resolution',120);
    writetable(L(:, {'t','u','rpm_meas','rpm','rpm_exp','theta','theta_sd','i_motor','T_g','T_sd_g','T_meas_g','vib','vib_index','status','u_limit'}), ...
        fullfile(outdir, sprintf('twin_%s.csv', lower(strrep(strrep(names{k},' ','_'),'+','')))));
end
fprintf('%s\n', summary);
writelines(summary, fullfile(outdir,'summary.txt'));
