%RUN_DAY1_CHECKS Milestone M1: build the model, run a nominal throttle
% profile, check steady state against an independent analytic solution,
% and check the datasheet no-load point. Writes figures and tables to
% ../results/day1.

clear; close all;
here = fileparts(mfilename('fullpath'));
addpath(here);
outdir = fullfile(here, '..', 'results', 'day1');
if ~exist(outdir, 'dir'), mkdir(outdir); end

P = params_A2217_1045();
push_params(P);
mdl = build_motor_prop_model();

%% 1) Nominal throttle staircase (step up, step down)
steps = [0 0.2 0.4 0.6 0.8 0.5 0];       % throttle levels
t_hold = 0.8;                            % s per level
tk = (0:numel(steps)-1)*t_hold;
u_in = [tk' steps'];
assignin('base','u_in',u_in);
assignin('base','t_stop',tk(end)+t_hold);
out = sim(mdl);

fig = figure('Position',[100 100 900 750],'Visible','off');
tiledlayout(4,1,'TileSpacing','compact');
nexttile; stairs(out.u.Time, out.u.Data,'k','LineWidth',1.2); ylabel('throttle u'); grid on;
title('A2217/8T 1100KV + 1045, 3S nominal throttle steps');
nexttile; plot(out.rpm.Time, out.rpm.Data,'LineWidth',1.2); ylabel('speed (rpm)'); grid on;
nexttile; plot(out.i_m.Time, out.i_m.Data, out.i_batt.Time, out.i_batt.Data,'LineWidth',1.2);
yline(P.I_max,'r--','18 A max'); ylabel('current (A)'); legend('motor','battery','Location','northwest'); grid on;
nexttile; yyaxis left; plot(out.T.Time, out.T.Data/9.80665*1000,'LineWidth',1.2); ylabel('thrust (g)');
yyaxis right; plot(out.Q.Time, out.Q.Data*1000,'LineWidth',1.2); ylabel('torque (mN m)');
xlabel('time (s)'); grid on;
exportgraphics(fig, fullfile(outdir,'nominal_throttle_steps.png'), 'Resolution',150);

%% 2) Steady-state sweep: Simulink vs independent analytic solution
u_list = 0.1:0.1:1.0;
assignin('base','t_stop',1.5);
ss = zeros(numel(u_list), 8);
for k = 1:numel(u_list)
    u = u_list(k);
    assignin('base','u_in',[0 u]);
    o = sim(mdl);
    sim_w = o.w.Data(end);
    ana = steady_state(P, u);
    ss(k,:) = [u, sim_w*60/(2*pi), ana.rpm, o.i_m.Data(end), ana.i, ...
               o.i_batt.Data(end), o.T.Data(end)/9.80665*1000, ana.T/9.80665*1000];
end
SS = array2table(ss, 'VariableNames', {'u','rpm_sim','rpm_analytic','i_motor_sim_A', ...
    'i_motor_analytic_A','i_batt_sim_A','thrust_sim_g','thrust_analytic_g'});
SS.rpm_err_pct = 100*(SS.rpm_sim - SS.rpm_analytic)./SS.rpm_analytic;
writetable(SS, fullfile(outdir,'steady_state_sweep.csv'));

fig = figure('Position',[100 100 900 380],'Visible','off');
tiledlayout(1,3,'TileSpacing','compact');
nexttile; plot(SS.u, SS.rpm_sim,'o-', SS.u, SS.rpm_analytic,'x--'); xlabel('u'); ylabel('rpm'); grid on;
legend('Simulink','analytic','Location','northwest');
nexttile; plot(SS.u, SS.i_motor_sim_A,'o-', SS.u, SS.i_batt_sim_A,'s-'); yline(P.I_max,'r--','18 A');
xlabel('u'); ylabel('current (A)'); legend('motor','battery','Location','northwest'); grid on;
nexttile; plot(SS.u, SS.thrust_sim_g,'o-', SS.u, SS.thrust_analytic_g,'x--'); xlabel('u'); ylabel('thrust (g)'); grid on;
exportgraphics(fig, fullfile(outdir,'steady_state_sweep.png'), 'Resolution',150);

%% 3) Datasheet no-load check: prop removed, 10 V, full throttle
Pn = P; Pn.cT_fac = 0; Pn.cP_fac = 0; Pn.Vb = P.V_I0;
push_params(Pn);
assignin('base','u_in',[0 1]); assignin('base','t_stop',2);
o = sim(mdl);
noload_I   = o.i_m.Data(end);
noload_rpm = o.rpm.Data(end);
push_params(P);

%% 4) Parameter table + summary
names = {'Kv','ke','kt','R_m','L_m','B_v','J_r','R_b','D_p','Vb','rho','I0','I_max'};
src = {'datasheet','1/Kv','= ke (SI)','datasheet','ASSUMPTION','from datasheet no-load I0', ...
       'ASSUMPTION (bell + prop estimate)','ASSUMPTION','1045 prop','3S nominal','ISA (BME280 live)', ...
       'datasheet','datasheet'};
vals = cellfun(@(n) P.(n), names);
writetable(table(names', vals', src', 'VariableNames',{'parameter','value','source'}), ...
    fullfile(outdir,'parameters.csv'));

fid = fopen(fullfile(outdir,'day1_summary.txt'),'w');
fprintf(fid, 'Day 1 / M1 summary (%s)\n\n', datestr(now,'yyyy-mm-dd HH:MM'));
fprintf(fid, 'No-load check (10 V, no prop): I = %.3f A (datasheet 1.0 A), %.0f rpm (Kv*V = %.0f)\n', ...
    noload_I, noload_rpm, P.Kv*P.V_I0);
fprintf(fid, 'Max |Simulink - analytic| rpm error over sweep: %.3f %%\n', max(abs(SS.rpm_err_pct)));
fprintf(fid, 'Full throttle 3S: %.0f rpm, motor %.1f A, battery %.1f A, thrust %.0f g\n', ...
    SS.rpm_sim(end), SS.i_motor_sim_A(end), SS.i_batt_sim_A(end), SS.thrust_sim_g(end));
fprintf(fid, 'Highest throttle with motor current <= 18 A: u = %.1f\n', ...
    max(SS.u(SS.i_motor_sim_A <= P.I_max)));
fprintf(fid, '\nSteady-state sweep:\n');
fprintf(fid, '%s\n', evalc('disp(SS)'));
fclose(fid);
type(fullfile(outdir,'day1_summary.txt'));

%% --- independent steady state: kt*i = kD(w) w^2 + B w,  i = (u Vb - ke w)/(R_m + u^2 R_b)
function s = steady_state(P, u)
Rtot = P.R_m + u^2*P.R_b;
CT = @(w) interp1(P.rpm_tab, P.CT_tab, min(max(w*60/(2*pi), P.rpm_tab(1)), P.rpm_tab(end)));
CP = @(w) interp1(P.rpm_tab, P.CP_tab, min(max(w*60/(2*pi), P.rpm_tab(1)), P.rpm_tab(end)));
Qa = @(w) P.cP_fac*CP(w)/(2*pi)*P.rho*(w/(2*pi)).^2*P.D_p^5;
f  = @(w) P.kt*(u*P.Vb - P.ke*w)/Rtot - Qa(w) - P.B_v*w;
w  = fzero(f, [0, u*P.Vb/P.ke]);
s.rpm = w*60/(2*pi);
s.i   = (u*P.Vb - P.ke*w)/Rtot;
s.T   = P.cT_fac*CT(w)*P.rho*(w/(2*pi))^2*P.D_p^4;
end
