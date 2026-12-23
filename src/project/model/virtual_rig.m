function [tel, truth, sc] = virtual_rig(name, P)
%VIRTUAL_RIG Run motor_prop_twin.slx as a stand-in for the physical rig and
% return telemetry sampled at 20 Hz exactly as the ESP32 would publish it
% (with sensor noise, sag and dropouts), plus the hidden truth.
%   [tel, truth, sc] = virtual_rig('Prop damage', P)
% Scenarios: 'Nominal', 'Prop damage', 'Imbalance', 'Hot day + low battery',
%            'Sensor dropout'.

if nargin < 2, P = params_A2217_1045(); end
sc = scenario(name);
push_params(P);
assignin('base','Vb',  sc.Vb);
assignin('base','rho', sc.rho);
assignin('base','u_in', sc.u_in);
assignin('base','theta_in', sc.theta_in);
assignin('base','t_stop', sc.t_end);
here = fileparts(mfilename('fullpath'));
load_system(fullfile(here,'motor_prop_twin.slx'));
out = sim('motor_prop_twin');

fs = 20; t = (0:1/fs:sc.t_end)';
rs = @(ts) interp1(ts.Time, ts.Data, t, 'previous', 'extrap');
truth = table(t, rs(out.u), rs(out.rpm), rs(out.i_m), rs(out.i_batt), rs(out.T)/9.80665*1000, ...
    interp1(sc.theta_in(:,1), sc.theta_in(:,2), t, 'linear', sc.theta_in(end,2)), ...
    'VariableNames', {'t','u','rpm','i_motor','i_batt','thrust_g','theta'});

rng(sc.seed);
n = numel(t);
rpm_m = truth.rpm + 25*randn(n,1);
rpm_m(truth.rpm < 300) = 0;                                      % FC-51 sees no pulses
drop = rand(n,1) < sc.p_drop; rpm_m(drop) = NaN;
imb = ones(n,1) + (sc.imb - 1).*(t >= sc.t_fault);
wk  = truth.rpm*2*pi/60/1000;                                    % krad/s
vib = 0.35 + 2.0*imb.*wk.^2 + 0.08*randn(n,1);                    % 1x imbalance ~ w^2 (m/s^2 rms)
Vb_m = sc.Vb - P.R_b*truth.i_batt + 0.03*randn(n,1);
T_m  = truth.thrust_g + 5*randn(n,1);
if ~sc.load_cell, T_m(:) = NaN; end

tel = table(t, truth.u, Vb_m, sc.rho + 0.002*randn(n,1), rpm_m, vib, T_m, ...
    'VariableNames', {'t','u','Vb','rho','rpm','vib','T_meas'});
end

function sc = scenario(name)
sc = struct('name',name, 'Vb',11.1, 'rho',1.20, 't_end',60, 'seed',7, ...
            'p_drop',0.01, 'imb',1, 't_fault',inf, 'load_cell',true);
lv = [0 0.30 0.45 0.60 0.70 0.55 0.40 0.65 0.50 0];
tk = [0 2 8 14 20 26 32 38 46 56];
sc.u_in = [tk' lv'];
sc.theta_in = [0 1; 1 1];
switch name
    case 'Nominal'
    case 'Prop damage'
        sc.theta_in = [0 1; 30 1; 32 0.84];  sc.imb = 1.6; sc.t_fault = 30;
        sc.desc = 'Propeller chip at t = 30 s: CT and CP drop 16 %, slight imbalance.';
    case 'Imbalance'
        sc.imb = 5; sc.t_fault = 25;
        sc.desc = 'Loose adapter / bent shaft at t = 25 s: 1x vibration x5, aero unchanged.';
    case 'Hot day + low battery'
        sc.Vb = 10.7; sc.rho = 1.12;
        sc.desc = 'Hot afternoon (rho 1.12) on a 3.57 V/cell pack: the twin lowers the thrust it can promise.';
    case 'Sensor dropout'
        sc.p_drop = 0.25;
        sc.desc = '25 % of FC-51 samples lost: the EKF keeps predicting with a wider band.';
    otherwise
        error('Unknown scenario "%s"', name);
end
if ~isfield(sc,'desc'), sc.desc = 'Healthy unit, throttle staircase 30-70 %.'; end
end
