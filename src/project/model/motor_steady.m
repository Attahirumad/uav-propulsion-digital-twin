function s = motor_steady(P, u, Vb, rho, theta, Rfac)
%MOTOR_STEADY Steady operating point of the motor-propeller model.
%   s = motor_steady(P, u, Vb, rho, theta, Rfac) solves
%   kt*i = theta*Q_aero(w) + B*w with i = (u*Vb - ke*w)/(Rfac*R_m + u^2*R_b).
%   Returns rpm, motor/battery current, thrust (N), torque (N m), P_elec (W).
if nargin < 5 || isempty(theta), theta = 1; end
if nargin < 6 || isempty(Rfac),  Rfac  = 1; end
Rtot = Rfac*P.R_m + u^2*P.R_b;
if u <= 0
    s = struct('w',0,'rpm',0,'i',0,'i_batt',0,'T',0,'Q',0,'P_elec',0); return;
end
f = @(w) P.kt*(u*Vb - P.ke*w)/Rtot - theta*prop_coeffs(P, w, rho, 'Q') - P.B_v*w;
w = fzero(f, [0, u*Vb/P.ke]);
s.w      = w;
s.rpm    = w*60/(2*pi);
s.i      = (u*Vb - P.ke*w)/Rtot;
s.i_batt = u*s.i;
s.T      = theta*prop_coeffs(P, w, rho, 'T');
s.Q      = theta*prop_coeffs(P, w, rho, 'Q');
s.P_elec = Vb*s.i_batt;
end

function v = prop_coeffs(P, w, rho, which)
rpm = min(max(w*60/(2*pi), P.rpm_tab(1)), P.rpm_tab(end));
n2  = (w/(2*pi)).^2;
if which == 'T'
    v = P.cT_fac*interp1(P.rpm_tab, P.CT_tab, rpm)*rho*n2*P.D_p^4;
else
    v = P.cP_fac*interp1(P.rpm_tab, P.CP_tab, rpm)/(2*pi)*rho*n2*P.D_p^5;
end
end
