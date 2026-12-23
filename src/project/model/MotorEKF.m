classdef MotorEKF < handle
%MOTOREKF Extended Kalman filter for the motor-propeller unit (Module 04a,
% augmented-state parameter estimation after Plett 2004).
%
%   State     x = [w; theta]   rotor speed (rad/s), propeller health factor
%   Inputs    u (throttle), Vb (V, divider), rho (kg/m^3, BME280)
%   Measured  y = w            from FC-51 rpm
%   Estimated (unmeasurable): theta, motor current, shaft torque, thrust,
%             electrical power -- each with a 1-sigma band.
%
% Current is quasi-steady (L/R ~ 0.2 ms << sample time), which removes the
% stiff electrical state:  i = max(0, (u Vb - ke w)/R_m), where Vb is the
% MEASURED battery terminal voltage (sag already included, so no R_b term).
% theta scales both CT and CP; it is a random walk with small process noise.

    properties
        P                       % parameter struct (params_A2217_1045)
        x  = [0; 1]             % state estimate
        Pk = diag([10^2, 0.05^2])
        Qw = diag([2.0^2, 1e-3^2])   % process noise per 50 ms step
        Rw = (25*2*pi/60)^2          % FC-51 rpm noise: 25 rpm 1-sigma
        nis_buf = nan(1,40)          % rolling normalized innovation squared
        nis_i = 0
        last = struct()
    end

    methods
        function obj = MotorEKF(P)
            obj.P = P;
            if isfield(P, 'rpm_noise_sd'), obj.Rw = (P.rpm_noise_sd*2*pi/60)^2; end   % measured on the rig
        end

        function reset(obj, w0)
            if nargin < 2, w0 = 0; end
            obj.x = [w0; 1]; obj.Pk = diag([10^2, 0.05^2]);
            obj.nis_buf(:) = nan; obj.nis_i = 0;
        end

        function out = step(obj, dt, u, Vb, rho, rpm_meas)
            % Predict
            f = @(x) obj.propagate(x, dt, u, Vb, rho);
            xp = f(obj.x);
            F  = obj.jacobian(f, obj.x);
            Pp = F*obj.Pk*F' + obj.Qw*(dt/0.05);

            % Update (skip on dropout)
            H = [1 0];
            if isfinite(rpm_meas)
                y  = rpm_meas*2*pi/60;
                nu = y - H*xp;
                S  = H*Pp*H' + obj.Rw;
                K  = Pp*H'/S;
                obj.x  = xp + K*nu;
                obj.Pk = (eye(2) - K*H)*Pp*(eye(2) - K*H)' + K*obj.Rw*K';   % Joseph form
                nis = nu^2/S;
            else
                obj.x = xp; obj.Pk = Pp; nu = nan; S = nan; nis = nan;
            end
            obj.x(1) = max(obj.x(1), 0);
            obj.x(2) = min(max(obj.x(2), 0.3), 1.6);
            obj.nis_i = mod(obj.nis_i, numel(obj.nis_buf)) + 1;
            obj.nis_buf(obj.nis_i) = nis;

            out = obj.outputs(u, Vb, rho);
            out.innov_rpm = nu*60/(2*pi);
            out.S_rpm     = sqrt(S)*60/(2*pi);
            out.nis       = nis;
            out.nis_mean  = mean(obj.nis_buf, 'omitnan');
            obj.last = out;
        end

        function out = outputs(obj, u, Vb, rho)
            P = obj.P; w = obj.x(1); th = obj.x(2);
            sw = sqrt(obj.Pk(1,1)); sth = sqrt(obj.Pk(2,2));
            i  = obj.current(w, u, Vb);
            [CT, CP] = obj.coeffs(w);
            n2 = (w/(2*pi))^2;
            T  = th*P.cT_fac*CT*rho*n2*P.D_p^4;
            Q  = th*P.cP_fac*CP/(2*pi)*rho*n2*P.D_p^5;
            out.rpm     = w*60/(2*pi);
            out.rpm_sd  = sw*60/(2*pi);
            out.theta   = th;
            out.theta_sd= sth;
            out.i_motor = i;
            out.i_sd    = P.ke/P.R_m*sw;
            out.i_batt  = u*i;
            out.T_N     = T;
            out.T_sd    = sqrt((T/max(th,eps)*sth)^2 + (2*T/max(w,eps)*sw)^2);
            out.Q_Nm    = Q;
            out.P_elec  = Vb*u*i;
            out.P_shaft = Q*w;
            out.eta     = out.P_shaft/out.P_elec;
            if out.P_elec < 1, out.eta = NaN; end
        end

        function i = current(obj, w, u, Vb)
            P = obj.P;
            i = max(0, (u*Vb - P.ke*w)/P.R_m);
        end

        function [CT, CP] = coeffs(obj, w)
            P = obj.P;
            rpm = min(max(w*60/(2*pi), P.rpm_tab(1)), P.rpm_tab(end));
            CT = interp1(P.rpm_tab, P.CT_tab, rpm);
            CP = interp1(P.rpm_tab, P.CP_tab, rpm);
        end

        function xn = propagate(obj, x, dt, u, Vb, rho)
            % RK4 on the rotor equation, theta held (random walk)
            P = obj.P; th = x(2);
            dw = @(w) (P.kt*obj.current(w,u,Vb) ...
                       - th*P.cP_fac*obj.cp_at(w)/(2*pi)*rho*(w/(2*pi))^2*P.D_p^5 ...
                       - P.B_v*w)/P.J_r;
            nsub = max(1, ceil(dt/0.005)); h = dt/nsub; w = x(1);
            for k = 1:nsub
                k1 = dw(w); k2 = dw(w+h/2*k1); k3 = dw(w+h/2*k2); k4 = dw(w+h*k3);
                w = max(0, w + h/6*(k1+2*k2+2*k3+k4));
            end
            xn = [w; th];
        end

        function c = cp_at(obj, w)
            [~, c] = obj.coeffs(w);
        end

        function F = jacobian(~, f, x)
            fx = f(x); F = zeros(2);
            d = [max(1e-3*abs(x(1)),1e-2); 1e-4];
            for j = 1:2
                xd = x; xd(j) = xd(j) + d(j);
                F(:,j) = (f(xd) - fx)/d(j);
            end
        end
    end
end
