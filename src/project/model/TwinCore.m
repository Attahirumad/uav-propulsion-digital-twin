classdef TwinCore < handle
%TWINCORE The digital-twin "brain", independent of data source (Simulink
% virtual rig replay or live MQTT from the ESP32).
%
% Each telemetry sample -> (1) surrogate expectation for a HEALTHY unit at
% the measured conditions, (2) EKF estimate of the unmeasurable quantities,
% (3) vibration imbalance index, (4) Healthy/Warning/Anomaly decision,
% (5) throttle limit command sent back to the physical rig.

    properties
        P                   % model parameters
        S                   % surrogate struct (doe/surrogate.mat)
        ekf                 % MotorEKF
        I_cont = 16         % A, continuous current limit (datasheet 5-16 A)
        u_safe = 0.30       % throttle cap after an anomaly
        status = "HEALTHY"
        u_limit = 0.85
        vib_coef = [NaN NaN] % healthy baseline vib = a0 + a2*(w/1000)^2, learned
        vib_cal = zeros(0,2)
        t_last = NaN
        persist = 0          % seconds the raw status has disagreed
        raw_prev = "HEALTHY"
        limit_timer = 0
        thrust_avail_g = NaN
        log = []
    end

    methods
        function obj = TwinCore(P, S)
            obj.P = P; obj.S = S; obj.ekf = MotorEKF(P);
            if isfield(P, 'vib_coef'), obj.vib_coef = P.vib_coef; end   % rig baseline, else learned online
            obj.u_limit = obj.compute_limit(P.Vb, P.rho, 1);
        end

        function reset(obj)
            obj.ekf.reset(0); obj.status = "HEALTHY"; obj.t_last = NaN;
            obj.vib_coef = [NaN NaN]; obj.vib_cal = zeros(0,2); obj.persist = 0;
            if isfield(obj.P, 'vib_coef'), obj.vib_coef = obj.P.vib_coef; end
            obj.raw_prev = "HEALTHY"; obj.limit_timer = 0; obj.log = [];
            obj.u_limit = obj.compute_limit(obj.P.Vb, obj.P.rho, 1);
        end

        function o = step(obj, s)
            % s: t, u, Vb, rho, rpm (NaN = dropout), vib (m/s^2 rms), T_meas (NaN if no load cell)
            if isnan(obj.t_last), dt = 0.05; else, dt = max(1e-3, s.t - obj.t_last); end
            obj.t_last = s.t;

            e = obj.ekf.step(dt, s.u, s.Vb, s.rho, s.rpm);
            o = e; o.t = s.t; o.u = s.u; o.Vb = s.Vb; o.rho = s.rho;
            o.rpm_meas = s.rpm; o.vib = s.vib; o.T_meas_g = s.T_meas;
            o.T_g = e.T_N/9.80665*1000; o.T_sd_g = e.T_sd/9.80665*1000;

            % Open-circuit battery voltage (the DOE/surrogate input) from the
            % measured terminal voltage and the estimated battery current
            Voc = s.Vb + obj.P.R_b*e.i_batt;
            o.Voc = Voc;

            % (1) Surrogate expectation for a healthy unit at these conditions
            x = [s.u Voc s.rho 1 1];
            o.in_envelope = all(x >= obj.S.lo - 1e-9 & x <= obj.S.hi + 1e-9);
            z = (min(max(x, obj.S.lo), obj.S.hi) - obj.S.lo)./(obj.S.hi - obj.S.lo);
            if s.u >= obj.S.lo(1) - 0.05
                [o.rpm_exp, sd] = predict(obj.S.gpr.rpm, z);
                o.i_exp  = predict(obj.S.gpr.i_motor_A, z);
                o.T_exp_g= predict(obj.S.gpr.thrust_g, z);
                o.P_exp  = predict(obj.S.gpr.P_elec_W, z);
                o.resid_rpm = o.rpm - o.rpm_exp;                       % filtered speed vs healthy twin
                o.resid_norm = o.resid_rpm/sqrt(sd^2 + e.rpm_sd^2 + 15^2);
            else
                [o.rpm_exp, o.i_exp, o.T_exp_g, o.P_exp, o.resid_rpm, o.resid_norm] = deal(NaN);
            end

            % (3) Vibration: learn healthy baseline in the first steady samples
            wk = e.rpm*2*pi/60/1000;
            if any(isnan(obj.vib_coef)) && isfinite(s.vib) && s.u > 0.2
                obj.vib_cal(end+1,:) = [wk s.vib];
                if size(obj.vib_cal,1) >= 60 && range(obj.vib_cal(:,1)) > 0.05
                    A = [ones(size(obj.vib_cal,1),1) obj.vib_cal(:,1).^2];
                    obj.vib_coef = (A\obj.vib_cal(:,2))';
                end
            end
            if all(isfinite(obj.vib_coef)) && isfinite(s.vib) && s.u > 0.1
                o.vib_exp = obj.vib_coef(1) + obj.vib_coef(2)*wk^2;
                o.vib_index = s.vib/max(o.vib_exp, 1e-3);
            else
                o.vib_exp = NaN; o.vib_index = NaN;
            end

            % (4) Health decision with 1 s persistence
            dth = abs(e.theta - 1);
            spinning = s.u > 0.15 && e.rpm > 1500;
            raw = obj.status;                      % hold the verdict while stopped
            if spinning
                raw = "HEALTHY";
                if dth > 0.12 || o.vib_index > 2.5, raw = "ANOMALY";
                elseif dth > 0.06 || o.vib_index > 1.6 || e.nis_mean > 4, raw = "WARNING";
                end
            end
            if obj.status == "ANOMALY", raw = "ANOMALY"; end   % latched until reset
            if raw ~= obj.status
                if raw == obj.raw_prev, obj.persist = obj.persist + dt; else, obj.persist = dt; end
                if obj.persist >= 1.0, obj.status = raw; obj.persist = 0; end
            else
                obj.persist = 0;
            end
            obj.raw_prev = raw;
            o.status = obj.status;
            o.health_pct = max(0, 100*(1 - dth/0.2));

            % (5) Throttle limit back to the rig (recomputed every 0.5 s)
            obj.limit_timer = obj.limit_timer + dt;
            if obj.limit_timer >= 0.5
                obj.limit_timer = 0;
                ul = obj.compute_limit(Voc, s.rho, e.theta);
                if obj.status == "ANOMALY", ul = min(ul, obj.u_safe); end
                obj.u_limit = ul;
                st = motor_steady(obj.P, ul, Voc, s.rho, e.theta, 1);
                obj.thrust_avail_g = st.T/9.80665*1000;      % thrust the unit can still promise
            end
            o.u_limit = obj.u_limit;
            o.thrust_avail_g = obj.thrust_avail_g;
            o.decision = obj.decision_text(o);
            obj.log = [obj.log; o]; %#ok<AGROW>
        end

        function ul = compute_limit(obj, Vb, rho, theta)
            % Largest throttle whose steady motor current stays <= I_cont
            g = @(u) motor_steady(obj.P, u, Vb, rho, theta, 1).i - obj.I_cont;
            if g(1) <= 0, ul = 1; return; end
            ul = fzero(g, [0.05 1]);
            ul = floor(ul*100)/100;
        end

        function txt = decision_text(~, o)
            switch o.status
                case "HEALTHY"
                    txt = sprintf('Fit to fly. Throttle limit %.0f%% (I <= 16 A).', 100*o.u_limit);
                case "WARNING"
                    txt = sprintf('Inspect propeller after this run. Prop health %.0f%%.', o.health_pct);
                otherwise
                    txt = sprintf('NOT fit to fly. Throttle capped at %.0f%%. Replace propeller / check mount.', 100*o.u_limit);
            end
        end
    end
end
