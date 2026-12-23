function P = params_A2217_1045(which)
%PARAMS_A2217_1045 Parameters for the A2217/8T 1100KV + 1045 prop
% + Skywalker 40A V2 bench unit. Every value carries its source; values
% marked ASSUMPTION are to be calibrated on the rig.
%
%   P = params_A2217_1045()            calibrated set if data/params_calibrated.json
%                                      exists (written by calibrate_from_rig.m), else nominal
%   P = params_A2217_1045('nominal')   datasheet / literature values only
%
% Model (Gauthier et al. 2023, Eqs. 5-6, with viscous friction kept):
%   L di/dt = Vm - R i - ke w
%   J dw/dt = kt i - kD(w) w^2 - B w
%   T       = kT(w) w^2
%   Vm      = u Vb - u^2 Rb i      (averaged ESC, battery resistance Rb)

here = fileparts(mfilename('fullpath'));

%% Motor - A2217/8T 1100KV datasheet
P.Kv     = 1100;                     % rpm/V            datasheet
P.ke     = 60/(2*pi*P.Kv);           % V s/rad          = 1/Kv
P.kt     = P.ke;                     % N m/A            SI identity kt = ke
P.R_m    = 0.150;                    % ohm              datasheet internal resistance
P.I0     = 1.0;                      % A                datasheet no-load current at 10 V
P.V_I0   = 10;                       % V                datasheet no-load test voltage
P.I_max  = 18;                       % A (60 s)         datasheet max current
P.L_m    = 30e-6;                    % H                ASSUMPTION: typical 22xx outrunner (20-50 uH)

% Viscous friction from the no-load point: kt*I0 = B*w0, w0 = (V - I0 R)/ke
w0       = (P.V_I0 - P.I0*P.R_m)/P.ke;
P.B_v    = P.kt*P.I0/w0;             % N m s/rad        derived from datasheet

%% Rotor inertia - ASSUMPTION (weigh bell and prop to refine)
J_bell   = 0.025*0.013^2;            % ~25 g bell at ~13 mm radius
J_prop   = 0.7*0.012*0.254^2/12;     % ~12 g prop, tapered slender rod (0.7 factor)
P.J_r    = J_bell + J_prop;          % kg m^2

%% Propeller - generic 1045, UIUC APC SF 10x4.7 static data
P.D_p    = 0.254;                    % m (10 in)
tab      = readmatrix(fullfile(here,'..','data','prop_apcsf_10x4.7_static.csv'));
P.rpm_tab = tab(:,1)';
P.CT_tab  = tab(:,2)';
P.CP_tab  = tab(:,3)';
P.cT_fac = 1.0;                      % health multiplier on CT (1 = healthy)
P.cP_fac = 1.0;                      % health multiplier on CP (1 = healthy)
P.theta_in = [0 1; 1 1];               % [t theta] time-varying prop health input (fault injection)

%% ESC / battery - Skywalker 40A V2, 3S LiPo
P.Vb     = 11.1;                     % V                3S nominal
P.R_b    = 0.030;                    % ohm              ASSUMPTION: 3S pack + wiring + ESC FETs
P.pwm_min = 1100;                    % us               ESC manual default (recalibrate to 1000)
P.pwm_max = 1940;                    % us               ESC manual default (recalibrate to 2000)

%% Environment
P.rho    = 1.225;                    % kg/m^3           ISA sea level; BMP280 supplies live value

%% Sensors / health baseline (overwritten by calibration)
P.rpm_noise_sd = 25;                 % rpm 1-sigma      ASSUMPTION for the FC-51 (EKF R)
P.vib_coef     = [NaN NaN];          % vib = a0 + a2*(w/1000)^2 ; NaN -> learned online
P.source       = 'nominal';

%% Calibrated overrides from the rig
if nargin < 1, which = 'auto'; end
cal = fullfile(here, '..', 'data', 'params_calibrated.json');
if ~strcmp(which, 'nominal') && exist(cal, 'file')
    C = jsondecode(fileread(cal));
    for f = {'rpm_tab','CT_tab','CP_tab','J_r','ke','kt','B_v','rpm_noise_sd'}
        if isfield(C, f{1}), P.(f{1}) = C.(f{1})(:)'; end
    end
    if isfield(C, 'vib_coef'), P.vib_coef = C.vib_coef(:)'; end
    P.Kv = 60/(2*pi*P.ke);
    P.source = ['calibrated ' C.calibrated_on];
end
end
