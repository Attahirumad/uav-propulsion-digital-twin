classdef PropulsionTwinApp < handle
%PROPULSIONTWINAPP Operator interface for the A2217 motor-propeller digital twin.
%
%   app = PropulsionTwinApp;            % launch
%
% Data sources
%   Virtual rig  - motor_prop_twin.slx runs a scenario, telemetry is replayed
%                  in real time through the twin exactly as live data would be.
%   Live rig     - MQTT telemetry from the ESP32 (or tools/rig_emulator.py);
%                  the twin publishes its throttle limit + status back.
%
% Tabs mirror the twin pipeline: set-up, 3D rig, live analysis, EKF/health,
% surrogate (DOE), telemetry/MQTT, equations/model, hardware.

    properties (Constant)
        BG    = [0.04 0.08 0.14]
        PANEL = [0.07 0.13 0.21]
        CARD  = [0.09 0.17 0.27]
        TEAL  = [0.10 0.42 0.40]
        TXT   = [0.92 0.95 0.98]
        DIM   = [0.60 0.68 0.78]
        GREEN = [0.20 0.80 0.45]
        AMBER = [1.00 0.70 0.15]
        RED   = [0.95 0.25 0.25]
        CYAN  = [0.30 0.80 1.00]
    end

    properties
        Fig; Tabs; Header; Banner; StatusPill
        % setup
        SourceDD; ScenarioDD; SpeedDD; HostEF; PortEF; AssetEF; TruthCB
        ThrottleSL; ThrottleLbl; ArmBtn; FaultPanel
        StartBtn; StopBtn
        % 3D
        Ax3; H3; Cards = struct(); AxStripT; AxStripR; DecisionLbl
        % analysis
        AxRpm; AxCur; AxThr; AxVib
        % EKF
        AxTheta; AxNis; AxStatus; EstTable
        % surrogate
        SurSliders = struct(); SurLabels = struct(); SurAx
        % telemetry
        TopicTable; RawText; LogText; RateLbl
        % engine
        P; S; Core; Tmr
        Mode = "idle"; Tel; Truth; Scn; k = 0; t0 = 0
        Mq = []; Queue = {}; LastRaw = ""; MsgCount = 0; RateT0 = 0
        Buf; TruthBuf; angle = 0; Root
        Armed = false; RigArmed = false; LastPub = 0
        RunFile = ''                       % recorded rig run for 'Recorded rig run (CSV)'
    end

    methods
        % ================================================================ build
        function app = PropulsionTwinApp()
            app.Root = fileparts(fileparts(mfilename('fullpath')));
            addpath(fullfile(app.Root, 'model'), fullfile(app.Root, 'app'));
            app.P = params_A2217_1045();
            app.S = load(fullfile(app.Root, 'doe', 'surrogate.mat'));
            app.Core = TwinCore(app.P, app.S);
            app.buildUI();
            app.resetBuffers();
            app.Tmr = timer('ExecutionMode', 'fixedSpacing', 'Period', 0.1, ...
                'TimerFcn', @(~,~) app.tick(), 'BusyMode', 'drop', 'Name', 'PropulsionTwinTimer');
        end

        function buildUI(app)
            app.Fig = uifigure('Name', 'A2217 Propulsion Digital Twin', 'Color', app.BG, ...
                'Position', [40 40 1560 900], 'CloseRequestFcn', @(~,~) app.onClose());
            g = uigridlayout(app.Fig, [4 1], 'RowHeight', {56, 30, '1x', 48}, ...
                'BackgroundColor', app.BG, 'Padding', [10 8 10 8], 'RowSpacing', 6);

            hdr = uigridlayout(g, [1 3], 'ColumnWidth', {'1x', 230, 150}, 'BackgroundColor', [0.03 0.12 0.24], 'Padding', [14 6 14 6]);
            app.Header = uilabel(hdr, 'Text', 'A2217 / 1045   PROPULSION DIGITAL TWIN   •   ASSET A2217-01', ...
                'FontSize', 22, 'FontWeight', 'bold', 'FontColor', 'w');
            uilabel(hdr, 'Text', 'AE 541 • KFUPM • decide: fit to fly?', 'FontColor', app.DIM, 'FontSize', 12, 'HorizontalAlignment', 'right');
            app.StatusPill = uilabel(hdr, 'Text', 'IDLE', 'FontSize', 16, 'FontWeight', 'bold', ...
                'HorizontalAlignment', 'center', 'BackgroundColor', [0.3 0.33 0.38], 'FontColor', 'w');

            app.Banner = uilabel(g, 'Text', '  READY  |  choose a data source in "1 Set up run" and press Start', ...
                'FontSize', 13, 'FontWeight', 'bold', 'FontColor', [0.05 0.2 0.1], 'BackgroundColor', [0.80 0.95 0.85]);

            app.Tabs = uitabgroup(g);
            app.buildSetupTab(uitab(app.Tabs, 'Title', '1 Set up run', 'BackgroundColor', app.PANEL));
            t3 = uitab(app.Tabs, 'Title', '2 RIG 3D VIEW', 'BackgroundColor', app.PANEL);
            app.build3DTab(t3);
            app.buildAnalysisTab(uitab(app.Tabs, 'Title', '3 Live analysis', 'BackgroundColor', app.PANEL));
            app.buildEkfTab(uitab(app.Tabs, 'Title', '4 EKF & health', 'BackgroundColor', app.PANEL));
            app.buildSurrogateTab(uitab(app.Tabs, 'Title', '5 Surrogate (DOE)', 'BackgroundColor', app.PANEL));
            app.buildTelemetryTab(uitab(app.Tabs, 'Title', '6 Telemetry & MQTT', 'BackgroundColor', app.PANEL));
            app.buildModelTab(uitab(app.Tabs, 'Title', '7 Equations & model', 'BackgroundColor', app.PANEL));
            app.buildHardwareTab(uitab(app.Tabs, 'Title', '8 Rig hardware', 'BackgroundColor', app.PANEL));
            app.Tabs.SelectedTab = t3;

            bar = uigridlayout(g, [1 8], 'ColumnWidth', {140, 100, 150, 150, 150, 150, 170, '1x'}, ...
                'BackgroundColor', app.BG, 'Padding', [0 4 0 4]);
            app.StartBtn = uibutton(bar, 'Text', 'Start run', 'BackgroundColor', app.TEAL, 'FontColor', 'w', ...
                'FontWeight', 'bold', 'ButtonPushedFcn', @(~,~) app.start());
            app.StopBtn = uibutton(bar, 'Text', 'Stop', 'Enable', 'off', 'ButtonPushedFcn', @(~,~) app.stop("Stopped by operator"));
            uibutton(bar, 'Text', 'Open Simulink 3D', 'ButtonPushedFcn', @(~,~) app.openSimulink(true));
            uibutton(bar, 'Text', 'Open physics model', 'ButtonPushedFcn', @(~,~) app.openSimulink(false));
            uibutton(bar, 'Text', 'Export run log', 'ButtonPushedFcn', @(~,~) app.exportLog());
            uibutton(bar, 'Text', 'Open results', 'ButtonPushedFcn', @(~,~) winopen(fullfile(app.Root, 'results')));
            uibutton(bar, 'Text', 'Present full screen', 'BackgroundColor', [0.9 0.35 0.2], 'FontColor', 'w', ...
                'ButtonPushedFcn', @(~,~) set(app.Fig, 'WindowState', 'fullscreen'));
            uilabel(bar, 'Text', 'Prop rotation is shown slowed down; the blur disc shows the real speed.', ...
                'FontColor', app.DIM, 'FontSize', 11);
        end

        % ------------------------------------------------------------- tab 1
        function buildSetupTab(app, tab)
            g = uigridlayout(tab, [1 3], 'ColumnWidth', {'1x', '1x', '1x'}, 'BackgroundColor', app.PANEL, 'Padding', 16, 'ColumnSpacing', 16);

            p1 = app.card(g, 'DATA SOURCE');
            l = uigridlayout(p1, [9 2], 'ColumnWidth', {130, '1x'}, 'RowHeight', repmat({30}, 1, 9), 'BackgroundColor', app.CARD);
            app.lbl(l, 'Source');
            app.SourceDD = uidropdown(l, 'Items', {'Virtual rig (Simulink replay)', 'Live rig (MQTT)', 'Recorded rig run (CSV)'}, ...
                'ValueChangedFcn', @(~,~) app.onSource());
            app.lbl(l, 'Scenario');
            app.ScenarioDD = uidropdown(l, 'Items', {'Nominal', 'Prop damage', 'Imbalance', 'Hot day + low battery', 'Sensor dropout'}, 'Value', 'Prop damage');
            app.lbl(l, 'Replay speed');
            app.SpeedDD = uidropdown(l, 'Items', {'1x real time', '2x', '4x'}, 'Value', '2x');
            app.lbl(l, 'Show hidden truth');
            app.TruthCB = uicheckbox(l, 'Text', 'overlay (validation only)', 'Value', true, 'FontColor', app.TXT);
            app.lbl(l, 'Broker host');
            app.HostEF = uieditfield(l, 'Value', 'localhost');
            app.lbl(l, 'Broker port');
            app.PortEF = uieditfield(l, 'numeric', 'Value', 1883);
            app.lbl(l, 'Asset ID');
            app.AssetEF = uieditfield(l, 'Value', 'A2217-01');
            uilabel(l, 'Text', ' ');
            uilabel(l, 'Text', 'Live mode: run tools/start_broker.py, then the ESP32 or tools/rig_emulator.py', ...
                'FontColor', app.DIM, 'WordWrap', 'on');

            p2 = app.card(g, 'OPERATOR (LIVE RIG)');
            l2 = uigridlayout(p2, [6 1], 'RowHeight', {30, 50, 30, 44, 30, '1x'}, 'BackgroundColor', app.CARD);
            app.ThrottleLbl = uilabel(l2, 'Text', 'Throttle request: 0 %', 'FontColor', app.TXT, 'FontSize', 14, 'FontWeight', 'bold');
            app.ThrottleSL = uislider(l2, 'Limits', [0 100], 'Value', 0, 'FontColor', app.TXT, ...
                'ValueChangingFcn', @(~,e) app.onThrottle(e.Value), 'ValueChangedFcn', @(s,~) app.onThrottle(s.Value));
            uilabel(l2, 'Text', 'The rig applies min(request, twin limit). Arming only at 0 %.', 'FontColor', app.DIM);
            app.ArmBtn = uibutton(l2, 'state', 'Text', 'ARM MOTOR', 'FontWeight', 'bold', 'FontSize', 15, ...
                'BackgroundColor', [0.35 0.1 0.1], 'FontColor', 'w', 'ValueChangedFcn', @(b,~) app.onArm(b.Value));
            uilabel(l2, 'Text', 'Safety: prop guard on, stand clear of the prop plane, battery last.', 'FontColor', app.AMBER, 'WordWrap', 'on');

            p3 = app.card(g, 'FAULT INJECTION (EMULATOR ONLY)');
            l3 = uigridlayout(p3, [7 1], 'RowHeight', repmat({38}, 1, 7), 'BackgroundColor', app.CARD);
            uibutton(l3, 'Text', 'Chip the propeller (theta 0.85)', 'ButtonPushedFcn', @(~,~) app.fault(struct('theta', 0.85)));
            uibutton(l3, 'Text', 'Loose prop adapter (imbalance x4)', 'ButtonPushedFcn', @(~,~) app.fault(struct('imbalance', 4)));
            uibutton(l3, 'Text', 'Battery sag (-0.6 V)', 'ButtonPushedFcn', @(~,~) app.fault(struct('vb_drop', 0.6)));
            uibutton(l3, 'Text', 'FC-51 dropouts (20 %)', 'ButtonPushedFcn', @(~,~) app.fault(struct('drop', 0.2)));
            uibutton(l3, 'Text', 'Clear faults', 'ButtonPushedFcn', @(~,~) app.fault(struct('reset', true)));
            uibutton(l3, 'Text', 'Reset twin (new propeller fitted)', 'ButtonPushedFcn', @(~,~) app.Core.reset());
            uilabel(l3, 'Text', 'These publish to uavtwin/<asset>/sim and only affect the emulator.', 'FontColor', app.DIM, 'WordWrap', 'on');
        end

        % ------------------------------------------------------------- tab 2
        function build3DTab(app, tab)
            g = uigridlayout(tab, [2 2], 'ColumnWidth', {'1x', 380}, 'RowHeight', {'1x', 190}, ...
                'BackgroundColor', app.PANEL, 'Padding', 8, 'RowSpacing', 6, 'ColumnSpacing', 8);
            app.Ax3 = uiaxes(g, 'Color', app.PANEL, 'XColor', app.DIM, 'YColor', app.DIM, 'ZColor', app.DIM, 'GridColor', [0.3 0.4 0.5]);
            app.Ax3.Layout.Row = 1; app.Ax3.Layout.Column = 1;
            title(app.Ax3, 'PRINTED THRUST RIG  •  live state', 'Color', app.TXT);
            app.H3 = rig_draw(app.Ax3);
            grid(app.Ax3, 'on');

            side = uigridlayout(g, [6 1], 'RowHeight', {'1x', '1x', '1x', '1x', '1x', '1.3x'}, 'BackgroundColor', app.PANEL, 'Padding', 0, 'RowSpacing', 6);
            side.Layout.Row = [1 2]; side.Layout.Column = 2;
            app.Cards.thrust = app.kpi(side, 'THRUST  (estimated, not measured)');
            app.Cards.current = app.kpi(side, 'MOTOR CURRENT  (estimated)');
            app.Cards.speed = app.kpi(side, 'ROTOR SPEED  (FC-51 / EKF)');
            app.Cards.health = app.kpi(side, 'PROPELLER HEALTH  theta');
            app.Cards.limit = app.kpi(side, 'TWIN -> RIG  throttle limit');
            pd = app.card(side, 'DECISION');
            ld = uigridlayout(pd, [1 1], 'BackgroundColor', app.CARD);
            app.DecisionLbl = uilabel(ld, 'Text', 'Waiting for data', 'FontColor', app.TXT, 'FontSize', 15, 'FontWeight', 'bold', 'WordWrap', 'on');

            sg = uigridlayout(g, [1 2], 'BackgroundColor', app.PANEL, 'Padding', 0);
            sg.Layout.Row = 2; sg.Layout.Column = 1;
            app.AxStripT = app.darkAxes(sg, 'THRUST: twin estimate vs load cell (g)');
            app.AxStripR = app.darkAxes(sg, 'SPEED: measured vs healthy-twin expectation (rpm)');
        end

        % ------------------------------------------------------------- tab 3
        function buildAnalysisTab(app, tab)
            g = uigridlayout(tab, [2 2], 'BackgroundColor', app.PANEL, 'Padding', 10);
            app.AxRpm = app.darkAxes(g, 'Rotor speed (rpm): FC-51, EKF, surrogate (healthy)');
            app.AxCur = app.darkAxes(g, 'Motor current (A): EKF estimate vs 16 A continuous limit');
            app.AxThr = app.darkAxes(g, 'Thrust (g): EKF \pm2\sigma, load cell, truth');
            app.AxVib = app.darkAxes(g, 'Vibration (m/s^2 rms) and imbalance index');
        end

        % ------------------------------------------------------------- tab 4
        function buildEkfTab(app, tab)
            g = uigridlayout(tab, [2 2], 'ColumnWidth', {'2x', '1x'}, 'BackgroundColor', app.PANEL, 'Padding', 10);
            app.AxTheta = app.darkAxes(g, 'Propeller health theta \pm2\sigma (1 = healthy)');
            app.EstTable = uitable(g, 'ColumnName', {'Quantity', 'Estimate', '1 sigma', 'Source'}, ...
                'RowName', {}, 'ColumnWidth', {170, 90, 80, '1x'}, 'FontSize', 13);
            app.EstTable.Layout.Row = [1 2]; app.EstTable.Layout.Column = 2;
            sub = uigridlayout(g, [1 2], 'BackgroundColor', app.PANEL, 'Padding', 0);
            sub.Layout.Row = 2; sub.Layout.Column = 1;
            app.AxNis = app.darkAxes(sub, 'Innovation consistency: NIS (rolling mean, expect ~1)');
            app.AxStatus = app.darkAxes(sub, 'Health verdict timeline');
        end

        % ------------------------------------------------------------- tab 5
        function buildSurrogateTab(app, tab)
            g = uigridlayout(tab, [1 2], 'ColumnWidth', {420, '1x'}, 'BackgroundColor', app.PANEL, 'Padding', 10, 'ColumnSpacing', 12);
            p = app.card(g, 'WHAT-IF: GPR SURROGATE (0.3 ms per query)');
            l = uigridlayout(p, [12 2], 'ColumnWidth', {150, '1x'}, 'RowHeight', [repmat({40}, 1, 5), repmat({26}, 1, 6), {'1x'}], 'BackgroundColor', app.CARD);
            names = app.S.vars; labels = {'Throttle u', 'Battery V (open circuit)', 'Air density rho', 'Prop health theta', 'Winding R factor'};
            defaults = [0.6 11.1 1.2 1.0 1.0];
            for j = 1:5
                app.lbl(l, sprintf('%s', labels{j}));
                app.SurSliders.(names{j}) = uislider(l, 'Limits', [app.S.lo(j) app.S.hi(j)], 'Value', defaults(j), ...
                    'FontColor', app.TXT, 'ValueChangingFcn', @(~,~) app.onSurrogate(), 'ValueChangedFcn', @(~,~) app.onSurrogate());
            end
            outs = {'rpm', 'i_motor_A', 'thrust_g', 'P_elec_W', 't63_s'};
            ol = {'Speed', 'Motor current', 'Thrust', 'Electrical power', 'Spin-up t63'};
            for j = 1:5
                app.lbl(l, ol{j});
                app.SurLabels.(outs{j}) = uilabel(l, 'Text', '-', 'FontColor', app.CYAN, 'FontSize', 15, 'FontWeight', 'bold');
            end
            app.SurLabels.note = uilabel(l, 'Text', '', 'FontColor', app.AMBER, 'WordWrap', 'on');
            app.SurLabels.note.Layout.Column = [1 2];
            right = uigridlayout(g, [2 1], 'RowHeight', {'1.4x', '1x'}, 'BackgroundColor', app.PANEL, 'Padding', 0);
            uiimage(right, 'ImageSource', fullfile(app.Root, 'doe', 'surrogate_validation.png'), 'ScaleMethod', 'fit');
            m = app.S.metrics;
            uitable(right, 'Data', [cellstr(m.output) cellstr(m.model) num2cell(round([m.R2 m.RMSE m.MAE m.NRMSE_pct], 4))], ...
                'ColumnName', {'Output', 'Model', 'R2 (30 unseen)', 'RMSE', 'MAE', 'NRMSE %'}, 'RowName', {}, 'FontSize', 12);
            app.onSurrogate();
        end

        % ------------------------------------------------------------- tab 6
        function buildTelemetryTab(app, tab)
            g = uigridlayout(tab, [2 2], 'RowHeight', {220, '1x'}, 'BackgroundColor', app.PANEL, 'Padding', 10);
            app.TopicTable = uitable(g, 'ColumnName', {'Topic', 'Direction', 'Rate', 'Payload'}, 'RowName', {}, ...
                'ColumnWidth', {250, 140, 70, '1x'}, 'FontSize', 12);
            app.refreshTopics();
            pr = app.card(g, 'LAST TELEMETRY MESSAGE');
            lr = uigridlayout(pr, [2 1], 'RowHeight', {24, '1x'}, 'BackgroundColor', app.CARD);
            app.RateLbl = uilabel(lr, 'Text', 'no messages', 'FontColor', app.CYAN, 'FontWeight', 'bold');
            app.RawText = uitextarea(lr, 'Editable', 'off', 'FontName', 'Consolas', 'FontSize', 12, ...
                'BackgroundColor', [0.05 0.1 0.17], 'FontColor', app.TXT);
            pl = app.card(g, 'EVENT LOG');
            pl.Layout.Column = [1 2];
            ll = uigridlayout(pl, [1 1], 'BackgroundColor', app.CARD);
            app.LogText = uitextarea(ll, 'Editable', 'off', 'FontName', 'Consolas', 'FontSize', 12, 'Value', {''}, ...
                'BackgroundColor', [0.05 0.1 0.17], 'FontColor', app.TXT);
        end

        % ------------------------------------------------------------- tab 7
        function buildModelTab(app, tab)
            g = uigridlayout(tab, [1 2], 'ColumnWidth', {'1.2x', '1x'}, 'BackgroundColor', app.PANEL, 'Padding', 10);
            eq = {
                'PHYSICS (Gauthier et al. 2023, viscous friction kept)'
                '  ESC            Vm = u*Vb - u^2*Rb*i'
                '  Electrical     L di/dt = Vm - R i - ke w            (i >= 0, brake disabled)'
                '  Rotor          J dw/dt = kt i - Q_aero - B w'
                '  Propeller      T = theta*CT(rpm) rho n^2 D^4,  Q = theta*CP(rpm)/(2pi) rho n^2 D^5'
                '                 CT, CP: UIUC APC SF 10x4.7 static tables'
                ''
                'SURROGATE (Day 3-5)'
                '  100-case maximin LHS over u, Vb, rho, theta, R-factor; 30 unseen validation cases'
                '  GPR, ARD squared-exponential kernel + linear basis, one per output'
                ''
                'EKF (Module 04a, augmented state after Plett 2004)'
                '  x = [w; theta],  y = w (FC-51),  inputs u, Vb (divider), rho (BME280)'
                '  quasi-steady current  i = (u Vb_meas - ke w)/R'
                '  theta: random walk; estimates T, i, Q, P with 1-sigma from P'
                ''
                'HEALTH + DECISION'
                '  |theta-1| > 0.06 or vibration index > 1.6 or NIS > 4  -> WARNING'
                '  |theta-1| > 0.12 or vibration index > 2.5            -> ANOMALY (latched)'
                '  1 s persistence; throttle limit keeps steady current <= 16 A'
                '  ANOMALY caps throttle at 30 % and is sent to the ESP32 over MQTT'};
            ta = uitextarea(g, 'Value', eq, 'Editable', 'off', 'FontName', 'Consolas', 'FontSize', 13, ...
                'BackgroundColor', app.CARD, 'FontColor', app.TXT);
            ta.Layout.Column = 1;
            r = uigridlayout(g, [2 1], 'RowHeight', {'1x', '1x'}, 'BackgroundColor', app.PANEL, 'Padding', 0);
            uiimage(r, 'ImageSource', fullfile(app.Root, 'results', 'day1', 'simulink_top.png'), 'ScaleMethod', 'fit');
            uiimage(r, 'ImageSource', fullfile(app.Root, 'results', 'day1', 'steady_state_sweep.png'), 'ScaleMethod', 'fit');
        end

        % ------------------------------------------------------------- tab 8
        function buildHardwareTab(app, tab)
            g = uigridlayout(tab, [1 2], 'ColumnWidth', {'1.3x', '1x'}, 'BackgroundColor', app.PANEL, 'Padding', 10);
            img = fullfile(app.Root, 'results', 'cad', 'rig_iso.png');
            if exist(img, 'file'), uiimage(g, 'ImageSource', img, 'ScaleMethod', 'fit'); else, uilabel(g, 'Text', ''); end
            bom = {
                'PRINTED PARTS (PETG, 0.2 mm, 4 walls, 30 % gyroid)   cad/print/stl + step'
                '  base_plate .......... 1    210 x 200 mm, bench-clamp corners'
                '  load_cell_tower ..... 1    fixed end of the bar load cell'
                '  motor_carriage ...... 1    motor X-mount slots, FC-51 arm, MPU6050 wing'
                '  guard_quadrant_x4 ... 4    shroud + exhaust finger grid, M3 joined'
                '  guard_stand ......... 1    3 saddle posts (never touches the load path)'
                '  electronics_box/lid . 1+1  ESP32, HX711, divider; BME280 mast on lid'
                '  esc_cradle .......... 1    Skywalker 40A V2, zip-tie channels'
                ''
                'HARDWARE'
                '  A2217/8T 1100KV, 1045 prop (pusher mount), Skywalker 40A V2, 3S LiPo'
                '  ESP32 DevKit, FC-51 + reflective tape on bell, MPU6050, BME280'
                '  5 kg bar load cell + HX711 (bench validation only), 100k/27k divider'
                '  M4 x 20 (x8), M3 x 12 (x16) + nuts, zip ties'
                ''
                'SIGNALS  (uavtwin/<asset>/telemetry, 20 Hz JSON)'
                '  u, rpm, vb, vib, rho (+T, p, RH), T_g (load cell), armed, seq, t_ms'};
            uitextarea(g, 'Value', bom, 'Editable', 'off', 'FontName', 'Consolas', 'FontSize', 13, ...
                'BackgroundColor', app.CARD, 'FontColor', app.TXT);
        end

        % ================================================================ run control
        function start(app)
            app.resetBuffers(); app.Core.reset(); app.k = 0; app.angle = 0;
            src = app.SourceDD.Value;
            try
                if startsWith(src, 'Virtual')
                    app.setBanner(sprintf('RUNNING SIMULINK  |  scenario "%s" ...', app.ScenarioDD.Value), [0.85 0.9 1.0]);
                    drawnow;
                    [app.Tel, app.Truth, app.Scn] = virtual_rig(app.ScenarioDD.Value, app.P);
                    app.Mode = "replay";
                    app.log(sprintf('Virtual rig: %s - %s (%d samples)', app.Scn.name, app.Scn.desc, height(app.Tel)));
                    app.setBanner(sprintf('REPLAY  |  %s  |  %s', app.Scn.name, app.Scn.desc), [0.80 0.95 0.85]);
                elseif startsWith(src, 'Recorded')
                    % a real rig run logged by tools/rig_sweep.py (expo backup / post-analysis)
                    if isempty(app.RunFile) || ~exist(app.RunFile, 'file'), app.pickRun(); end
                    if isempty(app.RunFile), app.setBanner('READY  |  no recording chosen', [0.85 0.9 1.0]); return; end
                    [~, app.Tel] = rig_load(app.RunFile);
                    app.Tel.Vb(~isfinite(app.Tel.Vb)) = app.P.Vb;
                    app.Truth = [];
                    app.Mode = "replay";
                    [~, nm] = fileparts(app.RunFile);
                    app.log(sprintf('Recorded rig run: %s (%d samples, %.0f s)', nm, height(app.Tel), app.Tel.t(end)));
                    app.setBanner(sprintf('RECORDED RIG DATA  |  %s  |  replayed through the twin (load cell shown for comparison only)', nm), [0.95 0.90 0.75]);
                else
                    app.connectMqtt();
                    app.Mode = "live";
                    app.setBanner(sprintf('LIVE  |  MQTT %s:%d  |  asset %s', app.HostEF.Value, app.PortEF.Value, app.AssetEF.Value), [0.80 0.95 0.85]);
                end
            catch err
                app.setBanner(['ERROR  |  ' err.message], [1 0.8 0.8]); app.log(err.message); return;
            end
            app.t0 = tic; app.RateT0 = tic; app.MsgCount = 0;
            app.StartBtn.Enable = 'off'; app.StopBtn.Enable = 'on';
            start(app.Tmr);
        end

        function stop(app, why)
            if strcmp(app.Tmr.Running, 'on'), stop(app.Tmr); end
            if app.Mode == "live"
                app.publishCmd(0, false); app.ArmBtn.Value = false; app.onArm(false);
                try, delete(app.Mq); catch, end
                app.Mq = [];                       % rig disarms itself when the heartbeat stops
            end
            app.Mode = "idle";
            app.StartBtn.Enable = 'on'; app.StopBtn.Enable = 'off';
            app.setBanner(sprintf('RUN ENDED  |  %s  |  status %s', why, app.Core.status), [0.80 0.95 0.85]);
            app.log(why);
        end

        function tick(app)
            ttick = tic;
            try
                if app.Mode == "replay"
                    sp = sscanf(app.SpeedDD.Value, '%d'); if isempty(sp), sp = 1; end
                    tnow = toc(app.t0)*sp;
                    while app.k < height(app.Tel) && app.Tel.t(app.k+1) <= tnow
                        app.k = app.k + 1;
                        s = table2struct(app.Tel(app.k, :));
                        if isempty(app.Truth), app.ingest(s, []); else, app.ingest(s, app.Truth(app.k, :)); end
                        app.LastRaw = jsonencode(s, 'PrettyPrint', true); app.MsgCount = app.MsgCount + 1;
                    end
                    if app.k >= height(app.Tel), app.render(); app.stop('Scenario complete'); return; end
                elseif app.Mode == "live"
                    % heartbeat first: the rig disarms if the twin is silent > 1 s
                    if toc(app.t0) - app.LastPub > 0.2, app.publishTwin(); app.LastPub = toc(app.t0); end
                    q = app.Queue; app.Queue = {};
                    if numel(q) > 10, q = q(end-9:end); end      % backlog: keep the freshest 0.5 s
                    for j = 1:numel(q), app.ingestJson(q{j}); end
                end
                app.render();
                if toc(ttick) > 0.8, app.log(sprintf('slow tick %.2f s', toc(ttick))); end
            catch err
                app.log(['tick: ' err.message]);
            end
        end

        function ingestJson(app, raw)
            d = jsondecode(raw);
            g = @(f, dflt) app.field(d, f, dflt);
            s = struct('t', g('t_ms', 0)/1000, 'u', g('u', 0), 'Vb', g('vb', app.P.Vb), 'rho', g('rho', app.P.rho), ...
                'rpm', g('rpm', NaN), 'vib', g('vib', NaN), 'T_meas', g('T_g', NaN));
            app.LastRaw = raw; app.MsgCount = app.MsgCount + 1;
            if isfield(d, 'armed')
                if app.RigArmed && ~d.armed && app.Armed      % armed -> disarmed edge on the rig
                    app.ArmBtn.Value = false; app.onArm(false);
                    app.log('Rig DISARMED itself (failsafe): re-arm at 0 % throttle');
                end
                app.RigArmed = logical(d.armed);
            end
            app.ingest(s, []);
        end

        function ingest(app, s, truth)
            o = app.Core.step(s);
            b = app.Buf;
            row = [o.t, o.u, o.rpm_meas, o.rpm, o.rpm_exp, o.theta, o.theta_sd, o.i_motor, o.i_sd, ...
                   o.T_g, o.T_sd_g, o.T_meas_g, o.vib, o.vib_index, o.nis_mean, double(categorical(o.status, ["HEALTHY","WARNING","ANOMALY"])), o.u_limit];
            b(end+1, :) = row;
            if size(b, 1) > 2400, b(1, :) = []; end
            app.Buf = b;
            if ~isempty(truth)
                app.TruthBuf(end+1, :) = [truth.t truth.rpm truth.i_motor truth.thrust_g truth.theta];
                if size(app.TruthBuf, 1) > 2400, app.TruthBuf(1, :) = []; end
            end
        end

        % ================================================================ rendering
        function render(app)
            if isempty(app.Buf), return; end
            b = app.Buf; L = b(end, :); o = app.Core.ekf.last;
            st = app.Core.status; col = app.statusColor(st);
            app.StatusPill.Text = char(st); app.StatusPill.BackgroundColor = col;

            % 3D: slowed rotation, blur disc, thrust arrow, prop colour = health
            rpm = max(L(4), 0);
            app.angle = mod(app.angle + min(rpm/7000*55, 70), 360);
            app.H3.rotor.Matrix = makehgtform('zrotate', deg2rad(app.angle));
            a = min(0.38, rpm/7500*0.38);
            set(app.H3.blur, 'FaceAlpha', a, 'EdgeAlpha', min(1, 2.5*a), 'FaceColor', 0.5*col + 0.5*[0.6 0.8 1]);
            blades = findobj(app.H3.rotor, 'Tag', 'rotor_blades');
            if ~isempty(blades), blades.FaceColor = 0.25*col + 0.05; end
            set(app.H3.thrust, 'UData', max(L(10), 0)/1000*150);

            app.setKpi(app.Cards.thrust, sprintf('%.0f g', L(10)), sprintf('± %.0f g (2σ)   load cell: %s', 2*L(11), app.numOr(L(12), '%.0f g', 'off')));
            app.setKpi(app.Cards.current, sprintf('%.1f A', L(8)), sprintf('battery %.1f A   P = %.0f W', o.i_batt, o.P_elec));
            app.setKpi(app.Cards.speed, sprintf('%.0f rpm', L(4)), sprintf('FC-51 %s   expected %s', app.numOr(L(3), '%.0f', 'dropout'), app.numOr(L(5), '%.0f', '-')));
            app.setKpi(app.Cards.health, sprintf('%.0f %%', 100*L(6)), sprintf('θ = %.3f ± %.3f (2σ)   vib index %s', L(6), 2*L(7), app.numOr(L(14), '%.2f', 'n/a')));
            app.setKpi(app.Cards.limit, sprintf('%.0f %%', 100*L(17)), sprintf('throttle now %.0f %%   status %s', 100*L(2), st));
            app.Cards.health.val.FontColor = col;
            app.DecisionLbl.Text = app.Core.log(end).decision;
            app.DecisionLbl.FontColor = col;

            t = b(:, 1); tw = t >= t(end) - 30;
            tb = app.TruthBuf; showT = app.TruthCB.Value && ~isempty(tb);
            app.plotLines(app.AxStripT, {t(tw), b(tw,10), app.CYAN, '-'; t(tw), b(tw,12), app.AMBER, '.'});
            app.plotLines(app.AxStripR, {t(tw), b(tw,3), app.AMBER, '.'; t(tw), b(tw,5), [0.7 0.7 0.7], '--'; t(tw), b(tw,4), app.CYAN, '-'});

            if app.Tabs.SelectedTab.Title(1) == '3'
                c = {t, b(:,3), app.AMBER, '.'; t, b(:,4), app.CYAN, '-'; t, b(:,5), [0.75 0.75 0.75], '--'};
                if showT, c(end+1, :) = {tb(:,1), tb(:,2), [1 1 1], ':'}; end
                app.plotLines(app.AxRpm, c);
                c = {t, b(:,8), app.CYAN, '-'; t, 16*ones(size(t)), app.RED, '--'};
                if showT, c(end+1, :) = {tb(:,1), tb(:,3), [1 1 1], ':'}; end
                app.plotLines(app.AxCur, c);
                c = {t, b(:,10), app.CYAN, '-'; t, b(:,10)+2*b(:,11), [0.3 0.5 0.7], '-'; t, b(:,10)-2*b(:,11), [0.3 0.5 0.7], '-'; t, b(:,12), app.AMBER, '.'};
                if showT, c(end+1, :) = {tb(:,1), tb(:,4), [1 1 1], ':'}; end
                app.plotLines(app.AxThr, c);
                app.plotLines(app.AxVib, {t, b(:,13), app.AMBER, '-'; t, b(:,14), app.CYAN, '-'; t, 1.6*ones(size(t)), [1 0.8 0.3], '--'; t, 2.5*ones(size(t)), app.RED, '--'});
            elseif app.Tabs.SelectedTab.Title(1) == '4'
                c = {t, b(:,6), app.CYAN, '-'; t, b(:,6)+2*b(:,7), [0.3 0.5 0.7], '-'; t, b(:,6)-2*b(:,7), [0.3 0.5 0.7], '-'; ...
                     t, 0.94*ones(size(t)), app.AMBER, '--'; t, 0.88*ones(size(t)), app.RED, '--'};
                if showT, c(end+1, :) = {tb(:,1), tb(:,5), [1 1 1], ':'}; end
                app.plotLines(app.AxTheta, c); ylim(app.AxTheta, [0.7 1.15]);
                app.plotLines(app.AxNis, {t, b(:,15), app.CYAN, '-'; t, 4*ones(size(t)), app.AMBER, '--'});
                app.plotLines(app.AxStatus, {t, b(:,16), app.CYAN, '-'}); ylim(app.AxStatus, [0.5 3.5]);
                yticks(app.AxStatus, 1:3); yticklabels(app.AxStatus, {'HEALTHY', 'WARNING', 'ANOMALY'});
                app.EstTable.Data = {
                    'Thrust (g)', round(L(10), 1), round(L(11), 1), 'EKF (unmeasured)';
                    'Motor current (A)', round(L(8), 2), round(L(9), 2), 'EKF (unmeasured)';
                    'Shaft torque (mN m)', round(1000*o.Q_Nm, 1), NaN, 'EKF (unmeasured)';
                    'Electrical power (W)', round(o.P_elec, 1), NaN, 'EKF (unmeasured)';
                    'Efficiency (shaft/elec)', round(o.eta, 3), NaN, 'EKF (unmeasured)';
                    'Prop health theta', round(L(6), 4), round(L(7), 4), 'EKF augmented state';
                    'Rotor speed (rpm)', round(L(4)), round(o.rpm_sd), 'EKF (FC-51 filtered)';
                    'Expected speed (rpm)', round(L(5)), NaN, 'GPR surrogate, healthy';
                    'Vibration index', round(L(14), 2), NaN, 'MPU6050 / learned baseline';
                    'Throttle limit', L(17), NaN, 'twin decision -> ESP32'};
            elseif app.Tabs.SelectedTab.Title(1) == '6'
                app.RawText.Value = splitlines(string(app.LastRaw));
                app.RateLbl.Text = sprintf('%d messages, %.1f msg/s', app.MsgCount, app.MsgCount/max(toc(app.RateT0), 1e-3));
            end
            drawnow limitrate;
        end

        % ================================================================ MQTT
        function connectMqtt(app)
            if ~isempty(app.Mq), try, delete(app.Mq); catch, end, end
            app.Mq = mqttclient("tcp://" + string(app.HostEF.Value), Port = app.PortEF.Value, ClientID = "twin-" + string(app.AssetEF.Value));
            base = "uavtwin/" + string(app.AssetEF.Value);
            subscribe(app.Mq, base + "/telemetry", QualityOfService = 0, Callback = @(~, data) app.onTelemetry(data));
            subscribe(app.Mq, base + "/status", QualityOfService = 1, Callback = @(~, data) app.log("rig status: " + string(data)));
            app.log("MQTT connected to " + app.HostEF.Value);
            app.publishTwin();
        end

        function onTelemetry(app, data)
            app.Queue{end+1} = char(data);
            if numel(app.Queue) > 200, app.Queue(1) = []; end
        end

        function publishTwin(app)
            if isempty(app.Mq), return; end
            o = app.Core.ekf.last; if isempty(fieldnames(o)), o = struct('theta', 1, 'T_N', 0, 'i_motor', 0); end
            msg = jsonencode(struct('u_limit', app.Core.u_limit, 'status', app.Core.status, 'theta', o.theta, ...
                'T_est_g', o.T_N/9.80665*1000, 'i_est_A', o.i_motor, 't', posixtime(datetime('now'))));
            write(app.Mq, "uavtwin/" + string(app.AssetEF.Value) + "/twin", msg);
        end

        function publishCmd(app, thr, arm)
            if isempty(app.Mq), return; end
            write(app.Mq, "uavtwin/" + string(app.AssetEF.Value) + "/cmd", jsonencode(struct('throttle', thr, 'arm', arm)));
        end

        function onThrottle(app, v)
            app.ThrottleLbl.Text = sprintf('Throttle request: %.0f %%', v);
            if app.Mode == "live", app.publishCmd(v/100, app.Armed); end
        end

        function onArm(app, on)
            if on && app.ThrottleSL.Value > 0
                app.ArmBtn.Value = false; app.log('Arm refused: set throttle to 0 % first'); return;
            end
            app.Armed = on;
            app.ArmBtn.Text = ternary(on, 'ARMED  (press to disarm)', 'ARM MOTOR');
            app.ArmBtn.BackgroundColor = ternary(on, [0.7 0.15 0.1], [0.35 0.1 0.1]);
            if app.Mode == "live", app.publishCmd(app.ThrottleSL.Value/100, on); end
            app.log(ternary(on, 'Motor armed', 'Motor disarmed'));
        end

        function fault(app, f)
            if app.Mode ~= "live" || isempty(app.Mq)
                app.log('Fault injection needs Live mode with tools/rig_emulator.py running'); return;
            end
            write(app.Mq, "uavtwin/" + string(app.AssetEF.Value) + "/sim", jsonencode(f));
            app.log("Fault injected: " + jsonencode(f));
        end

        % ================================================================ misc
        function onSource(app)
            live = contains(app.SourceDD.Value, 'Live');
            rec = contains(app.SourceDD.Value, 'Recorded');
            app.ScenarioDD.Enable = ~live && ~rec; app.SpeedDD.Enable = ~live;
            if rec, app.pickRun(); end
        end

        function pickRun(app)
            d = fullfile(app.Root, 'data', 'rig_runs');
            if ~exist(d, 'dir'), mkdir(d); end
            [f, p] = uigetfile(fullfile(d, '*.csv'), 'Choose a recorded rig run');
            if isequal(f, 0), return; end
            app.RunFile = fullfile(p, f);
            app.log("Recording selected: " + f);
        end

        function onSurrogate(app)
            x = cellfun(@(n) app.SurSliders.(n).Value, app.S.vars);
            z = (x - app.S.lo)./(app.S.hi - app.S.lo);
            fmt = struct('rpm', '%.0f rpm', 'i_motor_A', '%.2f A', 'thrust_g', '%.0f g', 'P_elec_W', '%.1f W', 't63_s', '%.3f s');
            for n = fieldnames(fmt)'
                [m, s] = predict(app.S.gpr.(n{1}), z);
                app.SurLabels.(n{1}).Text = sprintf([fmt.(n{1}) '  \x00B1 ' strrep(fmt.(n{1}), '%', '%')], m, 2*s);
            end
            i = predict(app.S.gpr.i_motor_A, z);
            if i > 16, app.SurLabels.note.Text = sprintf('Above the 16 A continuous rating (%.1f A): the twin would cap throttle here.', i);
            else, app.SurLabels.note.Text = 'Inside the continuous current rating.'; end
        end

        function openSimulink(app, threeD)
            push_params(app.P); assignin('base', 'u_in', [0 0; 0.5 0.6; 3 0.4]); assignin('base', 't_stop', 6);
            assignin('base', 'viz_slow', 1/40);
            if threeD, open_system(fullfile(app.Root, 'model', 'motor_prop_twin_3d.slx'));
            else, open_system(fullfile(app.Root, 'model', 'motor_prop_twin.slx')); end
        end

        function exportLog(app)
            if isempty(app.Core.log), app.log('Nothing to export yet'); return; end
            d = fullfile(app.Root, 'results', 'runs'); if ~exist(d, 'dir'), mkdir(d); end
            stamp = string(datetime('now', 'Format', 'yyyyMMdd_HHmmss'));
            T = struct2table(app.Core.log(:));
            keep = {'t','u','Vb','rho','rpm_meas','rpm','rpm_exp','theta','theta_sd','i_motor','T_g','T_sd_g','T_meas_g','vib','vib_index','nis_mean','status','u_limit'};
            f = fullfile(d, stamp + "_twin_log.csv");
            writetable(T(:, keep), f);
            if app.Mode ~= "live"                  % exportapp is unsafe while MQTT callbacks run
                exportapp(app.Fig, fullfile(d, stamp + "_screen.png"));
            end
            app.log("Saved " + f);
        end

        function onClose(app)
            try, stop(app.Tmr); delete(app.Tmr); catch, end
            try, if ~isempty(app.Mq), app.publishCmd(0, false); delete(app.Mq); end, catch, end
            delete(app.Fig);
        end

        function resetBuffers(app)
            app.Buf = zeros(0, 17); app.TruthBuf = zeros(0, 5);
        end

        function refreshTopics(app)
            a = "uavtwin/" + string(app.AssetEF.Value);
            if isempty(app.AssetEF), a = "uavtwin/A2217-01"; end
            app.TopicTable.Data = {
                char(a + "/telemetry"), 'rig -> twin', '20 Hz', 'u, rpm, vb, vib, rho, T_g, armed, seq, t_ms';
                char(a + "/twin"),      'twin -> rig', '5 Hz',  'u_limit, status, theta, T_est_g, i_est_A (heartbeat)';
                char(a + "/cmd"),       'operator -> rig', 'on change', 'throttle, arm';
                char(a + "/status"),    'rig (retained, LWT)', 'on change', 'online / offline';
                char(a + "/sim"),       'twin -> emulator', 'on demand', 'theta, imbalance, vb_drop, drop, reset'};
        end

        % ---------------------------------------------------------- UI helpers
        function p = card(app, parent, ttl)
            p = uipanel(parent, 'Title', ttl, 'BackgroundColor', app.CARD, 'ForegroundColor', app.CYAN, ...
                'FontWeight', 'bold', 'FontSize', 13, 'BorderType', 'none');
        end

        function c = kpi(app, parent, ttl)
            p = app.card(parent, ttl);
            l = uigridlayout(p, [2 1], 'RowHeight', {'1x', 20}, 'BackgroundColor', app.CARD, 'Padding', [10 2 10 4], 'RowSpacing', 0);
            c.val = uilabel(l, 'Text', '-', 'FontSize', 26, 'FontWeight', 'bold', 'FontColor', app.TXT);
            c.sub = uilabel(l, 'Text', '', 'FontSize', 12, 'FontColor', app.DIM);
        end

        function setKpi(~, c, v, s)
            c.val.Text = v; c.sub.Text = s;
        end

        function l = lbl(app, parent, txt)
            l = uilabel(parent, 'Text', txt, 'FontColor', app.TXT);
        end

        function ax = darkAxes(app, parent, ttl)
            ax = uiaxes(parent, 'Color', [0.05 0.1 0.17], 'XColor', app.DIM, 'YColor', app.DIM, 'GridColor', [0.35 0.45 0.55]);
            title(ax, ttl, 'Color', app.TXT, 'FontSize', 11); grid(ax, 'on'); xlabel(ax, 'time (s)');
        end

        function plotLines(~, ax, c)
            % reuse line objects (fast) - one per row of c: {x, y, colour, style}
            h = findobj(ax, 'Type', 'line', '-and', 'Tag', 'twin');
            if numel(h) ~= size(c, 1)
                delete(h); h = gobjects(size(c, 1), 1);
                for j = 1:size(c, 1)
                    if strcmp(c{j,4}, '.')
                        h(j) = line(ax, NaN, NaN, 'LineStyle', 'none', 'Marker', '.', 'MarkerSize', 6, 'Color', c{j,3}, 'Tag', 'twin');
                    else
                        h(j) = line(ax, NaN, NaN, 'LineStyle', c{j,4}, 'LineWidth', 1.4, 'Color', c{j,3}, 'Tag', 'twin');
                    end
                end
            else
                h = flipud(h);
            end
            for j = 1:size(c, 1), set(h(j), 'XData', c{j,1}, 'YData', c{j,2}); end
        end

        function col = statusColor(app, st)
            switch string(st)
                case "HEALTHY", col = app.GREEN;
                case "WARNING", col = app.AMBER;
                case "ANOMALY", col = app.RED;
                otherwise, col = [0.3 0.33 0.38];
            end
        end

        function setBanner(app, txt, bg)
            app.Banner.Text = ['  ' txt]; app.Banner.BackgroundColor = bg;
        end

        function log(app, msg)
            line = sprintf('[%s] %s', string(datetime('now', 'Format', 'HH:mm:ss')), string(msg));
            v = app.LogText.Value; v = [{line}; v(:)];
            app.LogText.Value = v(1:min(end, 300));
        end

        function s = numOr(~, x, fmt, alt)
            if isfinite(x), s = sprintf(fmt, x); else, s = alt; end
        end

        function v = field(~, d, f, dflt)
            if isfield(d, f) && ~isempty(d.(f)) && ~(isnumeric(d.(f)) && any(isnan(d.(f)))), v = double(d.(f)); else, v = dflt; end
        end
    end
end

function out = ternary(c, a, b)
if c, out = a; else, out = b; end
end
