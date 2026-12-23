%TEST_APP_RECORDED Smoke test: replay a recorded rig run (CSV) through the app.
here = fileparts(mfilename('fullpath')); addpath(here);
out = fullfile(here, '..', 'results', 'app'); if ~exist(out, 'dir'), mkdir(out); end
runs = dir(fullfile(here, '..', 'data', 'rig_runs', '*_sweep.csv'));
[~, i] = max([runs.datenum]);
app = PropulsionTwinApp();
app.SourceDD.Value = 'Recorded rig run (CSV)';     % set directly: onSource would open a file dialog
app.ScenarioDD.Enable = 'off';
app.RunFile = fullfile(runs(i).folder, runs(i).name);
app.SpeedDD.Value = '4x';
app.start();
t = tic;
while app.Mode ~= "idle" && toc(t) < 90, pause(0.5); end
fprintf('Recorded replay of %s: %d samples, status %s, theta %.3f, P %s\n', runs(i).name, ...
    size(app.Buf, 1), app.Core.status, app.Buf(end, 6), app.P.source);
exportapp(app.Fig, fullfile(out, 'recorded_run_3d.png'));
app.Tabs.SelectedTab = app.Tabs.Children(arrayfun(@(t) t.Title(1) == '3', app.Tabs.Children)); app.render(); pause(1);
exportapp(app.Fig, fullfile(out, 'recorded_run_analysis.png'));
app.onClose();
