%TEST_APP_REPLAY Smoke test: launch the app, replay a scenario at 4x,
% screenshot each tab to ../results/app/.
here = fileparts(mfilename('fullpath')); addpath(here);
out = fullfile(here, '..', 'results', 'app'); if ~exist(out, 'dir'), mkdir(out); end
app = PropulsionTwinApp();
app.ScenarioDD.Value = 'Prop damage'; app.SpeedDD.Value = '4x';
app.start();
t = tic;
while app.Mode ~= "idle" && toc(t) < 60, pause(0.5); end
fprintf('Replay finished in %.1f s, status %s, %d samples, log rows %d\n', toc(t), app.Core.status, size(app.Buf,1), numel(app.Core.log));
tabs = app.Tabs.Children;
[~, ord] = sort(arrayfun(@(t) t.Title(1), tabs)); tabs = tabs(ord);
for k = 1:numel(tabs)
    app.Tabs.SelectedTab = tabs(k); app.render(); drawnow; pause(1.0);
    exportapp(app.Fig, fullfile(out, sprintf('tab%d.png', k)));
end
app.Tabs.SelectedTab = tabs(2); app.render(); drawnow;
app.onClose();
