%TEST_APP_LIVE End-to-end MQTT test: broker + rig emulator must be running.
% Arms the rig from the app, runs at 60 %, injects a propeller chip and
% checks that the twin flags it and the rig obeys the 30 % cap.
here = fileparts(mfilename('fullpath')); addpath(here);
out = fullfile(here, '..', 'results', 'app'); if ~exist(out, 'dir'), mkdir(out); end
app = PropulsionTwinApp();
app.SourceDD.Value = 'Live rig (MQTT)'; app.onSource();
app.start();
waitp(app, 5);
app.ThrottleSL.Value = 0; app.onThrottle(0);
app.ArmBtn.Value = true; app.onArm(true);
waitp(app, 2);
app.ThrottleSL.Value = 60; app.onThrottle(60);
waitp(app, 14);
b = app.Buf; fprintf('Healthy @60%%: u=%.2f rpm=%.0f T=%.0f g theta=%.3f status=%s limit=%.2f msgs=%d\n', ...
    b(end,2), b(end,4), b(end,10), b(end,6), app.Core.status, app.Core.u_limit, app.MsgCount);
app.fault(struct('theta', 0.85));
waitp(app, 16);
b = app.Buf; fprintf('After chip:   u=%.2f rpm=%.0f T=%.0f g theta=%.3f status=%s limit=%.2f\n', ...
    b(end,2), b(end,4), b(end,10), b(end,6), app.Core.status, app.Core.u_limit);
app.fault(struct('reset', true));
app.stop('Live test complete');
pause(1);
exportapp(app.Fig, fullfile(out, 'live_anomaly.png'));
app.Tabs.SelectedTab = app.Tabs.Children(arrayfun(@(t) t.Title(1)=='3', app.Tabs.Children)); app.render(); pause(1);
exportapp(app.Fig, fullfile(out, 'live_analysis.png'));
fprintf('%s\n', app.LogText.Value{:});
app.onClose();

function waitp(app, s)
for k = 1:s
    pause(1);
    fprintf('  +%2d s  buf=%d  queue=%d  msgs=%d  timer=%s\n', k, size(app.Buf,1), numel(app.Queue), app.MsgCount, app.Tmr.Running);
end
end
