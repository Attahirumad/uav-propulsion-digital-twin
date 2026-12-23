%START_TWIN Launch the A2217 propulsion digital twin.
%   Run from this folder:  start_twin
% Live mode also needs (two terminals, from this folder):
%   python tools/start_broker.py
%   python tools/rig_emulator.py      (or power the ESP32 rig)
root = fileparts(mfilename('fullpath'));
addpath(fullfile(root, 'model'), fullfile(root, 'app'));
if ~exist(fullfile(root, 'doe', 'surrogate.mat'), 'file')
    error('Surrogate missing: run model/doe_run.m then model/surrogate_fit.m first.');
end
app = PropulsionTwinApp();
