function export_params_json()
%EXPORT_PARAMS_JSON Write ../data/params.json so the Python rig emulator
% (and any container service) uses exactly the MATLAB parameter set.
here = fileparts(mfilename('fullpath'));
P = params_A2217_1045();
P = rmfield(P, 'theta_in');
fid = fopen(fullfile(here, '..', 'data', 'params.json'), 'w');
fprintf(fid, '%s', jsonencode(P, 'PrettyPrint', true));
fclose(fid);
end
