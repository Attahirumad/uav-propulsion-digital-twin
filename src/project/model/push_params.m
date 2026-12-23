function push_params(P)
%PUSH_PARAMS Copy the fields of parameter struct P into the base workspace,
% where the Simulink model resolves its block parameters.
f = fieldnames(P);
for k = 1:numel(f)
    assignin('base', f{k}, P.(f{k}));
end
end
