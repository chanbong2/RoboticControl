function [J_s,Slist] = space_jacobian_robotis(q)

add_project_paths();

[Slist,~] = poe_params_robotis();
J_s = space_jacobian_from_slist(q,Slist);
end

function add_project_paths()
persistent is_added
if ~isempty(is_added)
    return;
end

part4_dir = fileparts(mfilename('fullpath'));
repo_dir = fileparts(part4_dir);
addpath(part4_dir);
addpath(fullfile(repo_dir,'Part_2'));
addpath(fullfile(repo_dir,'lib'));
is_added = true;
end
