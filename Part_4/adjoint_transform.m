function AdT = adjoint_transform(T)

add_project_paths();

R = T(1:3,1:3);
p = T(1:3,4);

AdT = [ ...
    R,              zeros(3,3); ...
    skew3(p) * R,   R ...
    ];
end

function add_project_paths()
persistent is_added
if ~isempty(is_added)
    return;
end

part4_dir = fileparts(mfilename('fullpath'));
repo_dir = fileparts(part4_dir);
addpath(fullfile(repo_dir,'Part_2'));
addpath(fullfile(repo_dir,'lib'));
is_added = true;
end
