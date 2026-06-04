function J_s = space_jacobian_from_slist(q,Slist)

add_project_paths();

q = q(:);
n = size(Slist,2);

if size(Slist,1) ~= 6
    error('Slist must be a 6-by-n matrix.');
end

if numel(q) ~= n
    error('q must have %d elements, but got %d.',n,numel(q));
end

J_s = zeros(6,n);
T = eye(4);

for idx = 1:n
    if idx == 1
        J_s(:,idx) = Slist(:,idx);
    else
        T = T * twist_exp(Slist(:,idx-1),q(idx-1));
        J_s(:,idx) = adjoint_transform(T) * Slist(:,idx);
    end
end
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
