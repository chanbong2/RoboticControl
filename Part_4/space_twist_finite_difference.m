function [V_s,omega_s,p_dot] = space_twist_finite_difference(T0,T1,dt)

if nargin < 3 || isempty(dt)
    dt = 1;
end

add_project_paths();

R0 = T0(1:3,1:3);
R1 = T1(1:3,1:3);
p0 = T0(1:3,4);
p1 = T1(1:3,4);

omega_s = r2w(R1 * R0') / dt;
p_dot = (p1 - p0) / dt;
v_s = p_dot - cross(omega_s,p0);

V_s = [omega_s; v_s];
end

function add_project_paths()
persistent is_added
if ~isempty(is_added)
    return;
end

part4_dir = fileparts(mfilename('fullpath'));
repo_dir = fileparts(part4_dir);
addpath(fullfile(repo_dir,'lib'));
is_added = true;
end
