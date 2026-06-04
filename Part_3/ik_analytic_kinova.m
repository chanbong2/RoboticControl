function [q_sol,success,info] = ik_analytic_kinova(T_goal,q_seed)

if nargin < 2 || isempty(q_seed)
    q_seed = zeros(6,1);
end

add_project_paths();

R_goal = T_goal(1:3,1:3);
p_goal = T_goal(1:3,4);

limits = [ ...
    -2.66, 2.66; ...
    -2.41, 2.41; ...
    -2.66, 2.66; ...
    -2.66, 2.66; ...
    -2.23, 2.23; ...
    -2.66, 2.66 ...
    ];

R_tool = rot_z(-pi) * rot_x(pi);
R06 = R_goal * R_tool';

p6 = p_goal - R06 * [0;0;-0.0615];
p5 = p6 + 0.1059 * R06(:,3);

rho = hypot(p5(1),p5(2));
z_rel = p5(3) - 0.2848;
L1 = 0.4100;
L2 = 0.3143;

candidates = [];

for rho_sign = [1,-1]
    h = rho_sign * rho;
    c = z_rel + 1i*h;
    r_abs = abs(c);
    cos_arg = (r_abs^2 - L1^2 - L2^2) / (2*L1*L2);

    if abs(cos_arg) > 1 + 1e-9
        continue;
    end
    cos_arg = min(1,max(-1,cos_arg));

    for elbow = [1,-1]
        q3 = elbow * acos(cos_arg);
        A = L1 + L2*exp(-1i*q3);
        q2 = angle(c) - angle(A);
        q1 = atan2(-p5(2)/h,p5(1)/h);

        Rpre = kinova_Rpre(q1,q2,q3);
        Rw = Rpre' * R06;
        wrist_solutions = euler_z_y_z(Rw);

        for wrist_idx = 1:size(wrist_solutions,2)
            q = [q1;q2;q3;wrist_solutions(:,wrist_idx)];
            candidates = [candidates, q];
        end
    end
end

[q_sol,success,info] = select_solution(candidates,q_seed,limits,@fk_dh_kinova,T_goal);
end

function Rpre = kinova_Rpre(q1,q2,q3)
Rpre = rot_x(-pi) * rot_z(q1) * ...
    rot_x(pi/2) * rot_z(q2) * ...
    rot_x(pi) * rot_z(q3) * ...
    rot_x(pi/2);
end

function sols = euler_z_y_z(R)
tol = 1e-9;
sb_abs = hypot(R(1,3),R(2,3));
sols = [];

if sb_abs < tol
    q4 = atan2(R(2,1),R(1,1));
    q5 = atan2(0,R(3,3));
    q6 = 0;
    sols = [q4;q5;q6];
    return;
end

for sb = [sb_abs,-sb_abs]
    q5 = atan2(sb,R(3,3));
    q4 = atan2(R(2,3)/sb,R(1,3)/sb);
    q6 = atan2(R(3,2)/sb,-R(3,1)/sb);
    sols = [sols, [q4;q5;q6]];
end
end

function [q_sol,success,info] = select_solution(candidates,q_seed,limits,fk_fun,T_goal)
pos_tol = 2e-5;
rot_tol = 3e-5;

info = struct();
info.candidates = candidates;
info.valid_candidates = [];
info.position_errors = [];
info.rotation_errors = [];

best_cost = inf;
q_sol = q_seed;
success = false;

for idx = 1:size(candidates,2)
    [q,is_valid_wrap] = normalize_to_limits(candidates(:,idx),limits);
    if ~is_valid_wrap
        continue;
    end
    if ~within_limits(q,limits)
        continue;
    end

    T_fk = fk_fun(q);
    pos_err = norm(T_goal(1:3,4) - T_fk(1:3,4));
    rot_err = rotation_error(T_goal(1:3,1:3),T_fk(1:3,1:3));

    info.valid_candidates = [info.valid_candidates, q];
    info.position_errors = [info.position_errors; pos_err];
    info.rotation_errors = [info.rotation_errors; rot_err];
    seed_dist = norm(wrap_to_pi(q-q_seed));
    if (pos_err < pos_tol) && (rot_err < rot_tol)
        cost = seed_dist;
    else
        cost = 1e3 + pos_err/pos_tol + rot_err/rot_tol + seed_dist;
    end

    if cost < best_cost
        best_cost = cost;
        q_sol = q;
        success = (pos_err < pos_tol) && (rot_err < rot_tol);
    end
end

info.best_cost = best_cost;
if isempty(info.position_errors)
    info.best_position_error = inf;
    info.best_rotation_error = inf;
else
    T_fk = fk_fun(q_sol);
    info.best_position_error = norm(T_goal(1:3,4) - T_fk(1:3,4));
    info.best_rotation_error = rotation_error(T_goal(1:3,1:3),T_fk(1:3,1:3));
end
end

function tf = within_limits(q,limits)
tf = all(q >= limits(:,1)-1e-8) && all(q <= limits(:,2)+1e-8);
end

function qn = normalize_to_seed(q,q_seed)
qn = q;
for idx = 1:length(q)
    qn(idx) = q_seed(idx) + wrap_to_pi(q(idx)-q_seed(idx));
end
end

function [qn,success] = normalize_to_limits(q,limits)
qn = q;
success = true;

for idx = 1:length(q)
    while qn(idx) < limits(idx,1)-1e-8
        qn(idx) = qn(idx) + 2*pi;
    end
    while qn(idx) > limits(idx,2)+1e-8
        qn(idx) = qn(idx) - 2*pi;
    end

    if qn(idx) < limits(idx,1)-1e-8 || qn(idx) > limits(idx,2)+1e-8
        success = false;
        return;
    end
end
end

function err = rotation_error(R_ref,R_test)
R_err = R_ref' * R_test;
cos_angle = (trace(R_err)-1)/2;
cos_angle = min(1,max(-1,cos_angle));
err = abs(acos(cos_angle));
end

function a = wrap_to_pi(a)
a = mod(a+pi,2*pi)-pi;
end

function R = rot_x(t)
R = [1 0 0; 0 cos(t) -sin(t); 0 sin(t) cos(t)];
end

function R = rot_z(t)
R = [cos(t) -sin(t) 0; sin(t) cos(t) 0; 0 0 1];
end

function add_project_paths()
persistent is_added
if ~isempty(is_added)
    return;
end

part3_dir = fileparts(mfilename('fullpath'));
repo_dir = fileparts(part3_dir);
addpath(fullfile(repo_dir,'Part_2'));
addpath(fullfile(repo_dir,'lib'));
is_added = true;
end
