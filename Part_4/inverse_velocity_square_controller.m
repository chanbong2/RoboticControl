function [q_next,do_draw,info] = inverse_velocity_square_controller(robot_id,tick,q_rev,T_ee)

persistent ctrls

robot_id = lower(robot_id);
field_name = matlab.lang.makeValidName(robot_id);

if isempty(ctrls) || ~isfield(ctrls,field_name) || tick <= 1
    ctrls.(field_name) = init_controller(robot_id,T_ee);
end

ctrl = ctrls.(field_name);
q_rev = q_rev(:);

path_tick = max(tick - ctrl.warmup_ticks,1);
[p_goal,~,~] = square_path_target(path_tick,ctrl.center,ctrl.side_len,ctrl.ticks_per_side);
T_goal = pr2t(p_goal,ctrl.R_goal);

[V_cmd,pose_error] = pose_error_to_space_twist(T_ee,T_goal,ctrl);
J_s = ctrl.jacobian(q_rev);
qdot = damped_least_squares(J_s,V_cmd,ctrl.lambda);
qdot = clamp_vector(qdot,ctrl.max_qdot);

q_next = q_rev + ctrl.dt * qdot;

path_idx = mod(path_tick-1,4*ctrl.ticks_per_side) + 1;
do_draw = tick > ctrl.warmup_ticks && path_idx > 1;

info = struct();
info.T_goal = T_goal;
info.p_goal = p_goal;
info.V_cmd = V_cmd;
info.pose_error = pose_error;
info.qdot = qdot;
info.path_tick = path_tick;
info.path_idx = path_idx;
end

function ctrl = init_controller(robot_id,T_ee)
add_project_paths();

ctrl = struct();
ctrl.R_goal = T_ee(1:3,1:3);
ctrl.dt = 1.0;
ctrl.ticks_per_side = 55;
ctrl.warmup_ticks = 90;
ctrl.kp_pos = 1.2;
ctrl.kp_rot = 1.0;
ctrl.lambda = 0.04;
ctrl.max_qdot = 0.045;

switch robot_id
    case 'kinova'
        ctrl.center = [0.00; -0.28; 0.72];
        ctrl.side_len = 0.18;
        ctrl.jacobian = @space_jacobian_kinova;
    case 'robotis'
        ctrl.center = [0.35; 0.00; 0.34];
        ctrl.side_len = 0.14;
        ctrl.jacobian = @space_jacobian_robotis;
    case 'panda'
        ctrl.center = [0.36; 0.00; 0.72];
        ctrl.side_len = 0.18;
        ctrl.jacobian = @space_jacobian_panda;
        ctrl.lambda = 0.05;
        ctrl.max_qdot = 0.05;
    otherwise
        error('Unknown robot_id: %s',robot_id);
end
end

function [V_s,pose_error] = pose_error_to_space_twist(T_current,T_goal,ctrl)
R_current = T_current(1:3,1:3);
R_goal = T_goal(1:3,1:3);
p_current = T_current(1:3,4);
p_goal = T_goal(1:3,4);

omega_cmd = ctrl.kp_rot * r2w(R_goal * R_current');
p_dot_cmd = ctrl.kp_pos * (p_goal - p_current);

v_cmd = p_dot_cmd - cross(omega_cmd,p_current);
V_s = [omega_cmd; v_cmd];

pose_error = struct();
pose_error.position = p_goal - p_current;
pose_error.rotation = r2w(R_goal * R_current');
end

function qdot = damped_least_squares(J,V,lambda)
qdot = J' * ((J * J' + (lambda^2) * eye(size(J,1))) \ V);
end

function x = clamp_vector(x,max_norm)
norm_x = norm(x);
if norm_x > max_norm
    x = x * (max_norm / norm_x);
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
addpath(fullfile(repo_dir,'Part_3'));
addpath(fullfile(repo_dir,'Part_2'));
addpath(fullfile(repo_dir,'lib'));
is_added = true;
end
