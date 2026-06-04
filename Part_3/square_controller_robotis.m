function [ret,do_draw] = square_controller_robotis(tick,q_rev,T_ee)

persistent ctrl

if isempty(ctrl) || tick <= 1
    ctrl = init_controller(T_ee,q_rev);
end

path_idx = mod(tick-1,size(ctrl.q_path,2)) + 1;
ret = ctrl.q_path(:,path_idx);

do_draw = tick > ctrl.warmup_ticks && path_idx > 1;
end

function ctrl = init_controller(T_ee,q_seed)
add_project_paths();

ctrl.R_goal = T_ee(1:3,1:3);
ctrl.center = [0.30; 0.00; 0.34];
ctrl.side_len = 0.18;
ctrl.ticks_per_side = 35;
ctrl.warmup_ticks = 5;
ctrl.q_path = precompute_square_path(ctrl,q_seed);
end

function q_path = precompute_square_path(ctrl,q_seed)
n_path = 4 * ctrl.ticks_per_side;
q_path = zeros(numel(q_seed),n_path);
q_prev = q_seed(:);

for tick = 1:n_path
    p_goal = square_path_target(tick,ctrl.center,ctrl.side_len,ctrl.ticks_per_side);
    T_goal = pr2t(p_goal,ctrl.R_goal);
    [q_sol,success] = ik_analytic_robotis(T_goal,q_prev);

    if success
        q_prev = q_sol;
    end
    q_path(:,tick) = q_prev;
end
end

function add_project_paths()
part3_dir = fileparts(mfilename('fullpath'));
repo_dir = fileparts(part3_dir);
addpath(part3_dir);
addpath(fullfile(repo_dir,'Part_2'));
addpath(fullfile(repo_dir,'lib'));
end
