function [summary,data] = analyze_square_velocity_jacobian(varargin)

ps = inputParser;
addParameter(ps,'dt',1);
addParameter(ps,'n_ticks',221);
addParameter(ps,'do_plot',true);
addParameter(ps,'figure_idx',4);
addParameter(ps,'qdot_jump_threshold',1.0);
parse(ps,varargin{:});

dt = ps.Results.dt;
n_ticks = ps.Results.n_ticks;
do_plot = ps.Results.do_plot;
figure_idx = ps.Results.figure_idx;
qdot_jump_threshold = ps.Results.qdot_jump_threshold;

add_project_paths();
clear square_controller_kinova square_controller_robotis inverse_velocity_square_controller

configs = make_robot_configs();
data_cell = cell(1,numel(configs));

for robot_idx = 1:numel(configs)
    data_cell{robot_idx} = analyze_one_robot(configs(robot_idx),n_ticks,dt);
end

data = [data_cell{:}];

summary = make_summary_table(data,qdot_jump_threshold);
disp(summary);

if do_plot
    plot_velocity_comparison(data,figure_idx);
end
end

function result = analyze_one_robot(config,n_ticks,dt)
chain = load_robot_chain(config.robot_name);
q_curr = get_q_rev_for_ik(chain);

if isfield(config,'initial_q') && ~isempty(config.initial_q)
    q_curr = config.initial_q(:);
    chain = update_chain_q(chain,chain.rev_joint_names,q_curr);
end

T_curr = get_chain_transform(chain);

n_dof = numel(q_curr);
q_hist = zeros(n_dof,n_ticks);
T_hist = zeros(4,4,n_ticks);

for tick = 1:n_ticks
    [q_cmd,~] = config.controller(tick,q_curr,T_curr);
    chain = update_chain_q(chain,chain.rev_joint_names,q_cmd);
    q_curr = get_q_chain(chain,chain.rev_joint_names);
    T_curr = get_chain_transform(chain);

    q_hist(:,tick) = q_curr;
    T_hist(:,:,tick) = config.fk(q_curr);
end

n_interval = n_ticks - 1;
qdot_hist = zeros(n_dof,n_interval);
V_jac_hist = zeros(6,n_interval);
V_fd_hist = zeros(6,n_interval);
pdot_jac_hist = zeros(3,n_interval);
pdot_fd_hist = zeros(3,n_interval);
omega_err = zeros(n_interval,1);
pdot_err = zeros(n_interval,1);
twist_err = zeros(n_interval,1);
qdot_norm = zeros(n_interval,1);

for idx = 1:n_interval
    qdot = wrap_to_pi(q_hist(:,idx+1) - q_hist(:,idx)) / dt;
    J_s = config.jacobian(q_hist(:,idx));
    V_jac = J_s * qdot;
    [V_fd,~,pdot_fd] = space_twist_finite_difference(T_hist(:,:,idx),T_hist(:,:,idx+1),dt);

    p = T_hist(1:3,4,idx);
    pdot_jac = V_jac(4:6) + cross(V_jac(1:3),p);

    qdot_hist(:,idx) = qdot;
    V_jac_hist(:,idx) = V_jac;
    V_fd_hist(:,idx) = V_fd;
    pdot_jac_hist(:,idx) = pdot_jac;
    pdot_fd_hist(:,idx) = pdot_fd;

    omega_err(idx) = norm(V_jac(1:3) - V_fd(1:3));
    pdot_err(idx) = norm(pdot_jac - pdot_fd);
    twist_err(idx) = norm(V_jac - V_fd);
    qdot_norm(idx) = norm(qdot);
end

result = struct();
result.name = config.name;
result.q = q_hist;
result.T = T_hist;
result.qdot = qdot_hist;
result.V_jac = V_jac_hist;
result.V_fd = V_fd_hist;
result.pdot_jac = pdot_jac_hist;
result.pdot_fd = pdot_fd_hist;
result.omega_err = omega_err;
result.pdot_err = pdot_err;
result.twist_err = twist_err;
result.qdot_norm = qdot_norm;
result.dt = dt;
end

function configs = make_robot_configs()
configs = struct([]);

configs(1).name = 'Kinova';
configs(1).robot_name = 'kortex_gen36dof';
configs(1).controller = @square_controller_kinova;
configs(1).fk = @fk_poe_kinova;
configs(1).jacobian = @space_jacobian_kinova;
configs(1).initial_q = [];

configs(2).name = 'Robotis';
configs(2).robot_name = 'manipulator-h';
configs(2).controller = @square_controller_robotis;
configs(2).fk = @fk_poe_robotis;
configs(2).jacobian = @space_jacobian_robotis;
configs(2).initial_q = [];

configs(3).name = 'Panda';
configs(3).robot_name = 'panda';
configs(3).controller = @square_controller_panda_velocity;
configs(3).fk = @fk_poe_panda;
configs(3).jacobian = @space_jacobian_panda;
configs(3).initial_q = [0; -0.5; 0; -1.8; 0; 1.3; 0];
end

function [q_next,do_draw,info] = square_controller_panda_velocity(tick,q_rev,T_ee)
[q_next,do_draw,info] = inverse_velocity_square_controller('panda',tick+90,q_rev,T_ee);
end

function summary = make_summary_table(data,qdot_jump_threshold)
n_robot = numel(data);
robot = strings(n_robot,1);
samples = zeros(n_robot,1);
continuous_samples = zeros(n_robot,1);
mean_omega_err = zeros(n_robot,1);
max_omega_err = zeros(n_robot,1);
mean_pdot_err = zeros(n_robot,1);
max_pdot_err = zeros(n_robot,1);
mean_twist_err = zeros(n_robot,1);
max_twist_err = zeros(n_robot,1);
mean_twist_err_cont = zeros(n_robot,1);
max_twist_err_cont = zeros(n_robot,1);
max_qdot_norm = zeros(n_robot,1);

for idx = 1:n_robot
    continuous_mask = data(idx).qdot_norm < qdot_jump_threshold;

    robot(idx) = data(idx).name;
    samples(idx) = numel(data(idx).omega_err);
    continuous_samples(idx) = sum(continuous_mask);
    mean_omega_err(idx) = mean(data(idx).omega_err);
    max_omega_err(idx) = max(data(idx).omega_err);
    mean_pdot_err(idx) = mean(data(idx).pdot_err);
    max_pdot_err(idx) = max(data(idx).pdot_err);
    mean_twist_err(idx) = mean(data(idx).twist_err);
    max_twist_err(idx) = max(data(idx).twist_err);
    max_qdot_norm(idx) = max(data(idx).qdot_norm);

    if any(continuous_mask)
        mean_twist_err_cont(idx) = mean(data(idx).twist_err(continuous_mask));
        max_twist_err_cont(idx) = max(data(idx).twist_err(continuous_mask));
    else
        mean_twist_err_cont(idx) = nan;
        max_twist_err_cont(idx) = nan;
    end
end

summary = table(robot,samples,continuous_samples,max_qdot_norm,...
    mean_omega_err,max_omega_err,mean_pdot_err,max_pdot_err,...
    mean_twist_err,max_twist_err,mean_twist_err_cont,max_twist_err_cont);
end

function plot_velocity_comparison(data,figure_idx)
if ishandle(figure_idx)
    close(figure_idx);
end

figure(figure_idx);
set(gcf,'Name','Part 4.2 - Jacobian velocity relationship');
tiledlayout(numel(data),2,'TileSpacing','compact','Padding','compact');

for robot_idx = 1:numel(data)
    t = (0:size(data(robot_idx).pdot_fd,2)-1) * data(robot_idx).dt;

    nexttile;
    plot(t,data(robot_idx).pdot_fd(1,:),'r-',...
        t,data(robot_idx).pdot_jac(1,:),'r--',...
        t,data(robot_idx).pdot_fd(2,:),'g-',...
        t,data(robot_idx).pdot_jac(2,:),'g--',...
        t,data(robot_idx).pdot_fd(3,:),'b-',...
        t,data(robot_idx).pdot_jac(3,:),'b--','LineWidth',1.0);
    grid on;
    xlabel('tick');
    ylabel('p dot [m/tick]');
    title(sprintf('%s EE linear velocity',data(robot_idx).name));
    legend('fd x','jac x','fd y','jac y','fd z','jac z','Location','best');

    nexttile;
    semilogy(t,data(robot_idx).omega_err,'LineWidth',1.0);
    hold on;
    semilogy(t,data(robot_idx).pdot_err,'LineWidth',1.0);
    semilogy(t,data(robot_idx).twist_err,'LineWidth',1.0);
    hold off;
    grid on;
    xlabel('tick');
    ylabel('error norm');
    title(sprintf('%s error',data(robot_idx).name));
    legend('omega [rad/tick]','p dot [m/tick]','space twist [mixed]','Location','best');
end

drawnow;
end

function chain = load_robot_chain(robot_name)
part4_dir = fileparts(mfilename('fullpath'));
repo_dir = fileparts(part4_dir);
urdf_path = fullfile(repo_dir,'urdf',robot_name,sprintf('%s_urdf.xml',robot_name));
cache_folder = fullfile(repo_dir,'cache');

chain = get_chain_from_urdf_with_caching(robot_name,...
    'urdf_path',urdf_path,'cache_folder',cache_folder);
end

function T = get_chain_transform(chain)
p = chain.joint(chain.n_joint).p;
R = chain.joint(chain.n_joint).R;
T = pr2t(p,R);
end

function q = wrap_to_pi(q)
q = mod(q + pi,2*pi) - pi;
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
