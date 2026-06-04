function part4_3_square_compare_three(max_ticks)

if nargin < 1
    max_ticks = inf;
end

part4_dir = fileparts(mfilename('fullpath'));
repo_dir = fileparts(part4_dir);
addpath(part4_dir);
addpath(fullfile(repo_dir,'Part_3'));
addpath(fullfile(repo_dir,'Part_2'));
addpath(fullfile(repo_dir,'lib'));

clc
if ishandle(6)
    close(6)
end
clear inverse_velocity_square_controller

configs = make_robot_configs();
n_robot = numel(configs);
chains = cell(1,n_robot);
q = cell(1,n_robot);
T = cell(1,n_robot);
traj = cell(1,n_robot);

for robot_idx = 1:n_robot
    chains{robot_idx} = load_robot_chain(repo_dir,configs(robot_idx).robot_name);
    q{robot_idx} = initial_q_rev_for_iv_square(configs(robot_idx).robot_name,chains{robot_idx});
    chains{robot_idx} = update_chain_q(chains{robot_idx},chains{robot_idx}.rev_joint_names,q{robot_idx});
    T{robot_idx} = get_end_effector_transform(chains{robot_idx});
    traj{robot_idx} = [];
end

offsets = {[-1.25;0;0], [0;0;0], [1.25;0;0]};
traj_colors = {[0.1,0.2,0.8], [0.8,0.1,0.1], [0.0,0.55,0.20]};
axis_info = [-1.75 1.75 -0.9 0.9 0 1.35];

tick = 0;
fig = [];

while tick < max_ticks
    tick = tick + 1;

    for robot_idx = 1:n_robot
        [q_cmd,do_draw] = configs(robot_idx).controller(tick,q{robot_idx},T{robot_idx});
        chains{robot_idx} = update_chain_q(...
            chains{robot_idx},chains{robot_idx}.rev_joint_names,q_cmd);
        q{robot_idx} = get_q_chain(chains{robot_idx},chains{robot_idx}.rev_joint_names);
        T{robot_idx} = get_end_effector_transform(chains{robot_idx});

        if do_draw
            traj{robot_idx}(end+1,:) = (T{robot_idx}(1:3,4) + offsets{robot_idx}).';
        else
            traj{robot_idx} = [];
        end
    end

    for robot_idx = 1:n_robot
        display_chain = offset_chain(chains{robot_idx},offsets{robot_idx});
        fig = plot_chain(display_chain,...
            'fig_idx',6,'subfig_idx',robot_idx,...
            'fig_pos',first_figure_position(robot_idx),...
            'view_info',[88,16],'axis_info',axis_info,'AXIS_EQUAL',1,...
            'PLOT_MESH',true,'mfc',0.55*[1,1,1],'mfa',0.55,...
            'PLOT_LINK',true,'llc','k','llw',1.0,...
            'PLOT_BOX',0,'PLOT_BOX_ADDED',0,...
            'PLOT_JOINT_AXIS',0,'PLOT_ROTATE_AXIS',0,...
            'PLOT_JOINT_SPHERE',0,'SET_CAMLIGHT',1,...
            'USE_DRAGZOOM',0,'REMOVE_MENUBAR',0);

        plot_traj(traj{robot_idx},'fig_idx',6,'subfig_idx',10+robot_idx,...
            'tlc',traj_colors{robot_idx},'tlw',2,'tls','--');
    end

    if tick == 1
        set(fig,'MenuBar','figure','ToolBar','figure');
        rotate3d(fig,'on');
    end

    title_str = sprintf('Part 4.3 inverse velocity square | tick: %d | Kinova / Robotis / Panda',tick);
    plot_title_with_text(title_str,'fig_idx',6,'tfs',14,'interpreter','none');

    drawnow limitrate
    if ~ishandle(fig)
        break;
    end
end
end

function configs = make_robot_configs()
configs = struct([]);
configs(1).name = 'Kinova';
configs(1).robot_name = 'kortex_gen36dof';
configs(1).controller = @iv_square_controller_kinova;

configs(2).name = 'Robotis';
configs(2).robot_name = 'manipulator-h';
configs(2).controller = @iv_square_controller_robotis;

configs(3).name = 'Panda';
configs(3).robot_name = 'panda';
configs(3).controller = @iv_square_controller_panda;
end

function pos = first_figure_position(robot_idx)
if robot_idx == 1
    pos = [0.05,0.20,0.90,0.70];
else
    pos = '';
end
end

function chain = load_robot_chain(repo_dir,robot_name)
urdf_path = fullfile(repo_dir,'urdf',robot_name,sprintf('%s_urdf.xml',robot_name));
cache_folder = fullfile(repo_dir,'cache');
chain = get_chain_from_urdf_with_caching(robot_name,...
    'urdf_path',urdf_path,'cache_folder',cache_folder);
end

function q_rev = initial_q_rev_for_iv_square(robot_name,chain)
q_rev = get_q_rev_for_ik(chain);

if strcmp(robot_name,'panda')
    q_rev = [0;-0.5;0;-1.8;0;1.3;0];
end
end

function T = get_end_effector_transform(chain)
p = chain.joint(chain.n_joint).p;
R = chain.joint(chain.n_joint).R;
T = pr2t(p,R);
end

function chain_out = offset_chain(chain_in,offset)
chain_out = chain_in;
for joint_idx = 1:chain_out.n_joint
    chain_out.joint(joint_idx).p = chain_out.joint(joint_idx).p + offset(:);
end
end
