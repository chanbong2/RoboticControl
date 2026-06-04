function part3_square_compare(max_ticks)

if nargin < 1
    max_ticks = inf;
end

part3_dir = fileparts(mfilename('fullpath'));
repo_dir = fileparts(part3_dir);
addpath(fullfile(repo_dir,'lib'));
addpath(fullfile(repo_dir,'Part_2'));
addpath(part3_dir);

clc
if ishandle(3)
    close(3)
end

clear square_controller_kinova square_controller_robotis

kinova_name = 'kortex_gen36dof';
robotis_name = 'manipulator-h';

kinova = load_robot_chain(repo_dir,kinova_name);
robotis = load_robot_chain(repo_dir,robotis_name);

q_kinova = get_q_rev_for_ik(kinova);
q_robotis = get_q_rev_for_ik(robotis);

T_kinova = get_end_effector_transform(kinova);
T_robotis = get_end_effector_transform(robotis);

traj_kinova = [];
traj_robotis = [];
offset_kinova = [-0.75;0;0];
offset_robotis = [0.75;0;0];
axis_info = [-1.35 1.35 -0.8 0.8 0 1.25];

tick = 0;
fig = [];

while tick < max_ticks
    tick = tick + 1;

    [q_kinova,draw_kinova] = square_controller_kinova(tick,q_kinova,T_kinova);
    [q_robotis,draw_robotis] = square_controller_robotis(tick,q_robotis,T_robotis);

    kinova = update_chain_q(kinova,kinova.rev_joint_names,q_kinova);
    robotis = update_chain_q(robotis,robotis.rev_joint_names,q_robotis);

    T_kinova = get_end_effector_transform(kinova);
    T_robotis = get_end_effector_transform(robotis);

    kinova_display = offset_chain(kinova,offset_kinova);
    robotis_display = offset_chain(robotis,offset_robotis);

    fig = plot_chain(kinova_display,...
        'fig_idx',3,'subfig_idx',1,'fig_pos',[0.05,0.20,0.90,0.70],...
        'view_info',[88,16],'axis_info',axis_info,'AXIS_EQUAL',1,...
        'PLOT_MESH',true,'mfc',0.55*[1,1,1],'mfa',0.55,...
        'PLOT_LINK',true,'llc','k','llw',1.0,...
        'PLOT_BOX',0,...
        'PLOT_BOX_ADDED',0,'PLOT_JOINT_AXIS',0,'PLOT_ROTATE_AXIS',0,...
        'PLOT_JOINT_SPHERE',0,'SET_CAMLIGHT',1,'USE_DRAGZOOM',0,...
        'REMOVE_MENUBAR',0);

    plot_chain(robotis_display,...
        'fig_idx',3,'subfig_idx',2,'fig_pos','',...
        'view_info',[88,16],'axis_info',axis_info,'AXIS_EQUAL',1,...
        'PLOT_MESH',true,'mfc',0.55*[1,1,1],'mfa',0.55,...
        'PLOT_LINK',true,'llc','k','llw',1.0,...
        'PLOT_BOX',0,...
        'PLOT_BOX_ADDED',0,'PLOT_JOINT_AXIS',0,'PLOT_ROTATE_AXIS',0,...
        'PLOT_JOINT_SPHERE',0,'SET_CAMLIGHT',1,'USE_DRAGZOOM',0,...
        'REMOVE_MENUBAR',0);

    if tick == 1
        set(fig,'MenuBar','figure','ToolBar','figure');
        rotate3d(fig,'on');
    end

    if draw_kinova
        traj_kinova(end+1,:) = (T_kinova(1:3,4) + offset_kinova).';
    else
        traj_kinova = [];
    end

    if draw_robotis
        traj_robotis(end+1,:) = (T_robotis(1:3,4) + offset_robotis).';
    else
        traj_robotis = [];
    end

    plot_traj(traj_kinova,'fig_idx',3,'subfig_idx',11,...
        'tlc',[0.1,0.2,0.8],'tlw',2,'tls','--');
    plot_traj(traj_robotis,'fig_idx',3,'subfig_idx',12,...
        'tlc',[0.8,0.1,0.1],'tlw',2,'tls','--');

    title_str = sprintf('Part 3.3 square path comparison | tick: %d | left: Kinova, right: Robotis',tick);
    plot_title_with_text(title_str,'fig_idx',3,'tfs',14,'interpreter','none');

    drawnow limitrate
    if ~ishandle(fig)
        break;
    end
end
end

function chain = load_robot_chain(repo_dir,robot_name)
urdf_path = fullfile(repo_dir,'urdf',robot_name,sprintf('%s_urdf.xml',robot_name));
cache_folder = fullfile(repo_dir,'cache');
chain = get_chain_from_urdf_with_caching(robot_name,...
    'urdf_path',urdf_path,'cache_folder',cache_folder);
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
