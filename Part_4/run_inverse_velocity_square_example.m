function run_inverse_velocity_square_example(robot_name,controller_handle)

part4_dir = fileparts(mfilename('fullpath'));
repo_dir = fileparts(part4_dir);
addpath(part4_dir);
addpath(fullfile(repo_dir,'Part_3'));
addpath(fullfile(repo_dir,'Part_2'));
addpath(fullfile(repo_dir,'lib'));

clc
close all
clear inverse_velocity_square_controller

urdf_path = fullfile(repo_dir,'urdf',robot_name,sprintf('%s_urdf.xml',robot_name));
cache_folder = fullfile(repo_dir,'cache');
chain = get_chain_from_urdf_with_caching(robot_name,...
    'urdf_path',urdf_path,'cache_folder',cache_folder);
q_rev = initial_q_rev_for_iv_square(robot_name,chain);
chain = update_chain_q(chain,chain.rev_joint_names,q_rev);

robotdraw_extcontroller(chain,controller_handle,...
    'q_rev',q_rev,...
    'PLOT_MESH',false,...
    'PLOT_LINK',true,...
    'PLOT_ENDEFFECTOR',0,...
    'PLOT_EETRAJ',1,...
    'PLOT_JOINT_AXIS',0,...
    'PLOT_ROTATE_AXIS',0,...
    'PLOT_JOINT_SPHERE',0);
end

function q_rev = initial_q_rev_for_iv_square(robot_name,chain)
q_rev = get_q_rev_for_ik(chain);

if strcmp(robot_name,'panda')
    q_rev = [0;-0.5;0;-1.8;0;1.3;0];
end
end
