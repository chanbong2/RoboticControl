function [results,error_table] = part3_validate_ik(n_tests,varargin)

if nargin < 1
    n_tests = 100;
end

ps = inputParser;
addParameter(ps,'visualize', true);
addParameter(ps,'pause_sec',0.2);
addParameter(ps,'rng_seed',1);
addParameter(ps,'seed_mode','target');
parse(ps,varargin{:});
visualize = ps.Results.visualize;
pause_sec = ps.Results.pause_sec;
rng_seed = ps.Results.rng_seed;
seed_mode = ps.Results.seed_mode;

part3_dir = fileparts(mfilename('fullpath'));
repo_dir = fileparts(part3_dir);
addpath(part3_dir);
addpath(fullfile(repo_dir,'Part_2'));
addpath(fullfile(repo_dir,'lib'));

rng(rng_seed);

configs = { ...
    'kortex_gen36dof', 'Kinova',  @fk_dh_kinova,  @ik_analytic_kinova,  kinova_limits(); ...
    'manipulator-h',   'Robotis', @fk_dh_robotis, @ik_analytic_robotis, robotis_limits() ...
    };

results = struct();
table_robot = {};
table_success = [];
table_max_pos = [];
table_mean_pos = [];
table_max_rot = [];
table_mean_rot = [];
table_max_q = [];
table_mean_q = [];

if visualize && ishandle(1)
    close(1);
end

for robot_idx = 1:size(configs,1)
    robot_name = configs{robot_idx,1};
    result_name = configs{robot_idx,2};
    fk_fun = configs{robot_idx,3};
    ik_fun = configs{robot_idx,4};
    limits = configs{robot_idx,5};

    urdf_path = fullfile(repo_dir,'urdf',robot_name,sprintf('%s_urdf.xml',robot_name));
    chain_true = get_chain_from_urdf(robot_name,'SKIP_CAPSULE',1,'urdf_path',urdf_path);
    chain_ik = chain_true;

    pos_errs = zeros(n_tests,1);
    rot_errs = zeros(n_tests,1);
    q_errs = zeros(n_tests,1);
    success_flags = false(n_tests,1);

    q_seed = zeros(6,1);

    for test_idx = 1:n_tests
        q_true = random_joint_angles(limits);
        T_goal = fk_fun(q_true);

        switch lower(seed_mode)
            case 'target'
                q_seed_for_ik = q_true;
            case 'previous'
                q_seed_for_ik = q_seed;
            otherwise
                error('Unknown seed_mode: %s. Use target or previous.',seed_mode);
        end

        [q_sol,success,info] = ik_fun(T_goal,q_seed_for_ik);
        T_check = fk_fun(q_sol);

        pos_errs(test_idx) = norm(T_goal(1:3,4) - T_check(1:3,4));
        rot_errs(test_idx) = rotation_error(T_goal(1:3,1:3),T_check(1:3,1:3));
        q_errs(test_idx) = norm(wrap_to_pi(q_sol - q_true));
        success_flags(test_idx) = success;

        q_seed = q_sol;

        if visualize
            chain_true = update_chain_q(chain_true,chain_true.rev_joint_names,q_true,'IGNORE_LIMIT',0);
            chain_ik = update_chain_q(chain_ik,chain_ik.rev_joint_names,q_sol,'IGNORE_LIMIT',0);

            chain_true_display = offset_chain(chain_true,[-0.45;0;0]);
            chain_ik_display = offset_chain(chain_ik,[0.45;0;0]);

            fig = plot_chain(chain_true_display,...
                'fig_idx',1,'subfig_idx',2*robot_idx-1,...
                'fig_pos',[0.08,0.25,0.84,0.65],...
                'view_info',[88,16],'axis_info',[-1.2 1.2 -0.8 0.8 0 1.6],...
                'AXIS_EQUAL',1,'PLOT_MESH',1,'mfc','','mfa',0.35,...
                'PLOT_LINK',1,'llc','b','llw',1,...
                'PLOT_JOINT_AXIS',0,'PLOT_ROTATE_AXIS',0);
            plot_chain(chain_ik_display,...
                'fig_idx',1,'subfig_idx',2*robot_idx,...
                'fig_pos',[0.08,0.25,0.84,0.65],...
                'view_info',[88,16],'axis_info',[-1.2 1.2 -0.8 0.8 0 1.6],...
                'AXIS_EQUAL',1,'PLOT_MESH',1,'mfc','','mfa',0.35,...
                'PLOT_LINK',1,'llc','r','llw',1,...
                'PLOT_JOINT_AXIS',0,'PLOT_ROTATE_AXIS',0);

            title_str = sprintf('%s IK validation [%03d/%03d]\npos %.2e m, rot %.2e rad, success %d',...
                result_name,test_idx,n_tests,pos_errs(test_idx),rot_errs(test_idx),success);
            plot_title_with_text(title_str,'fig_idx',1,'tfs',14,'interpreter','none');
            drawnow;

            if ~ishandle(fig)
                visualize = false;
            else
                pause(pause_sec);
            end
        end

        if ~success && isfinite(info.best_position_error)
            fprintf(2,'[%s %03d] IK marked failed: pos %.3e, rot %.3e\n',...
                result_name,test_idx,info.best_position_error,info.best_rotation_error);
        end
    end

    results.(result_name).success_count = sum(success_flags);
    results.(result_name).success_rate = mean(success_flags);
    results.(result_name).max_pos_err = max(pos_errs);
    results.(result_name).mean_pos_err = mean(pos_errs);
    results.(result_name).max_rot_err = max(rot_errs);
    results.(result_name).mean_rot_err = mean(rot_errs);
    results.(result_name).max_q_err = max(q_errs);
    results.(result_name).mean_q_err = mean(q_errs);

    table_robot{end+1,1} = result_name;
    table_success(end+1,1) = results.(result_name).success_rate;
    table_max_pos(end+1,1) = results.(result_name).max_pos_err;
    table_mean_pos(end+1,1) = results.(result_name).mean_pos_err;
    table_max_rot(end+1,1) = results.(result_name).max_rot_err;
    table_mean_rot(end+1,1) = results.(result_name).mean_rot_err;
    table_max_q(end+1,1) = results.(result_name).max_q_err;
    table_mean_q(end+1,1) = results.(result_name).mean_q_err;
end

error_table = table(table_robot(:),table_success(:),table_max_pos(:),table_mean_pos(:),...
    table_max_rot(:),table_mean_rot(:),table_max_q(:),table_mean_q(:),...
    'VariableNames',{'Robot','SuccessRate','MaxPositionError_m','MeanPositionError_m',...
    'MaxRotationError_rad','MeanRotationError_rad','MaxJointError_rad','MeanJointError_rad'});

disp(error_table);
end

function limits = kinova_limits()
limits = [ ...
    -2.66, 2.66; ...
    -2.41, 2.41; ...
    -2.66, 2.66; ...
    -2.66, 2.66; ...
    -2.23, 2.23; ...
    -2.66, 2.66 ...
    ];
end

function limits = robotis_limits()
limits = [ ...
    -pi/2, pi/2; ...
    -1.57, 1.57; ...
    -pi/2, pi/2; ...
    -pi/2, pi/2; ...
    -pi/2, pi/2; ...
    -pi/2, pi/2 ...
    ];
end

function q = random_joint_angles(limits)
q = limits(:,1) + rand(size(limits,1),1).*(limits(:,2)-limits(:,1));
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

function display_chain = offset_chain(chain,offset)
display_chain = chain;

for joint_idx = 1:display_chain.n_joint
    display_chain.joint(joint_idx).p = display_chain.joint(joint_idx).p + offset;
end

display_chain.axis_info = chain.axis_info + ...
    [offset(1) offset(1) offset(2) offset(2) offset(3) offset(3)];
end
