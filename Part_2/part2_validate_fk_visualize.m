function [results,error_table] = part2_validate_fk_visualize(n_tests,varargin)

if nargin < 1
    n_tests = 50;
end

ps = inputParser;
addParameter(ps,'pause_sec',0.2);
addParameter(ps,'visualize',true);
addParameter(ps,'rng_seed',1);
addParameter(ps,'max_attempts',200);
parse(ps,varargin{:});
pause_sec = ps.Results.pause_sec;
visualize = ps.Results.visualize;
rng_seed = ps.Results.rng_seed;
max_attempts = ps.Results.max_attempts;

part2_dir = fileparts(mfilename('fullpath'));
repo_dir = fileparts(part2_dir);
addpath(part2_dir);
addpath(fullfile(repo_dir,'lib'));

rng(rng_seed);

configs = { ...
    'kortex_gen36dof', 'Kinova',  @fk_dh_kinova,  @fk_poe_kinova; ...
    'manipulator-h',   'Robotis', @fk_dh_robotis, @fk_poe_robotis; ...
    'panda',           'Panda',   @fk_dh_panda,   @fk_poe_panda ...
    };
n_robot = size(configs,1);

chains = cell(n_robot,1);
fk_dh_funs = cell(n_robot,1);
fk_poe_funs = cell(n_robot,1);
result_names = cell(n_robot,1);

for robot_idx = 1:n_robot
    robot_name = configs{robot_idx,1};
    result_names{robot_idx} = configs{robot_idx,2};
    fk_dh_funs{robot_idx} = configs{robot_idx,3};
    fk_poe_funs{robot_idx} = configs{robot_idx,4};

    urdf_path = fullfile(repo_dir,'urdf',robot_name,sprintf('%s_urdf.xml',robot_name));
    chains{robot_idx} = get_chain_from_urdf(robot_name,'SKIP_CAPSULE',1,'urdf_path',urdf_path);
end

dh_pos_errs = zeros(n_tests,n_robot);
dh_rot_errs = zeros(n_tests,n_robot);
poe_pos_errs = zeros(n_tests,n_robot);
poe_rot_errs = zeros(n_tests,n_robot);
display_offsets = {[-1.25;0;0], [0;0;0], [1.25;0;0]};
axis_info = [-1.8 1.8 -0.9 0.9 0 1.8];

if visualize && ishandle(1)
    close(1);
end

for test_idx = 1:n_tests
    display_chains = cell(n_robot,1);

    for robot_idx = 1:n_robot
        [q,chains{robot_idx},T_sim] = random_nonnegative_pose(...
            chains{robot_idx},max_attempts);

        T_dh = fk_dh_funs{robot_idx}(q);
        T_poe = fk_poe_funs{robot_idx}(q);

        dh_pos_errs(test_idx,robot_idx) = norm(T_sim(1:3,4) - T_dh(1:3,4));
        dh_rot_errs(test_idx,robot_idx) = rotation_error(T_sim(1:3,1:3),T_dh(1:3,1:3));
        poe_pos_errs(test_idx,robot_idx) = norm(T_sim(1:3,4) - T_poe(1:3,4));
        poe_rot_errs(test_idx,robot_idx) = rotation_error(T_sim(1:3,1:3),T_poe(1:3,1:3));

        display_chains{robot_idx} = offset_chain(chains{robot_idx},display_offsets{robot_idx});
    end

    if visualize
        for robot_idx = 1:n_robot
            fig = plot_chain(display_chains{robot_idx},...
                'fig_idx',1,...
                'subfig_idx',robot_idx,...
                'fig_pos',[0.05,0.25,0.9,0.65],...
                'view_info',[88,16],...
                'axis_info',axis_info,...
                'AXIS_EQUAL',1,...
                'PLOT_MESH',1,'mfc','','mfa',0.45,...
                'PLOT_LINK',1,'llc','k','llw',1,...
                'PLOT_JOINT_AXIS',1,'jal',0.08,'jalw',1,...
                'PLOT_JOINT_SPHERE',1,'jsr',0.015,...
                'PLOT_ROTATE_AXIS',1,'ral',0.08,...
                'NO_MARGIN',0);
        end

        title_str = sprintf(['Random FK validation [%03d/%03d]\n', ...
            'Kinova: %.1e m | Robotis: %.1e m | Panda: %.1e m'],...
            test_idx,n_tests,...
            dh_pos_errs(test_idx,1),dh_pos_errs(test_idx,2),dh_pos_errs(test_idx,3));
        plot_title_with_text(title_str,'fig_idx',1,'tfs',14,'interpreter','none');
        drawnow;

        if ~ishandle(fig)
            visualize = false;
        else
            pause(pause_sec);
        end
    end
end

[results,error_table] = make_results_table(result_names,dh_pos_errs,dh_rot_errs,...
    poe_pos_errs,poe_rot_errs);
disp(error_table);
end

function [q,chain,T_sim] = random_nonnegative_pose(chain,max_attempts)
for attempt = 1:max_attempts
    q = random_joint_angles(chain);
    candidate = update_chain_q(chain,chain.rev_joint_names,q,'IGNORE_LIMIT',0);
    T_sim = pr2t(candidate.joint(candidate.n_joint).p,candidate.joint(candidate.n_joint).R);

    if T_sim(3,4) >= 0
        chain = candidate;
        return;
    end
end

q = zeros(chain.n_rev_joint,1);
chain = update_chain_q(chain,chain.rev_joint_names,q,'IGNORE_LIMIT',0);
T_sim = pr2t(chain.joint(chain.n_joint).p,chain.joint(chain.n_joint).R);
fprintf(2,'[part2_validate_fk_visualize] Could not sample z >= 0 pose. Zero pose was used.\n');
end

function q = random_joint_angles(chain)
q = zeros(chain.n_rev_joint,1);

for joint_idx = 1:chain.n_rev_joint
    joint_name = chain.rev_joint_names{joint_idx};
    idx = idx_cell(chain.joint_names,joint_name);
    limit = chain.joint(idx).limit;

    if isempty(limit) || any(~isfinite(limit))
        limit = [-pi,pi];
    end

    q(joint_idx) = limit(1) + rand()*(limit(2)-limit(1));
end
end

function display_chain = offset_chain(chain,offset)
display_chain = chain;

for joint_idx = 1:display_chain.n_joint
    display_chain.joint(joint_idx).p = display_chain.joint(joint_idx).p + offset;
end

display_chain.axis_info = chain.axis_info + ...
    [offset(1) offset(1) offset(2) offset(2) offset(3) offset(3)];
end

function err = rotation_error(R_ref,R_test)
R_err = R_ref' * R_test;
cos_angle = (trace(R_err)-1)/2;
cos_angle = min(1,max(-1,cos_angle));
err = abs(acos(cos_angle));
end

function [results,error_table] = make_results_table(result_names,dh_pos_errs,dh_rot_errs,...
    poe_pos_errs,poe_rot_errs)

results = struct();
table_robot = {};
table_method = {};
table_max_pos = [];
table_mean_pos = [];
table_max_rot = [];
table_mean_rot = [];

for robot_idx = 1:length(result_names)
    result_name = result_names{robot_idx};

    results.(result_name).DH.max_pos_err = max(dh_pos_errs(:,robot_idx));
    results.(result_name).DH.mean_pos_err = mean(dh_pos_errs(:,robot_idx));
    results.(result_name).DH.max_rot_err = max(dh_rot_errs(:,robot_idx));
    results.(result_name).DH.mean_rot_err = mean(dh_rot_errs(:,robot_idx));

    results.(result_name).PoE.max_pos_err = max(poe_pos_errs(:,robot_idx));
    results.(result_name).PoE.mean_pos_err = mean(poe_pos_errs(:,robot_idx));
    results.(result_name).PoE.max_rot_err = max(poe_rot_errs(:,robot_idx));
    results.(result_name).PoE.mean_rot_err = mean(poe_rot_errs(:,robot_idx));

    [table_robot,table_method,table_max_pos,table_mean_pos,table_max_rot,table_mean_rot] = ...
        append_error_row(table_robot,table_method,table_max_pos,table_mean_pos,table_max_rot,table_mean_rot,...
        result_name,'DH',results.(result_name).DH);
    [table_robot,table_method,table_max_pos,table_mean_pos,table_max_rot,table_mean_rot] = ...
        append_error_row(table_robot,table_method,table_max_pos,table_mean_pos,table_max_rot,table_mean_rot,...
        result_name,'PoE',results.(result_name).PoE);
end

error_table = table(table_robot(:),table_method(:),table_max_pos(:),table_mean_pos(:),...
    table_max_rot(:),table_mean_rot(:),...
    'VariableNames',{'Robot','Method','MaxPositionError_m','MeanPositionError_m',...
    'MaxRotationError_rad','MeanRotationError_rad'});
end

function [robots,methods,max_pos,mean_pos,max_rot,mean_rot] = append_error_row(...
    robots,methods,max_pos,mean_pos,max_rot,mean_rot,robot,method,result)

robots{end+1,1} = robot;
methods{end+1,1} = method;
max_pos(end+1,1) = result.max_pos_err;
mean_pos(end+1,1) = result.mean_pos_err;
max_rot(end+1,1) = result.max_rot_err;
mean_rot(end+1,1) = result.mean_rot_err;
end
