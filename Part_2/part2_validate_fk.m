function results = part2_validate_fk(n_tests)

if nargin < 1
    n_tests = 50;
end

part2_dir = fileparts(mfilename('fullpath'));
repo_dir = fileparts(part2_dir);
addpath(part2_dir);
addpath(fullfile(repo_dir,'lib'));

configs = { ...
    'kortex_gen36dof', 'Kinova',  @fk_dh_kinova,  @fk_poe_kinova; ...
    'manipulator-h',   'Robotis', @fk_dh_robotis, @fk_poe_robotis; ...
    'panda',           'Panda',   @fk_dh_panda,   @fk_poe_panda ...
    };

results = struct();

for robot_idx = 1:size(configs,1)
    robot_name = configs{robot_idx,1};
    result_name = configs{robot_idx,2};
    fk_dh_fun = configs{robot_idx,3};
    fk_poe_fun = configs{robot_idx,4};

    urdf_path = fullfile(repo_dir,'urdf',robot_name,sprintf('%s_urdf.xml',robot_name));
    chain = get_chain_from_urdf(robot_name,'SKIP_CAPSULE',1,'urdf_path',urdf_path);

    dh_pos_errs = zeros(n_tests,1);
    dh_rot_errs = zeros(n_tests,1);
    poe_pos_errs = zeros(n_tests,1);
    poe_rot_errs = zeros(n_tests,1);

    for test_idx = 1:n_tests
        q = random_joint_angles(chain);

        chain = update_chain_q(chain,chain.rev_joint_names,q,'IGNORE_LIMIT',0);
        T_sim = pr2t(chain.joint(chain.n_joint).p,chain.joint(chain.n_joint).R);
        T_dh = fk_dh_fun(q);
        T_poe = fk_poe_fun(q);

        dh_pos_errs(test_idx) = norm(T_sim(1:3,4) - T_dh(1:3,4));
        dh_rot_errs(test_idx) = rotation_error(T_sim(1:3,1:3),T_dh(1:3,1:3));
        poe_pos_errs(test_idx) = norm(T_sim(1:3,4) - T_poe(1:3,4));
        poe_rot_errs(test_idx) = rotation_error(T_sim(1:3,1:3),T_poe(1:3,1:3));
    end

    results.(result_name).DH.max_pos_err = max(dh_pos_errs);
    results.(result_name).DH.mean_pos_err = mean(dh_pos_errs);
    results.(result_name).DH.max_rot_err = max(dh_rot_errs);
    results.(result_name).DH.mean_rot_err = mean(dh_rot_errs);

    results.(result_name).PoE.max_pos_err = max(poe_pos_errs);
    results.(result_name).PoE.mean_pos_err = mean(poe_pos_errs);
    results.(result_name).PoE.max_rot_err = max(poe_rot_errs);
    results.(result_name).PoE.mean_rot_err = mean(poe_rot_errs);

    fprintf('%-8s  DH  max position error: %.3e m, max rotation error: %.3e rad\n',...
        result_name,results.(result_name).DH.max_pos_err,results.(result_name).DH.max_rot_err);
    fprintf('%-8s  PoE max position error: %.3e m, max rotation error: %.3e rad\n',...
        result_name,results.(result_name).PoE.max_pos_err,results.(result_name).PoE.max_rot_err);
end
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

function err = rotation_error(R_ref,R_test)
R_err = R_ref' * R_test;
cos_angle = (trace(R_err)-1)/2;
cos_angle = min(1,max(-1,cos_angle));
err = abs(acos(cos_angle));
end
