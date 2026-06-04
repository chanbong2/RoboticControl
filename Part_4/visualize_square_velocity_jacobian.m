function visualize_square_velocity_jacobian(data,varargin)

ps = inputParser;
addParameter(ps,'figure_idx',5);
addParameter(ps,'pause_sec',0.03);
addParameter(ps,'repeat',false);
parse(ps,varargin{:});

figure_idx = ps.Results.figure_idx;
pause_sec = ps.Results.pause_sec;
repeat = ps.Results.repeat;

add_project_paths();

if nargin < 1 || isempty(data)
    [~,data] = analyze_square_velocity_jacobian('do_plot',false);
end

if ishandle(figure_idx)
    close(figure_idx);
end

configs = make_robot_configs();
configs = configs(1:min(numel(configs),numel(data)));
data = data(1:numel(configs));
chains = cell(1,numel(configs));

for robot_idx = 1:numel(configs)
    chains{robot_idx} = load_robot_chain(configs(robot_idx).robot_name);
end

base_offsets = {[-1.25;0;0], [0;0;0], [1.25;0;0]};
offsets = base_offsets(1:numel(configs));
axis_info = [-1.75 1.75 -0.85 0.85 0 1.35];
traj_colors = {[0.1,0.2,0.8], [0.8,0.1,0.1], [0.0,0.45,0.25]};
traj = cell(1,numel(configs));
for robot_idx = 1:numel(configs)
    traj{robot_idx} = [];
end

n_ticks = min(arrayfun(@(x) size(x.q,2),data));
fig = [];
keep_running = true;

while keep_running
    for tick = 1:n_ticks
        for robot_idx = 1:numel(configs)
            chains{robot_idx} = update_chain_q(...
                chains{robot_idx},...
                chains{robot_idx}.rev_joint_names,...
                data(robot_idx).q(:,tick));
        end

        display_chains = cell(1,numel(configs));
        for robot_idx = 1:numel(configs)
            display_chains{robot_idx} = offset_chain(chains{robot_idx},offsets{robot_idx});
        end

        for robot_idx = 1:numel(configs)
            fig_pos = '';
            if robot_idx == 1
                fig_pos = [0.05,0.20,0.90,0.70];
            end

            fig_tmp = plot_chain(display_chains{robot_idx},...
                'fig_idx',figure_idx,'subfig_idx',robot_idx,...
                'fig_pos',fig_pos,...
                'view_info',[88,16],'axis_info',axis_info,'AXIS_EQUAL',1,...
                'PLOT_MESH',true,'mfc',0.55*[1,1,1],'mfa',0.55,...
                'PLOT_LINK',true,'llc','k','llw',1.0,...
                'PLOT_BOX',0,'PLOT_BOX_ADDED',0,...
                'PLOT_JOINT_AXIS',0,'PLOT_ROTATE_AXIS',0,...
                'PLOT_JOINT_SPHERE',0,'SET_CAMLIGHT',1,...
                'USE_DRAGZOOM',0,'REMOVE_MENUBAR',0);

            if robot_idx == 1
                fig = fig_tmp;
            end
        end

        if tick == 1
            set(fig,'MenuBar','figure','ToolBar','figure');
            rotate3d(fig,'on');
            for robot_idx = 1:numel(configs)
                traj{robot_idx} = [];
            end
        end

        for robot_idx = 1:numel(configs)
            p_display = data(robot_idx).T(1:3,4,tick) + offsets{robot_idx};
            traj{robot_idx}(end+1,:) = p_display.';
        end

        for robot_idx = 1:numel(configs)
            plot_traj(traj{robot_idx},'fig_idx',figure_idx,'subfig_idx',10+robot_idx,...
                'tlc',traj_colors{robot_idx},'tlw',2,'tls','--');
        end

        title_str = make_title(data,tick,n_ticks);
        plot_title_with_text(title_str,'fig_idx',figure_idx,...
            'tfs',13,'interpreter','none');

        drawnow limitrate
        if ~ishandle(fig)
            keep_running = false;
            break;
        end
        pause(pause_sec);
    end

    if ~repeat
        keep_running = false;
    end
end
end

function title_str = make_title(data,tick,n_ticks)
robot_text = cell(1,numel(data));

for robot_idx = 1:numel(data)
    err_idx = min(tick,numel(data(robot_idx).pdot_err));
    robot_text{robot_idx} = sprintf('%s p-dot %.2e, twist %.2e',...
        data(robot_idx).name,...
        data(robot_idx).pdot_err(err_idx),...
        data(robot_idx).twist_err(err_idx));
end

title_str = sprintf('Part 4.2 square velocity visualization | tick: %d/%d\n%s',...
    tick,n_ticks,strjoin(robot_text,' | '));
end

function configs = make_robot_configs()
configs = struct([]);
configs(1).robot_name = 'kortex_gen36dof';
configs(2).robot_name = 'manipulator-h';
configs(3).robot_name = 'panda';
end

function chain = load_robot_chain(robot_name)
part4_dir = fileparts(mfilename('fullpath'));
repo_dir = fileparts(part4_dir);
urdf_path = fullfile(repo_dir,'urdf',robot_name,sprintf('%s_urdf.xml',robot_name));
cache_folder = fullfile(repo_dir,'cache');

chain = get_chain_from_urdf_with_caching(robot_name,...
    'urdf_path',urdf_path,'cache_folder',cache_folder);
end

function chain_out = offset_chain(chain_in,offset)
chain_out = chain_in;
for joint_idx = 1:chain_out.n_joint
    chain_out.joint(joint_idx).p = chain_out.joint(joint_idx).p + offset(:);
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
