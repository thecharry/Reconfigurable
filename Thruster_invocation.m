%% 最简主份/单故障备份推力器调用策略
% 为六维控制指令生成最简主备调用组、同步时序及完整诊断信息。
% 旧口径保留：连续分配视图不再使用时序样本凸包。
%     if strcmpi(reuse_mode, 'asynchronous_time_division') || strcmpi(reuse_mode, 'task_book')
% 旧口径保留：连续分配视图不再使用时序样本凸包。
%     min_duty = params.t_min / params.T;
function [Prop_Final, info] = Thruster_invocation(v_cmd1, v_cmd2, Matrix_sub, faulty_thrusters, params)
    % Matrix_sub(:,i) 为第 i 台推力器满占空比产生的六维控制效率：
    %   Matrix_sub = [F_x; F_y; F_z; M_x; M_y; M_z].
    %
    % 当前规则：按方向选择纯控制组；覆盖和物理轴复用仅统计，不作硬约束。
    % 以下为原最简主备策略说明，保留供对照：
    % 策略只有两层：
    % 1) 标况：为每个正负轴向选取能够瞬时保持纯力/纯力矩的最少
    %    完整偶数推力器组；
    % 2) 单故障：故障命中主份时，当前完整主份组整体退出，改用健康
    %    的完整偶数备用组，绝不由主份残余成员继续喷气。
    %
    % 健康推力器允许在新的完整备用组中复用；永久关停某一固定搭档
    % 会破坏当前布局部分轴向的单故障重构能力。候选组必须满足
    %   B_S u = d*s_k*e_k, u>0,
    % 因而目标轴之外的五维控制量接近零，从调用层抑制姿轨耦合。

    N = size(Matrix_sub, 2);
    if size(Matrix_sub, 1) ~= 6
        error('Thruster_invocation:InvalidMatrix', 'Matrix_sub 必须是 6xN 控制效率矩阵。');
    end
    command = [v_cmd1(:); v_cmd2(:)];
    if numel(command) ~= 6
        error('Thruster_invocation:InvalidCommand', '轨控和姿控指令必须分别包含三个分量。');
    end
    faulty_thrusters = faulty_thrusters(:)';
    faulty_thrusters = unique(faulty_thrusters(faulty_thrusters >= 1 & faulty_thrusters <= N));

    % 同一入口保留软件中的三种调用方式，避免再由多个 .m 文件转发。
    reuse_mode = 'synchronous_time_division';
    allocation_mode = 'primary_backup';
    if isfield(params, 'alloc_mode') && ~isempty(params.alloc_mode)
        reuse_mode = char(string(params.alloc_mode));
    end
    if isfield(params, 'allocation_strategy') && ~isempty(params.allocation_strategy)
        allocation_mode = char(string(params.allocation_strategy));
    end
    % 连续能力只读取分配规则，不进入脉宽、周期或调度执行层。
    capability_only = (isfield(params,'continuous_capability_only') && params.continuous_capability_only) || ...
        (isfield(params,'strategy_model_only') && params.strategy_model_only);
    if isfield(params,'axis_distribution_only') && params.axis_distribution_only
        [members,ratio]=Axiswise_Pseudoinverse_Rule(params.query_axis,params.query_direction,setdiff(1:N,faulty_thrusters));
        Prop_Final=[]; info=struct('thrusters',members,'unit_duty',ratio);
        return;
    end
    % 组合包络唯一策略入口：分析模块不再自行保存调用组规则。
    if isfield(params,'switch_combination_only') && params.switch_combination_only
        if N>20, error('SwitchEnvelope:Size','精确开关枚举最多支持20台。'); end
        Prop_Final=[]; healthy=setdiff(1:N,faulty_thrusters);
        states=dec2bin(0:2^numel(healthy)-1)-'0';
        fullStates=false(size(states,1),N); if ~isempty(healthy), fullStates(:,healthy)=logical(states); end
        joint=strcmpi(reuse_mode,'joint_optimization') || strcmpi(allocation_mode,'joint_optimization');
        pending=joint || any(strcmpi(reuse_mode,{'asynchronous_time_division','task_book'}));
        if pending
            note='待解决：暂以全部健康推力器开关组合包络代替策略包络';
        else
            cp=params; cp.switch_combination_only=false; cp.continuous_capability_only=true;
            cp.T=1; cp.t_min=0; % 组合模型不依赖外部周期/最小脉宽。
            [~,domain]=Thruster_invocation(zeros(3,1),zeros(3,1),Matrix_sub,faulty_thrusters,cp);
            masks=uint32(0); weights=uint32(2.^(0:N-1));
            for row=1:6
                groups=domain.groups([domain.groups.axis]==row);
                next=masks;
                for gi=1:numel(groups)
                    mask=sum(weights(groups(gi).thrusters),'native');
                    compatible=masks(bitand(masks,mask)==0);
                    next=[next;bitor(compatible(:),mask)]; %#ok<AGROW>
                end
                masks=unique(next(:));
            end
            fullStates=false(numel(masks),N);
            for member=1:N, fullStates(:,member)=logical(bitget(masks,member)); end
            note='完整调用组开关组合的凸包；同轴组选互斥，共用成员不同时重复占用';
        end
        info=struct('mode',reuse_mode,'states',fullStates,'healthy',healthy, ...
            'pending',pending,'note',note,'includes_timing_limits',false, ...
            'model','switch_combination_hull');
        return;
    end
    % 剩余能力专用接口：异步故障执行是逐轴伪逆后逐台直接截取，
    % 不能用旧纯组库或独立硬件能力代替。只评价一个新增反向轴指令。
    if isfield(params,'idle_axis_reserve_only') && params.idle_axis_reserve_only
        if ~any(strcmpi(reuse_mode,{'asynchronous_time_division','task_book'})) || ...
                strcmpi(allocation_mode,'joint_optimization') || isempty(faulty_thrusters)
            error('Thruster_invocation:ReserveMode','该接口只适用于异步故障逐轴伪逆策略。');
        end
        Prop_Final=[];
        info=Async_Idle_Axis_Reserve();
        return;
    end
    if capability_only && any(strcmpi(reuse_mode,{'asynchronous_time_division','task_book'})) && ...
            ~strcmpi(allocation_mode,'joint_optimization')
        Prop_Final=[];
        info=struct('mode',reuse_mode,'allocation_domain','independent_continuous', ...
            'healthy',setdiff(1:N,faulty_thrusters),'groups',[],'pending',true, ...
            'note','待解决：策略能力暂用全部健康推力器组合');
        return;
    end
    if capability_only && (strcmpi(reuse_mode,'joint_optimization') || strcmpi(allocation_mode,'joint_optimization'))
        Prop_Final = [];
        info = struct('mode',reuse_mode,'allocation_domain','independent_continuous', ...
            'healthy',setdiff(1:N,faulty_thrusters),'groups',[]);
        return;
    end
    if strcmpi(reuse_mode, 'joint_optimization') || strcmpi(allocation_mode, 'joint_optimization')
        [Prop_Final, info] = Joint_Optimization();
        return;
    end
    % 原分支保留：if strcmpi(reuse_mode, 'asynchronous_time_division') || strcmpi(reuse_mode, 'task_book')
    if ~capability_only && (strcmpi(reuse_mode, 'asynchronous_time_division') || strcmpi(reuse_mode, 'task_book'))
        [Prop_Final, info] = Asynchronous_Reuse();
        return;
    end

    % 原执行口径：min_duty = params.t_min / params.T;
    if capability_only
        min_duty = 0;
    else
        min_duty = params.t_min / params.T;
    end
    row_scale = max(abs(Matrix_sub), [], 2);
    row_scale(row_scale < 1e-12) = 1;
    % 瞬时纯控制组及周期平均备用均枚举健康推力器中的2/4/6台。
    config.max_strict_group_size = min(N, 6); % 每个轴向最多使用6台推力器。
    config.max_periodic_group_size = min(N, 6);
    config.candidate_limit = inf; % 联合选组不得截掉覆盖/复用约束所需候选。
    config.nominal_axis_limit = inf; % 仅统计复用，不设置硬上限。
    config.selection_time_limit = 30;
    config.debug_selection = isfield(params,'debug_selection') && params.debug_selection;
    config.fit_tol = 1e-8;
    config.unit_duty_tol = 1e-10;
    config.command_tol = 1e-6;
    config.duty_tol = 1e-9;
    config.even_group_only = true;
    config.require_instantaneous_group = true;
    config.instantaneous_tol = config.fit_tol;
    config.periodic_candidate_limit = 512;
    config.row_scale = row_scale;
    config.three_tier = strcmpi(reuse_mode,'synchronous_time_division') && ...
        ~(isfield(params,'disable_synchronous_tiers') && params.disable_synchronous_tiers);
    config.pose_scale=[ones(3,1);deg2rad(ones(3,1))]; % 1m/1deg，优化归一化尺度。
    if isfield(params,'fallback_pose_scale'), config.pose_scale=params.fallback_pose_scale(:); end
    validateattributes(config.pose_scale,{'numeric'},{'size',[6,1],'positive','finite'});
    config.mass=3700; config.inertia=diag([10000,6000,13000]); % 与 Get_params 缺省一致。
    if isfield(params,'m'), config.mass=params.m; end
    if isfield(params,'J'), config.inertia=params.J; end
    validateattributes(config.mass,{'numeric'},{'scalar','positive','finite'});
    validateattributes(config.inertia,{'numeric'},{'size',[3,3],'finite'});
    if norm(config.inertia-config.inertia','fro')>1e-9 || min(eig(config.inertia))<=0
        error('Thruster_invocation:InvalidInertia','惯量矩阵必须对称正定。');
    end
    config.square_tol=1e-8;
    config.periodic_max_duty=1e4;
    config.periodic_solver_iterations=250;
    config.periodic_solver_starts=4;
    config.periodic_model='constant_B_small_angle_common_start';
    % 优化布局的严格验收契约：统一物理归一化、纯组容差及能力门槛。
    config.strict_group_contract = [];
    if isfield(params,'strict_group_contract') && ~isempty(params.strict_group_contract)
        contract = params.strict_group_contract;
        if ~all(isfield(contract,{'row_reference','pure_tolerance','min_axis_capacity','max_group_size'})) || ...
                numel(contract.row_reference) ~= 6 || any(~isfinite(contract.row_reference(:)) | contract.row_reference(:)<=0) || ...
                ~isscalar(contract.pure_tolerance) || ~isfinite(contract.pure_tolerance) || contract.pure_tolerance<=0 || ...
                ~isscalar(contract.min_axis_capacity) || ~isfinite(contract.min_axis_capacity) || contract.min_axis_capacity<=contract.pure_tolerance || ...
                ~isscalar(contract.max_group_size) || ~ismember(contract.max_group_size,[2,4,6])
            error('Thruster_invocation:InvalidStrictContract','严格组验收契约无效。');
        end
        config.strict_group_contract = contract;
        config.max_strict_group_size = min(N,contract.max_group_size);
    end
    % 候选调用组：记录能够完成某一带符号轴向控制的推力器组合及其性质。
    candidate_template = struct( ...
        'group', [], ... % 组内推力器编号。
        'unit_duty', [], ... % 使归一化目标轴控制量等于 1 时，各成员的占空比。
        'group_size', inf, ... % 该候选组包含的推力器台数。
        'coupling_norm', inf, ... % 非目标五个轴上的归一化残余耦合量。
        'pulse_sum_unit', inf, ... % 单位目标控制量所需的组内占空比总和。
        'max_duty_unit', inf, ... % 单位目标控制量时组内最大的单台占空比。
        'pair_count', inf, ... % 组内可构成的推力器对数量，仅作诊断记录。
        'instantaneous_pure', false, ... % 同步喷气的每个阶段是否都只产生目标轴控制量。
        'instantaneous_mode_count', 0, ... % 同步喷气过程中保持纯控制的阶段数量。
        'is_impulse_margin_fallback', false, ... % 兼容旧数据字段，恒为false。
        'priority_tier',1,'square_residual',0,'pose_coefficient',zeros(6,1), ...
        'pose_score',0,'optimization_status','instantaneous_verified');

    % 轴向调用策略：记录某一个力轴或力矩轴在当前周期的实际调用结果。
    strategy_template = struct( ...
        'row_idx', 0, ... % 六维控制矩阵的行号：1~3 为力，4~6 为力矩。
        'command', 0, ... % 该轴的期望控制量。
        'thrusters', [], ... % 当前实际选中的推力器编号。
        'nominal_thrusters', [], ... % 无故障主份调用组的推力器编号。
        'blocked_thrusters', [], ... % 当前已故障、不可调用的推力器编号。
        'duty', [], ... % 缩放前该组各成员的期望占空比。
        'applied_duty', [], ... % 经最小脉宽和周期容量处理后的实际占空比。
        'applied_scale', 1, ... % 实际占空比相对期望占空比的组统一缩放比例。
        'coupling_norm', NaN, ... % 当前调用组在非目标轴上的归一化耦合量。
        'desired_residual', NaN, ... % 当前轴实际控制量相对期望控制量的误差。
        'max_duty', 0, ... % 当前组内最大的单台占空比。
        'pulse_sum', 0, ... % 当前组内各推力器占空比之和。
        'active_count', 0, ... % 当前实际喷气的推力器台数。
        'pair_count', 0, ... % 当前调用组的推力器对数量。
        'instantaneous_pure', false, ... % 当前组同步喷气时是否始终保持纯控制。
        'instantaneous_mode_count', 0, ... % 当前组同步喷气的纯控制阶段数量。
        'is_impulse_margin_fallback', false, ... % 已停用的旧数据字段，恒为false。
        'impulse_margin', struct(), ... % 已停用的旧数据字段，保持空结构。
        'retired_primary_thrusters', [], ... % 故障后整组退役、不再按主份喷气的推力器编号。
        'reconfigured', false, ... % 当前调用组是否相对主份发生切换。
        'structurally_reconfigurable', true, ... % 当前故障下该轴是否还能找到候选调用组。
        'priority_tier',0,'square_residual',NaN,'pose_coefficient',zeros(6,1), ...
        'predicted_pose_error',zeros(6,1),'pose_score',NaN, ...
        'optimization_status','not_evaluated', ...
        'status', 'empty'); % 当前轴调用状态，例如主份、备用、最小脉宽剔除等。

    % 布局不变时复用主份和故障备份表。故障表按故障集合按需建立，
    % 在线控制阶段只需查表和按指令幅值缩放占空比。
    persistent strategy_cache
    cache_idx = 0;
    for index = 1:numel(strategy_cache)
        if isequaln(strategy_cache(index).matrix, Matrix_sub) && isequaln(strategy_cache(index).config, config)
            cache_idx = index;
            break;
        end
    end
    if cache_idx == 0
        [nominal_bank, nominal_usage] = Build_Nominal_Bank();
        cache_entry = struct('matrix', Matrix_sub, 'config', config, 'nominal_bank', {nominal_bank}, 'nominal_usage', nominal_usage, 'fault_keys', {{}}, 'fault_banks', {{}});
        if isempty(strategy_cache)
            strategy_cache = cache_entry;
        else
            strategy_cache(end + 1) = cache_entry;
        end
        cache_limit = 6;
        if numel(strategy_cache) > cache_limit
            strategy_cache(1:end - cache_limit) = [];
        end
        cache_idx = numel(strategy_cache);
    end

    nominal_bank = strategy_cache(cache_idx).nominal_bank;
    nominal_usage = strategy_cache(cache_idx).nominal_usage;
    if isempty(faulty_thrusters)
        active_bank = nominal_bank;
    else
        fault_key = sprintf('%d,', faulty_thrusters);
        fault_idx = find(strcmp(strategy_cache(cache_idx).fault_keys, fault_key), 1);
        if isempty(fault_idx)
            fault_bank = Build_Fault_Bank(faulty_thrusters, nominal_bank, nominal_usage);
            strategy_cache(cache_idx).fault_keys{end + 1} = fault_key;
            strategy_cache(cache_idx).fault_banks{end + 1} = fault_bank;
            fault_idx = numel(strategy_cache(cache_idx).fault_banks);
        end
        active_bank = strategy_cache(cache_idx).fault_banks{fault_idx};
    end

    if capability_only
        Prop_Final=[];
        info=Continuous_Allocation_Domain();
        return;
    end

    % 先为每一个有指令的轴保存一整组“纯轴向”占空比模板。这里不做
    % 单台饱和或单台最小脉宽截断；否则会改变组内各台的比例，原本的
    % 力/力矩配平将不再成立。
    orbit_axis_duty = zeros(N, 3);
    attitude_axis_duty = zeros(N, 3);
    axis_strategy = cell(2, 3);
    for allocation_type = 1:2
        for axis_idx = 1:3
            row_idx = axis_idx + 3 * (allocation_type - 1);
            if abs(command(row_idx)) < config.command_tol
                axis_strategy{allocation_type, axis_idx} = strategy_template;
                axis_strategy{allocation_type, axis_idx}.row_idx = row_idx;
                axis_strategy{allocation_type, axis_idx}.command = command(row_idx);
            else
                [u_axis, axis_strategy{allocation_type, axis_idx}] = Select_Axis_Strategy(row_idx, command(row_idx), active_bank, nominal_bank);
                if allocation_type == 1
                    orbit_axis_duty(:, axis_idx) = u_axis;
                else
                    attitude_axis_duty(:, axis_idx) = u_axis;
                end
            end
        end
    end

    % 任务书的姿控优先在这里以“整组同倍率缩放”实现：
    %
    %   u_T = lambda_T * sum_j(u_T,j),
    %   u_F = lambda_F * sum_j(u_F,j),
    %   0 <= lambda_T, lambda_F <= 1.
    %
    % 每个 u_T,j、u_F,j 都是纯轴向模板。最小脉宽筛选后保留下来的
    % 指令分别记为 F_sel、T_sel，故缩放后仍满足
    %   B*u_F = [lambda_F*F_sel; 0],
    %   B*u_T = [0; lambda_T*T_sel].
    % 先为姿控留足硬件脉宽；仅当保留姿控组无需容量缩放时，才将剩余
    % 脉宽分配给轨控。
    [u_F_raw, u_T_raw, ~, ~, orbit_axis_duty, attitude_axis_duty, axis_strategy, scaling] = Decoupled_Group_Scaling(orbit_axis_duty, attitude_axis_duty, axis_strategy, min_duty);
    Prop_F = u_F_raw * params.T;
    Prop_T = u_T_raw * params.T;

    % 同一轴调用组共同起喷；同一台推力器的不同组按最早空闲时刻排列。
    Prop_F_axis_raw = scaling.force_scale * orbit_axis_duty * params.T;
    Prop_T_axis_raw = scaling.attitude_scale * attitude_axis_duty * params.T;
    [pulse_schedule, Prop_F_axis, Prop_T_axis, scheduler_info] = Build_Synchronous_Schedule(Prop_F_axis_raw, Prop_T_axis_raw);
    if scheduler_info.time_scale < 1 - config.duty_tol
        scaling.force_scale = scaling.force_scale * scheduler_info.time_scale;
        scaling.attitude_scale = scaling.attitude_scale * scheduler_info.time_scale;
        for scale_type = 1:2
            for axis_idx = 1:3
                strategy = axis_strategy{scale_type, axis_idx};
                strategy.applied_duty = strategy.applied_duty * scheduler_info.time_scale;
                strategy.applied_scale = strategy.applied_scale * scheduler_info.time_scale;
                axis_strategy{scale_type, axis_idx} = strategy;
            end
        end
    end
    if config.three_tier
        % 用最终已排程脉宽回写诊断，预测随实际组倍率的平方变化。
        for family=1:2
            for ax=1:3
                strategy=axis_strategy{family,ax};
                if isempty(strategy.thrusters), continue; end
                if family==1, pulses=Prop_F_axis(:,ax); else, pulses=Prop_T_axis(:,ax); end
                strategy.applied_duty=pulses(strategy.thrusters)/params.T;
                strategy.applied_scale=sum(strategy.applied_duty)/max(sum(strategy.duty),eps);
                strategy.predicted_pose_error=strategy.predicted_pose_error*strategy.applied_scale^2;
                if ~any(strategy.applied_duty) && any(strategy.duty)
                    if ~strcmp(strategy.status,'attitude_priority_suppressed')
                        strategy.status='below_minimum_pulse';
                    end
                end
                axis_strategy{family,ax}=strategy;
            end
        end
    end
    Prop_F_used = sum(Prop_F_axis, 2);
    Prop_T_used = sum(Prop_T_axis, 2);
    Prop_Final = pulse_schedule.total_pulse;
    u_F_used = Prop_F_used / params.T;
    u_T_used = Prop_T_used / params.T;

    reuse_scale = ones(N, 1);
    force_active = Prop_F > config.duty_tol * params.T;
    reuse_scale(force_active) = Prop_F_used(force_active) ./ Prop_F(force_active);

    if nargout > 1
        duty = Prop_Final / params.T;
        info.mode = 'synchronous_time_division';
        info.reuse_strategy = 'synchronous_time_division';
        info.allocation_strategy = 'primary_backup';
        info.solver = 'primary_backup_fixed_template';
        if config.three_tier, info.solver='synchronous_three_tier_fixed_template'; end
        info.three_tier_enabled=config.three_tier;
        info.pose_normalization_scale=config.pose_scale;
        info.pose_prediction_model=config.periodic_model;
        info.fault_policy = 'retire_affected_complete_group';
        info.strict_paired_mode = config.require_instantaneous_group;
        info.uses_impulse_margin_fallback = false; % 兼容旧评价字段，已删除备用算法。
        info.uses_periodic_fallback=false;
        for pf=1:2
            for pa=1:3
                ss=axis_strategy{pf,pa};
                info.uses_periodic_fallback=info.uses_periodic_fallback || ...
                    (ss.priority_tier>=2 && any(ss.applied_duty>config.duty_tol));
            end
        end
        if info.uses_periodic_fallback, info.strict_paired_mode=false; end
        info.nominal_reuse_count = nominal_usage;
        info.nominal_selection = nominal_bank{1,1}.selection_diagnostics;
        info.table_selection = active_bank{1,1}.selection_diagnostics;
        info.structurally_reconfigurable = true;
        info.strictly_reconfigurable = true;
        for diagnostic_row = 1:6
            for diagnostic_direction = 1:2
                candidates = active_bank{diagnostic_row, diagnostic_direction}.candidates;
                info.structurally_reconfigurable = info.structurally_reconfigurable && ~isempty(candidates);
                strict_found=~isempty(candidates) && any([candidates.instantaneous_pure]);
                if config.three_tier && ~isempty(candidates)
                    strict_found=any([candidates.instantaneous_pure] & [candidates.priority_tier]==1);
                end
                info.strictly_reconfigurable = info.strictly_reconfigurable && strict_found;
            end
        end
        info.Prop_F = Prop_F;
        info.Prop_T = Prop_T;
        info.Prop_F_axis = Prop_F_axis;
        info.Prop_F_axis_raw = Prop_F_axis_raw;
        info.Prop_T_axis = Prop_T_axis;
        info.Prop_T_axis_raw = Prop_T_axis_raw;
        info.axis_strategy = axis_strategy;
        info.impulse_margin_unavailable_axes = []; % 兼容旧数据字段。
        info.Prop_F_used = Prop_F_used;
        info.Prop_T_used = Prop_T_used;
        info.Prop_6D = zeros(N, 1);
        info.Prop_Final = Prop_Final;
        info.reuse_scale = reuse_scale;
        info.schedule = pulse_schedule;
        info.scheduler = scheduler_info;
        info.scheduler_force_axis_suppressed = scheduler_info.suppressed_force_axes;
        info.force_scale = scaling.force_scale;
        info.attitude_scale = scaling.attitude_scale;
        info.force_scale_reason = scaling.force_reason;
        info.attitude_scale_reason = scaling.attitude_reason;
        info.orbit_wrench_raw = Matrix_sub * u_F_raw;
        info.attitude_wrench_raw = Matrix_sub * u_T_raw;
        info.orbit_wrench = Matrix_sub * u_F_used;
        info.attitude_wrench = Matrix_sub * u_T_used;
        info.orbit_cross_torque = norm(info.orbit_wrench(4:6));
        info.attitude_cross_force = norm(info.attitude_wrench(1:3));
        info.period_average_decoupled = info.orbit_cross_torque <= config.fit_tol && info.attitude_cross_force <= config.fit_tol;
        info.duty = duty;
        info.command = command;
        info.actual = Matrix_sub * duty;
        info.residual = command - info.actual;
        info.orbit_keep_ratio = sum(Prop_F_used) / (sum(Prop_F) + 1e-12);
        info.att_keep_ratio = scaling.attitude_scale;
        info.max_raw_pulse = max(Prop_F + Prop_T);
        info.attitude_window = NaN;
        info.position_window = NaN;
    end

    function ccInfo=Continuous_Allocation_Domain()
        % 与执行路径隔离局部变量，避免 MATLAB 嵌套工作区共享 entry/candidate。
        % 固定主/备组选 preferred_idx；需在线评分的备用组保留其候选库并集。
        % 连续视图不进入脉宽和时序执行。
        ccGroups=repmat(struct('axis',0,'direction',0,'thrusters',[], ...
            'ratio',[],'endpoint',zeros(6,1),'backup_candidates',false,'priority_tier',0,'pose_score',0, ...
            'square_residual',0),0,1);
        for ccAxis=1:6
            for ccDirection=1:2
                ccEntry=active_bank{ccAxis,ccDirection};
                if isempty(ccEntry.candidates), continue; end
                if ccEntry.preferred_idx>0
                    ccIndices=ccEntry.preferred_idx;
                else
                    ccIndices=1:numel(ccEntry.candidates);
                end
                for ccIndex=ccIndices
                    ccCandidate=ccEntry.candidates(ccIndex);
                    ccRatio=ccCandidate.unit_duty(:)/max(ccCandidate.unit_duty);
                    ccEndpoint=Matrix_sub(:,ccCandidate.group)*ccRatio;
                    ccGroups(end+1,1)=struct('axis',ccAxis,'direction',2*ccDirection-3, ...
                        'thrusters',ccCandidate.group,'ratio',ccRatio,'endpoint',ccEndpoint, ...
                        'backup_candidates',ccEntry.uses_periodic_fallback, ...
                        'priority_tier',ccCandidate.priority_tier,'pose_score',ccCandidate.pose_score, ...
                        'square_residual',ccCandidate.square_residual); %#ok<AGROW>
                end
            end
        end
        ccInfo=struct('mode',reuse_mode,'allocation_domain','fixed_ratio_union', ...
            'healthy',setdiff(1:N,faulty_thrusters),'groups',ccGroups, ...
            'table_selection',active_bank{1,1}.selection_diagnostics);
    end

    % 新规则：纯控制优先，标况最少台数；不强制全覆盖、不限制复用轴数。
    % 旧逐方向贪心实现完整保留在下面的 *_Legacy 本地函数中。
    function [bank, usage_count] = Build_Nominal_Bank()
        bank = Build_Raw_Bank([], false);
        if config.debug_selection, fprintf('Pure candidates: %d\n',sum(cellfun(@(e)numel(e.candidates),bank),'all')); end
        [bank, usage_count] = Select_Complete_Table(bank, 1:N, true);
    end

    function bank = Build_Fault_Bank(faults, nominal, nominal_usage)
        if ~config.three_tier
            % 异步仍走原流程，本次仅调整同步故障表。
            bank=Build_Fault_Bank_Rebuild_All_Legacy(faults,nominal,nominal_usage);
            return;
        end
        bank=nominal; healthy=setdiff(1:N,faults);
        for ax=1:6
            for dc=1:2
                original=nominal{ax,dc}; entry=original;
                entry.fixed_primary=false; entry.fault_affected=false;
                if original.preferred_idx>0
                    primary=original.candidates(original.preferred_idx);
                    if any(ismember(primary.group,faults))
                        % 只为受损主份对应的正/负方向重新生成三层备用候选。
                        entry=Build_Axis_Entry(ax,2*dc-3,healthy,true);
                        entry.fixed_primary=false; entry.fault_affected=true;
                    else
                        % 直接沿用该主份及比例，不重新搜索、不重新排序。
                        entry.candidates=primary; entry.preferred_idx=1;
                        entry.fixed_primary=true;
                    end
                    entry.nominal_group=primary.group;
                end
                bank{ax,dc}=entry;
            end
        end
        % 此处只汇总完整表的诊断；fixed_primary 条目不参加重新选组。
        [bank,~]=Select_Complete_Table(bank,healthy,false);
    end

    function bank = Build_Fault_Bank_Rebuild_All_Legacy(faults, nominal, ~)
        bank = Build_Raw_Bank(faults, config.three_tier);
        for ax=1:6
            for dc=1:2
                old=nominal{ax,dc}; entry=bank{ax,dc};
                if old.preferred_idx>0
                    entry.nominal_group=old.candidates(old.preferred_idx).group;
                end
                bank{ax,dc}=entry;
            end
        end
        [bank, ~] = Select_Complete_Table(bank, setdiff(1:N,faults), false);
    end

    function [bank, usage_count] = Select_Complete_Table(bank, healthy, is_nominal)
        % 两个跨轴硬约束已取消，各方向可独立选组，无需整数规划。
        % 保留候选缺失方向的其他可用组，不因未覆盖成员而否决整张表。
        counts=cellfun(@(e)numel(e.candidates),bank);
        axis_usage=false(N,6); total_members=0;
        for ch=1:numel(bank)
            entry=bank{ch}; entry.preferred_idx=0;
            if ~isempty(entry.candidates)
                pool=entry.candidates;
                if ~is_nominal && isfield(entry,'fixed_primary') && entry.fixed_primary
                    entry.preferred_idx=1;
                else
                if is_nominal
                    rank=[[pool.group_size]',[pool.pulse_sum_unit]',[pool.max_duty_unit]'];
                else
                    if entry.uses_periodic_fallback
                        rank=[[pool.priority_tier]',[pool.pose_score]',[pool.max_duty_unit]',[pool.pulse_sum_unit]'];
                    else
                        rank=[[pool.max_duty_unit]',[pool.pulse_sum_unit]'];
                    end
                end
                [~,order]=sortrows(rank); entry.preferred_idx=order(1);
                end
                group=pool(entry.preferred_idx).group; [ax,~]=ind2sub([6,2],ch);
                axis_usage(group,ax)=true; total_members=total_members+numel(group);
                if is_nominal, entry.nominal_group=group; end
            end
            bank{ch}=entry;
        end
        usage_count=sum(axis_usage,2); valid=any(counts(:)>0);
        status='optimal'; if ~valid, status='infeasible'; end
        diag=struct('status',status,'exitflag',1,'objective',total_members, ...
            'valid',valid,'complete_directions',all(counts(:)>0), ...
            'covered_thrusters',find(any(axis_usage,2))', ...
            'uncovered_thrusters',setdiff(healthy,find(any(axis_usage,2))'), ...
            'axis_assignment',axis_usage,'axis_reuse_count',usage_count, ...
            'missing_directions',find(counts==0),'nominal_axis_limit',inf, ...
            'minimum_required_max_axis_reuse',NaN, ...
            'require_all_thrusters',false,'enforce_axis_reuse_limit',false, ...
            'priority_tiers',zeros(6,2),'pose_scale',config.pose_scale, ...
            'periodic_model',config.periodic_model, ...
            'fault_affected_directions',false(6,2),'local_fault_replacement',false);
        for tier_ch=1:numel(bank)
            e=bank{tier_ch};
            if isfield(e,'fault_affected'), diag.fault_affected_directions(tier_ch)=e.fault_affected; end
            if isfield(e,'fixed_primary'), diag.local_fault_replacement=true; end
            if e.preferred_idx>0, diag.priority_tiers(tier_ch)=e.candidates(e.preferred_idx).priority_tier; end
        end
        if any(diag.priority_tiers(:)>=2)
            diag.status='best_found_verified_templates';
            diag.global_optimum_proven=false;
        else
            diag.global_optimum_proven=true;
        end
        if ~valid, diag.exitflag=-2; diag.global_optimum_proven=false; end
        for ch=1:numel(bank)
            entry=bank{ch}; entry.selection_diagnostics=diag; bank{ch}=entry;
        end
    end

    function [bank, usage_count] = Select_Complete_Table_Constrained_Legacy(bank, healthy, is_nominal)
        % x 为每个方向的候选选择，y(i,k) 为推力器 i 是否参与物理轴 k。
        counts=cellfun(@(e)numel(e.candidates),bank);
        channels=find(counts>0); nx=sum(counts(:)); ny=6*N;
        usage_count=zeros(N,1); selected=zeros(6,2); axis_usage=false(N,6);
        status='infeasible'; exitflag=-2; objective=NaN; minimum_reuse=NaN;
        if nx>0
            eq=sparse(numel(channels),nx+ny); link=sparse(ny,nx+ny);
            coverage=sparse(numel(healthy),nx+ny); cost=zeros(nx+ny,1);
            offsets=zeros(6,2); offset=0;
            for ci=1:numel(channels)
                ch=channels(ci); [ax,~]=ind2sub([6,2],ch); entry=bank{ch};
                ix=offset+(1:counts(ch)); offsets(ch)=offset; eq(ci,ix)=1;
                for gi=1:counts(ch)
                    members=entry.candidates(gi).group;
                    link((ax-1)*N+members,ix(gi))=1;
                    if is_nominal
                        cost(ix(gi))=numel(members);
                    else
                        % 故障不惩罚台数/复用；等资格时偏好较强的方向能力。
                        cost(ix(gi))=entry.candidates(gi).max_duty_unit;
                    end
                end
                offset=offset+counts(ch);
            end
            % 同一物理轴只有正负两个方向，故 sum(x含i)<=2*y 足够。
            link(:,nx+(1:ny))=-2*speye(ny);
            exact=-link; exact(:,nx+(1:ny))=speye(ny);
            for hi=1:numel(healthy)
                coverage(hi,nx+healthy(hi)+(0:5)*N)=-1;
            end
            A=[link;exact;coverage]; rhs=[zeros(2*ny,1);-ones(numel(healthy),1)];
            if is_nominal
                limits=sparse(N,nx+ny);
                for ax=1:6, limits(:,nx+(ax-1)*N+(1:N))=speye(N); end
                A=[A;limits]; rhs=[rhs;config.nominal_axis_limit*ones(N,1)];
            end
            try
                options=optimoptions('intlinprog','Display','off','MaxTime',config.selection_time_limit, ...
                    'RelativeGapTolerance',1e-6,'AbsoluteGapTolerance',1e-7, ...
                    'RootLPMaxIterations',3000,'LPMaxIterations',3000);
                if config.debug_selection, fprintf('MILP: %d variables, %d inequalities\n',nx+ny,size(A,1)); end
                [solution,objective,exitflag]=intlinprog(cost,1:(nx+ny),A,rhs,eq, ...
                    ones(numel(channels),1),zeros(nx+ny,1),ones(nx+ny,1),options);
                if config.debug_selection, fprintf('MILP returned: %d\n',exitflag); end
                if ~isempty(solution)
                    rounded=round(solution);
                    valid=all(abs(solution-rounded)<1e-5) && ...
                        all(A*rounded<=rhs+1e-7) && all(abs(eq*rounded-1)<1e-7);
                    if valid
                        status='feasible'; if exitflag==1, status='optimal'; end
                        for ci=1:numel(channels)
                            ch=channels(ci); [ax,~]=ind2sub([6,2],ch);
                            gi=find(rounded(offsets(ch)+(1:counts(ch)))>0,1);
                            selected(ch)=gi; members=bank{ch}.candidates(gi).group;
                            axis_usage(members,ax)=true;
                        end
                        usage_count=sum(axis_usage,2);
                    end
                elseif exitflag~=-2
                    status='undetermined';
                end
                if is_nominal && exitflag==-2
                    % 只做诊断，不放宽实际调用：证明全覆盖纯组所需的最小最大复用轴数。
                    relaxed=[A(1:end-N,:),sparse(size(A,1)-N,1); ...
                        limits,-ones(N,1)];
                    relaxedCost=[zeros(nx+ny,1);1];
                    [~,reuseObjective,reuseFlag]=intlinprog(relaxedCost,1:(nx+ny), ...
                        relaxed,[rhs(1:end-N);zeros(N,1)],[eq,sparse(size(eq,1),1)], ...
                        ones(numel(channels),1),zeros(nx+ny+1,1),[ones(nx+ny,1);6],options);
                    if reuseFlag==1, minimum_reuse=round(reuseObjective); end
                end
            catch selection_error
                status=['solver_error: ',selection_error.identifier];
            end
        end
        valid_table=any(strcmp(status,{'feasible','optimal'}));
        diag=struct('status',status,'exitflag',exitflag,'objective',objective, ...
            'valid',valid_table,'complete_directions',numel(channels)==12, ...
            'covered_thrusters',find(any(axis_usage,2))', ...
            'uncovered_thrusters',setdiff(healthy,find(any(axis_usage,2))'), ...
            'axis_assignment',axis_usage,'axis_reuse_count',usage_count, ...
            'missing_directions',find(counts==0),'nominal_axis_limit',config.nominal_axis_limit, ...
            'minimum_required_max_axis_reuse',minimum_reuse);
        for ch=1:numel(bank)
            entry=bank{ch}; entry.selection_diagnostics=diag;
            entry.preferred_idx=selected(ch);
            if valid_table && selected(ch)>0 && is_nominal
                entry.nominal_group=entry.candidates(selected(ch)).group;
            elseif ~valid_table
                % 保留候选用于诊断，但禁止退回第一候选绕过覆盖/复用约束。
                entry.rejected_candidates=entry.candidates;
                entry.candidates=repmat(candidate_template,0,1);
            end
            bank{ch}=entry;
        end
    end

    % 为无故障工况建立最简主份调用库并记录推力器复用次数。
    function [bank, usage_count] = Build_Nominal_Bank_Legacy()
        bank = Build_Raw_Bank([], false);
        usage_count = zeros(N, 1);

        % 候选数少的轴向优先选主份。每个轴向只在“最少台数候选”
        % 之间比较，先减少与已选主份的重叠，再比较总脉宽。
        channel_rows = repelem((1:6)', 2);
        channel_cols = repmat((1:2)', 6, 1);
        difficulty = inf(numel(channel_rows), 1);
        for channel_idx = 1:numel(channel_rows)
            entry = bank{channel_rows(channel_idx), channel_cols(channel_idx)};
            difficulty(channel_idx) = numel(entry.candidates);
        end
        [~, channel_order] = sort(difficulty, 'ascend');

        for order_idx = 1:numel(channel_rows)
            channel_idx = channel_order(order_idx);
            row_idx = channel_rows(channel_idx);
            direction_col = channel_cols(channel_idx);
            entry = bank{row_idx, direction_col};
            if isempty(entry.candidates)
                continue;
            end

            rank = zeros(numel(entry.candidates), 4);
            for candidate_idx = 1:numel(entry.candidates)
                group = entry.candidates(candidate_idx).group;
                trial_usage = usage_count;
                trial_usage(group) = trial_usage(group) + 1;
                rank(candidate_idx, :) = [sum(usage_count(group)), max(trial_usage), entry.candidates(candidate_idx).pulse_sum_unit, candidate_idx];
            end
            [~, order] = sortrows(rank, [1 2 3 4]);
            entry.preferred_idx = order(1);
            entry.nominal_group = entry.candidates(entry.preferred_idx).group;
            usage_count(entry.nominal_group) = usage_count(entry.nominal_group) + 1;
            bank{row_idx, direction_col} = entry;
        end
    end

    % 为给定故障集合建立健康备用调用库。
    function bank = Build_Fault_Bank_Legacy(faults, nominal, nominal_usage)
        bank = Build_Raw_Bank(faults, false);
        for bank_row = 1:6
            for direction_col = 1:2
                entry = bank{bank_row, direction_col};
                nominal_entry = nominal{bank_row, direction_col};
                if nominal_entry.preferred_idx > 0
                    entry.nominal_group = nominal_entry.candidates(nominal_entry.preferred_idx).group;
                end
                if isempty(entry.candidates)
                    bank{bank_row, direction_col} = entry;
                    continue;
                end

                % 故障未命中主份时保持原主份，避免无谓切换。
                if ~any(ismember(entry.nominal_group, faults))
                    same_idx = 0;
                    for candidate_idx = 1:numel(entry.candidates)
                        if isequal(sort(entry.candidates(candidate_idx).group), sort(entry.nominal_group))
                            same_idx = candidate_idx;
                            break;
                        end
                    end
                    if same_idx > 0
                        entry.preferred_idx = same_idx;
                        bank{bank_row, direction_col} = entry;
                        continue;
                    end
                end

                % 故障命中主份时，从健康最小组中优先选择较少占用其他
                % 标况轴向主份的组合，随后比较所需脉宽。
                rank = zeros(numel(entry.candidates), 4);
                for candidate_idx = 1:numel(entry.candidates)
                    group = entry.candidates(candidate_idx).group;
                    rank(candidate_idx, :) = [sum(nominal_usage(group)), max(nominal_usage(group)), entry.candidates(candidate_idx).pulse_sum_unit, candidate_idx];
                end
                [~, order] = sortrows(rank, [1 2 3 4]);
                entry.preferred_idx = order(1);
                bank{bank_row, direction_col} = entry;
            end
        end
    end

    % 搜索所有带符号轴向的瞬时纯控制组及同步周期备用。
    function bank = Build_Raw_Bank(blocked_thrusters, allow_periodic_fallback)
        healthy=setdiff(1:N,blocked_thrusters); bank=cell(6,2);
        for ax=1:6
            for dc=1:2
                bank{ax,dc}=Build_Axis_Entry(ax,2*dc-3,healthy,allow_periodic_fallback);
            end
        end
    end

    function entry=Build_Axis_Entry(row,direction,healthy,allow_fallback)
        candidates=Build_Candidate_Pool(row,direction,healthy,true,true);
        uses_impulse=false; uses_periodic=false;
        if isempty(candidates) && allow_fallback
            if config.three_tier
                candidates=Build_Periodic_Pool(row,direction,healthy);
                uses_periodic=~isempty(candidates);
            end
        end
        entry=struct('direction',direction,'candidates',candidates, ...
            'preferred_idx',double(~isempty(candidates)),'nominal_group',[], ...
            'uses_impulse_margin_fallback',uses_impulse,'uses_periodic_fallback',uses_periodic);
    end

    function bank = Build_Raw_Bank_Legacy(blocked_thrusters, allow_periodic_fallback)
        healthy = setdiff(1:N, blocked_thrusters);
        bank = cell(6, 2);
        for bank_row = 1:6
            for direction_col = 1:2
                direction = 2 * direction_col - 3;
                candidates = Build_Candidate_Pool(bank_row, direction, healthy, true, true);
                uses_impulse_margin_fallback = false; uses_periodic_fallback=false;
                if isempty(candidates) && allow_periodic_fallback
                    if config.three_tier
                        candidates=Build_Periodic_Pool(bank_row,direction,healthy);
                        uses_periodic_fallback=~isempty(candidates);
                    end
                end
                bank{bank_row, direction_col} = struct('direction', direction, 'candidates', candidates, ...
                    'preferred_idx', double(~isempty(candidates)), 'nominal_group', [], ...
                    'uses_impulse_margin_fallback', uses_impulse_margin_fallback, ...
                    'uses_periodic_fallback',uses_periodic_fallback);
            end
        end
    end

    function candidates=Build_Periodic_Pool(row_idx,direction,healthy)
        % 固定单位目标输出，枚举2/4/6台健康组。先验证非负线性可行性，
        % 再在其零空间内优化平方项；多起点局部优化不宣称全局最优或无解证明。
        candidates=repmat(candidate_template,0,1);
        normM=Matrix_sub./row_scale;
        target=zeros(6,1); target(row_idx)=direction;
        other=setdiff(1:6,row_idx);
        dynamics=blkdiag(eye(3)/config.mass,config.inertia\eye(3));
        lpOpts=optimoptions('linprog','Display','none');
        nlOpts=optimoptions('fmincon','Display','off','Algorithm','sqp', ...
            'MaxIterations',config.periodic_solver_iterations,'MaxFunctionEvaluations',3000, ...
            'ConstraintTolerance',1e-10,'OptimalityTolerance',1e-10,'StepTolerance',1e-12);
        for sz=2:2:min(config.max_periodic_group_size,numel(healthy))
            subsets=nchoosek(healthy,sz);
            for si=1:size(subsets,1)
                group=subsets(si,:); A=normM(:,group); base=pinv(A)*target;
                if norm(A*base-target,inf)>config.fit_tol, continue; end
                Z=null(A); eta=config.unit_duty_tol*10; ub=config.periodic_max_duty;
                seeds=[];
                if all(base>eta) && max(base)<=ub, seeds=base; end
                if ~isempty(Z)
                    % 最大化组内最小权重，避免把带零权重的奇数组冒充偶数组。
                    [interior,~,flag]=linprog([zeros(sz,1);-1], ...
                        [-eye(sz),ones(sz,1)],zeros(sz,1),[A,zeros(6,1)],target, ...
                        [eta*ones(sz,1);0],[ub*ones(sz,1);ub],lpOpts);
                    if flag==1 && interior(end)>eta, seeds(:,end+1)=interior(1:sz); end %#ok<AGROW>
                    [fuel,~,flag]=linprog(ones(sz,1),[],[],A,target,eta*ones(sz,1),ub*ones(sz,1),lpOpts);
                    if flag==1, seeds(:,end+1)=fuel; end %#ok<AGROW>
                end
                if isempty(seeds), continue; end
                physical=Matrix_sub(:,group); physical(row_idx,:)=0;
                L=(dynamics*physical)./config.pose_scale;
                linearIneq=[-Z;Z]; linearRhs=[base-eta;ub-base];
                proposals=seeds; local_runs=0;
                if ~isempty(Z)
                    % 零空间优化保持 Bq=target 精确，不让非线性求解破坏净冲量。
                    for seedIndex=1:min(size(seeds,2),config.periodic_solver_starts)
                        z0=Z'*(seeds(:,seedIndex)-base);
                        for kind=1:2
                            if kind==1, metric=A(other,:); else, metric=L; end
                            denom=max(1e-16,norm(metric,'fro')^2*max(1,max(seeds(:,seedIndex)))^4);
                            fun=@(z)sum((metric*((base+Z*z).^2)).^2)/denom;
                            try
                                z=fmincon(fun,z0,linearIneq,linearRhs,[],[],[],[],[],nlOpts);
                                proposals(:,end+1)=base+Z*z; local_runs=local_runs+1; %#ok<AGROW>
                            catch
                                % 保留线性已验证模板，记录局部优化未能提供额外候选。
                            end
                        end
                    end
                end
                verified=repmat(candidate_template,0,1);
                for pi=1:size(proposals,2)
                    q=proposals(:,pi);
                    if any(~isfinite(q)) || any(q<=config.unit_duty_tol) || ...
                            any(q>ub*(1+1e-8)) || norm(A*q-target,inf)>config.fit_tol, continue; end
                    square=norm(A(other,:)*((q/max(q)).^2),inf);
                    pose=-0.5*dynamics*physical*(q.^2);
                    candidate=candidate_template;
                    candidate.group=group; candidate.unit_duty=q; candidate.group_size=sz;
                    candidate.coupling_norm=norm(A(other,:)*q);
                    candidate.pulse_sum_unit=sum(q); candidate.max_duty_unit=max(q);
                    candidate.pair_count=sz/2;
                    [candidate.instantaneous_pure,candidate.instantaneous_mode_count]= ...
                        Is_Instantaneously_Pure_Group(group,q,row_idx,direction,normM);
                    candidate.priority_tier=3;
                    if square<=config.square_tol, candidate.priority_tier=2; end
                    candidate.square_residual=square; candidate.pose_coefficient=pose;
                    candidate.pose_score=sum((pose./config.pose_scale).^2);
                    candidate.optimization_status='unique_linear_template_verified';
                    if ~isempty(Z)
                        candidate.optimization_status=sprintf('best_found_local_%d_runs',local_runs);
                    end
                    verified(end+1,1)=candidate; %#ok<AGROW>
                end
                if ~isempty(verified)
                    rr=[[verified.priority_tier]',[verified.pose_score]',[verified.max_duty_unit]'];
                    [~,ii]=sortrows(rr);
                    % 同组保留不同的已验证比例，供实际幅值/最小脉宽筛选；不截掉可执行替代。
                    retained=[];
                    for vi=ii(:)'
                        qv=verified(vi).unit_duty;
                        duplicate=false;
                        for ri=retained
                            if norm(qv-verified(ri).unit_duty,inf)<=config.unit_duty_tol*max(1,max(qv))
                                duplicate=true; break;
                            end
                        end
                        if ~duplicate
                            candidates(end+1,1)=verified(vi); retained(end+1)=vi; %#ok<AGROW>
                        end
                    end
                end
            end
        end
        if ~isempty(candidates)
            rr=[[candidates.priority_tier]',[candidates.pose_score]',[candidates.max_duty_unit]',[candidates.pulse_sum_unit]'];
            [~,ii]=sortrows(rr); candidates=candidates(ii);
        end
    end

    % 枚举给定轴向的最简纯控制候选组。
    function candidates = Build_Candidate_Pool(row_idx, direction, healthy, require_even_group, require_instantaneous)
        normalized_matrix = bsxfun(@rdivide, Matrix_sub, row_scale);
        target = zeros(6, 1);
        target(row_idx) = direction;
        candidates = repmat(candidate_template, 0, 1);

        if require_even_group
            group_sizes = 2:2:min(config.max_strict_group_size, numel(healthy));
        else
            group_sizes = 1:min(config.max_periodic_group_size, numel(healthy));
        end

        for group_size = group_sizes
            % healthy 包含全部健康推力器；此处不按模块限制组合，因此会
            % 同时搜索同模块、对角线、跨模块及故障后的备用调用组。
            combinations = nchoosek(healthy, group_size);
            size_candidates = repmat(candidate_template, 0, 1);
            for combination_idx = 1:size(combinations, 1)
                group = combinations(combination_idx, :);
                A = normalized_matrix(:, group);
                other_rows = setdiff(1:6, row_idx);
                equal_wrench = sum(A, 2);
                equal_scale = direction * equal_wrench(row_idx);
                if require_instantaneous && ~isempty(config.strict_group_contract)
                    contract = config.strict_group_contract;
                    physical = sum(Matrix_sub(:,group),2)./contract.row_reference(:);
                    if direction*physical(row_idx) >= contract.min_axis_capacity-contract.pure_tolerance && ...
                            max(abs(physical(other_rows))) <= contract.pure_tolerance && equal_scale > 0
                        candidate = candidate_template;
                        candidate.group = group;
                        candidate.unit_duty = ones(group_size,1)/equal_scale;
                        candidate.group_size = group_size;
                        candidate.coupling_norm = norm(physical(other_rows));
                        candidate.pulse_sum_unit = sum(candidate.unit_duty);
                        candidate.max_duty_unit = max(candidate.unit_duty);
                        candidate.instantaneous_pure = true;
                        candidate.instantaneous_mode_count = 1;
                        candidate.pair_count = group_size/2;
                        candidate.is_impulse_margin_fallback = false;
                        size_candidates(end+1,1) = candidate; %#ok<AGROW>
                    end
                    continue;
                end
                % 共同起喷的第一阶段全部成员均喷气，必须已是正向纯控制。
                % 用必要条件预筛，避免对不可能瞬时纯的组反复求伪逆。
                if require_instantaneous && (equal_scale<=config.fit_tol || ...
                        norm(equal_wrench(other_rows))>config.fit_tol)
                    continue;
                end
                duty_options = zeros(group_size, 0);
                if equal_scale > config.fit_tol && norm(equal_wrench(other_rows)) <= config.fit_tol
                    % 对所有成员施加相同脉宽时，整个喷气阶段始终为纯控制。
                    duty_options(:, end + 1) = ones(group_size, 1) / equal_scale; %#ok<AGROW>
                end
                pinv_duty = pinv(A) * target;
                pinv_actual = A * pinv_duty;
                if all(isfinite(pinv_duty)) && all(pinv_duty > config.unit_duty_tol) && norm(pinv_actual - target) <= config.fit_tol
                    if isempty(duty_options) || norm(pinv_duty - duty_options(:, 1)) > config.unit_duty_tol
                        duty_options(:, end + 1) = pinv_duty; %#ok<AGROW>
                    end
                end
                for duty_index = 1:size(duty_options, 2)
                    unit_duty = duty_options(:, duty_index);
                    actual = A * unit_duty;
                    candidate = candidate_template;
                    candidate.group = group;
                    candidate.unit_duty = unit_duty;
                    candidate.group_size = group_size;
                    candidate.coupling_norm = norm(actual(other_rows));
                    candidate.pulse_sum_unit = sum(unit_duty);
                    candidate.max_duty_unit = max(unit_duty);
                    [candidate.instantaneous_pure, candidate.instantaneous_mode_count] = Is_Instantaneously_Pure_Group(group, unit_duty, row_idx, direction, normalized_matrix);
                    candidate.pair_count = floor(group_size / 2);
                    candidate.is_impulse_margin_fallback = false;
                    size_candidates(end + 1, 1) = candidate; %#ok<AGROW>
                end
            end

            if require_instantaneous
                instantaneous_mask = [size_candidates.instantaneous_pure];
                if any(instantaneous_mask)
                    candidates = [candidates; size_candidates(instantaneous_mask)];
                    % 原最小台数提前退出保留为注释：break;
                end
            else
                candidates = [candidates; size_candidates]; %#ok<AGROW>
            end
        end

        if isempty(candidates)
            return;
        end
        if require_instantaneous
            rank = [[candidates.coupling_norm]', [candidates.pulse_sum_unit]', [candidates.max_duty_unit]'];
            [~, order] = sortrows(rank, [1 2 3]);
        else
            % 旧非瞬时候选排序保留作参考，当前周期备用使用专门的位姿优化。
            rank = [[candidates.group_size]', [candidates.pulse_sum_unit]', [candidates.max_duty_unit]'];
            [~, order] = sortrows(rank, [1 2 3]);
        end
        candidates = candidates(order);
        if require_instantaneous
            candidate_limit = config.candidate_limit;
        else
            candidate_limit = config.periodic_candidate_limit;
        end
        candidates = candidates(1:min(numel(candidates), candidate_limit));
    end

    % 检查共同起喷、逐台关断的每个阶段是否仍保持纯目标轴向。
    function [is_pure, mode_count] = Is_Instantaneously_Pure_Group(group, unit_duty, row_idx, direction, normalized_matrix)
        % 同一起点喷气时，脉宽较短的成员会先关断。逐一检查每个
        % 关断阶段仍处于开启状态的集合，只有每个集合均为偶数台且
        % 仅产生目标轴向时，才称该调用组为瞬时纯控制组。
        is_pure = true;
        mode_count = 0;
        positive = unit_duty > config.unit_duty_tol;
        levels = unique(unit_duty(positive));
        other_rows = setdiff(1:6, row_idx);
        for level_idx = 1:numel(levels)
            active = unit_duty >= levels(level_idx) - config.unit_duty_tol;
            active_group = group(active);
            if config.even_group_only && mod(numel(active_group), 2) ~= 0
                is_pure = false;
                return;
            end
            instantaneous_wrench = sum(normalized_matrix(:, active_group), 2);
            if direction * instantaneous_wrench(row_idx) <= config.instantaneous_tol || norm(instantaneous_wrench(other_rows)) > config.instantaneous_tol
                is_pure = false;
                return;
            end
            mode_count = mode_count + 1;
        end
    end

    % 按主份及同步三层备用的优先级选择一个轴向调用组。
    function [u_axis, strategy] = Select_Axis_Strategy(row_idx, cmd, bank, nominal)
        u_axis = zeros(N, 1);
        strategy = strategy_template;
        strategy.row_idx = row_idx;
        strategy.command = cmd;
        direction_col = Direction_Column(sign(cmd));
        entry = bank{row_idx, direction_col};
        nominal_entry = nominal{row_idx, direction_col};

        if nominal_entry.preferred_idx > 0
            nominal_group = nominal_entry.candidates(nominal_entry.preferred_idx).group;
        else
            nominal_group = [];
        end
        strategy.nominal_thrusters = nominal_group;
        strategy.blocked_thrusters = faulty_thrusters;
        strategy.structurally_reconfigurable = ~isempty(entry.candidates);
        if isempty(entry.candidates)
            strategy.status = 'unreconfigurable_fault';
            if config.three_tier && ~isempty(faulty_thrusters) && nominal_entry.preferred_idx==0
                strategy.status='no_nominal_primary';
            elseif isfield(entry,'selection_diagnostics') && ~entry.selection_diagnostics.valid
                strategy.status='table_selection_infeasible';
                if ~strcmp(entry.selection_diagnostics.status,'infeasible')
                    strategy.status='table_selection_undetermined';
                end
            end
            return;
        end

        order = 1:numel(entry.candidates);
        if entry.preferred_idx > 0
            order = [entry.preferred_idx, setdiff(order, entry.preferred_idx, 'stable')];
        end

        command_scale = abs(cmd) / row_scale(row_idx);

        % 候选已经按“标况主份/故障备份”的优先级排好。此处故意不做
        % 0~1 限幅：限幅应在六轴叠加后统一进行，才能保留组内比例。
        if entry.uses_periodic_fallback
            selected_idx=0;
            % 同层按离线位姿评分排序，只切换到当前幅值能满足最小脉宽的模板。
            for trial_idx=1:numel(entry.candidates)
                trial=command_scale*entry.candidates(trial_idx).unit_duty;
                trial_scale=min(1,1/max(trial));
                if min(trial*trial_scale)>=min_duty-config.duty_tol
                    selected_idx=trial_idx; break;
                end
            end
            if selected_idx==0
                strategy.status='below_minimum_pulse'; return;
            end
        else
            selected_idx = order(1);
        end
        selected = entry.candidates(selected_idx);
        selected_duty = command_scale * selected.unit_duty;
        u_axis(selected.group) = selected_duty;
        actual = Matrix_sub * u_axis;
        other_rows = setdiff(1:6, row_idx);
        fault_hits_primary = any(ismember(nominal_group, faulty_thrusters));
        if entry.uses_periodic_fallback
            if selected.priority_tier==2
                selected_status='fault_periodic_zero_moment';
            else
                selected_status='fault_periodic_min_pose';
            end
        elseif fault_hits_primary
            if selected.instantaneous_pure
                selected_status = 'fault_paired_backup_group';
            else
                selected_status = 'fault_even_average_backup';
            end
        elseif isequal(sort(selected.group), sort(nominal_group))
            if selected.instantaneous_pure
                selected_status = 'nominal_paired_instantaneous_group';
            else
                selected_status = 'nominal_even_average_group';
            end
        else
            if selected.instantaneous_pure
                selected_status = 'command_paired_backup_group';
            else
                selected_status = 'command_even_average_backup';
            end
        end
        strategy.thrusters = selected.group;
        strategy.duty = selected_duty;
        strategy.applied_duty = selected_duty;
        strategy.active_count = numel(selected.group);
        strategy.coupling_norm = norm(actual(other_rows) ./ row_scale(other_rows));
        strategy.desired_residual = abs(actual(row_idx) - cmd) / (abs(cmd) + 1e-12);
        strategy.max_duty = max(selected_duty);
        strategy.pulse_sum = sum(selected_duty);
        strategy.pair_count = selected.pair_count;
        strategy.instantaneous_pure = selected.instantaneous_pure;
        strategy.instantaneous_mode_count = selected.instantaneous_mode_count;
        strategy.is_impulse_margin_fallback = false;
        strategy.impulse_margin = struct();
        strategy.retired_primary_thrusters = [];
        if fault_hits_primary
            % 故障时不允许主份内未故障的成员以残缺组方式续喷。当前
            % 主份整组退役；若健康成员在备用组中再次出现，它属于新组，
            % 而非故障组的残余部分。
            strategy.retired_primary_thrusters = nominal_group;
        end
        strategy.reconfigured = ~isequal(sort(selected.group), sort(nominal_group));
        strategy.priority_tier=selected.priority_tier;
        strategy.square_residual=selected.square_residual;
        strategy.pose_coefficient=selected.pose_coefficient;
        strategy.predicted_pose_error=(params.T*command_scale)^2*selected.pose_coefficient;
        strategy.pose_score=selected.pose_score;
        strategy.optimization_status=selected.optimization_status;
        strategy.status = selected_status;
    end

    % 按姿控优先原则对轨控组和姿控组实施整组同比例容量缩放。
    function [u_F_raw, u_T_raw, u_F_used, u_T_used, orbit_axis, attitude_axis, strategies, scaling] = Decoupled_Group_Scaling(orbit_axis, attitude_axis, strategies, duty_min)
        % 本函数是调用策略的执行层。它不修改任意一个组内部的相对
        % 脉宽，只会删除整组，或将同一控制类别的全部组乘以同一个
        % 标量。因此纯轨控组仍只产生力，纯姿控组仍只产生力矩。
        [attitude_axis, strategies, lambda_T, attitude_reason] = Fit_Group_Family(attitude_axis, strategies, 2, ones(N, 1), duty_min);
        u_T_raw = sum(attitude_axis, 2);
        u_T_used = lambda_T * u_T_raw;

        if lambda_T < 1 - config.duty_tol
            % 姿控需求本身已超出一个周期的可执行范围。按照姿控硬优先，
            % 本周期停掉全部轨控组；姿控仍保持原三轴方向的同比例缩放。
            orbit_axis(:) = 0;
            for axis = 1:3
                strategy = strategies{1, axis};
                if isempty(strategy) || isempty(strategy.duty)
                    continue;
                end
                strategy.applied_duty = zeros(size(strategy.duty));
                strategy.applied_scale = 0;
                strategy.status = 'attitude_priority_suppressed';
                strategies{1, axis} = strategy;
            end
            lambda_F = 0;
            force_reason = 'attitude_capacity_priority';
        else
            remaining_duty = max(0, 1 - u_T_used);
            [orbit_axis, strategies, lambda_F, force_reason] = Fit_Group_Family(orbit_axis, strategies, 1, remaining_duty, duty_min);
        end
        u_F_raw = sum(orbit_axis, 2);
        u_F_used = lambda_F * u_F_raw;

        scaling = struct('attitude_scale', lambda_T, 'force_scale', lambda_F, 'attitude_reason', attitude_reason, 'force_reason', force_reason);
    end

    % 在不破坏各调用组内部比例的条件下拟合一类控制组的可用脉宽。
    function [axis_duty, strategies, scale, reason] = Fit_Group_Family(axis_duty, strategies, control_type, available_duty, duty_min)
        % 求所有该类控制组共享的最大倍率
        %
        %   scale = min(1, min_i available_duty(i)/sum_j(u_j(i))).
        %
        % 因为每个组与每个轴都使用同一 scale，六维配平方程在缩放前后
        % 同时成立。若缩放后某组任一成员低于最小脉宽，则丢弃整组，再
        % 重新求倍率，直至稳定。
        reason = 'full_command';
        for iteration = 1:(size(axis_duty, 2) + 1)
            raw_duty = sum(axis_duty, 2);
            scale = Capacity_Scale(raw_duty, available_duty);
            [axis_duty, strategies, group_removed] = Drop_Undersized_Groups(axis_duty, strategies, control_type, scale, duty_min);
            if ~group_removed
                break;
            end
            reason = 'minimum_pulse_group_removed';
        end
        raw_duty = sum(axis_duty, 2);
        scale = Capacity_Scale(raw_duty, available_duty);
        if scale < 1 - config.duty_tol
            reason = 'hardware_capacity_scaled';
        end
        for axis = 1:3
            strategy = strategies{control_type, axis};
            if isempty(strategy) || isempty(strategy.duty) || strcmp(strategy.status, 'below_minimum_pulse') || strcmp(strategy.status, 'attitude_priority_suppressed')
                continue;
            end
            strategy.applied_scale = scale;
            strategy.applied_duty = scale * strategy.duty;
            strategies{control_type, axis} = strategy;
        end
    end

    % 计算一类调用组可共同使用的最大占空比倍率。
    function scale = Capacity_Scale(raw_duty, available_duty)
        active = raw_duty > config.duty_tol;
        if ~any(active)
            scale = 1;
            return;
        end
        scale = min(1, min(available_duty(active) ./ raw_duty(active)));
        scale = max(0, scale);
    end

    % 删除缩放后任一成员低于最小脉宽的完整调用组。
    function [axis_duty, strategies, removed] = Drop_Undersized_Groups(axis_duty, strategies, control_type, scale, duty_min)
        removed = false;
        if duty_min <= config.duty_tol
            return;
        end
        for axis = 1:size(axis_duty, 2)
            group_duty = axis_duty(:, axis);
            active = group_duty > config.duty_tol;
            if ~any(active) || all(scale * group_duty(active) >= duty_min - config.duty_tol)
                continue;
            end

            % 最小脉宽不能通过提高组内某台的脉宽来满足；那会在这一
            % 周期额外引入力/力矩。整组跳过仍保持已执行控制的纯轴向性。
            axis_duty(:, axis) = 0;
            strategy = strategies{control_type, axis};
            strategy.applied_duty = zeros(size(strategy.duty));
            strategy.applied_scale = 0;
            strategy.status = 'below_minimum_pulse';
            strategies{control_type, axis} = strategy;
            removed = true;
        end
    end

    % 将同步调用组安排为同组同步、同台不重叠的实际喷气时段。
    function [schedule_out, force_axis, attitude_axis, scheduler_out] = Build_Synchronous_Schedule(force_axis, attitude_axis)
        intervals = cell(N, 1);
        force_intervals = cell(N, 1);
        attitude_intervals = cell(N, 1);
        axis_intervals = cell(N, 1);
        available_time = zeros(N, 1);
        for schedule_type = 2:-1:1
            for control_axis = 1:3
                if schedule_type == 1
                    axis_pulse = force_axis(:, control_axis);
                    axis_code = control_axis;
                else
                    axis_pulse = attitude_axis(:, control_axis);
                    axis_code = control_axis + 3;
                end
                members = find(axis_pulse > config.duty_tol * params.T);
                if isempty(members)
                    continue;
                end
                start_time = max(available_time(members));
                for member_idx = members(:)'
                    interval = [start_time, start_time + axis_pulse(member_idx)];
                    if schedule_type == 1
                        force_intervals{member_idx}(end + 1, :) = interval;
                    else
                        attitude_intervals{member_idx}(end + 1, :) = interval;
                    end
                    axis_intervals{member_idx}(end + 1, :) = [interval, axis_code];
                    available_time(member_idx) = interval(2);
                end
            end
        end
        time_scale = min(1, params.T / max(params.T, max(available_time)));
        if time_scale < 1
            force_axis = time_scale * force_axis;
            attitude_axis = time_scale * attitude_axis;
            for member_idx = 1:N
                force_intervals{member_idx} = time_scale * force_intervals{member_idx};
                attitude_intervals{member_idx} = time_scale * attitude_intervals{member_idx};
                if ~isempty(axis_intervals{member_idx})
                    axis_intervals{member_idx}(:, 1:2) = time_scale * axis_intervals{member_idx}(:, 1:2);
                end
            end
        end
        if config.three_tier && min_duty>config.duty_tol
            removed=false;
            for ax=1:3
                f=force_axis(:,ax); active=f>config.duty_tol*params.T;
                if any(active) && any(f(active)<min_duty*params.T-config.duty_tol*params.T)
                    force_axis(:,ax)=0; removed=true;
                end
                a=attitude_axis(:,ax); active=a>config.duty_tol*params.T;
                if any(active) && any(a(active)<min_duty*params.T-config.duty_tol*params.T)
                    attitude_axis(:,ax)=0; removed=true;
                end
            end
            if removed
                [schedule_out,force_axis,attitude_axis,scheduler_out]=Build_Synchronous_Schedule(force_axis,attitude_axis);
                scheduler_out.time_scale=time_scale*scheduler_out.time_scale;
                scheduler_out.status='whole_groups_removed_after_schedule_scaling';
                return;
            end
        end
        for member_idx = 1:N
            intervals{member_idx} = [attitude_intervals{member_idx}; force_intervals{member_idx}];
        end
        schedule_out = struct('enabled', true, 'intervals', {intervals}, 'force_intervals', {force_intervals}, 'attitude_intervals', {attitude_intervals}, 'total_pulse', sum(force_axis + attitude_axis, 2), 'force_pulse', sum(force_axis, 2), 'attitude_pulse', sum(attitude_axis, 2), 'job_starts', [], 'axis_intervals', {axis_intervals});
        scheduler_out = struct('peak_orbit_torque', NaN, 'peak_attitude_force', NaN, 'peak_torque_limit', NaN, 'peak_force_limit', NaN, 'peak_constraint_met', true, 'suppressed_force_axes', [], 'force_axis_pulse', force_axis, 'attitude_axis_pulse', attitude_axis, 'time_scale', time_scale, 'status', 'simple_group_schedule');
    end

    function [members,ratio]=Axiswise_Pseudoinverse_Rule(row,direction,healthy)
        % 单一分配规则供执行、补偿能力及调用成员查询复用。
        members=healthy(direction*Matrix_sub(row,healthy)>1e-3);
        efficiency=abs(Matrix_sub(row,members))';
        ratio=zeros(numel(members),1);
        if ~isempty(members), ratio=efficiency/sum(efficiency.^2); end
    end

    function reserveInfo=Async_Idle_Axis_Reserve()
        % 连续占空比补偿，不涉及最小脉宽/未来调度。固定已有任务，
        % 逐台补偿 u_i(c)=min(c*r_i,free_i)，忙碌成员截为零。
        % 枚举全部截取断点，精确检查各线性段上其余五维是否为零。
        % 这是单轴新增指令能力，不是任意多轴补偿可达域。
        free=params.idle_duty_limit(:);
        validateattributes(free,{'numeric'},{'size',[N,1],'>=',0,'<=',1,'finite'});
        healthy=setdiff(1:N,faulty_thrusters); free(faulty_thrusters)=0;
        scales=max(abs(Matrix_sub),[],2); scales(scales<1e-12)=1;
        A=Matrix_sub./scales; capacity=zeros(6,2);
        for ax=1:6
            other=setdiff(1:6,ax);
            for dc=1:2
                sg=2*dc-3;
                [members,r]=Axiswise_Pseudoinverse_Rule(ax,sg,healthy);
                if isempty(members), continue; end
                breaks=unique([0;free(members)./r]);
                for segment=1:numel(breaks)
                    left=breaks(segment); right=left;
                    if segment<numel(breaks), right=breaks(segment+1); end
                    mid=(left+right)/2; saturated=mid*r>=free(members);
                    slope=r; slope(saturated)=0;
                    offset=zeros(size(r)); offset(saturated)=free(members(saturated));
                    v=A(other,members)*slope; b=A(other,members)*offset;
                    candidates=[left;right];
                    if norm(v)>1e-14
                        candidates(end+1)=-dot(v,b)/dot(v,v);
                    end
                    for candidateValue=candidates(:)'
                        if candidateValue<left-1e-10 || candidateValue>right+1e-10, continue; end
                        clampedValue=max(left,min(right,candidateValue)); u=min(clampedValue*r,free(members));
                        if norm(A(other,members)*u,inf)<=1e-8
                            capacity(ax,dc)=max(capacity(ax,dc),sg*Matrix_sub(ax,members)*u);
                        end
                    end
                end
            end
        end
        reserveInfo=struct('axis_capacity',capacity, ...
            'reserve_definition','idle_single_axis_pseudoinverse_direct_cut_continuous', ...
            'includes_timing_limits',false,'includes_multi_axis_compensation',false);
    end

    function [output_pulse,result_info]=Asynchronous_Reuse()
        validateattributes(params.T,{'numeric'},{'scalar','positive','finite'});
        validateattributes(params.t_min,{'numeric'},{'scalar','nonnegative','finite'});
        cp=params; cp.alloc_mode='synchronous_time_division'; cp.allocation_strategy='primary_backup';
        cp.disable_synchronous_tiers=true; cp.continuous_capability_only=true;
        [~,nominal]=Thruster_invocation(zeros(3,1),zeros(3,1),Matrix_sub,[],cp);
        force_raw=zeros(N,3); attitude_raw=zeros(N,3); strategies=cell(2,3);
        healthy=setdiff(1:N,faulty_thrusters); fault_mode=~isempty(faulty_thrusters);
        for family=1:2
            for ax=1:3
                row=ax+3*(family-1); cmd=command(row); q=zeros(N,1); members=[];
                old=nominal.groups(arrayfun(@(g)g.axis==row && g.direction==sign(cmd),nominal.groups));
                old_members=[]; if ~isempty(old), old_members=old(1).thrusters; end
                status='empty';
                if abs(cmd)>=1e-6
                    if fault_mode
                        % 历史单轴同向效率伪逆，不做六维耦合配平。
                        [members,ratio]=Axiswise_Pseudoinverse_Rule(row,sign(cmd),healthy);
                        q(members)=abs(cmd)*ratio;
                        status='fault_axiswise_pseudoinverse';
                    elseif ~isempty(old)
                        members=old(1).thrusters;
                        q(members)=abs(cmd)*old(1).ratio/abs(old(1).endpoint(row));
                        status='nominal_paired_instantaneous_group';
                    else
                        status='no_nominal_primary';
                    end
                end
                if family==1, force_raw(:,ax)=params.T*q; else, attitude_raw(:,ax)=params.T*q; end
                strategies{family,ax}=struct('row_idx',row,'command',cmd,'thrusters',members, ...
                    'nominal_thrusters',old_members,'blocked_thrusters',faulty_thrusters, ...
                    'duty',q(members),'applied_duty',zeros(numel(members),1), ...
                    'instantaneous_pure',false,'is_impulse_margin_fallback',false, ...
                    'status',status,'reconfigured',fault_mode,'structurally_reconfigurable',~isempty(members));
            end
        end
        force_axis=force_raw; attitude_axis=attitude_raw;
        % 历史死区按每台的控制类别总脉宽检查；相邻轴段是同一次连续开阀。
        force_axis(sum(force_axis,2)<params.t_min,:)=0;
        attitude_axis(sum(attitude_axis,2)<params.t_min,:)=0;
        for member=1:N
            remaining=params.T;
            for family=2:-1:1
                for ax=1:3
                    if family==2, requested=attitude_axis(member,ax); else, requested=force_axis(member,ax); end
                    applied=min(max(0,requested),remaining);
                    if family==2, attitude_axis(member,ax)=applied; else, force_axis(member,ax)=applied; end
                    remaining=max(0,remaining-applied);
                end
            end
            if sum(force_axis(member,:)+attitude_axis(member,:))<params.t_min
                force_axis(member,:)=0; attitude_axis(member,:)=0;
            end
        end
        [schedule,scheduler]=Build_Asynchronous_Schedule(force_axis,attitude_axis);
        force_pulse=sum(force_axis,2); attitude_pulse=sum(attitude_axis,2);
        output_pulse=force_pulse+attitude_pulse;
        for family=1:2
            for ax=1:3
                st=strategies{family,ax};
                if family==1, actual_axis=force_axis(:,ax); raw_axis=force_raw(:,ax); else, actual_axis=attitude_axis(:,ax); raw_axis=attitude_raw(:,ax); end
                st.applied_duty=actual_axis(st.thrusters)/params.T;
                if any(abs(actual_axis-raw_axis)>1e-9), st.status='async_direct_clipped'; end
                strategies{family,ax}=st;
            end
        end
        result_info=struct('mode','asynchronous_time_division','reuse_strategy','asynchronous_time_division', ...
            'allocation_strategy','primary_backup','solver','nominal_primary_fault_axiswise_pseudoinverse_direct_cut', ...
            'fault_policy','all_axes_axiswise_pseudoinverse','three_tier_enabled',false, ...
            'strict_paired_mode',false,'uses_impulse_margin_fallback',false,'uses_periodic_fallback',false, ...
            'nominal_reuse_count',nominal.table_selection.axis_reuse_count, ...
            'nominal_selection',nominal.table_selection,'table_selection',[], ...
            'structurally_reconfigurable',false,'strictly_reconfigurable',false, ...
            'reconfigurability_status','actual_schedule_not_certified', ...
            'Prop_F',sum(force_raw,2),'Prop_T',sum(attitude_raw,2), ...
            'Prop_F_used',force_pulse,'Prop_T_used',attitude_pulse, ...
            'Prop_F_axis',force_axis,'Prop_T_axis',attitude_axis, ...
            'Prop_F_axis_raw',force_raw,'Prop_T_axis_raw',attitude_raw,'Prop_6D',zeros(N,1), ...
            'Prop_Final',output_pulse,'schedule',schedule,'scheduler',scheduler, ...
            'axis_strategy',{strategies},'impulse_margin_unavailable_axes',[], ...
            'force_scale',NaN,'attitude_scale',NaN,'force_scale_reason','direct_cut_no_ratio', ...
            'attitude_scale_reason','attitude_first_direct_cut','reuse_scale',NaN(N,1), ...
            'orbit_keep_ratio',NaN,'att_keep_ratio',NaN,'max_raw_pulse',max(sum(force_raw+attitude_raw,2)), ...
            'attitude_window',NaN,'position_window',NaN, ...
            'orbit_wrench_raw',Matrix_sub*sum(force_raw,2)/params.T, ...
            'attitude_wrench_raw',Matrix_sub*sum(attitude_raw,2)/params.T, ...
            'orbit_wrench',Matrix_sub*force_pulse/params.T,'attitude_wrench',Matrix_sub*attitude_pulse/params.T, ...
            'duty',output_pulse/params.T,'command',command,'actual',Matrix_sub*output_pulse/params.T);
        if ~fault_mode, result_info.table_selection=nominal.table_selection; end
        result_info.residual=command-result_info.actual;
        result_info.orbit_cross_torque=norm(result_info.orbit_wrench(4:6));
        result_info.attitude_cross_force=norm(result_info.attitude_wrench(1:3));
        result_info.period_average_decoupled=result_info.orbit_cross_torque<=1e-8 && result_info.attitude_cross_force<=1e-8;
    end

    % 执行任务书定义的逐台姿控优先异步分时复用。
    % 原比例分摊版本保留供对照，当前异步入口不调用。
    function [output_pulse, result_info] = Asynchronous_Reuse_Ratio_Legacy()
        synchronous_params = params;
        synchronous_params.alloc_mode = 'synchronous_time_division';
        synchronous_params.allocation_strategy = 'primary_backup';
        synchronous_params.disable_synchronous_tiers=true; % 异步保持原规则，避免继承同步新增备用层。
        [~, force_info] = Thruster_invocation(v_cmd1, zeros(3, 1), Matrix_sub, faulty_thrusters, synchronous_params);
        [~, attitude_info] = Thruster_invocation(zeros(3, 1), v_cmd2, Matrix_sub, faulty_thrusters, synchronous_params);
        requested_force_axis = max(0, force_info.Prop_F_axis);
        requested_attitude_axis = max(0, attitude_info.Prop_T_axis);
        requested_force = sum(requested_force_axis, 2);
        requested_attitude = sum(requested_attitude_axis, 2);
        attitude_pulse = min(requested_attitude, params.T);
        force_pulse = min(requested_force, max(0, params.T - attitude_pulse));
        attitude_ratio = zeros(N, 1);
        force_ratio = zeros(N, 1);
        active_attitude = requested_attitude > 1e-12;
        active_force = requested_force > 1e-12;
        attitude_ratio(active_attitude) = attitude_pulse(active_attitude) ./ requested_attitude(active_attitude);
        force_ratio(active_force) = force_pulse(active_force) ./ requested_force(active_force);
        attitude_axis = requested_attitude_axis .* attitude_ratio;
        force_axis = requested_force_axis .* force_ratio;
        [schedule_out, scheduler_out] = Build_Asynchronous_Schedule(force_axis, attitude_axis);
        output_pulse = attitude_pulse + force_pulse;
        result_info = force_info;
        result_info.mode = 'asynchronous_time_division';
        result_info.reuse_strategy = 'asynchronous_time_division';
        result_info.allocation_strategy = 'primary_backup';
        result_info.solver = 'primary_backup_then_taskbook_per_thruster_clipping';
        result_info.strict_paired_mode = force_info.strict_paired_mode && attitude_info.strict_paired_mode;
        result_info.uses_impulse_margin_fallback = force_info.uses_impulse_margin_fallback || attitude_info.uses_impulse_margin_fallback;
        result_info.nominal_reuse_count = max(force_info.nominal_reuse_count, attitude_info.nominal_reuse_count);
        result_info.structurally_reconfigurable = force_info.structurally_reconfigurable && attitude_info.structurally_reconfigurable;
        result_info.strictly_reconfigurable = force_info.strictly_reconfigurable && attitude_info.strictly_reconfigurable;
        result_info.Prop_F = requested_force;
        result_info.Prop_T = requested_attitude;
        result_info.Prop_F_used = force_pulse;
        result_info.Prop_T_used = attitude_pulse;
        result_info.Prop_F_axis = force_axis;
        result_info.Prop_T_axis = attitude_axis;
        result_info.Prop_F_axis_raw = requested_force_axis;
        result_info.Prop_T_axis_raw = requested_attitude_axis;
        result_info.Prop_6D = zeros(N, 1);
        result_info.Prop_Final = output_pulse;
        result_info.schedule = schedule_out;
        result_info.scheduler = scheduler_out;
        result_info.scheduler_force_axis_suppressed = [];
        result_info.axis_strategy(2, :) = attitude_info.axis_strategy(2, :);
        result_info.impulse_margin_unavailable_axes = unique([force_info.impulse_margin_unavailable_axes(:); attitude_info.impulse_margin_unavailable_axes(:)]);
        result_info.force_scale = sum(force_pulse) / (sum(requested_force) + eps);
        result_info.attitude_scale = sum(attitude_pulse) / (sum(requested_attitude) + eps);
        result_info.force_scale_reason = 'taskbook_per_thruster_remaining_time';
        result_info.attitude_scale_reason = 'attitude_priority';
        result_info.orbit_wrench_raw = Matrix_sub * (requested_force / params.T);
        result_info.attitude_wrench_raw = Matrix_sub * (requested_attitude / params.T);
        result_info.orbit_wrench = Matrix_sub * (force_pulse / params.T);
        result_info.attitude_wrench = Matrix_sub * (attitude_pulse / params.T);
        result_info.orbit_cross_torque = norm(result_info.orbit_wrench(4:6));
        result_info.attitude_cross_force = norm(result_info.attitude_wrench(1:3));
        result_info.period_average_decoupled = result_info.orbit_cross_torque <= 1e-8 && result_info.attitude_cross_force <= 1e-8;
        result_info.duty = output_pulse / params.T;
        result_info.command = command;
        result_info.actual = Matrix_sub * result_info.duty;
        result_info.residual = command - result_info.actual;
        result_info.reuse_scale = ones(N, 1);
        result_info.reuse_scale(active_force) = force_ratio(active_force);
        result_info.orbit_keep_ratio = result_info.force_scale;
        result_info.att_keep_ratio = result_info.attitude_scale;
        result_info.max_raw_pulse = max(requested_force + requested_attitude);
    end

    % 按每台推力器的“姿控后轨控”顺序生成异步脉冲时序。
    function [schedule_out, scheduler_out] = Build_Asynchronous_Schedule(force_axis, attitude_axis)
        intervals = cell(N, 1);
        force_intervals = cell(N, 1);
        attitude_intervals = cell(N, 1);
        axis_intervals = cell(N, 1);
        for member_idx = 1:N
            start_time = 0;
            for async_type = 2:-1:1
                for control_axis = 1:3
                    if async_type == 1
                        pulse = force_axis(member_idx, control_axis);
                        axis_code = control_axis;
                    else
                        pulse = attitude_axis(member_idx, control_axis);
                        axis_code = control_axis + 3;
                    end
                    if pulse <= 1e-12
                        continue;
                    end
                    interval = [start_time, start_time + pulse];
                    if async_type == 1
                        force_intervals{member_idx}(end + 1, :) = interval;
                    else
                        attitude_intervals{member_idx}(end + 1, :) = interval;
                    end
                    axis_intervals{member_idx}(end + 1, :) = [interval, axis_code];
                    start_time = interval(2);
                end
            end
            intervals{member_idx} = [attitude_intervals{member_idx}; force_intervals{member_idx}];
        end
        schedule_out = struct('enabled', true, 'intervals', {intervals}, 'force_intervals', {force_intervals}, 'attitude_intervals', {attitude_intervals}, 'total_pulse', sum(force_axis + attitude_axis, 2), 'force_pulse', sum(force_axis, 2), 'attitude_pulse', sum(attitude_axis, 2), 'job_starts', [], 'axis_intervals', {axis_intervals});
        scheduler_out = struct('peak_orbit_torque', NaN, 'peak_attitude_force', NaN, 'peak_torque_limit', NaN, 'peak_force_limit', NaN, 'peak_constraint_met', true, 'suppressed_force_axes', [], 'force_axis_pulse', force_axis, 'attitude_axis_pulse', attitude_axis, 'time_scale', 1, 'status', 'taskbook_asynchronous');
    end

    % 直接求健康推力器的有界六维最小二乘占空比。
% 原实现保留（口径或界面已调整；冲突部分停用）：
%         result_info = struct('mode', 'joint_optimization', 'reuse_strategy', 'joint_optimization', 'allocation_strategy', 'joint_optimization', 'solver', 'bounded_projected_gradient_weighted_least_squares', 'fault_policy', 'remove_faulty_columns_before_optimization', 'strict_paired_mode', false, 'uses_impulse_margin_fallback', false, 'nominal_reuse_count', zeros(N, 1), 'structurally_reconfigurable', relative_residual <= 5e-3, 'strictly_reconfigurable', relative_residual <= 5e-3, 'Prop_F', zeros(N, 1), 'Prop_T', zeros(N, 1), 'Prop_F_used', zeros(N, 1), 'Prop_T_used', zeros(N, 1), 'Prop_F_axis', zeros(N, 3), 'Prop_T_axis', zeros(N, 3), 'Prop_F_axis_raw', zeros(N, 3), 'Prop_T_axis_raw', zeros(N, 3), 'Prop_6D', output_pulse, 'Prop_Final', output_pulse, 'schedule', schedule_out, 'scheduler', struct('peak_orbit_torque', NaN, 'peak_attitude_force', NaN, 'peak_torque_limit', NaN, 'peak_force_limit', NaN, 'peak_constraint_met', true, 'suppressed_force_axes', [], 'force_axis_pulse', zeros(N, 3), 'attitude_axis_pulse', zeros(N, 3), 'time_scale', 1, 'status', 'joint_optimization'), 'scheduler_force_axis_suppressed', [], 'axis_strategy', {joint_strategy}, 'impulse_margin_unavailable_axes', [], 'force_scale', NaN, 'attitude_scale', NaN, 'force_scale_reason', 'not_separated_in_joint_optimization', 'attitude_scale_reason', 'not_separated_in_joint_optimization', 'orbit_wrench_raw', NaN(6, 1), 'attitude_wrench_raw', NaN(6, 1), 'orbit_wrench', NaN(6, 1), 'attitude_wrench', NaN(6, 1), 'orbit_cross_torque', NaN, 'attitude_cross_force', NaN, 'period_average_decoupled', false, 'duty', duty, 'command', command, 'actual', actual, 'residual', command - actual, 'relative_residual', relative_residual, 'iterations', iterations, 'healthy_thrusters', healthy, 'faulty_thrusters', faulty_thrusters, 'reuse_scale', ones(N, 1), 'orbit_keep_ratio', NaN, 'att_keep_ratio', NaN, 'max_raw_pulse', max(output_pulse), 'attitude_window', NaN, 'position_window', NaN);
    function [output_pulse, result_info] = Joint_Optimization()
        healthy = setdiff(1:N, faulty_thrusters);
        joint_scale = max(abs(Matrix_sub), [], 2);
        joint_scale(joint_scale < 1e-12) = 1;
        A = Matrix_sub(:, healthy) ./ joint_scale;
        b = command ./ joint_scale;
        duty_healthy = zeros(numel(healthy), 1);
        iterations = 0;
        if ~isempty(healthy)
            [duty_healthy, ~] = Projected_Gradient(A, b, 1e-6, zeros(numel(healthy), 1), ones(numel(healthy), 1), 800, 1e-9);
            active = duty_healthy >= params.t_min / params.T - 1e-9;
            lower = zeros(numel(healthy), 1);
            upper = zeros(numel(healthy), 1);
            lower(active) = params.t_min / params.T;
            upper(active) = 1;
            [duty_healthy, iterations] = Projected_Gradient(A, b, 1e-6, lower, upper, 800, 1e-9);
        end
        duty = zeros(N, 1);
        duty(healthy) = duty_healthy;
        output_pulse = duty * params.T;
        intervals = cell(N, 1);
        axis_intervals = cell(N, 1);
        for member_idx = find(output_pulse > 1e-12)'
            intervals{member_idx} = [0, output_pulse(member_idx)];
            axis_intervals{member_idx} = [0, output_pulse(member_idx), 0];
        end
        schedule_out = struct('enabled', true, 'intervals', {intervals}, 'force_intervals', {cell(N, 1)}, 'attitude_intervals', {cell(N, 1)}, 'total_pulse', output_pulse, 'force_pulse', zeros(N, 1), 'attitude_pulse', zeros(N, 1), 'job_starts', [], 'axis_intervals', {axis_intervals});
        joint_strategy = cell(2, 3);
        for joint_type = 1:2
            for control_axis = 1:3
                joint_strategy{joint_type, control_axis} = struct('status', 'joint_optimization', 'reconfigured', ~isempty(faulty_thrusters));
            end
        end
        actual = Matrix_sub * duty;
        relative_residual = norm((command - actual) ./ joint_scale) / (norm(command ./ joint_scale) + eps);
        % 单条指令的拟合误差不能证明12向可重构，更不能证明瞬时纯控制。
        % 全工况结论由Reconfig_eval复核，false在这里表示尚未取得该证明。
        result_info = struct('mode', 'joint_optimization', 'reuse_strategy', 'joint_optimization', 'allocation_strategy', 'joint_optimization', 'solver', 'bounded_projected_gradient_weighted_least_squares', 'fault_policy', 'remove_faulty_columns_before_optimization', 'strict_paired_mode', false, 'uses_impulse_margin_fallback', false, 'nominal_reuse_count', zeros(N, 1), 'structurally_reconfigurable', false, 'strictly_reconfigurable', false, 'reconfigurability_status', 'not_evaluated', 'command_tracking_met', relative_residual <= 5e-3, 'Prop_F', zeros(N, 1), 'Prop_T', zeros(N, 1), 'Prop_F_used', zeros(N, 1), 'Prop_T_used', zeros(N, 1), 'Prop_F_axis', zeros(N, 3), 'Prop_T_axis', zeros(N, 3), 'Prop_F_axis_raw', zeros(N, 3), 'Prop_T_axis_raw', zeros(N, 3), 'Prop_6D', output_pulse, 'Prop_Final', output_pulse, 'schedule', schedule_out, 'scheduler', struct('peak_orbit_torque', NaN, 'peak_attitude_force', NaN, 'peak_torque_limit', NaN, 'peak_force_limit', NaN, 'peak_constraint_met', true, 'suppressed_force_axes', [], 'force_axis_pulse', zeros(N, 3), 'attitude_axis_pulse', zeros(N, 3), 'time_scale', 1, 'status', 'joint_optimization'), 'scheduler_force_axis_suppressed', [], 'axis_strategy', {joint_strategy}, 'impulse_margin_unavailable_axes', [], 'force_scale', NaN, 'attitude_scale', NaN, 'force_scale_reason', 'not_separated_in_joint_optimization', 'attitude_scale_reason', 'not_separated_in_joint_optimization', 'orbit_wrench_raw', NaN(6, 1), 'attitude_wrench_raw', NaN(6, 1), 'orbit_wrench', NaN(6, 1), 'attitude_wrench', NaN(6, 1), 'orbit_cross_torque', NaN, 'attitude_cross_force', NaN, 'period_average_decoupled', false, 'duty', duty, 'command', command, 'actual', actual, 'residual', command - actual, 'relative_residual', relative_residual, 'iterations', iterations, 'healthy_thrusters', healthy, 'faulty_thrusters', faulty_thrusters, 'reuse_scale', ones(N, 1), 'orbit_keep_ratio', NaN, 'att_keep_ratio', NaN, 'max_raw_pulse', max(output_pulse), 'attitude_window', NaN, 'position_window', NaN);
    end

    % 用投影梯度法求解不依赖工具箱的有界最小二乘问题。
    function [duty, iterations] = Projected_Gradient(A, b, regularization, lower, upper, max_iterations, tolerance)
        duty = min(upper, max(lower, A \ b));
        step = 1 / max(norm(A, 2)^2 + regularization, 1e-12);
        for iterations = 1:max_iterations
            next_duty = min(upper, max(lower, duty - step * (A' * (A * duty - b) + regularization * duty)));
            if norm(next_duty - duty) <= tolerance * max(1, norm(duty))
                duty = next_duty;
                return;
            end
            duty = next_duty;
        end
    end

    % 将正负方向映射到调用库的两列。
    function direction_col = Direction_Column(direction)
        if direction < 0
            direction_col = 1;
        else
            direction_col = 2;
        end
    end

end
