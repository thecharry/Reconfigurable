function log = Closedloop_sim(params, B, sim_cfg_override)
    % 计算标况或故障条件下的闭环动力学响应。
    if nargin < 3 || isempty(sim_cfg_override)
        sim_cfg_override = struct();
    end

    sim_cfg = Sim_config(params, sim_cfg_override);
    r0 = sim_cfg.r0;
    rt = sim_cfg.rt;
    v0 = sim_cfg.v0;
    euler0 = sim_cfg.euler0;
    eulert = sim_cfg.eulert;
    sigma0 = sim_cfg.sigma0;
    omega0 = sim_cfg.omega0;
    T_sim = sim_cfg.T_sim;
    dt = sim_cfg.dt;

    next_ctrl = 0;
    Matrix_conf = params.F_max * B;
    Y = [r0; v0; sigma0; omega0];
    N = floor(T_sim / dt);
    max_ctrl = ceil(T_sim / params.T) + 10;
    faulty_trig = false;
    true_faults = sim_cfg.true_faults;
    estimated_faults = [];
    active_diag_next_idx = 1;
    diagnosis_trig = false;
    diagnosis_success = false;
    diagnosis_time = NaN;
    diagnosis_enable = true;

    int = [0;0;0];
    Kp_pos = sim_cfg.Kp_pos;
    Kd_pos = sim_cfg.Kd_pos;
    Kp_att = sim_cfg.Kp_att;
    Kd_att = sim_cfg.Kd_att;
    Ki_att = sim_cfg.Ki_att;

    log.Y_euler = zeros(3, N);
    log.Time = zeros(1, N);
    log.R = zeros(3, N);
    log.V = zeros(3, N);
    log.E = zeros(3, N);
    log.O = zeros(3, N);
    log.Y = zeros(12, N);
    log.Pulse_Widths = zeros(params.Num, N);
    log.Pulse_History = zeros(params.Num, max_ctrl);
    log.Pulse_Command_History = zeros(params.Num, max_ctrl);
    log.Pulse_Actual_History = zeros(params.Num, max_ctrl);
    log.Pulse_Att_History = zeros(params.Num, max_ctrl);
    log.Pulse_Orbit_History = zeros(params.Num, max_ctrl);
    log.Pulse_6D_History = zeros(params.Num, max_ctrl);
    log.Pulse_Schedule_History = cell(1, max_ctrl);
    log.Scheduler_Peak_Torque_History = NaN(1, max_ctrl);
    log.Scheduler_Peak_Force_History = NaN(1, max_ctrl);
    log.Scheduler_Torque_Limit_History = NaN(1, max_ctrl);
    log.Scheduler_Force_Suppressed_History = cell(1, max_ctrl);
    log.Requested_Wrench_History = zeros(6, max_ctrl);
    log.Commanded_Wrench_History = zeros(6, max_ctrl);
    log.Actual_Wrench_History = zeros(6, max_ctrl);
    log.Raw_Max_Pulse_History = NaN(1, max_ctrl);
    log.Attitude_Window_History = NaN(1, max_ctrl);
    log.Position_Window_History = NaN(1, max_ctrl);
    log.Alloc_Mode_History = strings(1, max_ctrl);
    log.Active_Diagnosis_History = zeros(1, max_ctrl);
    log.Estimated_Faults_History = cell(1,max_ctrl);
    log.Table_Selection_History = cell(1,max_ctrl);
    log.Control_Time = zeros(1, max_ctrl);
    log.Control_Period = params.T;
    log.Total_Pulse = 0;
    log.Control_Count = 0;
    log.faulty_thrusters = [];
    log.configured_faults = true_faults;
    log.estimated_faults = [];
    log.faulty_time = sim_cfg.faulty_time;
    log.diagnosis_time = NaN;
    log.diagnosis_success = false;

    for k = 1:N
        t = (k-1) * dt;
        if t >= log.faulty_time && ~faulty_trig
            faulty_trig = true;
            log.faulty_thrusters = true_faults;
            if ~diagnosis_enable
                estimated_faults = true_faults;
            end
        end
        if t >= next_ctrl

            r = Y(1:3);
            v = Y(4:6);
            sigma = Y(7:9);
            omega = Y(10:12);
            [r_d, v_d] = Guidance(t, r0, rt, T_sim);
            [euler_d, euler_rate_d] = Guidance(t, euler0, eulert, T_sim);
            [~, ~, R_b2o, R] = Matrix_conver(sigma, euler_d);
            sigma_d = Euler_to_MRPs(euler_d);
            omega_d = R * euler_rate_d;

            F_orbit_req =  Kp_pos * (r_d - r) + Kd_pos * (v_d - v);
            F_body_req = R_b2o' * F_orbit_req;

            sigma_err = ((1-sigma'*sigma)*sigma_d-(1-sigma_d'*sigma_d)*sigma-2*cross(sigma_d,-sigma))/...
                        (1+(sigma_d'*sigma_d)*(sigma'*sigma)-2*dot(sigma_d,-sigma));
            int = int + sigma_err * params.T;
            T_body_req = Kp_att * sigma_err + Kd_att * (omega_d - omega)+ Ki_att * int;

            [Prop_Command, alloc_info] = Invoke_Thruster_Allocator(F_body_req,T_body_req,Matrix_conf,estimated_faults,params);
            [Prop_Command, active_diag_next_idx, active_diag_thruster] = ...
                Apply_Active_Diagnosis(Prop_Command, active_diag_next_idx, faulty_trig, diagnosis_trig, diagnosis_enable, sim_cfg);
            Prop_Actual = Actual_invocation(Prop_Command, true_faults, faulty_trig);

            if faulty_trig && ~diagnosis_trig && diagnosis_enable
                [faults] = Diagnose_faults(Matrix_conf, Prop_Command, Prop_Actual, sim_cfg.residual_threshold);
                if ~isempty(faults)
                    diagnosis_trig = true;
                    estimated_faults = faults;
                    diagnosis_success = isequal(estimated_faults, true_faults);
                    diagnosis_time = t;
                    [Prop_Command, alloc_info] = Invoke_Thruster_Allocator(F_body_req,T_body_req,Matrix_conf,estimated_faults,params);
                    Prop_Actual = Actual_invocation(Prop_Command,true_faults,faulty_trig);
                end
            end
            [Prop_Att, Prop_Orbit, Prop_6D] = Allocation_Ownership(alloc_info, Prop_Command, Prop_Actual);

            log.Total_Pulse = log.Total_Pulse + sum(Prop_Actual);
            log.Control_Count = log.Control_Count + 1;
            log.Pulse_Command_History(:, log.Control_Count) = Prop_Command;
            log.Pulse_Actual_History(:, log.Control_Count) = Prop_Actual;
            log.Pulse_History(:, log.Control_Count) = Prop_Actual;
            log.Pulse_Att_History(:, log.Control_Count) = Prop_Att;
            log.Pulse_Orbit_History(:, log.Control_Count) = Prop_Orbit;
            log.Pulse_6D_History(:, log.Control_Count) = Prop_6D;
            if isfield(alloc_info, 'schedule')
                schedule_for_log = alloc_info.schedule;
                if faulty_trig && ~isempty(true_faults)

                    schedule_for_log = Remove_Faulty_Schedule( ...
                        schedule_for_log, true_faults);
                end
                log.Pulse_Schedule_History{log.Control_Count} = ...
                    schedule_for_log;
            end
            if isfield(alloc_info, 'scheduler')
                scheduler_info = alloc_info.scheduler;
                log.Scheduler_Peak_Torque_History(log.Control_Count) = ...
                    scheduler_info.peak_orbit_torque;
                log.Scheduler_Peak_Force_History(log.Control_Count) = ...
                    scheduler_info.peak_attitude_force;
                log.Scheduler_Torque_Limit_History(log.Control_Count) = ...
                    scheduler_info.peak_torque_limit;
                log.Scheduler_Force_Suppressed_History{ ...
                    log.Control_Count} = scheduler_info.suppressed_force_axes;
            end
            log.Requested_Wrench_History(:, log.Control_Count) = ...
                [F_body_req; T_body_req];
            log.Commanded_Wrench_History(:, log.Control_Count) = ...
                Matrix_conf * (Prop_Command / max(params.T, eps));
            log.Actual_Wrench_History(:, log.Control_Count) = ...
                Matrix_conf * (Prop_Actual / max(params.T, eps));
            log.Raw_Max_Pulse_History(log.Control_Count) = ...
                Get_Info_Field(alloc_info, 'max_raw_pulse', max(Prop_Command));
            log.Attitude_Window_History(log.Control_Count) = Get_Info_Field(alloc_info, 'attitude_window', NaN);
            log.Position_Window_History(log.Control_Count) = Get_Info_Field(alloc_info, 'position_window', NaN);
            log.Alloc_Mode_History(log.Control_Count) = string(Get_Info_Field(alloc_info, 'mode', 'unknown'));
            log.Active_Diagnosis_History(log.Control_Count) = active_diag_thruster;
            log.Control_Time(log.Control_Count) = t;
            log.Estimated_Faults_History{log.Control_Count}=estimated_faults;
            log.Table_Selection_History{log.Control_Count}=Get_Info_Field(alloc_info,'table_selection',[]);

            next_ctrl = next_ctrl + params.T;
        end
        time_in_cycle = t - (next_ctrl - params.T);
        use_scheduled_pulse = active_diag_thruster == 0 && ...
            isfield(alloc_info, 'schedule') && ...
            isfield(alloc_info.schedule, 'enabled') && ...
            alloc_info.schedule.enabled;
        if use_scheduled_pulse
            thruster_on = Scheduled_Thruster_On( ...
                alloc_info.schedule, time_in_cycle, params.Num);
            if faulty_trig && ~isempty(true_faults)
                thruster_on(true_faults) = false;
            end
            u_applied = params.F_max * double(thruster_on);
        else

            u_applied = params.F_max * (time_in_cycle < Prop_Actual);
        end

        W_total = B * u_applied;
        params.current_F = W_total(1:3);
        params.current_T = W_total(4:6);

        dY = Spacecraft_dynamics(Y, params);
        Y = Y + dY * dt;

        log.Y_euler(:,k) = MRPs_to_Euler(Y(7:9,:));
        log.Time(k) = t;
        log.R(:,k) = r_d;
        log.V(:,k) = v_d;
        log.E(:,k) = euler_d;
        log.O(:,k) = omega_d;
        log.Y(:,k) = Y;
        log.Pulse_Widths(1:params.Num,k) = Prop_Actual;
    end

    log.Pulse_History = log.Pulse_History(:, 1:log.Control_Count);
    log.Pulse_Command_History = log.Pulse_Command_History(:, 1:log.Control_Count);
    log.Pulse_Actual_History = log.Pulse_Actual_History(:, 1:log.Control_Count);
    log.Pulse_Att_History = log.Pulse_Att_History(:, 1:log.Control_Count);
    log.Pulse_Orbit_History = log.Pulse_Orbit_History(:, 1:log.Control_Count);
    log.Pulse_6D_History = log.Pulse_6D_History(:, 1:log.Control_Count);
    log.Pulse_Schedule_History = log.Pulse_Schedule_History(1:log.Control_Count);
    log.Scheduler_Peak_Torque_History = ...
        log.Scheduler_Peak_Torque_History(1:log.Control_Count);
    log.Scheduler_Peak_Force_History = ...
        log.Scheduler_Peak_Force_History(1:log.Control_Count);
    log.Scheduler_Torque_Limit_History = ...
        log.Scheduler_Torque_Limit_History(1:log.Control_Count);
    log.Scheduler_Force_Suppressed_History = ...
        log.Scheduler_Force_Suppressed_History(1:log.Control_Count);
    log.Requested_Wrench_History = ...
        log.Requested_Wrench_History(:, 1:log.Control_Count);
    log.Commanded_Wrench_History = ...
        log.Commanded_Wrench_History(:, 1:log.Control_Count);
    log.Actual_Wrench_History = ...
        log.Actual_Wrench_History(:, 1:log.Control_Count);
    log.Raw_Max_Pulse_History = ...
        log.Raw_Max_Pulse_History(1:log.Control_Count);
    log.Attitude_Window_History = log.Attitude_Window_History(1:log.Control_Count);
    log.Position_Window_History = log.Position_Window_History(1:log.Control_Count);
    log.Alloc_Mode_History = log.Alloc_Mode_History(1:log.Control_Count);
    log.Active_Diagnosis_History = log.Active_Diagnosis_History(1:log.Control_Count);
    log.Control_Time = log.Control_Time(1:log.Control_Count);
    log.Estimated_Faults_History=log.Estimated_Faults_History(1:log.Control_Count);
    log.Table_Selection_History=log.Table_Selection_History(1:log.Control_Count);
    log.estimated_faults = estimated_faults;
    log.diagnosis_time = diagnosis_time;
    log.diagnosis_success = diagnosis_success;

    log.Actual_Interference = Actual_Interference_Statistics();

    function result = Actual_Interference_Statistics()
        % 统计实际控制干扰。

        result=struct('version',2,'definition','instantaneous_transverse_requested_direction', ...
            'reserve_definition','idle_strategy_pure_axis_or_async_fault_single_axis_direct_cut', ...
            'reserve_includes_timing_limits',false,'reserve_includes_joint_compensation',false, ...
            'segments',zeros(0,8),'nominal',Empty_Stats(),'fault',Empty_Stats(), ...
            'unknown_intervals',0,'reserve_models',{{}});
        domainKeys={}; domains={}; reserveCache=containers.Map('KeyType','char','ValueType','any');
        lpOptions=optimoptions('linprog','Display','none');
        scales=max(abs(Matrix_conf),[],2); scales(scales<1e-12)=1;
        previous=false(2,2);
        lastEnd=[-inf,-inf];
        for cycle=1:log.Control_Count
            start=log.Control_Time(cycle);
            finish=min([start+params.T,N*dt]);
            if finish<=start, continue; end
            pulse=log.Pulse_Command_History(:,cycle);
            schedule=log.Pulse_Schedule_History{cycle};
            if isempty(schedule) || ~isfield(schedule,'intervals') || log.Active_Diagnosis_History(cycle)>0
                intervals=cell(params.Num,1);
                for ti=1:params.Num
                    if pulse(ti)>0, intervals{ti}=[0,min(params.T,pulse(ti))]; end
                end
                schedule=struct('intervals',{intervals});
            end
            edges=[0;finish-start];
            for ti=1:params.Num
                iv=schedule.intervals{ti}; if ~isempty(iv), edges=[edges;iv(:,1);iv(:,2)]; end
            end
            if ~isempty(true_faults) && log.faulty_time>start && log.faulty_time<finish
                edges(end+1)=log.faulty_time-start;
            end
            edges=unique(max(0,min(finish-start,edges)));
            req=log.Requested_Wrench_History(:,cycle);
            for ei=1:numel(edges)-1
                a=start+edges(ei); b=start+edges(ei+1); if b-a<1e-12, continue; end
                mid=(edges(ei)+edges(ei+1))/2;
                faultNow=~isempty(true_faults) && a>=log.faulty_time-1e-12;
                faults=[]; if faultNow, faults=true_faults; end
                on=Scheduled_Thruster_On(schedule,mid,params.Num); on(faults)=false;
                wrench=Matrix_conf*double(on); interference=zeros(6,1);
                for family=1:2
                    rr=(family-1)*3+(1:3); direction=req(rr);
                    if norm(direction)>1e-12
                        interference(rr)=wrench(rr)-direction*(direction'*wrench(rr))/(direction'*direction);
                    else
                        interference(rr)=wrench(rr);
                    end
                end
                estimated=log.Estimated_Faults_History{cycle};
                key=[sprintf('%d,',estimated),'/',sprintf('%d,',faults)];
                di=find(strcmp(domainKeys,key),1);
                if isempty(di)
                    cp=params; cp.continuous_capability_only=true;
                    mode='synchronous_time_division';
                    if isfield(cp,'alloc_mode'), mode=char(string(cp.alloc_mode)); end
                    joint=strcmpi(mode,'joint_optimization') || ...
                        (isfield(cp,'allocation_strategy') && strcmpi(cp.allocation_strategy,'joint_optimization'));
                    asyncFault=~joint && ~isempty(estimated) && ...
                        any(strcmpi(mode,{'asynchronous_time_division','task_book'}));
                    if asyncFault
                        domain=struct('allocation_domain','async_fault_direct_cut');
                    else
                        if ~joint && any(strcmpi(mode,{'asynchronous_time_division','task_book'}))

                            cp.alloc_mode='synchronous_time_division'; cp.disable_synchronous_tiers=true;
                        end
                        [~,domain]=Thruster_invocation(zeros(3,1),zeros(3,1),Matrix_conf,estimated,cp);
                    end
                    domainKeys{end+1}=key; domains{end+1}=domain; di=numel(domains);
                end
                domain=domains{di};
                if ~any(strcmp(result.reserve_models,domain.allocation_domain))
                    result.reserve_models{end+1}=domain.allocation_domain;
                end
                cacheKey=[key,'|',sprintf('%d',on)];
                if isKey(reserveCache,cacheKey)
                    capacity=reserveCache(cacheKey);
                else
                    if strcmp(domain.allocation_domain,'async_fault_direct_cut')
                        cp=params; cp.idle_axis_reserve_only=true;
                        cp.idle_duty_limit=double(~on); cp.idle_duty_limit(faults)=0;
                        [~,reserveInfo]=Thruster_invocation(zeros(3,1),zeros(3,1),Matrix_conf,estimated,cp);
                        capacity=reserveInfo.axis_capacity;
                    else
                        if strcmp(domain.allocation_domain,'independent_continuous')
                            R=eye(params.Num); R=R(:,domain.healthy);
                        else
                            R=zeros(params.Num,numel(domain.groups));
                            for gi=1:numel(domain.groups)
                                gg=domain.groups(gi);

                                if gg.backup_candidates, continue; end
                                R(gg.thrusters,gi)=gg.ratio;
                            end
                        end
                        free=ones(params.Num,1); free(on)=0; free(faults)=0;
                        W=bsxfun(@rdivide,Matrix_conf*R,scales); capacity=zeros(6,2);
                        for ax=1:6
                            other=setdiff(1:6,ax);
                            for dc=1:2
                                signValue=2*dc-3;
                                if isempty(R) || ~any(R(:)), continue; end
                                try
                                    [~,obj,flag]=linprog(-signValue*W(ax,:)',R,free,W(other,:), ...
                                        zeros(5,1),zeros(size(R,2),1),[],lpOptions);
                                    if flag==1
                                        capacity(ax,dc)=max(0,-obj*scales(ax));
                                    elseif flag==-2
                                        capacity(ax,dc)=0;
                                    else
                                        capacity(ax,dc)=NaN;
                                    end
                                catch
                                    capacity(ax,dc)=NaN;
                                end
                            end
                        end
                    end
                    reserveCache(cacheKey)=capacity;
                end
                over=false(1,2); unknown=false;
                for ax=1:6
                    if abs(interference(ax))<=1e-8*scales(ax), continue; end
                    dc=1+(interference(ax)<0); reserve=capacity(ax,dc);
                    if ~isfinite(reserve), unknown=true; continue; end
                    over(1+(ax>3))=over(1+(ax>3)) || abs(interference(ax))>reserve+1e-8*scales(ax);
                end
                state=1+faultNow; name='nominal'; if faultNow, name='fault'; end
                stats=result.(name);
                stats.peak_force=max(stats.peak_force,norm(interference(1:3)));
                stats.peak_torque=max(stats.peak_torque,norm(interference(4:6)));
                if a>lastEnd(state)+1e-9, previous(state,:)=false; end
                starts=over & ~previous(state,:);
                stats.force_count=stats.force_count+starts(1);
                stats.torque_count=stats.torque_count+starts(2);
                stats.force_duration=stats.force_duration+over(1)*(b-a);
                stats.torque_duration=stats.torque_duration+over(2)*(b-a);
                stats.evaluated_duration=stats.evaluated_duration+b-a;
                stats.unknown_duration=stats.unknown_duration+unknown*(b-a);
                result.(name)=stats; previous(state,:)=over; lastEnd(state)=b;
                result.unknown_intervals=result.unknown_intervals+unknown;
                result.segments(end+1,:)=[a,b,faultNow,norm(interference(1:3)), ...
                    norm(interference(4:6)),over,unknown];
            end
        end
    end

    function stats = Empty_Stats()
        % 初始化干扰统计数据。
        stats=struct('peak_force',0,'peak_torque',0,'force_count',0,'torque_count',0, ...
            'force_duration',0,'torque_duration',0,'evaluated_duration',0,'unknown_duration',0);
    end

    function sim_cfg = Sim_config(params, sim_cfg_override)
        % 设置仿真参数。
        sim_cfg.r0 = [0;15;55];
        sim_cfg.rt = [5;25;35];
        sim_cfg.v0 = [0;0;0];
        sim_cfg.euler0 = deg2rad([0;15;55]);
        sim_cfg.eulert = deg2rad([5;25;35]);
        sim_cfg.omega0 = [0;0;0];
        sim_cfg.T_sim = 2000;
        sim_cfg.dt = 0.005;

        sim_cfg.faulty_time = (0.2 + 0.6 * rand) * sim_cfg.T_sim;
        if isfield(params, 'true_faults') && ~isempty(params.true_faults)
            sim_cfg.true_faults = params.true_faults;
        else
            sim_cfg.true_faults = [];
        end
        sim_cfg.residual_threshold = 1e-9;

        sim_cfg.active_diagnosis_enable = false;
        sim_cfg.active_diagnosis_pulse = params.t_min;
        sim_cfg.active_diagnosis_command_tol = 1e-12;
        if isfield(params, 'active_diagnosis_enable') && ~isempty(params.active_diagnosis_enable)
            sim_cfg.active_diagnosis_enable = params.active_diagnosis_enable;
        end
        if isfield(params, 'active_diagnosis_pulse') && ~isempty(params.active_diagnosis_pulse)
            sim_cfg.active_diagnosis_pulse = params.active_diagnosis_pulse;
        end
        if isfield(params, 'active_diagnosis_command_tol') && ~isempty(params.active_diagnosis_command_tol)
            sim_cfg.active_diagnosis_command_tol = params.active_diagnosis_command_tol;
        end
        sim_cfg.Kp_pos = 10;
        sim_cfg.Kd_pos = 300;
        sim_cfg.Kp_att = 400 * eye(3);
        sim_cfg.Kd_att = 3200 * eye(3);
        sim_cfg.Ki_att = 20 * eye(3);

        has_sigma_override = isfield(sim_cfg_override, 'sigma0') && ~isempty(sim_cfg_override.sigma0);
        sim_cfg = Merge_Sim_Config(sim_cfg, sim_cfg_override);
        if ~has_sigma_override
            sim_cfg.sigma0 = Euler_to_MRPs(sim_cfg.euler0);
        end
    end

    function sim_cfg = Merge_Sim_Config(sim_cfg, sim_cfg_override)
        % 合并仿真配置。
        if isempty(sim_cfg_override)
            return;
        end

        if isfield(sim_cfg_override, 'fault_time') && ~isempty(sim_cfg_override.fault_time)
            sim_cfg_override.faulty_time = sim_cfg_override.fault_time;
        end
        if isfield(sim_cfg_override, 'faulty_thrusters_fixed') && ~isempty(sim_cfg_override.faulty_thrusters_fixed)
            sim_cfg_override.true_faults = sim_cfg_override.faulty_thrusters_fixed;
        end

        names = fieldnames(sim_cfg_override);
        for field_idx = 1:numel(names)
            field_name = names{field_idx};
            if ~isempty(sim_cfg_override.(field_name))
                sim_cfg.(field_name) = sim_cfg_override.(field_name);
            end
        end
    end

    function [Prop_Command, alloc_info] = Invoke_Thruster_Allocator(F_cmd, T_cmd, Matrix_conf, faulty_thrusters, params)
        % 调用推力器分配器。
        [Prop_Command, alloc_info] = Thruster_invocation( ...
            F_cmd, T_cmd, Matrix_conf, faulty_thrusters, params);
    end

    function [Prop_Att, Prop_Orbit, Prop_6D] = Allocation_Ownership(alloc_info, Prop_Command, Prop_Actual)
        % 确定分配量的控制轴归属。
        Prop_Att = zeros(params.Num, 1);
        Prop_Orbit = zeros(params.Num, 1);
        Prop_6D = zeros(params.Num, 1);

        actual_ratio = zeros(params.Num, 1);
        valid_idx = Prop_Command > 1e-12;
        actual_ratio(valid_idx) = Prop_Actual(valid_idx) ./ Prop_Command(valid_idx);
        actual_ratio = max(0, min(1, actual_ratio));

        if isfield(alloc_info, 'Prop_6D') && any(alloc_info.Prop_6D > 1e-12)
            Prop_6D = alloc_info.Prop_6D(:) .* actual_ratio;
            return;
        end

        if isfield(alloc_info, 'Prop_T_used')
            Prop_Att = alloc_info.Prop_T_used(:) .* actual_ratio;
        end
        if isfield(alloc_info, 'Prop_F_used')
            Prop_Orbit = alloc_info.Prop_F_used(:) .* actual_ratio;
        end
    end

    function [Prop_Command, next_idx, active_thruster] = Apply_Active_Diagnosis( ...
            Prop_Command, next_idx, faulty_trig, diagnosis_trig, diagnosis_enable, sim_cfg)
        % 应用主动故障诊断结果。
        active_thruster = 0;
        if ~faulty_trig || diagnosis_trig || ~diagnosis_enable || ...
                ~sim_cfg.active_diagnosis_enable
            return;
        end

        pulse = min(max(sim_cfg.active_diagnosis_pulse, 0), params.T);
        command_tol = sim_cfg.active_diagnosis_command_tol;
        if pulse <= command_tol
            return;
        end

        N_thr = numel(Prop_Command);
        for offset = 0:(N_thr - 1)
            thruster_idx = mod(next_idx - 1 + offset, N_thr) + 1;
            if Prop_Command(thruster_idx) > command_tol
                continue;
            end

            available_pulse = max(0, params.T - Prop_Command(thruster_idx));
            diag_pulse = min(pulse, available_pulse);
            if diag_pulse <= command_tol
                continue;
            end

            Prop_Command(thruster_idx) = Prop_Command(thruster_idx) + diag_pulse;
            active_thruster = thruster_idx;
            next_idx = mod(thruster_idx, N_thr) + 1;
            return;
        end
    end

    function value = Get_Info_Field(info, field_name, default_value)
        % 读取分配信息字段。
        if isfield(info, field_name) && ~isempty(info.(field_name))
            value = info.(field_name);
        else
            value = default_value;
        end
    end

    function thruster_on = Scheduled_Thruster_On( ...
            schedule, time_in_cycle, thruster_count)
        % 判断推力器在当前调度时刻是否喷气。

        thruster_on = false(thruster_count, 1);
        if ~isfield(schedule, 'intervals') || ...
                numel(schedule.intervals) ~= thruster_count
            return;
        end
        for thruster_idx = 1:thruster_count
            intervals = schedule.intervals{thruster_idx};
            if isempty(intervals)
                continue;
            end
            thruster_on(thruster_idx) = any( ...
                time_in_cycle >= intervals(:, 1) - 1e-12 & ...
                time_in_cycle < intervals(:, 2) - 1e-12);
        end
    end

    function schedule_out = Remove_Faulty_Schedule(schedule_in, faults)
        % 移除故障推力器的喷气调度。
        schedule_out = schedule_in;
        faults = unique(round(double(faults(:)')));
        faults = faults(faults >= 1 & faults <= params.Num);
        interval_fields = {'intervals', 'force_intervals', ...
            'attitude_intervals', 'axis_intervals'};
        for field_idx = 1:numel(interval_fields)
            field_name = interval_fields{field_idx};
            if ~isfield(schedule_out, field_name) || ...
                    ~iscell(schedule_out.(field_name))
                continue;
            end
            for thruster_idx = faults
                schedule_out.(field_name){thruster_idx} = [];
            end
        end
        pulse_fields = {'total_pulse', 'force_pulse', 'attitude_pulse'};
        for field_idx = 1:numel(pulse_fields)
            field_name = pulse_fields{field_idx};
            if isfield(schedule_out, field_name) && ...
                    numel(schedule_out.(field_name)) >= params.Num
                schedule_out.(field_name)(faults) = 0;
            end
        end
    end

    function Prop_Actual = Actual_invocation(Prop_Command, true_faults, fault_trig)
        % 计算推力器实际输出。
        Prop_Actual = Prop_Command;
        if fault_trig && ~isempty(true_faults)
            Prop_Actual(true_faults) = 0;
        end
    end

    function [faults] = Diagnose_faults(Matrix_conf, Prop_Command, Prop_Actual, residual_threshold)
        % 诊断推力器故障。
        residual = Matrix_conf * (Prop_Command - Prop_Actual);
        faults = [];
        if norm(residual) <= residual_threshold
            return;
        end

        errors = zeros(1, numel(Prop_Command));
        for ii = 1:numel(Prop_Command)
            expected_loss = Matrix_conf(:, ii) * Prop_Command(ii);
            errors(ii) = norm(residual - expected_loss);
        end
        [~, faults] = min(errors);
    end

    function dY = Spacecraft_dynamics(Y, params)
        % 计算飞行器动力学状态导数。
        r = Y(1:3);
        v = Y(4:6);
        sigma = Y(7:9);
        omega = Y(10:12);
        m = params.m;
        n = params.n;
        J = params.J;
        F_body = params.current_F;
        T_body = params.current_T;

        [sigma_f, sigma_c, R_b2o] = Matrix_conver(sigma);
        F_orbit = R_b2o * F_body;
        ax = 3*n^2*r(1) + 2*n*v(2) + F_orbit(1)/m;
        ay = -2*n*v(1) + F_orbit(2)/m;
        az = -n^2*r(3) + F_orbit(3)/m;
        dv = [ax; ay; az];

        G = 0.25 * ((1 - sigma_f) * eye(3) + 2 * sigma_c + 2 * (sigma * sigma'));
        dsigma = G * omega;

        domega = J \ (-cross(omega, J * omega) + T_body);
        dY = [v; dv; dsigma; domega];
    end

    function [r_d, v_d] = Guidance(t, r_start, r_final, T_total)
        % 生成参考位置与速度。
        tau = min(t / T_total, 1);
        s = 10*tau^3 - 15*tau^4 + 6*tau^5;
        ds = (30*tau^2 - 60*tau^3 + 30*tau^4) / T_total;
        r_d = r_start + (r_final - r_start) * s;
        v_d = (r_final - r_start) * ds;
    end

    function [sigma_f, sigma_c, R_b2o, R] = Matrix_conver(sigma, euler_d)
        % 计算姿态坐标变换矩阵。
        sigma_f = dot(sigma, sigma);
        sigma_c = [0, -sigma(3), sigma(2); sigma(3), 0, -sigma(1); -sigma(2), sigma(1), 0];
        R_b2o = eye(3) + (8 * sigma_c^2 - 4 * (1 - sigma_f) * sigma_c) / (1 + sigma_f)^2;
        if nargin > 1
            R = [1, 0, -sin(euler_d(2));
                0, cos(euler_d(1)), sin(euler_d(1))*cos(euler_d(2));
                0, -sin(euler_d(1)), cos(euler_d(1))*cos(euler_d(2))];
        end
    end

    function sigma = Euler_to_MRPs(euler)
        % 将欧拉角转换为修正罗德里格斯参数。
        c1 = cos(euler(3)/2); s1 = sin(euler(3)/2);
        c2 = cos(euler(2)/2); s2 = sin(euler(2)/2);
        c3 = cos(euler(1)/2); s3 = sin(euler(1)/2);
        q0 = c1*c2*c3 + s1*s2*s3;
        q1 = c1*c2*s3 - s1*s2*c3;
        q2 = c1*s2*c3 + s1*c2*s3;
        q3 = s1*c2*c3 - c1*s2*s3;
        sigma = [q1; q2; q3] / (1 + q0);
        if norm(sigma) > 1
            sigma = -sigma / (sigma' * sigma);
        end
    end

    function euler = MRPs_to_Euler(sigma)
        % 将修正罗德里格斯参数转换为欧拉角。
        q0 = (1 - sigma' * sigma) / (1 + sigma' * sigma);
        q1 = 2 * sigma(1) / (1 + sigma' * sigma);
        q2 = 2 * sigma(2) / (1 + sigma' * sigma);
        q3 = 2 * sigma(3) / (1 + sigma' * sigma);
        phi = atan2(2*(q0*q1 + q2*q3), 1 - 2*(q1^2 + q2^2));
        theta = asin(2*(q0*q2 - q3*q1));
        psi = atan2(2*(q0*q3 + q1*q2), 1 - 2*(q2^2 + q3^2));
        euler = [phi; theta; psi];
    end
end
