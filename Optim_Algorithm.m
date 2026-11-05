function result = Optim_Algorithm(params, cfg)
%OPTIM_ALGORITHM 全安装面整数遗传算法；每模块[y,z,alpha,beta]，停滞后部分重启。
% 不使用Python、拓扑队列、156项纯组约束或历史结果回退。
% GA最小化标况及单台故障下力/力矩包络裕度平方和的负值。
    if nargin<1 || isempty(params), params=Get_params(); end
    if nargin<2, cfg=struct(); end
    defaults=struct('x_face',2,'y_max',.6,'z_max',.6, ...
        'position_step_mm',1,'angle_step_deg',1, ...
        'min_install_distance',0,'min_install_angle_deg',0, ...
        'population_size',500,'max_generations',100,'function_tolerance',1e-4, ...
        'stall_generations',50,'restart_fraction',.5,'restart_perturbation',.25, ...
        'use_parallel',false,'display','off','save_result',true, ...
        'output_dir',fileparts(mfilename('fullpath')),'progress_callback',[]);
    for name=fieldnames(defaults)'
        if ~isfield(cfg,name{1}) || isempty(cfg.(name{1})), cfg.(name{1})=defaults.(name{1}); end
    end
    validateattributes(params.Num,{'numeric'},{'scalar','integer','>=',4,'<=',20});
    if mod(params.Num,4)~=0, error('RCDesigner:InvalidThrusterCount','推力器数量必须为4的整数倍。'); end
    validateattributes(params.F_max,{'numeric'},{'scalar','positive','finite'});
    validateattributes(cfg.x_face,{'numeric'},{'scalar','positive','finite'});
    validateattributes(cfg.y_max,{'numeric'},{'scalar','nonnegative','finite'});
    validateattributes(cfg.z_max,{'numeric'},{'scalar','nonnegative','finite'});
    validateattributes(cfg.min_install_distance,{'numeric'},{'scalar','nonnegative','finite'});
    validateattributes(cfg.min_install_angle_deg,{'numeric'},{'scalar','>=',0,'<=',180,'finite'});
    validateattributes(cfg.population_size,{'numeric'},{'scalar','integer','>=',4});
    validateattributes(cfg.max_generations,{'numeric'},{'scalar','integer','>=',1});
    validateattributes(cfg.function_tolerance,{'numeric'},{'scalar','positive','finite'});
    validateattributes(cfg.stall_generations,{'numeric'},{'scalar','integer','>=',1});
    validateattributes(cfg.restart_fraction,{'numeric'},{'scalar','>',0,'<',1,'finite'});
    validateattributes(cfg.restart_perturbation,{'numeric'},{'scalar','>',0,'<=',1,'finite'});
    validateattributes(cfg.position_step_mm,{'numeric'},{'scalar','positive','finite'});
    validateattributes(cfg.angle_step_deg,{'numeric'},{'scalar','positive','<=',90,'finite'});
    positionStep=cfg.position_step_mm/1000;
    % 对称映射会将方位角增加180度，因此整台布局的角度网格须兼容该映射。
    if abs(180/cfg.angle_step_deg-round(180/cfg.angle_step_deg))>1e-8
        error('RCDesigner:IncompatibleAngleStep','对称模块要求方向步长能整除180度，例如1、0.5或0.1度。');
    end
    if abs(cfg.x_face/positionStep-round(cfg.x_face/positionStep))>1e-8
        error('RCDesigner:IncompatibleFaceStep','固定X安装坐标也必须是位置步长的整数倍。');
    end
    yTicks=floor(cfg.y_max/positionStep+1e-10);
    zTicks=floor(cfg.z_max/positionStep+1e-10);
    alphaTicks=round(360/cfg.angle_step_deg)-1; % 去掉与0度重复的360度。
    betaTicks=floor(90/cfg.angle_step_deg+1e-10);
    cfg.position_a_range=[0,yTicks*positionStep];
    cfg.position_b_range=[-zTicks,zTicks]*positionStep;
    cfg.alpha_range=deg2rad([0,alphaTicks*cfg.angle_step_deg]);
    cfg.beta_range=deg2rad([0,betaTicks*cfg.angle_step_deg]);
    if exist('ga','file')~=2 || exist('optimoptions','file')~=2
        error('RCDesigner:MissingGAToolbox','需要Global Optimization Toolbox的ga；不会回退到历史数据。');
    end
    params.optim_x_face=cfg.x_face;
    modules=params.Num/4;
    lower=repmat([0,-zTicks,0,0],1,modules);
    upper=repmat([yTicks,zTicks,alphaTicks,betaTicks],1,modules);
    units=repmat([positionStep,positionStep,deg2rad(cfg.angle_step_deg),deg2rad(cfg.angle_step_deg)],1,modules);
    seedPhysical=Build_Invocation_Seed(params,lower.*units,upper.*units);
    seed=min(upper,max(lower,round(seedPhysical./units)));
    % y>0时各z均独立；y=0时z/-z是同一位置对，原点不能安装。
    siteCount=yTicks*(2*zTicks+1)+zTicks;
    if siteCount<modules
        error('RCDesigner:InsufficientInstallationSites','安装网格不足以放置所有不重合的对称模块。');
    end
    pairs=nchoosek(1:params.Num,2);
    options=optimoptions('ga','Display',cfg.display,'PopulationSize',cfg.population_size, ...
        'MaxGenerations',cfg.max_generations,'FunctionTolerance',cfg.function_tolerance, ...
        'MaxStallGenerations',cfg.stall_generations, ...
        'EliteCount',min(cfg.population_size-1,max(1,ceil(.05*cfg.population_size))), ...
        'UseParallel',cfg.use_parallel,'InitialPopulationMatrix',seed, ...
        'ConstraintTolerance',1e-8,'OutputFcn',@Generation_Output);
    started=tic; completed=0; totalEvaluations=0; restartCount=0;
    bestGenes=[]; bestValue=Inf; generationHistory=zeros(0,2);
    segments=struct('StartGeneration',{},'Generations',{},'Exitflag',{},'Best',{},'Message',{});
    restarts=struct('Generation',{},'Best',{},'RetainedCount',{}, ...
        'ReplacementCount',{},'RandomCount',{},'PerturbedCount',{});
    while completed<cfg.max_generations
        options.MaxGenerations=cfg.max_generations-completed;
        [candidate,candidateValue,segmentExit,segmentOutput,population,scores]=ga( ...
            @Objective,numel(lower),[],[],[],[],lower,upper,@Constraints,1:numel(lower),options);
        [violations,~]=Constraints(candidate);
        if any(abs(candidate-round(candidate))>1e-6) || any(violations>1e-8) || ...
                ~isfinite(candidateValue) || segmentExit<0
            error('RCDesigner:GAUnsuccessful','遗传算法未返回满足安装约束的布局：%s',segmentOutput.message);
        end
        if candidateValue<bestValue, bestGenes=candidate; bestValue=candidateValue; end
        segments(end+1)=struct('StartGeneration',completed,'Generations',segmentOutput.generations, ...
            'Exitflag',segmentExit,'Best',bestValue,'Message',segmentOutput.message); %#ok<AGROW>
        completed=completed+segmentOutput.generations;
        totalEvaluations=totalEvaluations+segmentOutput.funccount;
        if completed>=cfg.max_generations, break; end
        if ~ismember(segmentExit,[1,3,4]), break; end
        if segmentOutput.generations<1
            error('RCDesigner:GANoProgress','求解器未推进迭代，已停止以防止无进展重启循环。');
        end
        [newPopulation,details]=Reexplore(population,scores);
        restartCount=restartCount+1;
        details.Generation=completed; details.Best=bestValue;
        restarts(end+1)=details; %#ok<AGROW>
        options.InitialPopulationMatrix=newPopulation;
        if isa(cfg.progress_callback,'function_handle')
            cfg.progress_callback(struct('Stage','restart','Generation',completed, ...
                'MaxGenerations',cfg.max_generations,'Best',bestValue, ...
                'RestartCount',restartCount,'Elapsed',toc(started)));
        end
    end
    integerOpt=bestGenes; fval=bestValue; exitflag=segmentExit; output=segmentOutput;
    output.generations=completed; output.funccount=totalEvaluations;
    output.restart_count=restartCount;
    if completed>=cfg.max_generations
        exitflag=0;
        output.message=sprintf('已达到累计最大代数%d；期间停滞后重新探索%d次。',completed,restartCount);
    end
    x=Decode(integerOpt);
    [B_opt,r_opt]=Thruster_reconfig(x,params);
    [c,~]=Constraints(integerOpt);
    if any(c>1e-8) || ~isfinite(fval) || exitflag<0
        error('RCDesigner:GAUnsuccessful','遗传算法未返回满足安装约束的布局：%s',output.message);
    end
    margins=Hardware_Margins(B_opt,params);
    result=struct('B_opt',B_opt,'r_opt',r_opt,'x_opt',x,'fval',fval, ...
        'integer_opt',round(integerOpt),'position_step_mm',cfg.position_step_mm, ...
        'angle_step_deg',cfg.angle_step_deg,'source',"ga",'status',"completed",'feasible',true,'exitflag',exitflag,'output',output, ...
        'elapsed_time',toc(started),'thruster_count',params.Num,'base_thruster_count',modules, ...
        'pair_count',params.Num/2,'parameterization',"strict_centrosymmetric_four_thruster_module", ...
        'hardware_margins',margins,'hardware_reconfigurable_all_cases',all(margins(:)>0), ...
        'margin_method',"analytic_generator_support", ...
        'optimization_variable_count',numel(lower),'integer_encoding',"y_z_alpha_beta", ...
        'restart_count',restartCount,'restart_history',restarts,'segment_history',segments, ...
        'generation_history',generationHistory, ...
        'output_file',"",'message',string(output.message)+" 请执行可重构判断复核。");
    savedConfig=cfg; savedConfig.progress_callback=[]; result.constraints=savedConfig;
    if cfg.save_result
        if ~isfolder(cfg.output_dir), mkdir(cfg.output_dir); end
        output_file=fullfile(cfg.output_dir,['Optim_data_',char(datetime('now','Format','yyyyMMdd_HHmmss_SSS')),'_ga.mat']);
        result.output_file=string(output_file); x_opt=x; saved=result; %#ok<NASGU>
        integer_opt=result.integer_opt; %#ok<NASGU>
        save(output_file,'B_opt','r_opt','x_opt','integer_opt','fval','saved');
    end

    function x=Decode(k)
        x=round(k).*units;
    end

    function value=Objective(k)
        B=Thruster_reconfig(Decode(k),params);
        capabilities=Hardware_Margins(B,params);
        value=-sum(capabilities(:).^2);
        if ~isfinite(value), error('RCDesigner:GAEvaluation','硬件包络评价未得到有限值。'); end
    end

    function [c,ceq]=Constraints(k)
        genes=reshape(round(k),4,[])'; positions=genes(:,1:2);
        onCenterLine=positions(:,1)==0;
        positions(onCenterLine,2)=abs(positions(onCenterLine,2));
        overlapping=any(all(positions==0,2)) || size(unique(positions,'rows'),1)<modules;
        c=2*double(overlapping)-1; ceq=[];
        if cfg.min_install_distance==0 && cfg.min_install_angle_deg==0, return; end
        [B,r]=Thruster_reconfig(Decode(k),params);
        if cfg.min_install_distance>0
            ticks=round(r/positionStep);
            delta=ticks(:,pairs(:,1))-ticks(:,pairs(:,2));
            c=[c;((cfg.min_install_distance/positionStep)^2-sum(delta.^2,1))'];
        end
        if cfg.min_install_angle_deg>0
            c=[c;(sum(B(1:3,pairs(:,1)).*B(1:3,pairs(:,2)),1)-cosd(cfg.min_install_angle_deg))'];
        end
    end

    function [next,details]=Reexplore(population,scores)
        keep=max(1,min(cfg.population_size-1,floor(cfg.population_size*(1-cfg.restart_fraction))));
        next=repmat(round(bestGenes),cfg.population_size,1);
        [~,order]=sort(scores); retained=1;
        for index=order(:)'
            if retained>=keep, break; end
            row=round(population(index,:));
            [c,~]=Constraints(row);
            if all(c<=1e-8) && ~ismember(row,next(1:retained,:),'rows')
                retained=retained+1; next(retained,:)=row;
                if retained>=keep, break; end
            end
        end
        randomCount=0; perturbedCount=0;
        for rowIndex=keep+1:cfg.population_size
            globalSample=mod(rowIndex-keep,2)==1;
            % 有限次可行性重采样；极窄设计域中允许回退到最好布局，避免死循环。
            for attempt=1:100
                if globalSample
                    row=lower+floor(rand(size(lower)).*(upper-lower+1));
                else
                    row=round(bestGenes+cfg.restart_perturbation*(upper-lower).*randn(size(lower)));
                    row(3:4:end)=mod(row(3:4:end),alphaTicks+1);
                    row=min(upper,max(lower,row));
                end
                [c,~]=Constraints(row);
                if all(c<=1e-8) && ~ismember(row,next(1:rowIndex-1,:),'rows')
                    next(rowIndex,:)=row;
                    if globalSample, randomCount=randomCount+1; else, perturbedCount=perturbedCount+1; end
                    break;
                end
            end
        end
        details=struct('Generation',completed,'Best',bestValue,'RetainedCount',keep, ...
            'ReplacementCount',cfg.population_size-keep,'RandomCount',randomCount,'PerturbedCount',perturbedCount);
    end

    function [state,options,changed]=Generation_Output(options,state,flag)
        changed=false;
        [~,order]=sort(state.Score);
        for index=order(:)'
            if ~isfinite(state.Score(index)), continue; end
            [c,~]=Constraints(state.Population(index,:));
            if all(c<=1e-8)
                if state.Score(index)<bestValue
                    bestValue=state.Score(index); bestGenes=state.Population(index,:);
                end
                break;
            end
        end
        generation=completed+state.Generation;
        if isempty(generationHistory) || generationHistory(end,1)~=generation
            generationHistory(end+1,:)=[generation,bestValue];
        else
            generationHistory(end,2)=bestValue;
        end
        if isa(cfg.progress_callback,'function_handle')
            info=struct('Stage',flag,'Generation',generation,'MaxGenerations',cfg.max_generations, ...
                'Best',bestValue,'RestartCount',restartCount,'Elapsed',toc(started));
            cfg.progress_callback(info);
        end
    end
end

function margins=Hardware_Margins(B,params)
    % 直接由生成向量解析计算，不枚举组合点或构造凸包。
    margins=zeros(params.Num+1,2);
    for fault=0:params.Num
        faults=[]; if fault>0, faults=fault; end
        cap=Reconfig_eval('hardware_margin',params,B,faults);
        margins(fault+1,:)=[cap.ForceMargin,cap.TorqueMargin];
    end
end

%% 根据严格中心对称四推力器模块生成完整推力器布局
function [B_all, r] = Thruster_reconfig(x, params)
    if params.Num < 4 || params.Num ~= round(params.Num) || mod(params.Num, 4) ~= 0
        error('RCDesigner:InvalidThrusterCount', ...
            '推力器数量必须为4的整数倍（4n）。');
    end
    module_count = params.Num / 4;
    if numel(x) ~= 4 * module_count
        error('RCDesigner:InvalidOptimizationVector', ...
            '优化变量数量应为每个四推力器模块 4 个变量。');
    end

    r = zeros(3, params.Num);
    d = zeros(3, params.Num);
    x_face = 2;
    if isfield(params, 'optim_x_face') && isnumeric(params.optim_x_face) && ...
            isscalar(params.optim_x_face) && isfinite(params.optim_x_face) && ...
            params.optim_x_face > 0
        x_face = params.optim_x_face;
    end

    % 每个模块由 [y, z, alpha, beta] 唯一确定：+X 面两台推力器
    % 以安装面中心对称，-X 面再对这两台镜像。该硬约束使四台推力器
    % 具有明确的成对抵消关系，方便实际安装，也利于构造纯控制组。
    for module = 1:module_count
        variableIndex = 4 * (module - 1);
        thrusterIndex = 4 * (module - 1);
        y0 = x(variableIndex + 1);
        z0 = x(variableIndex + 2);
        alpha0 = x(variableIndex + 3);
        beta0 = x(variableIndex + 4);
        d1 = [-cos(beta0); sin(beta0) * cos(alpha0); sin(beta0) * sin(alpha0)];
        module_idx = thrusterIndex + (1:4);
        r(:, module_idx) = [x_face, x_face, -x_face, -x_face; ...
            y0, -y0, y0, -y0; z0, -z0, z0, -z0];
        d(:, module_idx) = [d1, [d1(1); -d1(2); -d1(3)], ...
            [-d1(1); d1(2); d1(3)], -d1];
    end

    B_all = zeros(6, params.Num);
    for index = 1:params.Num
        B_all(1:3, index) = d(:, index);
        B_all(4:6, index) = cross(r(:, index), d(:, index));
    end
end

% 从当前布局提取严格对称模块种子；它不参与非线性约束。
function seed = Build_Invocation_Seed(params, lb, ub)
    module_count = params.Num / 4;
    seed = zeros(1, 4 * module_count);
    can_use_layout = isfield(params, 'B_all') && isfield(params, 'r_all') && ...
        size(params.B_all, 2) == params.Num && size(params.r_all, 2) == params.Num;
    template = [0.6, 0, pi, pi / 3; 0.6, 0.6, 3 * pi / 2, pi / 4; 0.6, -0.6, pi / 2, pi / 4];
    for module = 1:module_count
        variableIndex = 4 * (module - 1);
        value = template(mod(module - 1, size(template, 1)) + 1, :);
        if can_use_layout
            positiveFace = find(params.r_all(1, :) > 0 & params.r_all(2, :) >= 0);
            if ~isempty(positiveFace)
                sourceIndex = positiveFace(mod(module - 1, numel(positiveFace)) + 1);
                direction = params.B_all(1:3, sourceIndex);
                directionNorm = norm(direction);
                if directionNorm > 1e-12
                    direction = direction / directionNorm;
                    value = [abs(params.r_all(2, sourceIndex)), params.r_all(3, sourceIndex), ...
                        mod(atan2(direction(3), direction(2)), 2 * pi), ...
                        acos(min(1, max(-1, -direction(1))))];
                end
            end
        end
        seed(variableIndex + (1:4)) = min(ub(variableIndex + (1:4)), ...
            max(lb(variableIndex + (1:4)), value));
    end
end
