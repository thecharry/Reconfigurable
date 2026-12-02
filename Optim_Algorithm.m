function result=Optim_Algorithm(params,cfg)
    % 搜索固定调用结构并折中选择控制能力与调用台数。
    if nargin<1 || isempty(params), params=Get_params(); end
    if nargin<2, cfg=struct(); end
    defaults=struct('x_face',2,'y_max',.6,'z_max',.6,'position_step_mm',1, ...
        'angle_step_deg',1,'min_install_distance',0,'min_install_angle_deg',0, ...
        'population_size',500,'max_generations',100,'function_tolerance',1e-4, ...
        'use_parallel',false,'display','off','save_result',true, ...
        'output_dir',fileparts(mfilename('fullpath')),'progress_callback',[], ...
        'pure_tolerance',1e-9,'min_axis_capacity',1e-6,'max_group_size',6, ...
        'exclude_reference_similarity',true,'reference_position_scale_mm',20,'reference_angle_scale_deg',5, ...
        'family_time_limit',2,'position_samples_per_family',3,'resume_file','','auto_resume',true);
    for field=fieldnames(defaults)'
        if ~isfield(cfg,field{1}) || isempty(cfg.(field{1})), cfg.(field{1})=defaults.(field{1}); end
    end
    validateattributes(params.Num,{'numeric'},{'scalar','integer','>=',4,'<=',20});
    if mod(params.Num,4)~=0, error('RCDesigner:InvalidThrusterCount','数量必须为4的整数倍。'); end
    if params.Num<6, error('RCDesigner:InsufficientControlRank','少于6台的控制矩阵秩不足6，无法建立六轴正负纯控制组。'); end
    for field={'x_face','position_step_mm','angle_step_deg','family_time_limit','pure_tolerance','min_axis_capacity','reference_position_scale_mm','reference_angle_scale_deg'}
        validateattributes(cfg.(field{1}),{'numeric'},{'scalar','positive','finite'});
    end
    validateattributes(params.F_max,{'numeric'},{'scalar','positive','finite'});
    for field={'y_max','z_max','min_install_distance','min_install_angle_deg'}
        validateattributes(cfg.(field{1}),{'numeric'},{'scalar','nonnegative','finite'});
    end
    for field={'population_size','max_generations','position_samples_per_family'}
        validateattributes(cfg.(field{1}),{'numeric'},{'scalar','integer','positive','finite'});
    end
    if cfg.min_axis_capacity<=cfg.pure_tolerance || ~ismember(cfg.max_group_size,[2,4,6]) || ...
            cfg.min_install_angle_deg>180 || cfg.angle_step_deg>90
        error('RCDesigner:InvalidStructureSettings','组选容差、组台数或安装角设置无效。');
    end
    if exist('intlinprog','file')~=2
        error('RCDesigner:MissingOptimizationToolbox','结构搜索需要Optimization Toolbox的intlinprog。');
    end
    step=cfg.position_step_mm/1000; angleStep=deg2rad(cfg.angle_step_deg);
    if abs(180/cfg.angle_step_deg-round(180/cfg.angle_step_deg))>1e-8 || ...
            abs(cfg.x_face/step-round(cfg.x_face/step))>1e-8
        error('RCDesigner:IncompatibleGrid','方向精度须整除180度，安装面坐标须为位置精度的整数倍。');
    end
    n=params.Num; m=n/4; np=2*m;
    ymax=floor(cfg.y_max/step+1e-10); zmax=floor(cfg.z_max/step+1e-10);
    amax=round(360/cfg.angle_step_deg)-1; bmax=floor(90/cfg.angle_step_deg+1e-10);
    plb=repmat([0;-zmax],m,1); pub=repmat([ymax;zmax],m,1);
    alb=zeros(1,np); aub=repmat([amax,bmax],1,m);
    units=repmat([step,step,angleStep,angleStep],1,m);
    lb=repmat([0,-zmax,0,0],1,m); ub=repmat([ymax,zmax,amax,bmax],1,m);
    cfg.position_a_range=[0,ymax*step];cfg.position_b_range=[-zmax,zmax]*step;
    cfg.alpha_range=[0,amax*angleStep];cfg.beta_range=[0,bmax*angleStep];
    params.optim_x_face=cfg.x_face;
    if isfield(params,'strict_group_contract'),params=rmfield(params,'strict_group_contract');end
    ref=params.F_max*[ones(3,1);cfg.x_face*ones(3,1)];
    contract=struct('row_reference',ref,'pure_tolerance',cfg.pure_tolerance, ...
        'min_axis_capacity',cfg.min_axis_capacity,'max_group_size',cfg.max_group_size);
    cp=params;cp.strict_group_contract=contract;cp.strict_group_catalog_only=true;
    rows=[1,2,3,4,4,5,6]; signs=[1,1,1,1,-1,1,1];
    seed=min(ub,max(lb,round(Build_Invocation_Seed(params,lb.*units,ub.*units)./units)));
    posIndex=reshape([1:4:n;2:4:n],1,[]);angIndex=reshape([3:4:n;4:4:n],1,[]);
    seedPos=seed(posIndex)';seedAng=seed(angIndex);
    [seedB,~]=Thruster_reconfig(seed.*units,params);
    [~,catalog]=Thruster_invocation(zeros(3,1),zeros(3,1),params.F_max*seedB,[],cp);
    masks=catalog.masks; sizes=sum(masks,1);groupCount=size(masks,2);
    pairs=nchoosek(1:n,2);started=tic;
    stats=struct('direction_sets',0,'force_excluded_direction_sets',0, ...
        'families_attempted',0,'position_solves',0,'solver_infeasible',0, ...
        'undetermined',0,'verified_layouts',0,'hardware_evaluations',0,'cache_hits',0);
    jobs=struct('angles',{},'seed_position',{},'base',{},'basis',{},'options',{}, ...
        'cursor',{},'exhausted',{},'visits',{});
    families=struct('key',{},'groups',{},'representative_axes',{},'representative_signs',{}, ...
        'direction_samples',{},'best_value',{},'best_genes',{},'position_model',{});
    paretoArchive=Empty_Tradeoff_Archive();
    directionSources=struct('key',{},'pareto',{},'visits',{});
    multiobjectiveHistory=zeros(0,4);
    pending=struct('job',{},'ids',{},'attempts',{});
    bestGenes=[];bestValue=Inf;bestMargins=[];bestCatalog=[];generationHistory=zeros(0,2);
    seenAngles=containers.Map('KeyType','char','ValueType','logical');
    evaluated=containers.Map('KeyType','char','ValueType','double');
    original=Get_params();referenceB=original.B_all;referenceR=original.r_all;
    scanCursor=alb;scanExhausted=false;completed=0;
    fingerprint=struct('Num',n,'F_max',params.F_max,'x_face',cfg.x_face, ...
        'bounds',[lb;ub],'units',units,'distance',cfg.min_install_distance, ...
        'angle',cfg.min_install_angle_deg,'contract',contract,'version',3, ...
        'exclude_reference_similarity',cfg.exclude_reference_similarity, ...
        'reference_scales',[cfg.reference_position_scale_mm,cfg.reference_angle_scale_deg], ...
        'reference_B',referenceB,'reference_R',referenceR);
    if isempty(cfg.resume_file) && cfg.auto_resume && isfolder(cfg.output_dir)
        candidates=[dir(fullfile(cfg.output_dir,'Optim_data_*_structure.mat')); ...
            dir(fullfile(cfg.output_dir,'Structure_search_*_pending.mat'))];
        stamps=regexp({candidates.name},'\d{8}_\d{6}_\d{3}','match','once');
        [~,order]=sort(string(stamps),'descend');
        for fileIndex=order
            trialFile=fullfile(candidates(fileIndex).folder,candidates(fileIndex).name);
            try
                previous=load(trialFile,'search_state');
            catch
                continue;
            end
            if isfield(previous,'search_state') && isequaln(previous.search_state.fingerprint,fingerprint)
                cfg.resume_file=trialFile;break;
            end
        end
    end
    if ~isempty(cfg.resume_file)
        loaded=load(cfg.resume_file,'search_state');
        if ~isfield(loaded,'search_state') || ~isequaln(loaded.search_state.fingerprint,fingerprint)
            error('RCDesigner:IncompatibleResume','续算文件的数量、精度或约束与本次设置不一致。');
        end
        state=loaded.search_state;jobs=state.jobs;families=state.families;stats=state.stats;pending=state.pending;
        bestGenes=state.bestGenes;bestValue=state.bestValue;scanCursor=state.scanCursor;
        scanExhausted=state.scanExhausted;completed=state.completed;generationHistory=state.generationHistory;
        for jj=1:numel(state.seen_angles),seenAngles(state.seen_angles{jj})=true;end
        for jj=1:numel(state.evaluated),evaluated(state.evaluated{jj})=state.evaluated_values{jj};end
        rng(state.rng_state);
        if isfield(state,'multiobjective_version') && state.multiobjective_version==1
            paretoArchive=state.pareto_archive;directionSources=state.direction_sources;
            multiobjectiveHistory=state.multiobjective_history;
            RefreshTradeoff();
        else
            oldKeys=keys(evaluated);
            for migrationIndex=1:numel(oldKeys)
                key=oldKeys{migrationIndex};value=evaluated(key);
                if ~isfinite(value),continue;end
                k=sscanf(key,'%d,')';
                [B,~]=Thruster_reconfig(k.*units,params);
                [~,cc]=Thruster_invocation(zeros(3,1),zeros(3,1),params.F_max*B,[],cp);
                Observe(k,value,cc,[]);
            end
        end
    else
        Consider(seed);
        AddDirection(seedAng,seedPos);
        for aa=[30,60,120]
            k=seed;
            for mm=1:m
                ii=4*(mm-1);directionSign=1-2*mod(mm-1,2);
                extra=max(0,mm-2);
                k(ii+(1:4))=[round((.8-.1*extra)*ymax),directionSign*round((.4-.05*extra)*zmax), ...
                    mod(round((directionSign*aa+17*extra)/cfg.angle_step_deg),amax+1),round((60+4*extra)/cfg.angle_step_deg)];
            end
            k=min(ub,max(lb,k));Consider(k);AddDirection(k(angIndex),k(posIndex)');
        end
    end
    referenceParams=params;
    for referenceField={'B_all','r_all'}
        if isfield(referenceParams,referenceField{1}),referenceParams=rmfield(referenceParams,referenceField{1});end
    end
    referenceSeed=min(ub,max(lb,round(Build_Invocation_Seed(referenceParams,lb.*units,ub.*units)./units)));
    Consider(referenceSeed);AddDirection(referenceSeed(angIndex),referenceSeed(posIndex)');
    milpOptions=optimoptions('intlinprog','Display','off','MaxTime',cfg.family_time_limit, ...
        'ConstraintTolerance',1e-9, ...
        'RelativeGapTolerance',1e-6);
    perRound=max(1,ceil(cfg.population_size/100));
    for roundIndex=1:cfg.max_generations
        generation=completed+roundIndex;
        if ~scanExhausted
            AddDirection(scanCursor,seedPos);
            [scanCursor,scanExhausted]=Advance(scanCursor,aub+1,alb);
        end
        if isempty(directionSources)
            baseAng=seedAng;basePos=seedPos;
        else
            [~,sourceIndex]=min([directionSources.visits]);
            directionSources(sourceIndex).visits=directionSources(sourceIndex).visits+1;
            front=directionSources(sourceIndex).pareto;
            pick=1+mod(directionSources(sourceIndex).visits-1,numel(front));
            baseGenes=front(pick).integer_opt;baseAng=baseGenes(angIndex);basePos=baseGenes(posIndex)';
        end
        if mod(generation,3)==0
            baseAng=referenceSeed(angIndex);basePos=referenceSeed(posIndex)';
        end
        mutation=baseAng;
        if mod(generation,4)==0
            mutation=floor(rand(1,np).*(aub+1));
        else
            slot=randi(np);amount=randi(max(1,round(15/cfg.angle_step_deg)))*(2*(rand>.5)-1);
            if mod(slot,2)==0
                mutation(baseAng==baseAng(slot) & mod(1:np,2)==0)=baseAng(slot)+amount;
            else
                for jj=1:2:np
                    if mod(baseAng(jj)-baseAng(slot),amax+1)==0,mutation(jj)=baseAng(jj)+amount;
                    elseif mod(baseAng(jj)+baseAng(slot),amax+1)==0,mutation(jj)=baseAng(jj)-amount;end
                end
            end
            mutation(1:2:end)=mod(mutation(1:2:end),amax+1);mutation=min(aub,max(alb,mutation));
        end
        AddDirection(mutation,basePos);
        for attempt=1:perRound
            active=find(~[jobs.exhausted]);retry=0;
            if ~isempty(pending) && (isempty(active) || mod(generation+attempt,3)==0)
                retry=1+mod(generation+attempt-1,numel(pending));ji=pending(retry).job;
                job=jobs(ji);ids=pending(retry).ids;pending(retry).attempts=pending(retry).attempts+1;
            else
                if isempty(active),break;end
                visits=[jobs(active).visits];[~,pick]=min(visits);ji=active(pick);
                job=jobs(ji);ids=zeros(1,7);
                for ch=1:7,ids(ch)=job.options{ch}(job.cursor(ch));end
                [jobs(ji).cursor,jobs(ji).exhausted]=Advance(job.cursor,cellfun(@numel,job.options),ones(1,7));
            end
            jobs(ji).visits=jobs(ji).visits+1;stats.families_attempted=stats.families_attempted+1;
            model=PositionModel(job,ids);
            familyFound=false;
            for sample=1:cfg.position_samples_per_family
                stats.position_solves=stats.position_solves+1;
                [position,flag]=SolvePosition(model,job.seed_position,sample);
                if isempty(position)
                    if flag==-2,stats.solver_infeasible=stats.solver_infeasible+1;
                    else,stats.undetermined=stats.undetermined+1;end
                    break;
                end
                k=zeros(1,n);k(angIndex)=job.angles;k(posIndex)=position;
                [valid,value]=Consider(k);
                if valid,RecordFamily(ids,k,value,model);familyFound=true;
                else,stats.undetermined=stats.undetermined+1;end
            end
            if ~familyFound
                stats.undetermined=stats.undetermined+1;
                if retry==0,pending(end+1)=struct('job',ji,'ids',ids,'attempts',1);end
            elseif retry>0,pending(retry)=[];end
        end
        generationHistory(end+1,:)=[generation,bestValue];
        if ~isempty(paretoArchive)
            [choice,distances]=Tradeoff_Choice(paretoArchive);
            multiobjectiveHistory(end+1,:)=[generation,-bestValue,paretoArchive(choice).minimum_thruster_sum,distances(choice)];
        end
        Notify(generation);
    end
    completed=completed+cfg.max_generations;
    search_state=Snapshot();
    if isempty(bestGenes)
        checkpoint='';
        if cfg.save_result
            if ~isfolder(cfg.output_dir),mkdir(cfg.output_dir);end
            checkpoint=fullfile(cfg.output_dir,['Structure_search_',char(datetime('now','Format','yyyyMMdd_HHmmss_SSS')),'_pending.mat']);
            save(checkpoint,'search_state');
        end
        error('RCDesigner:StructureUndetermined','本轮未找到同时满足精度、标况固定组及原布局差异约束的布局，不能据此判定无解。续算文件：%s',checkpoint);
    end
    RefreshTradeoff();
    x=bestGenes.*units;[B_opt,r_opt]=Thruster_reconfig(x,params);
    if isempty(bestMargins),bestMargins=Hardware_Margins(B_opt,params);end
    [selectedParetoIndex,tradeoffDistances,normalizedObjectives]=Tradeoff_Choice(paretoArchive);
    selectedTradeoff=paretoArchive(selectedParetoIndex);
    for candidateIndex=1:numel(paretoArchive)
        paretoArchive(candidateIndex).x_opt=paretoArchive(candidateIndex).integer_opt.*units;
        [frontB,frontR]=Thruster_reconfig(paretoArchive(candidateIndex).x_opt,params);
        paretoArchive(candidateIndex).B_opt=frontB;paretoArchive(candidateIndex).r_opt=frontR;
        paretoArchive(candidateIndex).reference_difference=Reference_Difference(frontB,frontR,referenceB,referenceR,cfg);
        paretoArchive(candidateIndex).compromise_distance=tradeoffDistances(candidateIndex);
        paretoArchive(candidateIndex).normalized_objectives=normalizedObjectives(candidateIndex,:);
    end
    verify=params;verify.strict_group_contract=contract;verify.continuous_capability_only=true;
    verify.alloc_mode='joint_optimization';verify.allocation_strategy='joint_optimization';
    [~,actual]=Thruster_invocation(zeros(3,1),zeros(3,1),params.F_max*B_opt,[],verify);
    if ~actual.table_selection.complete_directions || ...
            actual.table_selection.objective~=selectedTradeoff.minimum_thruster_sum
        error('RCDesigner:StructureVerification','最终布局的12方向固定组或最少台数未通过实际调用器复核，未保存为合格布局。');
    end
    message=sprintf('已验证标况12方向固定组；折中布局控制能力指标%.8g、最少调用台数总和%d；保留%d个非支配候选。搜索尚未穷尽，未证明全局最优。', ...
        selectedTradeoff.control_capacity,selectedTradeoff.minimum_thruster_sum,numel(paretoArchive));
    output=struct('generations',completed,'funccount',stats.hardware_evaluations, ...
        'restart_count',0,'message',message,'algorithm','direction_catalog_integer_position_search');
    result=struct('B_opt',B_opt,'r_opt',r_opt,'x_opt',x,'integer_opt',bestGenes, ...
        'fval',bestValue,'source',"structure_search",'status',"feasible_search_incomplete", ...
        'feasible',true,'exitflag',0,'output',output,'elapsed_time',toc(started), ...
        'thruster_count',n,'base_thruster_count',m,'pair_count',n/2, ...
        'parameterization',"strict_centrosymmetric_four_thruster_module", ...
        'position_step_mm',cfg.position_step_mm,'angle_step_deg',cfg.angle_step_deg, ...
        'hardware_margins',bestMargins,'hardware_reconfigurable_all_cases',all(bestMargins(:)>0), ...
        'margin_method',"analytic_generator_support",'optimization_variable_count',n, ...
        'integer_encoding',"y_z_alpha_beta",'restart_count',0,'generation_history',generationHistory, ...
        'nominal_fixed_groups_complete',true,'nominal_group_counts',bestCatalog.counts, ...
        'reference_difference',Reference_Difference(B_opt,r_opt,referenceB,referenceR,cfg), ...
        'control_capacity',selectedTradeoff.control_capacity, ...
        'minimum_thruster_sum',selectedTradeoff.minimum_thruster_sum, ...
        'minimum_thruster_counts',selectedTradeoff.minimum_thruster_counts, ...
        'pareto_front',paretoArchive,'selected_pareto_index',selectedParetoIndex, ...
        'compromise_distance',tradeoffDistances(selectedParetoIndex), ...
        'tradeoff_rule',"equal_normalized_distance_to_observed_ideal_ties_prefer_fewer_thrusters", ...
        'multiobjective_history',multiobjectiveHistory,'direction_source_count',numel(directionSources), ...
        'families',families,'pending_family_count',numel(pending),'search_statistics',stats,'search_complete',false, ...
        'global_optimum_proven',false,'family_definition',"calling_table_witness_with_fixed_angle_position_slices", ...
        'candidate_group_count',groupCount,'families_per_round',perRound, ...
        'budget_semantics',"population_size_controls_structure_trials_max_generations_controls_rounds", ...
        'representative_axes',rows,'representative_signs',signs, ...
        'resumed_from',string(cfg.resume_file),'output_file',"",'message',string(message));
    savedConfig=cfg;savedConfig.progress_callback=[];result.constraints=savedConfig;
    if cfg.save_result
        if ~isfolder(cfg.output_dir),mkdir(cfg.output_dir);end
        output_file=fullfile(cfg.output_dir,['Optim_data_',char(datetime('now','Format','yyyyMMdd_HHmmss_SSS')),'_structure.mat']);
        result.output_file=string(output_file);x_opt=x;integer_opt=bestGenes;fval=bestValue;saved=result;
        pareto_front=result.pareto_front;
        save(output_file,'B_opt','r_opt','x_opt','integer_opt','fval','saved','search_state','pareto_front');
    end

    function [valid,value]=Consider(k)
        % 仅评价精度、安装及12方向调用条件全部通过的布局。
        k=round(k);key=sprintf('%d,',k);valid=false;value=Inf;
        if isKey(evaluated,key),stats.cache_hits=stats.cache_hits+1;value=evaluated(key);valid=isfinite(value);return;end
        evaluated(key)=Inf;
        if any(k<lb | k>ub),return;end
        [B,R]=Thruster_reconfig(k.*units,params);
        if cfg.exclude_reference_similarity
            difference=Reference_Difference(B,R,referenceB,referenceR,cfg);
            if difference.applied && difference.score<1-1e-10,return;end
        end
        delta=round(R(:,pairs(:,1))/step)-round(R(:,pairs(:,2))/step);distance=sum(delta.^2,1);
        if cfg.min_install_distance>0
            if any(distance<(cfg.min_install_distance/step)^2-1e-8),return;end
        else
            same=distance==0;
            if any(same) && any(sum((B(1:3,pairs(same,1))-B(1:3,pairs(same,2))).^2,1)<=1e-20),return;end
        end
        if cfg.min_install_angle_deg>0 && any(sum(B(1:3,pairs(:,1)).*B(1:3,pairs(:,2)),1)>cosd(cfg.min_install_angle_deg)+1e-10),return;end
        [~,cc]=Thruster_invocation(zeros(3,1),zeros(3,1),params.F_max*B,[],cp);
        if ~all(cc.counts(:)>0),return;end
        plain=cp;plain=rmfield(plain,'strict_group_contract');
        [~,ordinary]=Thruster_invocation(zeros(3,1),zeros(3,1),params.F_max*B,[],plain);
        if ~all(ordinary.counts(:)>0),return;end
        margin=Hardware_Margins(B,params);value=-sum(margin(:).^2);
        if ~isfinite(value),return;end
        valid=true;evaluated(key)=value;stats.verified_layouts=stats.verified_layouts+1;stats.hardware_evaluations=stats.hardware_evaluations+1;
        Observe(k,value,cc,margin);
    end

    function Observe(k,value,cc,margin)
        % 同时维护全局折中候选和各调用结构的独立搜索分支。
        minimum=zeros(6,2);sourceIds=zeros(1,7);
        [B,~]=Thruster_reconfig(k.*units,params);W=params.F_max*B*masks;
        for ax=1:6
            for dc=1:2
                validIds=find(cc.valid(:,ax+6*(dc-1)));
                if isempty(validIds),return;end
                minimum(ax,dc)=min(sizes(validIds));
            end
        end
        for ch=1:7
            dc=1+(signs(ch)>0);validIds=find(cc.valid(:,rows(ch)+6*(dc-1)));
            validIds=validIds(sizes(validIds)==minimum(rows(ch),dc));
            [~,pick]=max(signs(ch)*W(rows(ch),validIds));sourceIds(ch)=validIds(pick);
        end
        candidate=struct('integer_opt',k,'control_capacity',-value, ...
            'minimum_thruster_sum',sum(minimum(:)),'minimum_thruster_counts',minimum, ...
            'nominal_group_counts',cc.counts,'hardware_margins',margin);
        paretoArchive=Update_Tradeoff_Archive(paretoArchive,candidate);
        sourceKey=sprintf('%d,',sourceIds);sourceIndex=find(strcmp({directionSources.key},sourceKey),1);
        if isempty(sourceIndex)
            directionSources(end+1)=struct('key',sourceKey,'pareto',candidate,'visits',0);
        else
            directionSources(sourceIndex).pareto=Update_Tradeoff_Archive(directionSources(sourceIndex).pareto,candidate);
        end
        RefreshTradeoff();
    end

    function RefreshTradeoff()
        % 从当前非支配前沿选择两个指标等权归一化的折中布局。
        if isempty(paretoArchive),return;end
        choice=Tradeoff_Choice(paretoArchive);selected=paretoArchive(choice);
        bestGenes=selected.integer_opt;bestValue=-selected.control_capacity;bestMargins=selected.hardware_margins;
        bestCatalog=struct('counts',selected.nominal_group_counts);
    end

    function AddDirection(angles,position)
        % 按必要力分量与力矩区间条件构造待解调用表。
        key=sprintf('%d,',angles);if isKey(seenAngles,key),return;end
        seenAngles(key)=true;stats.direction_sets=stats.direction_sets+1;
        k=zeros(1,n);k(angIndex)=angles;
        [B,~]=Thruster_reconfig(k.*units,params);base=params.F_max*B./ref;
        basis=zeros(6,n,np);
        for jj=1:np
            trial=k;trial(posIndex(jj))=1;
            [Bj,~]=Thruster_reconfig(trial.*units,params);basis(:,:,jj)=params.F_max*Bj./ref-base;
        end
        if cfg.min_install_angle_deg>0 && any(sum(B(1:3,pairs(:,1)).*B(1:3,pairs(:,2)),1)>cosd(cfg.min_install_angle_deg)+1e-10)
            stats.force_excluded_direction_sets=stats.force_excluded_direction_sets+1;return;
        end
        w0=base*masks;lo=w0;hi=w0;near=w0;
        for jj=1:np
            W=basis(:,:,jj)*masks;
            lo=lo+min(W*plb(jj),W*pub(jj));hi=hi+max(W*plb(jj),W*pub(jj));near=near+W*position(jj);
        end
        options=cell(1,7);
        for ch=1:7
            ax=rows(ch);other=setdiff(1:6,ax);
            possible=all(lo(other,:)<=cfg.pure_tolerance & hi(other,:)>=-cfg.pure_tolerance,1);
            if signs(ch)>0,possible=possible & hi(ax,:)>=cfg.min_axis_capacity;
            else,possible=possible & -lo(ax,:)>=cfg.min_axis_capacity;end
            ids=find(possible);
            if isempty(ids),stats.force_excluded_direction_sets=stats.force_excluded_direction_sets+1;return;end
            merit=vecnorm(near(other,ids),2,1)'+max(0,cfg.min_axis_capacity-signs(ch)*near(ax,ids)');
            [~,order]=sortrows([merit,sizes(ids)'],[1,2]);options{ch}=ids(order);
        end
        jobs(end+1)=struct('angles',angles,'seed_position',position,'base',base,'basis',basis, ...
            'options',{options},'cursor',ones(1,7),'exhausted',false,'visits',0);
    end

    function model=PositionModel(job,ids)
        % 将选定组的解耦条件展开为整数位置线性约束。
        C=zeros(35,np);d=zeros(35,1);H=zeros(7,np);h=zeros(7,1);offset=0;
        for ch=1:7
            mask=masks(:,ids(ch));w=job.base*mask;T=zeros(6,np);
            for jj=1:np,T(:,jj)=job.basis(:,:,jj)*mask;end
            ax=rows(ch);other=setdiff(1:6,ax);I=offset+(1:5);offset=offset+5;
            C(I,:)=T(other,:);d(I)=-w(other);H(ch,:)=signs(ch)*T(ax,:);h(ch)=signs(ch)*w(ax);
        end
        model=struct('coupling_matrix',C,'coupling_rhs',d,'target_matrix',H,'target_offset',h, ...
            'lower',plb,'upper',pub,'position_step_mm',cfg.position_step_mm, ...
            'direction_integer',job.angles,'pure_tolerance',cfg.pure_tolerance,'min_axis_capacity',cfg.min_axis_capacity);
    end

    function [position,flag]=SolvePosition(model,origin,sample)
        % 在线性调用约束内求取整数安装点并改变族内搜索方向。
        C=model.coupling_matrix;d=model.coupling_rhs;H=model.target_matrix;h=model.target_offset;
        if sample==1 && all(origin>=plb & origin<=pub) && ...
                all(abs(C*origin-d)<=cfg.pure_tolerance) && all(H*origin+h>=cfg.min_axis_capacity)
            position=origin;flag=1;return;
        end
        A=[C;-C;-H];b=[d+cfg.pure_tolerance;-d+cfg.pure_tolerance;h-cfg.min_axis_capacity];
        if sample==1
            objective=[zeros(np,1);ones(np,1)];
            A=[A,zeros(size(A));eye(np),-eye(np);-eye(np),-eye(np)];
            b=[b;origin;-origin];lo=[plb;zeros(np,1)];up=[pub;pub-plb];
        else
            objective=randn(np,1);lo=plb;up=pub;
        end
        try
            [solution,~,flag]=intlinprog(objective,1:np,A,b,[],[],lo,up,milpOptions);
        catch exception
            if strcmp(exception.identifier,'MATLAB:OperationTerminated'),rethrow(exception);end
            error('RCDesigner:StructureSolver','位置整数求解失败：%s',exception.message);
        end
        position=[];
        if isempty(solution),return;end
        u=round(solution(1:np));
        if any(u<plb | u>pub) || any(abs(C*u-d)>cfg.pure_tolerance*1.01) || ...
                any(H*u+h<cfg.min_axis_capacity-cfg.pure_tolerance),return;end
        position=u;
    end

    function RecordFamily(ids,k,value,model)
        % 记录调用表见证及其固定角度下的位置关系。
        key=sprintf('%d,',ids);index=find(strcmp({families.key},key),1);
        if isempty(index)
            groups=cell(1,7);for jj=1:7,groups{jj}=find(masks(:,ids(jj)))';end
            families(end+1)=struct('key',key,'groups',{groups},'representative_axes',rows, ...
                'representative_signs',signs,'direction_samples',1,'best_value',value,'best_genes',k,'position_model',model);
        else
            families(index).direction_samples=families(index).direction_samples+1;
            if value<families(index).best_value
                families(index).best_value=value;families(index).best_genes=k;families(index).position_model=model;
            end
        end
    end

    function Notify(generation)
        % 向原界面回报搜索轮次与当前最好结果。
        if isa(cfg.progress_callback,'function_handle')
            cfg.progress_callback(struct('Stage','structure','Generation',generation, ...
                'MaxGenerations',completed+cfg.max_generations,'Best',bestValue,'RestartCount',0, ...
                'Elapsed',toc(started),'FamiliesAttempted',stats.families_attempted, ...
                'VerifiedFamilies',numel(families),'ParetoCount',numel(paretoArchive)));
        end
    end

    function state=Snapshot()
        % 保存未遍历完的调用表游标与已验证结果供续算。
        state=struct('fingerprint',fingerprint,'jobs',jobs,'families',families,'pending',pending,'stats',stats, ...
            'bestGenes',bestGenes,'bestValue',bestValue,'scanCursor',scanCursor, ...
            'scanExhausted',scanExhausted,'completed',completed,'generationHistory',generationHistory, ...
            'seen_angles',{keys(seenAngles)},'evaluated',{keys(evaluated)},'evaluated_values',{values(evaluated)}, ...
            'rng_state',rng,'search_complete',false,'global_optimum_proven',false, ...
            'multiobjective_version',1,'pareto_archive',paretoArchive, ...
            'direction_sources',directionSources,'multiobjective_history',multiobjectiveHistory);
    end
end

function [next,exhausted]=Advance(current,counts,lower)
    % 以混合进制游标逐一遍历有限候选组合。
    next=current;exhausted=false;
    for jj=numel(current):-1:1
        if next(jj)<lower(jj)+counts(jj)-1,next(jj)=next(jj)+1;return;end
        next(jj)=lower(jj);
    end
    exhausted=true;
end

function archive=Empty_Tradeoff_Archive()
    % 建立控制能力与最少调用台数的候选前沿。
    archive=struct('integer_opt',{},'control_capacity',{},'minimum_thruster_sum',{}, ...
        'minimum_thruster_counts',{},'nominal_group_counts',{},'hardware_margins',{});
end

function archive=Update_Tradeoff_Archive(archive,candidate)
    % 删除被支配候选，同一台数总和仅保留控制能力最大的布局。
    if isempty(archive),archive=candidate;return;end
    capacity=[archive.control_capacity];counts=[archive.minimum_thruster_sum];
    if any(capacity>=candidate.control_capacity & counts<=candidate.minimum_thruster_sum),return;end
    remove=candidate.control_capacity>=capacity & candidate.minimum_thruster_sum<=counts;
    archive(remove)=[];archive(end+1)=candidate;
    [~,order]=sort([archive.minimum_thruster_sum]);archive=archive(order);
end

function [choice,distances,losses]=Tradeoff_Choice(archive)
    % 选择距当前前沿理想点最近的等权折中点，平局优先较少台数。
    capacity=[archive.control_capacity]';counts=[archive.minimum_thruster_sum]';
    capRange=max(capacity)-min(capacity);countRange=max(counts)-min(counts);
    losses=zeros(numel(archive),2);
    if capRange>0,losses(:,1)=(max(capacity)-capacity)/capRange;end
    if countRange>0,losses(:,2)=(counts-min(counts))/countRange;end
    distances=sqrt(sum(losses.^2,2)/2);candidates=find(distances<=min(distances)+1e-12);
    [~,order]=sortrows([counts(candidates),-capacity(candidates)],[1,2]);choice=candidates(order(1));
end

function result=Reference_Difference(B,R,referenceB,referenceR,cfg)
    % 以最佳编号匹配计算相对原布局的位置和方向差异。
    n=size(B,2);result=struct('applied',false,'score',Inf,'position_rms_mm',NaN,'angle_rms_deg',NaN,'matching',[]);
    if n~=size(referenceB,2),return;end
    D=B(1:3,:)./max(vecnorm(B(1:3,:),2,1),1e-12);
    D0=referenceB(1:3,:)./max(vecnorm(referenceB(1:3,:),2,1),1e-12);
    angle=acosd(max(-1,min(1,D'*D0)));position=zeros(n);
    for i=1:n,position(i,:)=sum((R(:,i)-referenceR).^2,1)*1e6;end
    cost=position/cfg.reference_position_scale_mm^2+angle.^2/cfg.reference_angle_scale_deg^2;
    matching=Minimum_Assignment(cost);indices=sub2ind([n,n],(1:n)',matching);
    result.applied=true;result.score=sqrt(mean(cost(indices)));
    result.position_rms_mm=sqrt(mean(position(indices)));result.angle_rms_deg=sqrt(mean(angle(indices).^2));
    result.matching=matching;
end

function matching=Minimum_Assignment(cost)
    % 用匈牙利算法消除推力器重新编号对差异判断的影响。
    n=size(cost,1);u=zeros(n+1,1);v=u;p=u;way=u;
    for i=1:n
        p(1)=i;j0=1;minimum=inf(n+1,1);used=false(n+1,1);
        while true
            used(j0)=true;i0=p(j0);delta=Inf;j1=0;
            for j=2:n+1
                if used(j),continue;end
                current=cost(i0,j-1)-u(i0+1)-v(j);
                if current<minimum(j),minimum(j)=current;way(j)=j0;end
                if minimum(j)<delta,delta=minimum(j);j1=j;end
            end
            for j=1:n+1
                if used(j),u(p(j)+1)=u(p(j)+1)+delta;v(j)=v(j)-delta;
                else,minimum(j)=minimum(j)-delta;end
            end
            j0=j1;if p(j0)==0,break;end
        end
        while j0~=1,j1=way(j0);p(j0)=p(j1);j0=j1;end
    end
    matching=zeros(n,1);for j=2:n+1,matching(p(j))=j-1;end
end

%{
function result = Optim_Algorithm(params, cfg)
    % 采用整数遗传算法优化布局，并在停滞后重新探索。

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

    if abs(180/cfg.angle_step_deg-round(180/cfg.angle_step_deg))>1e-8
        error('RCDesigner:IncompatibleAngleStep','对称模块要求方向步长能整除180度，例如1、0.5或0.1度。');
    end
    if abs(cfg.x_face/positionStep-round(cfg.x_face/positionStep))>1e-8
        error('RCDesigner:IncompatibleFaceStep','固定X安装坐标也必须是位置步长的整数倍。');
    end
    yTicks=floor(cfg.y_max/positionStep+1e-10);
    zTicks=floor(cfg.z_max/positionStep+1e-10);
    alphaTicks=round(360/cfg.angle_step_deg)-1;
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

    siteCount=yTicks*(2*zTicks+1)+zTicks;
    if cfg.min_install_distance>0 && siteCount<modules
        error('RCDesigner:InsufficientInstallationSites','安装网格不足以放置满足最小间距的对称模块。');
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
            'Exitflag',segmentExit,'Best',bestValue,'Message',segmentOutput.message);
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
        restarts(end+1)=details;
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
        result.output_file=string(output_file); x_opt=x; saved=result;
        integer_opt=result.integer_opt;
        save(output_file,'B_opt','r_opt','x_opt','integer_opt','fval','saved');
    end

    function x=Decode(k)
        % 将整数档位换算为位置和角度参数。
        x=round(k).*units;
    end

    function value=Objective(k)
        % 计算布局优化的目标函数值。
        B=Thruster_reconfig(Decode(k),params);
        capabilities=Hardware_Margins(B,params);
        value=-sum(capabilities(:).^2);
        if ~isfinite(value), error('RCDesigner:GAEvaluation','硬件包络评价未得到有限值。'); end
    end

    function [c,ceq]=Constraints(k)
        % 零间距时禁止同位置同方向，正间距时检查安装距离。
        [B,r]=Thruster_reconfig(Decode(k),params);
        ticks=round(r/positionStep);
        delta=ticks(:,pairs(:,1))-ticks(:,pairs(:,2));
        distanceSquared=sum(delta.^2,1);
        ceq=[];
        if cfg.min_install_distance>0
            c=((cfg.min_install_distance/positionStep)^2-distanceSquared)';
        else
            samePosition=distanceSquared==0;
            repeated=false(size(samePosition));
            if any(samePosition)
                coincidentPairs=pairs(samePosition,:);
                directionDelta=B(1:3,coincidentPairs(:,1))-B(1:3,coincidentPairs(:,2));
                repeated(samePosition)=sum(directionDelta.^2,1)<=1e-20;
            end
            c=2*double(repeated')-1;
        end
        if cfg.min_install_angle_deg>0
            c=[c;(sum(B(1:3,pairs(:,1)).*B(1:3,pairs(:,2)),1)-cosd(cfg.min_install_angle_deg))'];
        end
    end

    function [next,details]=Reexplore(population,scores)
        % 保留最好布局并更新部分种群以恢复搜索。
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
        % 记录累计迭代进度和历次最优目标值。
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

%}

function margins=Hardware_Margins(B,params)
    % 计算标况和各单台故障下的硬件包络裕度。

    margins=zeros(params.Num+1,2);
    for fault=0:params.Num
        faults=[]; if fault>0, faults=fault; end
        cap=Reconfig_eval('hardware_margin',params,B,faults);
        margins(fault+1,:)=[cap.ForceMargin,cap.TorqueMargin];
    end
end

function [B_all, r] = Thruster_reconfig(x, params)
    % 由对称模块参数生成推力器位置和控制矩阵。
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

function seed = Build_Invocation_Seed(params, lb, ub)
    % 根据现有布局生成优化初始个体。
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
