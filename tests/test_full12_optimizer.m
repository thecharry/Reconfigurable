function tests=test_full12_optimizer
% 遗传算法恢复后的接口、数据与安装约束回归。
    tests=functiontests(localfunctions);
end
function setupOnce(t)
    t.applyFixture(matlab.unittest.fixtures.PathFixture(fileparts(fileparts(mfilename('fullpath')))));
end
function testRealGeneticAlgorithmResultAndHardwareObjective(t)
    assumeTrue(t,exist('ga','file')==2);
    folder=t.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
    p=struct('Num',4,'F_max',2,'T',.001,'t_min',100,'alloc_mode','joint_optimization');
    cfg=struct('population_size',4,'max_generations',1,'save_result',true, ...
        'output_dir',folder.Folder,'y_max',.4,'z_max',.4);
    r=Optim_Algorithm(p,cfg);
    verifyEqual(t,r.source,"ga"); verifyTrue(t,r.feasible);
    verifyEqual(t,r.margin_method,"analytic_generator_support");
    verifySize(t,r.B_opt,[6,4]); verifySize(t,r.r_opt,[3,4]);
    verifyEqual(t,r.B_opt(4:6,:),cross(r.r_opt,r.B_opt(1:3,:),1),'AbsTol',1e-10);
    verifyEqual(t,r.fval,-sum(r.hardware_margins(:).^2),'AbsTol',1e-8);
    verifyFalse(t,r.hardware_reconfigurable_all_cases);
    verifyTrue(t,isfile(r.output_file));
    data=load(r.output_file); verifyEqual(t,data.B_opt,r.B_opt); verifyEqual(t,data.saved.source,"ga");
    for i=1:3
        for j=i+1:4, verifyGreaterThanOrEqual(t,norm(r.r_opt(:,i)-r.r_opt(:,j)),1e-6-1e-8); end
    end
end

function testAnalyticMarginsMatchIndependentSwitchHullForEveryFault(t)
    stream=RandStream('mt19937ar','Seed',7421);
    p=struct('F_max',10);
    for sample=1:8
        r=randn(stream,3,12); d=randn(stream,3,12); d=d./vecnorm(d);
        if mod(sample,2)==0
            % 同时覆盖原点严格在内部的中心对称包络。
            d(:,7:12)=-d(:,1:6); r(:,7:12)=r(:,1:6);
        end
        B=[d;cross(r,d,1)];
        for fault=0:12
            faults=[]; if fault>0, faults=fault; end
            actual=Reconfig_eval('hardware_margin',p,B,faults);
            healthy=setdiff(1:12,faults);
            G=p.F_max*B(:,healthy);
            verifyEqual(t,actual.ForceMargin,referenceHullMargin(G(1:3,:)),'AbsTol',1e-8);
            verifyEqual(t,actual.TorqueMargin,referenceHullMargin(G(4:6,:)),'AbsTol',1e-8);
            verifyFalse(t,isfield(actual,'Points'));
            verifyFalse(t,isfield(actual,'States'));
        end
    end
end

function testAnalyticMarginsHandleDegeneracyAndOriginBoundary(t)
    p=struct('F_max',2);
    matrices={zeros(3,4),[eye(3),zeros(3,1)], ...
        [1,-1,0,0;0,0,1,-1;0,0,0,0], ...
        [eye(3),-eye(3),zeros(3,1),[1;0;0]], ...
        [eye(3),-eye(3),[1;1e-11;0]]};
    for k=1:numel(matrices)
        G=matrices{k}; B=[G;G];
        a=Reconfig_eval('hardware_margin',p,B,[]);
        verifyEqual(t,a.ForceMargin,referenceHullMargin(2*G),'AbsTol',1e-8);
        b=Reconfig_eval('hardware_margin',p,B,1:size(B,2));
        verifyEqual(t,[b.ForceMargin,b.TorqueMargin],[0,0]);
    end
    B=[eye(3),-eye(3)]; B=[B;B];
    a=Reconfig_eval('hardware_margin',p,B,[]);
    p.F_max=6; b=Reconfig_eval('hardware_margin',p,B,[]);
    verifyEqual(t,[a.ForceMargin,a.TorqueMargin],[2,2],'AbsTol',1e-10);
    verifyEqual(t,b.ForceMargin,3*a.ForceMargin,'AbsTol',1e-10);
end

function margin=referenceHullMargin(G)
% 独立旧算法仅作为测试基准，生产优化不再使用该路径。
    bits=dec2bin(0:2^size(G,2)-1)-'0'; points=bits*G'; margin=0;
    scale=max(abs(points),[],'all');
    if isempty(scale) || scale==0, return; end
    P=points/scale;
    if rank(P-mean(P,1),1e-10)<3, return; end
    faces=convhulln(P);
    normals=cross(P(faces(:,2),:)-P(faces(:,1),:),P(faces(:,3),:)-P(faces(:,1),:),2);
    bounds=sum(normals.*P(faces(:,1),:),2);
    flip=normals*mean(P,1)'>bounds;
    bounds(flip)=-bounds(flip);
    lengths=vecnorm(normals,2,2); valid=lengths>1e-14;
    margin=max(0,min(bounds(valid)./lengths(valid))*scale);
    if margin<=1e-9*scale, margin=0; end
end
function testTwelveThrusterGAHasNoStrictSearchDependencies(t)
    assumeTrue(t,exist('ga','file')==2);
    p=struct('Num',12,'F_max',1);
    cfg=struct('population_size',4,'max_generations',1,'save_result',false);
    r=Optim_Algorithm(p,cfg);
    verifySize(t,r.B_opt,[6,12]); verifySize(t,r.hardware_margins,[13,2]);
    verifyFalse(t,isfield(r,'boundary_only'));
    verifyEqual(t,r.optimization_variable_count,12);
    verifySize(t,r.integer_opt,[1,12]);
    verifyEqual(t,r.integer_encoding,"y_z_alpha_beta");
    verifyEqual(t,size(unique(round(r.r_opt'/.001),'rows'),1),12);
    verifyEqual(t,r.output_file,""); verifyFalse(t,isfield(r,'solver_evidence'));
    verifyTrue(t,all(isfinite(r.hardware_margins(:))));
    verifyEqual(t,r.integer_opt,round(r.integer_opt));
    verifyLessThan(t,max(abs(r.r_opt(:)/.001-round(r.r_opt(:)/.001))),1e-8);
    angles=rad2deg(reshape(r.x_opt,4,[])');
    verifyLessThan(t,max(abs(angles(:,3:4)-round(angles(:,3:4))),[],'all'),1e-8);
    verifyEqual(t,rad2deg(r.constraints.alpha_range),[0,359],'AbsTol',1e-10);
end
function testInvalidSettingsAreNotReplacedByOldData(t)
    p=struct('Num',12,'F_max',10);
    verifyError(t,@()Optim_Algorithm(p,struct('population_size',3)),'MATLAB:notGreaterEqual');
    verifyError(t,@()Optim_Algorithm(p,struct('angle_step_deg',7)),'RCDesigner:IncompatibleAngleStep');
    verifyError(t,@()Optim_Algorithm(p,struct('position_step_mm',3)),'RCDesigner:IncompatibleFaceStep');
end

function testCustomGridSnapsBoundsInwardAndKeepsExactAngles(t)
    p=struct('Num',4,'F_max',1);
    cfg=struct('population_size',4,'max_generations',1,'save_result',false, ...
        'position_step_mm',2.5,'angle_step_deg',.5,'y_max',.601,'z_max',.603);
    r=Optim_Algorithm(p,cfg);
    verifyLessThan(t,max(abs(r.r_opt(:)/.0025-round(r.r_opt(:)/.0025))),1e-8);
    x=reshape(r.x_opt,4,[])';
    verifyLessThan(t,max(abs(rad2deg(x(:,3:4))/.5-round(rad2deg(x(:,3:4))/.5)),[],'all'),1e-8);
    verifyEqual(t,r.constraints.position_a_range,[0,.6],'AbsTol',1e-12);
    verifyEqual(t,r.constraints.position_b_range,[-.6025,.6025],'AbsTol',1e-12);
end

function testFullSurfaceIncludesInteriorAndRejectsInsufficientGrid(t)
    p=struct('Num',4,'F_max',1);
    % 单模块的三个维度裕度均为0，故可用内部初始个体验证其未被投影到边界。
    d=[-1;1;1]/sqrt(3); r=[2,.2,.1]';
    p.B_all=repmat([d;cross(r,d)],1,4); p.r_all=repmat(r,1,4);
    cfg=struct('population_size',4,'max_generations',1,'save_result',false, ...
        'position_step_mm',2.5,'y_max',.601,'z_max',.6025);
    result=Optim_Algorithm(p,cfg);
    verifyEqual(t,result.x_opt(1:2),[.2,.1],'AbsTol',1e-12);
    cfg.y_max=0; cfg.z_max=0;
    verifyError(t,@()Optim_Algorithm(p,cfg),'RCDesigner:InsufficientInstallationSites');
end

function testStagnationReexploresAndHonorsTotalGenerationBudget(t)
    % 单四台模块的力/力矩投影均不足三维，目标恒为0，确定触发停滞。
    p=struct('Num',4,'F_max',1);
    cfg=struct('population_size',12,'max_generations',12,'stall_generations',2,'save_result',false);
    r=Optim_Algorithm(p,cfg);
    verifyGreaterThan(t,r.restart_count,0);
    verifyEqual(t,r.output.generations,12);
    verifyEqual(t,r.exitflag,0);
    verifyEqual(t,sum([r.segment_history.Generations]),12);
    verifyEqual(t,numel(r.segment_history),r.restart_count+1);
    verifyEqual(t,r.fval,0,'AbsTol',1e-12);
    verifyTrue(t,all(diff(r.generation_history(:,1))==1));
    verifyEqual(t,r.generation_history(:,1),(0:12)');
    verifyTrue(t,all(diff(r.generation_history(:,2))<=0));
    verifyTrue(t,all([r.restart_history.RetainedCount]==6));
    verifyTrue(t,all([r.restart_history.RandomCount]>0));
    verifyTrue(t,all([r.restart_history.PerturbedCount]>0));
    verifyEqual(t,r.output.restart_count,r.restart_count);
end

function testRestartKeepsFeasibleBestWithSpacingAndAngle(t)
    p=struct('Num',4,'F_max',1);
    cfg=struct('population_size',8,'max_generations',8,'stall_generations',2, ...
        'min_install_distance',1.1,'min_install_angle_deg',5,'save_result',false);
    r=Optim_Algorithm(p,cfg);
    verifyGreaterThan(t,r.restart_count,0);
    verifyEqual(t,r.output.generations,8);
    verifyEqual(t,r.fval,-sum(r.hardware_margins(:).^2),'AbsTol',1e-8);
    for i=1:3
        for j=i+1:4
            verifyGreaterThanOrEqual(t,norm(r.r_opt(:,i)-r.r_opt(:,j)),1.1-1e-10);
            verifyLessThanOrEqual(t,dot(r.B_opt(1:3,i),r.B_opt(1:3,j)),cosd(5)+1e-10);
        end
    end
end

function testTwelveThrusterRestartPreservesBestObjectiveAndReportsProgress(t)
    p=struct('Num',12,'F_max',10); events={};
    cfg=struct('population_size',12,'max_generations',10,'stall_generations',2, ...
        'function_tolerance',1,'save_result',false,'progress_callback',@capture);
    r=Optim_Algorithm(p,cfg);
    verifyGreaterThan(t,r.restart_count,0);
    verifyLessThan(t,r.fval,0);
    verifyEqual(t,r.output.generations,10);
    verifyEqual(t,r.fval,-sum(r.hardware_margins(:).^2),'AbsTol',1e-8);
    verifyEqual(t,r.fval,min([r.segment_history.Best]),'AbsTol',1e-8);
    history=r.generation_history(:,2);
    verifyTrue(t,all(diff(history(isfinite(history)))<=0));
    isRestart=cellfun(@(e)strcmp(e.Stage,'restart'),events);
    verifyEqual(t,nnz(isRestart),r.restart_count);
    verifyEqual(t,events{end}.Generation,10);
    verifyEqual(t,size(unique(round(r.r_opt'/.001),'rows'),1),12);
    function capture(info)
        events{end+1}=info;
    end
end

function testZeroSpacingUsesExactGridRatherThanMicrometreThreshold(t)
    p=struct('Num',4,'F_max',1);
    cfg=struct('population_size',4,'max_generations',1,'save_result',false, ...
        'position_step_mm',.0001,'y_max',2e-7,'z_max',2e-7);
    r=Optim_Algorithm(p,cfg);
    verifyGreaterThan(t,norm(r.r_opt(:,1)-r.r_opt(:,2)),0);
    verifyLessThan(t,norm(r.r_opt(:,1)-r.r_opt(:,2)),1e-6);
    verifyEqual(t,size(unique(round(r.r_opt'/1e-7),'rows'),1),4);
end

function testPositiveEngineeringSpacingAndAngleRemainEnforced(t)
    p=struct('Num',4,'F_max',1);
    cfg=struct('population_size',4,'max_generations',1,'save_result',false, ...
        'min_install_distance',1.1,'min_install_angle_deg',5);
    r=Optim_Algorithm(p,cfg);
    for i=1:3
        for j=i+1:4
            verifyGreaterThanOrEqual(t,norm(r.r_opt(:,i)-r.r_opt(:,j)),1.1-1e-10);
            verifyLessThanOrEqual(t,dot(r.B_opt(1:3,i),r.B_opt(1:3,j)),cosd(5)+1e-10);
        end
    end
end
