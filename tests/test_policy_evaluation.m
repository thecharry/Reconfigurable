function tests=test_policy_evaluation
    tests=functiontests(localfunctions);
end

function setupOnce(t)
    t.applyFixture(matlab.unittest.fixtures.PathFixture(fileparts(fileparts(mfilename('fullpath')))));
    t.TestData.p=struct('F_max',10,'T',0.4,'t_min',0.02,'Num',12);
    t.TestData.B=[eye(6),-eye(6)];
end

function testHardwareDoesNotImplyBoundGroupCapability(t)
    p=t.TestData.p;
    z=Reconfig_eval(p,t.TestData.B,0,false);
    verifyEqual(t,z.Hardware.axis_capacity,10*ones(6,2),'AbsTol',1e-8);
    % Each signed basis column occurs once: a nonzero pure even group is impossible.
    verifyEqual(t,nnz(z.Invocation.strict_equal_axis),0);
    verifyEqual(t,nnz(z.Invocation.axis_callable),0);
    verifyEqual(t,z.Jc,[0,0]);
end

function testPolicySwitchAndMinimumImpulseGaps(t)
    p=t.TestData.p; p.alloc_mode='joint_optimization';
    z=Reconfig_eval(p,t.TestData.B,0,false);
    verifyTrue(t,z.Invocation.policy_reconfigurable);
    verifyTrue(t,z.Invocation.reference_commands_callable);
    verifyEqual(t,z.Invocation.axis_capacity,10*ones(6,2),'AbsTol',2e-5);
    p.t_min=0.2; q=Reconfig_eval(p,t.TestData.B,0,false);
    verifyEqual(t,q.Hardware,z.Hardware);
    verifyTrue(t,q.Invocation.policy_reconfigurable);
    verifyFalse(t,q.Invocation.reference_commands_callable);
    % Positive direction capacity does not imply small commands are reachable.
    verifyEqual(t,q.Invocation.reference_pass_rate,0);
end

function testNoFalseReconfigurationFromPositiveScores(t)
    p=t.TestData.p; z=Reconfig_eval(p,t.TestData.B,0,false);
    z.Score=1; z.MetricRaw=ones(1,4); z=RCPlotter.reconfigStatus(z);
    verifyTrue(t,z.IsReconfig); verifyTrue(t,isnan(z.Score));
    p.alloc_mode='joint_optimization'; z=Reconfig_eval(p,t.TestData.B,0,false);
    z.MetricRaw=zeros(1,4); z=RCPlotter.reconfigStatus(z);
    verifyTrue(t,z.IsReconfig);
end

function testAllFaultsPreservesNominal(t)
    p=t.TestData.p; p.alloc_mode='joint_optimization';
    z=Reconfig_eval(p,t.TestData.B,12,false);
    verifyTrue(t,z.Hardware(1).reconfigurable);
    verifyEqual(t,z.Hardware(2).axis_capacity,zeros(6,2));
    verifyFalse(t,z.Invocation(2).policy_reconfigurable);
end

function testImpulseCancellationDoesNotCancelFirstMoment(t)
    p=struct('T',1,'t_min',0.02);
    M=zeros(6,2); M(1,:)=[1,-1];
    schedule=struct('intervals',{{[0,.5];[.5,1]}});
    q=Reconfig_eval('schedule_metrics',M,schedule,p,zeros(6,1),[]);
    verifyTrue(t,q.valid);
    verifyEqual(t,q.end_cross_impulse,zeros(6,1),'AbsTol',1e-12);
    verifyEqual(t,q.first_moment(1),.25,'AbsTol',1e-12);
    verifyEqual(t,q.peak_cross_force,1);
    verifyEqual(t,q.peak_prefix_impulse(1),.5);
end

function testActualScheduleChecksHardwareLimits(t)
    p=struct('T',1,'t_min',.1); M=zeros(6,1); M(1)=1;
    for intervals={{[0,.05]},{[0,.4;.3,.7]},{[0,1.1]}}
        q=Reconfig_eval('schedule_metrics',M,struct('intervals',{intervals{1}}),p,zeros(6,1),[]);
        verifyFalse(t,q.valid);
    end
    q=Reconfig_eval('schedule_metrics',M,struct('intervals',{{[0,.2]}}),p,zeros(6,1),1);
    verifyFalse(t,q.valid);
    % Adjacent segments are one continuous firing, not two short pulses.
    q=Reconfig_eval('schedule_metrics',M,struct('intervals',{{[0,.06;.06,.12]}}),p,zeros(6,1),[]);
    verifyTrue(t,q.valid);
end

function testHistoricalCoverageAndIndependentWitnesses(t)
    p=t.TestData.p;
    x=[.2,0,0,pi/4,.6,-.2,pi/2,pi/4,.6,.2,3*pi/2,pi/4];
    B=zeros(6,12);
    for k=1:3
        y=x(4*k-3); zz=x(4*k-2); a=x(4*k-1); b=x(4*k);
        r=[2,2,-2,-2;y,-y,y,-y;zz,-zz,zz,-zz];
        d=[cos(b)*[-1,-1,1,1];sin(b)*cos(a)*[1,-1,1,-1];sin(b)*sin(a)*[1,-1,1,-1]];
        B(:,4*k-3:4*k)=[d;cross(r,d)];
    end
    z=Reconfig_eval(p,B,1,false);
    verifyEqual(t,sum(arrayfun(@(v)nnz(v.strict_equal_axis),z.Invocation)),152);
    for f=1:13
        inv=z.Invocation(f); upper=z.Hardware(f).axis_capacity;
        verifyLessThanOrEqual(t,inv.axis_capacity,upper+1e-5);
        for k=1:12
            w=inv.axis_witness{k}; if isempty(w), continue; end
            q=Reconfig_eval('schedule_metrics',10*B,w.schedule,p,w.command,z.FaultSets{f});
            verifyTrue(t,q.valid);
            verifyEqual(t,q.average,w.actual,'AbsTol',1e-10);
        end
    end
end

function testSubsetPlotDataPreservesPolicyAndHardware(t)
    p=t.TestData.p; p.alloc_mode='joint_optimization';
    layouts=struct('name','测试','B',t.TestData.B);
    a=RCPlotter.policyComparisonData(p,layouts,{[],1});
    verifySize(t,a.Data,[6,numel(a.ColumnNames)]);
    verifyEqual(t,numel(a.Evaluations{1,1}.Modes),3);
    verifyEqual(t,a.Evaluations{1,1}.Faults,[]);
    verifyEqual(t,a.Evaluations{1,2}.Faults,1);
    verifyEqual(t,a.Data(1:3,3),{'同步分时复用';'异步分时复用';'联合优化复用'});
    verifyFalse(t,any(contains(string(a.ColumnNames),{'综合','方向/','耗量','参考通过'})));
    b=RCPlotter.reconfigSummaryData(p,layouts,0);
    verifyEqual(t,b.Data{1,4},1);
    fig=uifigure('Visible','off'); c=onCleanup(@()delete(fig)); %#ok<NASGU>
    grid=uigridlayout(fig,[1,2]); axesList=[uiaxes(grid),uiaxes(grid)];
    RCPlotter.plotControlEnvelopeComparison(axesList(1),axesList(2),p,layouts,[]);
    verifyEmpty(t,findobj(axesList(1),'Type','bar'));
    verifyEmpty(t,findobj(axesList(1),'Tag','PolicySampleEnvelope'));
    verifyEmpty(t,findobj(axesList(1),'Tag','PolicyVerifiedPoints'));
    verifyEqual(t,numel(findobj(axesList(1),'Tag','ActualContinuousEnvelope')),1);
    verifyEqual(t,numel(findobj(axesList(1),'Type','patch')),2);
    verifyEqual(t,axesList(1).View,[-37.5,30]);
    RCPlotter.plotControlEnvelopeComparison(axesList(1),axesList(2),p,layouts,1:12);
    verifyEmpty(t,findobj(axesList(1),'Type','patch'));
    point=findobj(axesList(1),'Tag','ActualContinuousEnvelope');
    verifyEqual(t,[point.XData(:),point.YData(:),point.ZData(:)],zeros(1,3));
end

function testContinuousUnionIgnoresTimingAndKeepsFixedRatios(t)
    B=[kron([eye(3),-eye(3)],[1,1]);zeros(3,12)];
    p=struct('F_max',10,'alloc_mode','synchronous_time_division');
    a=Reconfig_eval('continuous_capability',p,B,[]);
    verifyEqual(t,a.Model,'fixed_ratio_joint');
    verifyEqual(t,a.AxisCapacity,[20*ones(3,2);zeros(3,2)],'AbsTol',1e-8);
    verifyEqual(t,numel(a.Groups),6);
    for k=1:numel(a.Groups)
        g=a.Groups(k);
        verifyEqual(t,g.ratio,ones(2,1),'AbsTol',1e-10);
        verifyEqual(t,g.endpoint,10*B(:,g.thrusters)*g.ratio,'AbsTol',1e-10);
        verifyEqual(t,max(g.ratio),1);
    end
    p.T=100; p.t_min=99; p.alloc_mode='asynchronous_time_division';
    b=Reconfig_eval('continuous_capability',p,B,[]);
    verifyTrue(t,b.Pending);
    verifyEqual(t,b.TheoryGenerators,10*B);
    verifyEmpty(t,b.Groups);
    verifyEqual(t,a.AxisCapacity,b.AxisCapacity);
    fault=Reconfig_eval('continuous_capability',p,B,1);
    verifyTrue(t,all(arrayfun(@(g)~ismember(1,g.thrusters),fault.Groups)));
    verifyFalse(t,fault.IncludesTimingLimits);
    fig=uifigure('Visible','off'); clean=onCleanup(@()delete(fig)); %#ok<NASGU>
    grid=uigridlayout(fig,[1,2]); ax=[uiaxes(grid),uiaxes(grid)];
    RCPlotter.plotControlEnvelopeComparison(ax(1),ax(2),p,struct('name','固定组','B',B),[]);
    actual=findobj(ax(1),'Tag','ActualContinuousEnvelope');
    verifyEqual(t,actual.Type,'patch');
    verifyEqual(t,numel(findobj(ax(1),'Type','patch')),2);
    vertices=actual.Vertices;
    verifyLessThan(t,min(vecnorm(vertices-[20,20,20],2,2)),1e-7);
    verifyLessThan(t,min(vecnorm(vertices-[-20,-20,-20],2,2)),1e-7);
    verifyTrue(t,actual.UserData.Convex);
end

function testContinuousOverlapIsUnionNotConvexHull(t)
    endpoints=[1,2,-3,0,0;0,0,0,4,2;0,0,0,0,0];
    result=RCPlotter.continuousUnionEndpoints(endpoints);
    verifyEqual(t,sortrows(result'),sortrows([2,0,0;-3,0,0;0,4,0]));
end

function testJointContinuousCapabilityEqualsIndependentHardware(t)
    p=struct('F_max',10,'alloc_mode','joint_optimization');
    a=Reconfig_eval('continuous_capability',p,t.TestData.B,[]);
    verifyEqual(t,a.Model,'independent_continuous');
    verifyEqual(t,a.TheoryGenerators,10*t.TestData.B);
    verifyEqual(t,a.AxisCapacity,10*ones(6,2),'AbsTol',1e-8);
    p.T=.001; p.t_min=1;
    b=Reconfig_eval('continuous_capability',p,t.TestData.B,1);
    verifyEqual(t,b.TheoryGenerators,10*t.TestData.B(:,2:end));
    verifyEqual(t,b.AxisCapacity(1,:),[10,0],'AbsTol',1e-8);
end

function testMultiAxisSharedThrusterCutsOffIndependentCorner(t)
    template=struct('axis',1,'direction',1,'thrusters',[1,2], ...
        'ratio',[1;1],'endpoint',[2;0;0;0;0;0],'backup_candidates',false);
    groups=repmat(template,2,1);
    groups(2).axis=2; groups(2).thrusters=[1,3]; groups(2).endpoint=[0;2;0;0;0;0];
    cap=struct('Groups',groups);
    projection=Reconfig_eval('continuous_projection',cap,1:3);
    verifyTrue(t,projection.Convex);
    verifyLessThanOrEqual(t,sum(projection.Vertices(:,1:2),2),2+1e-8);
    verifyEqual(t,sortrows(projection.Vertices),sortrows([0,0,0;2,0,0;0,2,0]),'AbsTol',1e-8);
    % Same groups without a shared thruster permit both axis maxima together.
    cap.Groups(2).thrusters=[3,4];
    independent=Reconfig_eval('continuous_projection',cap,1:3);
    verifyLessThan(t,min(vecnorm(independent.Vertices-[2,2,0],2,2)),1e-8);
end

function testExclusiveBackupGroupsAreNotConvexified(t)
    template=struct('axis',1,'direction',1,'thrusters',1, ...
        'ratio',1,'endpoint',[2;0;0;0;0;0],'backup_candidates',true);
    groups=repmat(template,3,1);
    groups(2).thrusters=2;
    groups(3).axis=2; groups(3).thrusters=[1,2];
    groups(3).ratio=[1;1]; groups(3).endpoint=[0;2;0;0;0;0];
    projection=Reconfig_eval('continuous_projection',struct('Groups',groups),1:3);
    verifyFalse(t,projection.Convex);
    verifyEqual(t,projection.BranchCount,2);
    % Mixing both X alternatives would create (4,0); selecting one never does.
    verifyLessThanOrEqual(t,projection.Vertices(:,1),2+1e-8);
    verifyEqual(t,numel(projection.Pieces),2);
end

function testInterferenceMarginUsesReverseDirectionAndWholeVector(t)
    M=[diag([10,10,1,1,1,1]),-eye(6)];
    cap=struct('Model','independent_continuous','TheoryGenerators',M);
    positive=Reconfig_eval('interference_margin',cap,[2;0;0],1:3);
    negative=Reconfig_eval('interference_margin',cap,[-2;0;0],1:3);
    verifyEqual(t,positive.Ratio,2,'AbsTol',1e-8);
    verifyEqual(t,negative.Ratio,.2,'AbsTol',1e-8);
    diagonal=Reconfig_eval('interference_margin',cap,[1;1;0],1:3);
    verifyEqual(t,diagonal.Ratio,1,'AbsTol',1e-8); % not sqrt(2)/minimum-axis-capacity
    cap.TheoryGenerators=zeros(6,0);
    none=Reconfig_eval('interference_margin',cap,[0;0;0],1:3);
    lost=Reconfig_eval('interference_margin',cap,[1;0;0],1:3);
    verifyEqual(t,none.Ratio,0); verifyEqual(t,lost.Ratio,Inf);
end

function testInterferencePageDoesNotCallFailedCommandsSafe(t)
    p=t.TestData.p; p.allocation_strategy='joint_optimization';
    report=Reconfig_eval('interference_comparison',p,t.TestData.B,[]);
    verifySize(t,report.Modes(1).ReferenceCommands,[6,52]);
    verifyTrue(t,any(sum(abs(report.Modes(1).ReferenceCommands)>0,1)==3));
    verifyEqual(t,{report.Modes.Mode},{'synchronous_time_division', ...
        'asynchronous_time_division','joint_optimization'});
    for k=1:3
        verifyEqual(t,report.Modes(k).ReferenceCommands,report.Modes(1).ReferenceCommands);
    end
    verifyFalse(t,report.Modes(1).ForceCommandsValid);
    verifyTrue(t,contains(report.Modes(1).ForceJudgment,'待复核'));
    verifyTrue(t,report.Modes(3).ForceCommandsValid);
    verifyEqual(t,report.Modes(3).ForcePeak,0,'AbsTol',1e-8);
    verifyEqual(t,report.Modes(3).ForceJudgment,'无显著干扰');
end

function testContinuousJudgmentIgnoresTiming(t)
    p=t.TestData.p; p.alloc_mode='joint_optimization'; p.evaluation_model='continuous_judgment';
    z=Reconfig_eval(p,t.TestData.B,0);
    p.T=.01; p.t_min=10;
    q=Reconfig_eval(p,t.TestData.B,0);
    verifyEqual(t,q,z);
    verifyTrue(t,z.Invocation.origin_interior);
    verifyFalse(t,z.IncludesTimingLimits);
    q=Reconfig_eval(p,t.TestData.B,1);
    verifyFalse(t,any([q.Invocation(2:end).origin_interior]));
end

function testHardwareJudgmentUsesSeparateForceTorqueProjections(t)
    p=t.TestData.p; p.alloc_mode='joint_optimization'; p.evaluation_model='continuous_judgment';
    % 力和力矩投影均三维包围原点，但F=M使完整空间只有三维。
    B=[eye(3),-eye(3);eye(3),-eye(3)];
    z=Reconfig_eval(p,B,0);
    verifyTrue(t,z.Invocation.origin_interior);
    verifyTrue(t,z.Hardware.reconfigurable);
    verifyFalse(t,z.Hardware.joint_origin_interior);
end

function testJointTableCoversEveryThrusterAndCountsPhysicalAxes(t)
    B=[kron([eye(3),-eye(3)],[1,1]);zeros(3,12)];
    p=t.TestData.p;
    [~,info]=Thruster_invocation([1;0;0],zeros(3,1),10*B,[],p);
    verifyTrue(t,info.nominal_selection.valid);
    verifyEqual(t,info.nominal_selection.covered_thrusters,1:12);
    verifyLessThanOrEqual(t,info.nominal_reuse_count,3*ones(12,1));
    verifyEqual(t,info.nominal_reuse_count,sum(info.nominal_selection.axis_assignment,2));
end

function testUnusedThrustersDoNotForceLargerGroups(t)
    B=zeros(6,6); B(1,:)=[1,1,-1,-1,0,0];
    p=t.TestData.p; p.Num=6; p.continuous_capability_only=true;
    [~,info]=Thruster_invocation(zeros(3,1),zeros(3,1),10*B,[],p);
    verifyTrue(t,info.table_selection.valid);
    verifyEqual(t,info.table_selection.covered_thrusters,1:4);
    verifyEqual(t,info.table_selection.uncovered_thrusters,[5,6]);
    verifyTrue(t,all(arrayfun(@(g)numel(g.thrusters)==2,info.groups)));
    verifyEqual(t,info.table_selection.nominal_axis_limit,inf);
    for g=info.groups'
        other=setdiff(1:6,g.axis);
        verifyLessThanOrEqual(t,norm(g.endpoint(other)),1e-8);
    end
end

function testNoSilentSelectionWhenCoverageIsImpossible(t)
    p=t.TestData.p;
    [u,info]=Thruster_invocation([1;0;0],zeros(3,1),10*t.TestData.B,[],p);
    verifyFalse(t,info.table_selection.valid);
    verifyEqual(t,info.table_selection.status,'infeasible');
    verifyEqual(t,u,zeros(12,1));
    verifyEqual(t,info.axis_strategy{1,1}.status,'table_selection_infeasible');
end

function testInterferenceEventsSplitAtFaultAndDoNotCountSamples(t)
    p=t.TestData.p; p.Num=2; p.alloc_mode='joint_optimization';
    p.m=100; p.n=.001; p.J=eye(3);
    % Unequal pulse durations cancel torque over the period, but not instantly.
    B=zeros(6,2); B(1,1)=1; B(5,:)=[1,-2];
    cfg=struct('T_sim',1.2,'dt',.02,'faulty_time',.55,'true_faults',2, ...
        'r0',zeros(3,1),'rt',[.1;0;0],'euler0',zeros(3,1),'eulert',zeros(3,1), ...
        'Kp_att',zeros(3),'Kd_att',zeros(3),'Ki_att',zeros(3));
    z=Closedloop_sim(p,B,cfg); m=z.Actual_Interference;
    verifyEqual(t,m.nominal.evaluated_duration,.55,'AbsTol',1e-10);
    verifyEqual(t,m.fault.evaluated_duration,.65,'AbsTol',1e-10);
    verifyEqual(t,sum(m.segments(:,2)-m.segments(:,1)),1.2,'AbsTol',1e-10);
    verifyEqual(t,m.unknown_intervals,0);
    verifyGreaterThan(t,m.nominal.peak_torque,0);
    verifyGreaterThan(t,m.nominal.torque_count,0);
    verifyGreaterThan(t,m.nominal.torque_duration,0);
    verifyLessThanOrEqual(t,m.fault.torque_duration,.65+1e-10);
    verifyTrue(t,any(abs(m.segments(:,1)-.55)<1e-10));
    % Event duration is independent of the dynamics integration sample count.
    cfg.dt=.01; zz=Closedloop_sim(p,B,cfg);
    verifyEqual(t,zz.Actual_Interference.nominal.evaluated_duration,.55,'AbsTol',1e-10);
end

function testFaultCoverageDropsNominalAxisRestriction(t)
    p=t.TestData.p; p.continuous_capability_only=true;
    x=[.2,0,0,pi/4,.6,-.2,pi/2,pi/4,.6,.2,3*pi/2,pi/4];
    B=zeros(6,12);
    for k=1:3
        y=x(4*k-3); zz=x(4*k-2); a=x(4*k-1); b=x(4*k);
        r=[2,2,-2,-2;y,-y,y,-y;zz,-zz,zz,-zz];
        d=[cos(b)*[-1,-1,1,1];sin(b)*cos(a)*[1,-1,1,-1];sin(b)*sin(a)*[1,-1,1,-1]];
        B(:,4*k-3:4*k)=[d;cross(r,d)];
    end
    [~,domain]=Thruster_invocation(zeros(3,1),zeros(3,1),10*B,5,p);
    diag=domain.table_selection;
    verifyTrue(t,diag.valid);
    verifyFalse(t,any(diag.covered_thrusters==5));
    verifyGreaterThan(t,max(diag.axis_reuse_count),2);
    verifyTrue(t,all(arrayfun(@(g)~any(g.thrusters==5),domain.groups)));
end

function testHistoricalNominalThreeAxisTableIsVisibleDespiteMinimumPulse(t)
    p=t.TestData.p; p.t_min=.39;
    x=[.2,0,0,pi/4,.6,-.2,pi/2,pi/4,.6,.2,3*pi/2,pi/4];
    B=zeros(6,12);
    for k=1:3
        y=x(4*k-3); zz=x(4*k-2); a=x(4*k-1); b=x(4*k);
        r=[2,2,-2,-2;y,-y,y,-y;zz,-zz,zz,-zz];
        d=[cos(b)*[-1,-1,1,1];sin(b)*cos(a)*[1,-1,1,-1];sin(b)*sin(a)*[1,-1,1,-1]];
        B(:,4*k-3:4*k)=[d;cross(r,d)];
    end
    [~,info]=Thruster_invocation(zeros(3,1),zeros(3,1),10*B,[],p);
    verifyTrue(t,info.nominal_selection.valid);
    verifyTrue(t,info.nominal_selection.complete_directions);
    verifyEqual(t,info.nominal_selection.nominal_axis_limit,inf);
    verifyEqual(t,info.nominal_selection.covered_thrusters,1:12);
    rows=RCPlotter.allocationComparisonData(p,struct('name','原布局','B',B),[]);
    verifyFalse(t,any(strcmp(rows.Data(:,2),'-')));
    used=regexp(strjoin(rows.Data(:,2),','),'\d+','match');
    verifyEqual(t,unique(str2double(used)),1:12);
end

function testOriginalLayoutThreeAxisTableAndReferenceComparison(t)
    folder=t.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
    root=fileparts(fileparts(mfilename('fullpath')));
    old=fileread(fullfile(root,'recovery','before_joint_coverage_20261013','Thruster_invocation.m'));
    old=strrep(old,'Thruster_invocation','Thruster_invocationReference');
    file=fullfile(folder.Folder,'Thruster_invocationReference.m');
    fid=fopen(file,'w','n','UTF-8'); cleaner=onCleanup(@()fclose(fid));
    fprintf(fid,'%s',old); clear cleaner;
    t.applyFixture(matlab.unittest.fixtures.PathFixture(folder.Folder));
    % Read the original layout directly, avoiding Get_params' unrelated full evaluation.
    src=fileread(fullfile(root,'Get_params.m'));
    first=strfind(src,'        r = zeros(3, 12);');
    last=strfind(src,'        B_all = zeros(6, 12);');
    eval(src(first(1):last(1)-1));
    B=[d;cross(r,d)]; p=t.TestData.p; cp=p; cp.continuous_capability_only=true;
    [~,domain]=Thruster_invocation(zeros(3,1),zeros(3,1),10*B,[],cp);
    verifyTrue(t,domain.table_selection.valid);
    verifyTrue(t,domain.table_selection.complete_directions);
    verifyEqual(t,domain.table_selection.nominal_axis_limit,inf);
    changed=0; oldCount=0; newCount=0;
    for ax=1:6
        for direction=[-1,1]
            command=zeros(6,1); command(ax)=direction;
            [~,reference]=Thruster_invocationReference(command(1:3),command(4:6),10*B,[],p);
            strategy=reference.axis_strategy{1+(ax>3),1+mod(ax-1,3)};
            g=domain.groups(arrayfun(@(g)g.axis==ax && g.direction==direction,domain.groups));
            different=~isequal(g.thrusters,strategy.thrusters);
            changed=changed+different;
            oldCount=oldCount+numel(strategy.thrusters); newCount=newCount+numel(g.thrusters);
            fprintf('Original axis %d sign %+d: before %s; after %s\n', ...
                ax,direction,mat2str(strategy.thrusters),mat2str(g.thrusters));
            other=setdiff(1:6,ax); verifyLessThanOrEqual(t,norm(g.endpoint(other)),1e-8);
        end
    end
    verifyEqual(t,newCount,oldCount);
    fprintf('Original comparison: %d changed directions, total members %d -> %d\n',changed,oldCount,newCount);
end

function testImportedLayoutsAreNotBlockedByCoverageOrReuse(t)
    names={'Optim_data_20250101_010101_unknown.mat', ...
        'Optim_data_20260603_150553_3jztlq.mat','Optim_data_20260603_161805_2jzm.mat'};
    expected=[12,2,12]; p=t.TestData.p; p.continuous_capability_only=true;
    for i=1:numel(names)
        data=load(names{i}); d=data.B_opt(1:3,:); d=d./vecnorm(d); B=[d;cross(data.r_opt,d)];
        [~,domain]=Thruster_invocation(zeros(3,1),zeros(3,1),10*B,[],p);
        verifyTrue(t,domain.table_selection.valid);
        verifyEqual(t,numel(domain.groups),expected(i));
        verifyEqual(t,domain.table_selection.nominal_axis_limit,inf);
        if i==1, verifyEqual(t,domain.table_selection.uncovered_thrusters,1:4); end
        if i==3, verifyGreaterThan(t,max(domain.table_selection.axis_reuse_count),3); end
    end
end

function testSyncThirdTierFixedRatioAndPosePrediction(t)
    p=struct('T',1,'t_min',.01,'m',1,'J',eye(3));
    M=zeros(6,3); M(1,:)=[1,1,1]; M(2,:)=[1,-2,-1];
    [nom,~]=Thruster_invocation([.3;0;0],zeros(3,1),M,[],p);
    verifyEqual(t,nom,[.15;0;.15],'AbsTol',1e-8); % 主份1/3受损后才触发周期备用。
    [pulse,info]=Thruster_invocation([.3;0;0],zeros(3,1),M,3,p);
    strategy=info.axis_strategy{1,1};
    verifyEqual(t,strategy.priority_tier,3);
    verifyEqual(t,pulse,[.2;.1;0],'AbsTol',1e-8);
    verifyEqual(t,M*pulse,[.3;zeros(5,1)],'AbsTol',1e-8);
    verifyEqual(t,strategy.predicted_pose_error(2),-.01,'AbsTol',1e-9);
    verifyFalse(t,strategy.is_impulse_margin_fallback);
    verifyFalse(t,info.strictly_reconfigurable);
    for mode={'asynchronous_time_division','joint_optimization'}
        pp=p; pp.alloc_mode=mode{1};
        [u,q]=Thruster_invocation([.3;0;0],zeros(3,1),M,3,pp);
        if strcmp(mode{1},'asynchronous_time_division')
            verifyGreaterThan(t,sum(u),0); verifyFalse(t,q.three_tier_enabled);
            verifyEqual(t,q.solver,'nominal_primary_fault_axiswise_pseudoinverse_direct_cut');
        else
            verifyGreaterThan(t,sum(u),0);
            verifyEqual(t,q.mode,'joint_optimization');
        end
    end
end

function testSyncSecondTierNoninstantaneousTemplate(t)
    p=struct('T',1,'t_min',.001,'m',1,'J',eye(3));
    M=zeros(6,7); M(1,1:6)=1; M(2,1:6)=[8,8,-6,-6,1,1];
    M(3,1:2)=[1,-1]; M(4,3:4)=[1,-1]; M(5,5:6)=[1,-1];
    M(:,7)=-M(:,1); M(1,7)=1; % 标况主份[1 7]。
    [pulse,info]=Thruster_invocation([.5;0;0],zeros(3,1),M,7,p);
    strategy=info.axis_strategy{1,1};
    verifyEqual(t,strategy.priority_tier,2);
    verifyFalse(t,strategy.instantaneous_pure);
    verifyEqual(t,M*pulse,[.5;zeros(5,1)],'AbsTol',1e-8);
    square=M*(pulse.^2); verifyLessThanOrEqual(t,norm(square(2:6)),1e-8);
    verifyLessThanOrEqual(t,norm(strategy.predicted_pose_error),1e-8);
    verifyTrue(t,all(pulse(1:6)>=p.t_min)); verifyEqual(t,pulse(7),0);
end

function testSyncFirstTierPreemptsPeriodicAndSmallPulseRejected(t)
    p=struct('T',1,'t_min',.05,'m',1,'J',eye(3));
    M=zeros(6,5); M(1,1:4)=1; M(2,1:4)=[1,-1,2,-3];
    [~,q]=Thruster_invocation([.4;0;0],zeros(3,1),M,5,p);
    verifyEqual(t,q.axis_strategy{1,1}.priority_tier,1);
    verifyTrue(t,q.axis_strategy{1,1}.instantaneous_pure);
    M=M(:,1:3); M(:,3)=0; M(1,3)=1; M(2,:)=[1,-2,-1];
    [pulse,q]=Thruster_invocation([.01;0;0],zeros(3,1),M,3,p);
    verifyEqual(t,pulse,zeros(3,1));
    verifyEqual(t,q.axis_strategy{1,1}.status,'below_minimum_pulse');
end

function testSyncThirdTierOptimizesPoseAcrossGroupsAndRatios(t)
    p=struct('T',1,'t_min',.001,'m',1,'J',eye(3),'fallback_pose_scale',ones(6,1));
    M=zeros(6,5); M(1,:)=1; M(2,1:2)=[1,-2]; M(3,3:4)=[1,-3];
    M(2,5)=-1; % 标况主份[1 5]，故障5后优化健康1~4。
    [pulse,info]=Thruster_invocation([.3;0;0],zeros(3,1),M,5,p);
    s=info.axis_strategy{1,1};
    verifyEqual(t,s.priority_tier,3);
    verifyEqual(t,s.thrusters,1:4);
    verifyEqual(t,M*pulse,[.3;zeros(5,1)],'AbsTol',1e-8);
    % Independent analytic solution: minimize a^4/81 + 9*(1-a)^4/256.
    c=(729/256)^(1/3); expected=c/(1+c);
    fraction=sum(pulse(1:2))/sum(pulse);
    verifyEqual(t,fraction,expected,'AbsTol',5e-4);
    verifyLessThan(t,s.pose_score,1/81);
    verifyFalse(t,info.table_selection.global_optimum_proven);
    verifyTrue(t,info.uses_periodic_fallback);
    verifyFalse(t,info.strict_paired_mode);
    % Uniform scaling preserves mean purity and scales pose error quadratically.
    [pulse2,info2]=Thruster_invocation([.15;0;0],zeros(3,1),M,5,p);
    verifyEqual(t,pulse2,.5*pulse,'AbsTol',1e-8);
    verifyEqual(t,info2.axis_strategy{1,1}.predicted_pose_error,.25*s.predicted_pose_error,'AbsTol',1e-8);
end

function testSyncImportedMissingPrimaryNotCreatedByFault(t)
    data=load('Optim_data_20260603_150553_3jztlq.mat');
    v=data.B_opt(1:3,:); v=v./vecnorm(v); M=10*[v;cross(data.r_opt,v)];
    p=struct('T',.4,'t_min',.02,'m',3700,'J',diag([10000,6000,13000]));
    for ax=1:2
        f=zeros(3,1); f(ax)=3;
        [before,~]=Thruster_invocation(f,zeros(3,1),M,[],p);
        [after,info]=Thruster_invocation(f,zeros(3,1),M,1,p);
        verifyEqual(t,before,zeros(12,1)); verifyEqual(t,after,before);
        verifyEmpty(t,info.axis_strategy{1,ax}.thrusters);
        verifyEqual(t,info.axis_strategy{1,ax}.status,'no_nominal_primary');
        verifyFalse(t,any(info.table_selection.fault_affected_directions(ax,:)));
    end
    p.continuous_capability_only=true;
    [~,before]=Thruster_invocation(zeros(3,1),zeros(3,1),M,[],p);
    [~,after]=Thruster_invocation(zeros(3,1),zeros(3,1),M,1,p);
    verifyEqual(t,numel(before.groups),2); verifyEqual(t,numel(after.groups),2);
    verifyTrue(t,all([after.groups.axis]==4));
end

function testSyncFinalScheduleDoesNotBreakMinimumPulseByClippingMembers(t)
    p=struct('T',.4,'t_min',.15,'m',1,'J',eye(3));
    M=zeros(6,4); M(1:3,1:3)=[1,1,-1;-1,1,1;1,-1,1];
    % Three overlapping pure pairs fit per-member capacity but need .6s in greedy order.
    [pulse,info]=Thruster_invocation(ones(3,1),zeros(3,1),M,4,p);
    verifyEqual(t,pulse,zeros(4,1));
    for ax=1:3
        s=info.axis_strategy{1,ax};
        verifyEqual(t,s.status,'below_minimum_pulse');
        verifyEqual(t,s.applied_duty,zeros(2,1));
    end
    p.t_min=.1;
    [pulse,info]=Thruster_invocation(ones(3,1),zeros(3,1),M,4,p);
    verifyGreaterThan(t,sum(pulse),0);
    verifyLessThanOrEqual(t,max(pulse),p.T+1e-9);
    for ax=1:3
        s=info.axis_strategy{1,ax};
        verifyEqual(t,s.applied_scale,2/3,'AbsTol',1e-8);
        verifyTrue(t,all(s.applied_duty*p.T>=p.t_min-1e-9));
        other=setdiff(1:6,ax); w=M(:,s.thrusters)*s.applied_duty;
        verifyLessThanOrEqual(t,norm(w(other)),1e-8);
    end
end

function testSyncLocalReplacementPreservesEveryHealthyPrimary(t)
    root=fileparts(fileparts(mfilename('fullpath'))); src=fileread(fullfile(root,'Get_params.m'));
    a=strfind(src,'        r = zeros(3, 12);'); b=strfind(src,'        B_all = zeros(6, 12);');
    eval(src(a(1):b(1)-1)); M=10*[d;cross(r,d)];
    p=struct('F_max',10,'T',.4,'t_min',.02,'m',3700,'J',diag([10000,6000,13000]), ...
        'continuous_capability_only',true);
    [~,nom]=Thruster_invocation(zeros(3,1),zeros(3,1),M,[],p);
    for failure=1:12
        [~,cc]=Thruster_invocation(zeros(3,1),zeros(3,1),M,failure,p);
        expected=false(6,2);
        for g=nom.groups'
            dc=1+(g.direction>0); expected(g.axis,dc)=any(g.thrusters==failure);
            found=cc.groups(arrayfun(@(h)h.axis==g.axis && h.direction==g.direction,cc.groups));
            if ~expected(g.axis,dc)
                verifyEqual(t,numel(found),1);
                verifyEqual(t,found.thrusters,g.thrusters);
                verifyEqual(t,found.ratio,g.ratio,'AbsTol',1e-10);
                verifyEqual(t,found.priority_tier,1);
            else
                for h=found', verifyFalse(t,any(h.thrusters==failure)); end
            end
        end
        verifyEqual(t,cc.table_selection.fault_affected_directions,expected);
    end
    % Reproduce screenshot: only -Fx,+Fy,+Mz may change for failure 1.
    [~,cc]=Thruster_invocation(zeros(3,1),zeros(3,1),M,1,p);
    expected=false(6,2); expected(1,1)=true; expected(2,2)=true; expected(6,2)=true;
    verifyEqual(t,cc.table_selection.fault_affected_directions,expected);
    rows=RCPlotter.allocationComparisonData(p,struct('name','原布局','B',M/10),1);
    for row=[1,4,5,6,7,8,9,10,12]
        verifyEqual(t,rows.Data{row,2},rows.Data{row,3});
        verifyFalse(t,contains(rows.Data{row,4},'故障主份'));
    end
    for row=[2,3,11], verifyNotEqual(t,rows.Data{row,2},rows.Data{row,3}); end
    % The former unnecessary larger +Fx group rejected this otherwise executable 1N command.
    p=rmfield(p,'continuous_capability_only');
    [pulse,info]=Thruster_invocation([1;0;0],zeros(3,1),M,1,p);
    verifyEqual(t,info.axis_strategy{1,1}.thrusters,[3,4]);
    verifyFalse(t,info.axis_strategy{1,1}.reconfigured);
    verifyEmpty(t,info.axis_strategy{1,1}.retired_primary_thrusters);
    verifyEqual(t,pulse(3:4),[.04;.04],'AbsTol',1e-9);
    verifyEqual(t,M*pulse/p.T,[1;zeros(5,1)],'AbsTol',1e-8);
end

function testSyncFailedBackupDoesNotModifyOtherDirections(t)
    M=zeros(6,4); M(1,1:2)=1; M(2,1:2)=[1,-1]; M(5,3:4)=1;
    p=struct('T',1,'t_min',.01,'m',1,'J',eye(3));
    [pulse,info]=Thruster_invocation([1;0;0],[0;1;0],M,1,p);
    verifyEmpty(t,info.axis_strategy{1,1}.thrusters);
    verifyEqual(t,info.axis_strategy{2,2}.thrusters,[3,4]);
    verifyFalse(t,info.axis_strategy{2,2}.reconfigured);
    verifyEqual(t,pulse,[0;0;.5;.5],'AbsTol',1e-9);
end

function testAsyncFaultUsesHistoricalAxiswisePseudoinverseAndDirectCut(t)
    M=zeros(6,3); M(1,:)=[1,2,0]; M(2,:)=[1,-1,0]; M(4,:)=[1,1,0];
    p=struct('T',1,'t_min',.05,'alloc_mode','asynchronous_time_division');
    [pulse,info]=Thruster_invocation([2;.4;0],[.8;0;0],M,3,p);
    verifyEqual(t,info.Prop_F_axis_raw(1:2,1:2),[.4,.4;.8,0],'AbsTol',1e-10);
    verifyEqual(t,info.Prop_T_axis_raw(1:2,1),[.4;.4],'AbsTol',1e-10);
    % Direct X-then-Y cut leaves .4/.2, rather than proportionally shrinking to .3/.3.
    verifyEqual(t,info.Prop_F_axis(1:2,1:2),[.4,.2;.6,0],'AbsTol',1e-10);
    verifyEqual(t,pulse,[1;1;0],'AbsTol',1e-10);
    verifyTrue(t,all(pulse<=p.T)); verifyFalse(t,info.uses_impulse_margin_fallback);
    verifyTrue(t,isnan(info.force_scale));
end

function testReuseColumnCountsDistinctPhysicalAxes(t)
    M=zeros(6,3); M(:,1)=[1;1;1;1;1;1]; M(:,2)=-M(:,1); M(:,3)=0;
    p=struct('T',1,'t_min',.01,'F_max',1,'alloc_mode','asynchronous_time_division');
    data=RCPlotter.allocationComparisonData(p,struct('name','原布局','B',M),3);
    verifySize(t,data.Data,[12,5]); verifyEqual(t,data.ColumnNames{5},'复用状态（原布局）');
    verifyTrue(t,all(strcmp(data.Data(:,5),'标况最多复用0个轴，故障最多复用6个轴')));
    for row=1:12
        expected='1'; if mod(row,2)==0, expected='2'; end
        verifyEqual(t,data.Data{row,3},expected);
        verifyEqual(t,data.Data{row,4},'故障后全轴同向效率伪逆分配');
    end
end

function testRemovedImpulseMarginOptionHasNoEffect(t)
    p=struct('T',1,'t_min',.01,'m',1,'J',eye(3));
    M=zeros(6,3); M(1,:)=[1,1,1]; M(2,:)=[1,-2,-1];
    [before,~]=Thruster_invocation([.3;0;0],zeros(3,1),M,3,p);
    p.allow_impulse_margin_fallback=true;
    [after,info]=Thruster_invocation([.3;0;0],zeros(3,1),M,3,p);
    verifyEqual(t,after,before,'AbsTol',1e-10);
    verifyFalse(t,info.uses_impulse_margin_fallback);
end

function testAsyncNominalUsesPrimaryAndAttitudeFirstDirectCut(t)
    M=zeros(6,3); M(1,:)=[1,1,-1]; M(5,:)=[-1,1,1];
    p=struct('T',1,'t_min',.01,'alloc_mode','asynchronous_time_division');
    [pulse,info]=Thruster_invocation([1.6;0;0],[0;1.2;0],M,[],p);
    verifyEqual(t,info.axis_strategy{1,1}.thrusters,[1,2]);
    verifyEqual(t,info.axis_strategy{2,2}.thrusters,[2,3]);
    verifyEqual(t,info.Prop_F_axis_raw(:,1),[.8;.8;0],'AbsTol',1e-10);
    verifyEqual(t,info.Prop_T_used,[0;.6;.6],'AbsTol',1e-10);
    verifyEqual(t,info.Prop_F_used,[.8;.4;0],'AbsTol',1e-10);
    verifyEqual(t,pulse,[.8;1;.6],'AbsTol',1e-10);
end

function testAsyncReserveUsesActualPseudoAndSaturation(t)
    % 原比例不纯，但直接截取至两台均满占空比后可恢复纯控制。
    M=zeros(6,3); M(1,1:2)=[1,2]; M(2,1:2)=[1,-1];
    p=struct('alloc_mode','asynchronous_time_division', ...
        'idle_axis_reserve_only',true,'idle_duty_limit',ones(3,1));
    [~,r]=Thruster_invocation(zeros(3,1),zeros(3,1),M,3,p);
    verifyEqual(t,r.axis_capacity(1,2),3,'AbsTol',1e-9);
    verifyEqual(t,r.axis_capacity(1,1),0);
    verifyFalse(t,r.includes_timing_limits);
    p.T=.1; p.t_min=.5; % 连续能力不应读取时序或最小脉宽。
    [~,r2]=Thruster_invocation(zeros(3,1),zeros(3,1),M,3,p);
    verifyEqual(t,r2.axis_capacity,r.axis_capacity);
    p.idle_duty_limit(2)=0;
    [~,busy]=Thruster_invocation(zeros(3,1),zeros(3,1),M,3,p);
    verifyEqual(t,busy.axis_capacity(1,2),0,'AbsTol',1e-9);
end

function testAsyncReserveStopsAtFirstLossOfPurity(t)
    M=zeros(6,3); M(1,1:2)=[1,2]; M(2,1:2)=[2,-1];
    p=struct('alloc_mode','task_book','idle_axis_reserve_only',true, ...
        'idle_duty_limit',ones(3,1));
    [~,r]=Thruster_invocation(zeros(3,1),zeros(3,1),M,3,p);
    verifyEqual(t,r.axis_capacity(1,2),2.5,'AbsTol',1e-9);
    p.allocation_strategy='joint_optimization';
    verifyError(t,@()Thruster_invocation(zeros(3,1),zeros(3,1),M,3,p), ...
        'Thruster_invocation:ReserveMode');
end

function testAsyncFaultInterferenceRunsNewReservePath(t)
    p=t.TestData.p; p.Num=3; p.alloc_mode='asynchronous_time_division';
    p.m=100; p.n=.001; p.J=eye(3);
    B=zeros(6,3); B(1,1:2)=[1,1]; B(2,1:2)=[1,-1];
    cfg=struct('T_sim',1.2,'dt',.02,'faulty_time',0,'true_faults',1, ...
        'r0',zeros(3,1),'rt',[.1;0;0],'euler0',zeros(3,1),'eulert',zeros(3,1), ...
        'Kp_att',zeros(3),'Kd_att',zeros(3),'Ki_att',zeros(3));
    z=Closedloop_sim(p,B,cfg);
    verifyTrue(t,any(cellfun(@(f)~isempty(f),z.Estimated_Faults_History)));
    verifyTrue(t,any(strcmp(z.Actual_Interference.reserve_models,'async_fault_direct_cut')));
    verifyEqual(t,z.Actual_Interference.version,2);
    verifyEqual(t,z.Actual_Interference.unknown_intervals,0);
    verifyEqual(t,z.Actual_Interference.fault.evaluated_duration,1.2,'AbsTol',1e-9);
end

function testHardwareJudgmentIndependentOfStrategyAndPulse(t)
    p=struct('F_max',3,'evaluation_model','hardware_judgment'); B=[eye(6),-eye(6)];
    a=Reconfig_eval(p,B,1);
    for mode={'synchronous_time_division','asynchronous_time_division','joint_optimization'}
        p.alloc_mode=mode{1}; p.T=.001; p.t_min=100;
        b=Reconfig_eval(p,B,1); verifyEqual(t,b,a);
    end
    verifyEqual(t,a.Jc(1,:),[3,3],'AbsTol',1e-9);
    verifyTrue(t,a.Hardware(1).reconfigurable);
    verifyFalse(t,any([a.Hardware(2:end).reconfigurable]));
    allFailed=Reconfig_eval(p,B,12);
    verifyEqual(t,allFailed.Jc(2,:),[0,0]);
end

function testSwitchEnvelopeFiltersPartialGroupsAndScales(t)
    B=zeros(6,4); B(1,:)=[1,1,-1,-1];
    p=struct('F_max',2,'alloc_mode','synchronous_time_division');
    c=Reconfig_eval('switch_envelope',p,B,[]);
    verifyEqual(t,c.CombinationCount,3);
    verifyEqual(t,sort(c.Points(:,1)),[-4;0;4]);
    verifyTrue(t,all(sum(c.States,2)==0 | sum(c.States,2)==2));
    p.T=.001; p.t_min=200;
    verifyEqual(t,Reconfig_eval('switch_envelope',p,B,[]),c);
    for mode={'asynchronous_time_division','joint_optimization'}
        p.alloc_mode=mode{1}; a=Reconfig_eval('switch_envelope',p,B,[]);
        verifyTrue(t,a.Pending); verifyEqual(t,a.CombinationCount,16);
        verifyTrue(t,contains(a.Note,'待解决'));
        f=Reconfig_eval('switch_envelope',p,B,1);
        verifyEqual(t,f.CombinationCount,8); verifyFalse(t,any(f.States(:,1)));
    end
end

function testForceHullMarginUsesFacesNotWeakestAxis(t)
    B=[eye(3),-ones(3,1);eye(3),-ones(3,1)];
    p=struct('F_max',2,'evaluation_model','hardware_judgment');
    c=Reconfig_eval(p,B,0);
    % 投影为非轴对齐zonotope；与显式凸包三角面计算独立检查。
    verifyGreaterThan(t,c.Jc(1,1),0);
    p.F_max=4; d=Reconfig_eval(p,B,0);
    verifyEqual(t,d.Jc,2*c.Jc,'AbsTol',1e-8);
    verifyTrue(t,c.Hardware.reconfigurable); verifyFalse(t,c.Hardware.joint_origin_interior);
end
