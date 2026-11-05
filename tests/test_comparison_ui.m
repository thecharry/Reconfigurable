function tests = test_comparison_ui
% 比较界面的回归测试。私有成员仅在临时测试副本中开放，生产源码不变。
    tests = functiontests(localfunctions);
end

function setupOnce(testCase)
    root = fileparts(fileparts(mfilename('fullpath')));
    testCase.applyFixture(matlab.unittest.fixtures.PathFixture(root));
    folder = testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
    source = fileread(fullfile(root, 'source', 'RCDesignerPrototype.m'));
    source = strrep(source, 'RCDesignerPrototype', 'RCDesignerComparisonTestApp');
    source = strrep(source, 'Access = private', 'Access = public');
    source = strrep(source, "app.UIFigure.Visible = 'on';", ...
        "app.UIFigure.Visible = 'off';");
    source = strrep(source, 'uialert(app.UIFigure, ME.message, titleText);', 'rethrow(ME);');
    path = fullfile(folder.Folder, 'RCDesignerComparisonTestApp.m');
    fid = fopen(path, 'w', 'n', 'UTF-8');
    assert(fid ~= -1, '无法创建临时测试类。');
    cleaner = onCleanup(@()fclose(fid));
    fprintf(fid, '%s', source);
    clear cleaner;
    testCase.applyFixture(matlab.unittest.fixtures.PathFixture(folder.Folder));
    testCase.TestData.App = RCDesignerComparisonTestApp;
    testCase.TestData.App.UIFigure.Visible = 'off';
    testCase.TestData.Root = root;
end

function teardownOnce(testCase)
    if isfield(testCase.TestData, 'App') && isvalid(testCase.TestData.App)
        delete(testCase.TestData.App);
    end
end

function setup(testCase)
    app = testCase.TestData.App;
    app.LayoutEntries = struct('Name', '原布局', 'B', app.ReferenceB, ...
        'r', app.ReferenceR, 'Kind', 'original');
    app.CurrentB = app.ReferenceB;
    app.CurrentR = app.ReferenceR;
    app.refreshLayoutDropDown('原布局');
    app.FmaxField_5.Value = 1;
    app.FmaxField_6.Value = 1;
    app.SimulationTimeField.Value = 1.0;
    app.MinPulseField_4.Value = 0.05;
    app.MinPulseField_5.Value = 0;
    app.SimulationLog = [];
end

function testFaultCountZeroAndFaultIdZero(testCase)
    app = testCase.TestData.App;
    params = app.readParamsFromUI();
    verifyEqual(testCase, app.FmaxField_5.Limits(1), 0);
    app.FmaxField_5.Value = 0;
    verifyEqual(testCase, app.requestedFaultCount(params.Num), 0);
    cases = app.getFaultCases(params, 1, 0);
    verifyEqual(testCase, cases, {[]});
    [cases, labels] = app.simulationFaultCases(params, cases);
    verifyEqual(testCase, cases, {[]});
    verifyEqual(testCase, labels, {'标况'});
    verifyEqual(testCase, app.selectedSummaryFaultNumbers(params.Num), 0);
    verifyEmpty(testCase, app.selectedMetricsFaultSet(params.Num));

    for faultCount = [1, 2]
        app.FmaxField_5.Value = faultCount;
        app.FmaxField_6.Value = 0;
        cases = app.getFaultCases(params, 0, faultCount);
        [cases, labels] = app.simulationFaultCases(params, cases);
        verifyEqual(testCase, numel(cases), params.Num + 1);
        verifyEmpty(testCase, cases{1});
        verifyEqual(testCase, cellfun(@(c)c, cases(2:end)), 1:params.Num);
        verifyEqual(testCase, labels, [{'标况'}, ...
            arrayfun(@(k)sprintf('故障%d', k), 1:params.Num, 'UniformOutput', false)]);
    end
end

function testOriginalAndSelectedLayoutOnly(testCase)
    app = testCase.TestData.App;
    original = app.selectedAllocationLayout();
    verifyEqual(testCase, numel(app.buildComparisonLayoutSet(original)), 1);
    installTestLayouts(app);
    selected = app.selectedSimulationLayout();
    layouts = app.buildComparisonLayoutSet(selected);
    verifyEqual(testCase, {layouts.name}, {'原布局', '测试布局'});
    verifyEqual(testCase, layouts(1).B, app.ReferenceB);
    verifyEqual(testCase, layouts(2).B, app.LayoutEntries(2).B);
end

function testAllocationColumnsAndWholeRowHighlight(testCase)
    app = testCase.TestData.App;
    params = app.readParamsFromUI();
    params.allocation_strategy = 'primary_backup';
    original = app.selectedAllocationLayout();
    strategy = RCPlotter.allocationComparisonData(params, original, 1);
    expectedHeaders = {'控制类型', '标况下调用（原布局）', ...
        '故障下调用（原布局）', '调用状态（原布局）','复用状态（原布局）'};
    verifyEqual(testCase, strategy.ColumnNames, expectedHeaders);
    verifySize(testCase, strategy.Data, [12, 5]);
    verifyEqual(testCase, string(strategy.Data(:, 1)), ...
        ["轨道控制+X"; "轨道控制-X"; "轨道控制+Y"; "轨道控制-Y"; ...
         "轨道控制+Z"; "轨道控制-Z"; "姿态控制+X"; "姿态控制-X"; ...
         "姿态控制+Y"; "姿态控制-Y"; "姿态控制+Z"; "姿态控制-Z"]);

    installTestLayouts(app);
    layouts = app.buildComparisonLayoutSet(app.selectedAllocationLayout());
    strategy = RCPlotter.allocationComparisonData(params, layouts, 1);
    verifyEqual(testCase, strategy.ColumnNames, [expectedHeaders, ...
        {'标况下调用（测试布局）', '故障下调用（测试布局）', '调用状态（测试布局）','复用状态（测试布局）'}]);
    verifySize(testCase, strategy.Data, [12, 9]);
    expectedFaultRows = false(12, 1);
    for row = 1:12
        for column = [2, 3, 6, 7]
            ids = str2double(regexp(strategy.Data{row, column}, '\d+', 'match'));
            expectedFaultRows(row) = expectedFaultRows(row) || any(ids == 1);
        end
    end
    verifyTrue(testCase, any(expectedFaultRows));
    verifyEqual(testCase, strategy.FaultRows, expectedFaultRows);
    app.updateAllocationStrategyTable(strategy);
    verifyEqual(testCase, app.AllocationFaultRows, expectedFaultRows);
    configs = app.AllocationStrategyTable.StyleConfigurations;
    redRows = [];
    for row = 1:height(configs)
        style = configs.Style(row);
        if iscell(style), style = style{1}; end
        color = style.BackgroundColor;
        if isnumeric(color) && color(1) > color(2) && color(1) > color(3)
            verifyEqual(testCase, string(configs.Target(row)), "row");
            indices = configs.TargetIndex{row};
            redRows = [redRows, indices(:)']; %#ok<AGROW>
        end
    end
    verifyEqual(testCase, unique(redRows(:)), find(expectedFaultRows));

    nominal = RCPlotter.allocationComparisonData(params, layouts, []);
    verifyEqual(testCase, nominal.Data(:, 2), nominal.Data(:, 3));
    verifyEqual(testCase, nominal.Data(:, 6), nominal.Data(:, 7));
    verifyFalse(testCase, any(nominal.FaultRows));
    app.updateAllocationStrategyTable(nominal);
    verifyFalse(testCase, any(app.AllocationFaultRows));
end

function testNoFaultSimulationHasOnlyNominal(testCase)
    app = testCase.TestData.App;
    app.FmaxField_5.Value = 0;
    app.RunSimulationButtonPushed([]);
    assertSimulationCompleted(testCase, app);
    verifyEqual(testCase, app.SimulationLog.ComparisonLabels, {'标况（原布局）'});
    verifySize(testCase, app.SimulationCaseViews, [4, 1]);
    verifySize(testCase,app.SimulationActualVerificationTable.Data,[3,14]);
    verifyTrue(testCase,all(cellfun(@(q)isfield(q,'Actual_Interference'),app.SimulationLog.StrategyComparisonLogs)));
    verifyFalse(testCase,any(cellfun(@(q)isfield(q,'Y'),app.SimulationLog.StrategyComparisonLogs)));
    verifyEqual(testCase, app.SimulationActualVerificationTable.Data(:, 1), ...
        {'同步分时复用｜标况（原布局）';'异步分时复用｜标况（原布局）';'联合优化复用｜标况（原布局）'});
    verifyTrue(testCase, all(arrayfun(@(view)view.Rendered, app.SimulationCaseViews(:))));
    for view = 1:4
        verifyEqual(testCase, numel(app.SimulationCaseViews(view, 1).Tab.Parent.Children), 1);
    end
    verifyEmpty(testCase, app.SimulationLog.ComparisonLogs{1}.faulty_thrusters);
end

function testTwoLayoutsAllComparisonViewsAndPhysicalOutputs(testCase)
    app = testCase.TestData.App;
    installTestLayouts(app);
    app.RunSimulationButtonPushed([]);
    assertSimulationCompleted(testCase, app);
    labels = {'标况（原布局）', '故障1（原布局）', ...
        '标况（测试布局）', '故障1（测试布局）'};
    verifyEqual(testCase, app.SimulationLog.ComparisonLabels, labels);
    verifyEqual(testCase, app.SimulationActualVerificationTable.Data(:, 1), ...
        app.SimulationLog.StrategyComparisonLabels');
    verifyEqual(testCase,size(app.SimulationActualVerificationTable.Data,1),3*numel(labels));
    verifySize(testCase, app.SimulationCaseViews, [4, 4]);
    expectedMainTabs = ["状态响应对比", "推力器实际输出对比", ...
        "位置姿态视图对比", "推力器实际脉宽对比", "实际干扰对比"];
    actualMainTabs = string({app.SimulationViewTabGroup.Children.Title});
    verifyEqual(testCase, sort(actualMainTabs), sort(expectedMainTabs));
    verifyFalse(testCase, any(actualMainTabs == "故障工况对比"));
    counts = [4, 6, 4, 12];
    for view = 1:4
        for caseIndex = 1:4
            app.renderSimulationCase(view, caseIndex);
            caseView = app.SimulationCaseViews(view, caseIndex);
            verifyEqual(testCase, caseView.Tab.Title, labels{caseIndex});
            verifyEqual(testCase, numel(caseView.Tab.Parent.Children), 4);
            verifyTrue(testCase, caseView.Rendered);
            verifyEqual(testCase, numel(caseView.Axes), counts(view));
            for axis = caseView.Axes
                verifyFalse(testCase, any(contains(string(axis.Title.String), ...
                    ["标况", "故障1", "原布局", "测试布局"])));
            end
        end
    end
    for caseIndex = [2, 4]
        log = app.SimulationLog.ComparisonLogs{caseIndex};
        verifyEqual(testCase, log.faulty_thrusters, 1);
        verifyTrue(testCase, all(log.Pulse_Actual_History(1, :) == 0));
        verifyTrue(testCase, all(log.Pulse_Widths(1, :) == 0));
        plot = findobj(app.SimulationCaseViews(4, caseIndex).Axes(1), 'Type', 'stair');
        verifyEqual(testCase, numel(plot), 1);
        verifyTrue(testCase, all(plot.YData == 0));
    end
    for caseIndex = 1:4
        log = app.SimulationLog.ComparisonLogs{caseIndex};
        B = app.SimulationLog.LayoutSet(app.SimulationLog.CaseLayoutIndices(caseIndex)).B;
        expected = app.CurrentParams.F_max * B * ...
            (log.Pulse_Actual_History / log.Control_Period);
        verifyEqual(testCase, log.Actual_Wrench_History, expected, 'AbsTol', 1e-12);
    end
    app.navigateToPage('闭环仿真');
    viewTabs = [app.SimulationPositionTab, app.SimulationCommandTab, ...
        app.SimulationTrajectoryTab, app.SimulationPulseTab];
    viewNames = {'state', 'output', 'trajectory', 'pulse'};
    artifactFolder = fullfile(testCase.TestData.Root, 'artifacts');
    if ~isfolder(artifactFolder), mkdir(artifactFolder); end
    for view = 1:4
        app.SimulationViewTabGroup.SelectedTab = viewTabs(view);
        caseView = app.SimulationCaseViews(view, 4);
        caseView.Tab.Parent.SelectedTab = caseView.Tab;
        drawnow;
        exportapp(app.UIFigure, fullfile(artifactFolder, ['comparison_ui_', viewNames{view}, '.png']));
    end
end

function testAllSingleFaultTabsIncludeNominal(testCase)
    app = testCase.TestData.App;
    app.FmaxField_5.Value = 2;
    app.FmaxField_6.Value = 0;
    app.RunSimulationButtonPushed([]);
    assertSimulationCompleted(testCase, app);
    labels = [{'标况（原布局）'}, arrayfun(@(k)sprintf('故障%d（原布局）', k), ...
        1:12, 'UniformOutput', false)];
    verifyEqual(testCase, app.SimulationLog.ComparisonLabels, labels);
    verifySize(testCase, app.SimulationCaseViews, [4, 13]);
    verifyEqual(testCase, app.SimulationActualVerificationTable.Data(:, 1), ...
        app.SimulationLog.StrategyComparisonLabels');
    verifyEqual(testCase,size(app.SimulationActualVerificationTable.Data,1),3*numel(labels));
    for view = 1:4
        tabTitles = arrayfun(@(v)v.Tab.Title, app.SimulationCaseViews(view, :), ...
            'UniformOutput', false);
        verifyEqual(testCase, tabTitles, labels);
        app.renderSimulationCase(view, 13);
        verifyEqual(testCase, app.SimulationCaseViews(view, 13).Tab.Title, '故障12（原布局）');
        verifyTrue(testCase, app.SimulationCaseViews(view, 13).Rendered);
    end
end

function testEachErrorAxisUsesMatchingResponseColor(testCase)
    app = testCase.TestData.App;
    fig = uifigure('Visible', 'off');
    cleaner = onCleanup(@()delete(fig)); %#ok<NASGU>
    grid = uigridlayout(fig, [2, 2]);
    axesList = gobjects(1, 4);
    for index = 1:4, axesList(index) = uiaxes(grid); end
    log = struct('Time', [0, 1, 2], 'Y', zeros(12, 3), ...
        'R', zeros(3, 3), 'Y_euler', zeros(3, 3), 'E', zeros(3, 3));
    log.Y(1:3, :) = [-1, 2, -3; 4, -5, 6; -7, 8, -9];
    log.Y_euler = [-0.1, 0.2, -0.3; 0.4, -0.5, 0.6; -0.7, 0.8, -0.9];
    options = struct('ShowFaultTime', false);
    RCPlotter.plotResponseComponents(axesList(1), log, {''}, 'pos', options);
    RCPlotter.plotResponseComponents(axesList(2), log, {''}, 'att', options);
    RCPlotter.plotErrorNorm(axesList(3), log, {''}, 'pos', options);
    RCPlotter.plotErrorNorm(axesList(4), log, {''}, 'att', options);
    colors = lines(3);
    expectedErrors = {abs(log.Y(1:3, :)), abs(log.Y_euler)};
    for type = 1:2
        response = findobj(axesList(type), 'Type', 'line');
        errors = findobj(axesList(type + 2), 'Type', 'line');
        verifyEqual(testCase, numel(response), 3);
        verifyEqual(testCase, numel(errors), 3);
        for component = 1:3
            responseIndex = find(arrayfun(@(line)isequal(line.Color, colors(component, :)), response));
            errorIndex = find(arrayfun(@(line)isequal(line.Color, colors(component, :)), errors));
            verifyEqual(testCase, numel(responseIndex), 1);
            verifyEqual(testCase, numel(errorIndex), 1);
            verifyEqual(testCase, errors(errorIndex).YData, expectedErrors{type}(component, :), 'AbsTol', 1e-12);
        end
    end
    verifyTrue(testCase, isvalid(app));
end

function testInterferenceUsesEachLayoutsMatrix(testCase)
    app = testCase.TestData.App;
    log = struct('Control_Time', 0, 'Requested_Wrench_History', ones(6, 1), ...
        'Actual_Wrench_History', zeros(6, 1), 'faulty_thrusters', [], ...
        'Alloc_Mode_History', "synchronous", 'Control_Period', 1, ...
        'Pulse_Orbit_History', ones(12, 1), 'Pulse_Att_History', ones(12, 1), ...
        'Raw_Max_Pulse_History', 0);
    result = app.buildActualInvocationVerification({ones(6, 12), 2 * ones(6, 12)}, ...
        {log, log}, {'标况（原布局）', '标况（测试布局）'});
    first = sscanf(result.Data{1, 4}, '%f');
    second = sscanf(result.Data{2, 4}, '%f');
    verifyEqual(testCase, second, 2 * first, 'RelTol', 1e-3);
    verifyEqual(testCase, result.Summary, '实际干扰对比');
end

function testFixedJointStrategyAndOldParameterFiles(testCase)
    app=testCase.TestData.App;
    verifyEmpty(testCase,app.AllocationModeDropDown_2); verifyEmpty(testCase,app.Label50_6);
    p=app.readParamsFromUI();
    verifyEqual(testCase,p.alloc_mode,'joint_optimization');
    verifyEqual(testCase,p.allocation_strategy,'joint_optimization');
    data=app.buildParameterFileTable(); row=find(string(data.Name)=="reuse_strategy");
    verifyEqual(testCase,string(data.Value(row)),"联合优化复用");
    data.Value{row}='同步分时复用';
    app.applyParameterFileTable(data);
    p=app.readParamsFromUI(); verifyEqual(testCase,p.alloc_mode,'joint_optimization');
    app.HelpButtonPushed([]); % No obsolete help dialog should be opened.
    verifyEmpty(testCase,app.SimulationScheduleTab);
    verifyEqual(testCase,string({app.SimulationViewTabGroup.Children.Title}), ...
        ["状态响应对比","位置姿态视图对比","推力器实际输出对比","推力器实际脉宽对比","实际干扰对比"]);
end

function testPolicyMetricsInterface(testCase)
    app=testCase.TestData.App;
    app.FmaxField_5.Value=0;
    app.MetricsEvaluateButtonPushed([]);
    verifyTrue(testCase,startsWith(app.StatusLabel.Text,'可重构设计指标计算完成'),app.StatusLabel.Text);
    verifyEqual(testCase,string({app.MetricsViewTabGroup.Children.Title}),["控制能力","可诊断性","归一化指标"]);
    verifyEqual(testCase,app.Label21.Text,'控制能力｜可诊断性');
    verifyEmpty(testCase,app.MetricsSingleFaultTab); verifyEmpty(testCase,app.SingleFaultTable);
    verifyEmpty(testCase,app.MetricsJtAxes); verifyEmpty(testCase,app.MetricsJfAxes);
    verifyFalse(testCase,isfield(app.EvaluationResult,'Score'));
    verifyFalse(testCase,isfield(app.EvaluationResult,'PolicyEvaluation'));
    verifySize(testCase,app.summaryToCell(app.EvaluationResult),[1,4]);
    verifyEqual(testCase,app.MetricsForceAxes.Title.String,'标况：力空间包络');
    verifyEqual(testCase,app.MetricsTorqueAxes.Title.String,'标况：力矩空间包络');
    verifyEmpty(testCase,app.MetricsForceAxes.Subtitle.String);
    verifyEqual(testCase,string(app.MetricsForceAxes.Legend.String),"原布局控制能力");
    verifyEqual(testCase,app.MetricsJcAxes.Title.String,'控制能力 J_c');
    verifyEqual(testCase,app.MetricsJoAxes.Title.String,'可诊断性 J_o');
    initial=app.EvaluationResult;
    app.navigateToPage('可重构评价');
    app.MetricsViewTabGroup.SelectedTab=app.MetricsControlTab; drawnow;
    exportapp(app.UIFigure,fullfile(testCase.TestData.Root,'artifacts','hardware_metrics_capacity.png'));
    app.MetricsViewTabGroup.SelectedTab=app.MetricsChartsTab; drawnow;
    exportapp(app.UIFigure,fullfile(testCase.TestData.Root,'artifacts','hardware_metrics_normalized.png'));
    app.MetricsEvaluateButtonPushed([]);
    verifyEqual(testCase,app.EvaluationResult,initial);
    % Repeated evaluation rebuilds all runtime cases without leftover axes or score tabs.
    app.FmaxField_5.Value=1; app.FmaxField_6.Value=0;
    app.MetricsEvaluateButtonPushed([]);
    verifyTrue(testCase,startsWith(app.StatusLabel.Text,'可重构设计指标计算完成'),app.StatusLabel.Text);
    verifyEqual(testCase,numel(app.EvaluationResult.HardwareEvaluation.FaultSets),13);
    verifyEqual(testCase,numel(findall(app.MetricsChartsTab,'Type','axes')),26);
    verifyEqual(testCase,numel(findall(app.MetricsControlTab,'Tag','TheorySwitchEnvelope')),26);
end

function installTestLayouts(app)
    order = [2:12, 1];
    app.LayoutEntries(2) = struct('Name', '测试布局', ...
        'B', app.ReferenceB(:, order), 'r', app.ReferenceR(:, order), 'Kind', 'imported');
    app.LayoutEntries(3) = struct('Name', '未选布局', ...
        'B', app.ReferenceB, 'r', app.ReferenceR, 'Kind', 'imported');
    app.refreshLayoutDropDown('测试布局');
end

function assertSimulationCompleted(testCase, app)
    assertTrue(testCase, startsWith(app.StatusLabel.Text, '闭环仿真完成'), app.StatusLabel.Text);
    assertTrue(testCase, isstruct(app.SimulationLog));
    assertTrue(testCase, isfield(app.SimulationLog, 'ComparisonLogs'));
end

function testJudgmentUsesContinuousInterior(testCase)
    app=testCase.TestData.App; p=app.readParamsFromUI();
    p.alloc_mode='joint_optimization'; p.allocation_strategy='joint_optimization';
    B=[eye(6),-eye(6)];
    a=app.evaluateReconfigJudgment('测试',B,p,{[],1});
    p.T=.001; p.t_min=10;
    b=app.evaluateReconfigJudgment('测试',B,p,{[],1});
    verifyEqual(testCase,a,b);
    verifyTrue(testCase,a(1).PolicyReconfigurable);
    verifyFalse(testCase,a(2).PolicyReconfigurable);
    verifyEqual(testCase,a(1).Conclusion,'可重构');
    verifyEqual(testCase,a(2).Conclusion,'不可重构');
end


function testGeneticAlgorithmControlsAndCleanFooter(testCase)
    app=testCase.TestData.App;
    verifyEqual(testCase,app.DropDown1.Items,{'遗传算法（GA）'});
    verifyEqual(testCase,app.Label35_3.Text,'种群大小');
    verifyEqual(testCase,app.Label36_3.Text,'最大迭代代数');
    verifyEqual(testCase,app.FunctionToleranceLabel.Text,'函数收敛容差');
    verifyFalse(testCase,isprop(app,'ProgressLabel'));
    verifyFalse(testCase,isprop(app,'SearchProgressTrack'));
    verifyFalse(testCase,isprop(app,'LoadSearchRecordButton'));
    verifyEqual(testCase,numel(app.GridLayout2.Children),1);
    verifyEqual(testCase,app.GridLayout2.Children,app.StatusLabel);
    verifyEqual(testCase,app.RootGrid.RowHeight,{72,'1x',34});
    cfg=app.readGASettings();
    verifyEqual(testCase,cfg.population_size,round(app.PopulationField.Value));
    verifyEqual(testCase,cfg.max_generations,round(app.GenerationField_3.Value));
    verifyEqual(testCase,cfg.population_size,500);
    verifyEqual(testCase,cfg.max_generations,100);
    app.navigateToPage('配置优化');
    app.LayoutViewTabGroup.SelectedTab=app.LayoutParametersTab; drawnow;
    exportapp(app.UIFigure,fullfile(testCase.TestData.Root,'artifacts','ga_optimization_ui.png'));
end


function testGeneticAlgorithmButtonCreatesUsableLayout(testCase)
    assumeTrue(testCase,exist('ga','file')==2);
    app=testCase.TestData.App;
    folder=testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
    oldRoot=app.ProjectRoot; oldPopulation=app.PopulationField.Value; oldGenerations=app.GenerationField_3.Value;
    restore=onCleanup(@()restoreGAControls(app,oldRoot,oldPopulation,oldGenerations)); %#ok<NASGU>
    app.ProjectRoot=folder.Folder; app.PopulationField.Value=4; app.GenerationField_3.Value=1;
    app.StartOptimizationButtonPushed([]);
    verifyFalse(testCase,app.OptimizationRunning);
    verifyEqual(testCase,app.OptimResult.source,"ga");
    verifyFalse(testCase,isfield(app.OptimResult,'boundary_only'));
    verifyEqual(testCase,app.OptimResult.optimization_variable_count,12);
    verifyTrue(testCase,isfile(app.OptimResult.output_file));
    verifyEqual(testCase,app.StartOptimizationButton_3.Enable,matlab.lang.OnOffSwitchState.on);
    verifyTrue(testCase,startsWith(app.StatusLabel.Text,'遗传算法完成'));
    verifyTrue(testCase,any(strcmp({app.LayoutEntries.Kind},'optimized')));
    data=app.readLayoutFile(char(app.OptimResult.output_file));
    verifySize(testCase,data,[6,12]);
end

function restoreGAControls(app,root,population,generations)
    app.ProjectRoot=root; app.PopulationField.Value=population; app.GenerationField_3.Value=generations;
end

function testGAStatusShowsCumulativeGenerationsAndRestarts(testCase)
    app=testCase.TestData.App;
    info=struct('Stage','restart','Generation',51,'MaxGenerations',500,'Best',-12000,'RestartCount',1);
    app.updateGAStatus(info);
    verifyTrue(testCase,contains(app.StatusLabel.Text,'停滞后重新探索'));
    verifyTrue(testCase,contains(app.StatusLabel.Text,'累计51/500代'));
    info.Stage='iter'; info.Generation=52;
    app.updateGAStatus(info);
    verifyTrue(testCase,contains(app.StatusLabel.Text,'累计52/500代'));
    verifyTrue(testCase,contains(app.StatusLabel.Text,'已重新探索1次'));
end

function testGridControlsLayoutAnglesAndFileRoundTrip(testCase)
    app=testCase.TestData.App;
    verifyFalse(testCase,isprop(app,'EditField1_2'));
    verifyFalse(testCase,isprop(app,'EditField1_3'));
    verifyFalse(testCase,isprop(app,'EditField1_4'));
    verifyFalse(testCase,isprop(app,'EditField1_5'));
    verifyEqual(testCase,app.PositionStepField.Value,1);
    verifyEqual(testCase,app.AngleStepField.Value,1);
    verifyEqual(testCase,app.NumericEditField2_4.Layout.Row,2);
    verifyEqual(testCase,app.NumericEditField2_4.Layout.Column,2);
    verifyEqual(testCase,app.NumericEditField2_5.Layout.Row,3);
    verifyEqual(testCase,app.NumericEditField2_6.Layout.Row,3);
    verifySize(testCase,app.LayoutTable.Data,[12,9]);
    verifyEqual(testCase,app.LayoutTable.ColumnEditable(8:9),[false,false]);
    app.populateLayoutTable(app.ReferenceB,app.ReferenceR);
    values=app.layoutTableNumericData();
    d=app.ReferenceB(1:3,:)'; d=d./vecnorm(d,2,2);
    a=values(:,8); b=values(:,9); inward=ones(12,1); inward(app.ReferenceR(1,:)'<0)=-1;
    reconstructed=[-inward.*cosd(b),sind(b).*cosd(a),sind(b).*sind(a)];
    verifyEqual(testCase,reconstructed,d,'AbsTol',1e-10);
    folder=testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
    data=array2table(values,'VariableNames',{'ID','X','Y','Z','Dx','Dy','Dz','Alpha','Beta'});
    file=fullfile(folder.Folder,'layout.csv'); writetable(data,file);
    [B,r]=app.readLayoutFile(file);
    verifyEqual(testCase,r,app.ReferenceR,'AbsTol',1e-10);
    verifyEqual(testCase,B(1:3,:)',d,'AbsTol',1e-10);
    app.PositionStepField.Value=2.5; app.AngleStepField.Value=.5;
    table=app.buildParameterFileTable();
    app.PositionStepField.Value=1; app.AngleStepField.Value=1;
    app.applyParameterFileTable(table);
    verifyEqual(testCase,app.PositionStepField.Value,2.5);
    verifyEqual(testCase,app.AngleStepField.Value,.5);
    app.PositionStepField.Value=1; app.AngleStepField.Value=1;
    app.navigateToPage('配置优化');
    app.LayoutViewTabGroup.SelectedTab=app.LayoutParametersTab; drawnow;
    exportapp(app.UIFigure,fullfile(testCase.TestData.Root,'artifacts','ga_optimization_ui.png'));
end


function testConfigurationUnitsNavigationAndRemovedViews(testCase)
    app=testCase.TestData.App;
    app.populateParameterControls(); app.populateLayoutTable(app.ReferenceB,app.ReferenceR);
    verifyEqual(testCase,app.FmaxField_4.Value,4000);
    verifyEqual(testCase,app.NumericEditField1_2.Value,1200);
    verifyEqual(testCase,app.NumericEditField2_4.Value,1200);
    verifyEqual(testCase,app.PositionStepLabel.Text,'位置精度');
    verifyEqual(testCase,app.AngleStepLabel.Text,'方向精度');
    verifyEmpty(testCase,app.AllocationModeDropDown_2);
    params=app.readParamsFromUI();
    verifyEqual(testCase,params.alloc_mode,'joint_optimization');
    cfg=app.readGASettings();
    verifyEqual(testCase,cfg.x_face,2); verifyEqual(testCase,cfg.y_max,.6); verifyEqual(testCase,cfg.z_max,.6);
    verifyEqual(testCase,app.Label7.Text,'布局配置优化');
    verifyEqual(testCase,app.Label14.Text,'配置优化');
    verifyTrue(testCase,any(strcmp(app.NavigationList.Items,'配置优化')));
    verifyEqual(testCase,app.StartOptimizationButton_3.Text,'优化布局');
    verifyEqual(testCase,string({app.LayoutViewTabGroup.Children.Title}),["当前布局","布局参数"]);
    verifyFalse(testCase,isprop(app,'LayoutViewsTab'));
    verifyFalse(testCase,isprop(app,'LayoutYZAxes'));
    verifyEqual(testCase,app.LayoutTable.ColumnName(end-1:end),{'α';'β'});
    shown=str2double(string(app.LayoutTable.Data(:,2:4)));
    verifyEqual(testCase,shown,app.ReferenceR'*1000,'AbsTol',1e-10);
    app.LayoutTable.Data{1,2}=1900;
    [~,r]=app.readLayoutFromTable(); verifyEqual(testCase,r(1,1),1.9,'AbsTol',1e-12);
    app.populateLayoutTable(app.ReferenceB,app.ReferenceR);
    fileTable=app.buildParameterFileTable();
    keys=string(fileTable.Name);
    row=find(keys=="install_boundary_L"); verifyEqual(testCase,string(fileTable.Unit(row)),"mm");
    % Legacy parameter files in metres must retain the same physical size.
    rows=ismember(keys,["install_face_X","install_boundary_L","install_boundary_W","min_install_distance"]);
    old=fileTable;
    for i=find(rows)'
        old.Value{i}=num2str(str2double(string(old.Value{i}))/1000,17);
        old.Unit{i}='m';
    end
    app.applyParameterFileTable(old);
    verifyEqual(testCase,app.FmaxField_4.Value,4000); verifyEqual(testCase,app.NumericEditField1_2.Value,1200);
    folder=testCase.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
    values=app.layoutTableNumericData(); values(:,2:4)=values(:,2:4)*1000;
    t=array2table(values,'VariableNames',{'ID','X_mm','Y_mm','Z_mm','Dx','Dy','Dz','Alpha','Beta'});
    file=fullfile(folder.Folder,'mm_layout.csv'); writetable(t,file);
    [~,r]=app.readLayoutFile(file); verifyEqual(testCase,r,app.ReferenceR,'AbsTol',1e-10);
    app.navigateToPage('配置优化'); app.LayoutViewTabGroup.SelectedTab=app.LayoutParametersTab; drawnow;
    exportapp(app.UIFigure,fullfile(testCase.TestData.Root,'artifacts','ga_optimization_ui.png'));
end


function testStepBasedFormattingRetainsPrecisionAndRefreshes(testCase)
    app=testCase.TestData.App;
    originalB=app.ReferenceB; originalR=app.ReferenceR;
    app.PositionStepField.Value=1; app.AngleStepField.Value=1;
    app.populateLayoutTable(app.ReferenceB,app.ReferenceR);
    verifyEqual(testCase,app.LayoutTable.Data{1,2},'2000');
    verifyEqual(testCase,app.LayoutTable.Data{1,3},'-600');
    verifyEqual(testCase,app.LayoutTable.Data{1,5},'-0.500');
    verifyEqual(testCase,app.LayoutTable.Data{5,5},'-0.707');
    verifyEqual(testCase,app.LayoutTable.Data{1,8},'0');
    precise=app.layoutTableNumericData();
    app.PositionStepField.Value=.5; app.AngleStepField.Value=.25;
    app.ResolutionDisplayChanged([]);
    verifyEqual(testCase,app.LayoutTable.Data{1,2},'2000.0');
    verifyEqual(testCase,app.LayoutTable.Data{1,8},'0.00');
    verifyEqual(testCase,app.LayoutTable.Data{5,5},'-0.707');
    verifyEqual(testCase,app.layoutTableNumericData(),precise,'AbsTol',1e-12);
    % Loading a layout with more significant digits must not quantize its calculation.
    B=app.ReferenceB; B(1:3,1)=[-.123456789; .456789123; .880123456];
    app.populateLayoutTable(B,app.ReferenceR);
    read=app.layoutTableNumericData();
    verifyEqual(testCase,read(1,5:7),B(1:3,1)','AbsTol',1e-14);
    % A user deliberately re-entering the displayed rounded value is an actual edit.
    app.ApplyLayoutButtonPushed(struct('Indices',[1,5]));
    verifyEqual(testCase,app.CurrentB(1,1)/app.CurrentB(2,1),-.123/B(2,1),'AbsTol',1e-12);
    app.PositionStepField.Value=1; app.AngleStepField.Value=1;
    app.ReferenceB=originalB; app.ReferenceR=originalR; app.CurrentB=originalB; app.CurrentR=originalR;
    app.populateLayoutTable(originalB,originalR);
    app.navigateToPage('配置优化'); app.LayoutViewTabGroup.SelectedTab=app.LayoutParametersTab; drawnow;
    exportapp(app.UIFigure,fullfile(testCase.TestData.Root,'artifacts','ga_optimization_ui.png'));
end

function testFullInstallationDimensionsAndLegacyFiles(testCase)
    app=testCase.TestData.App; app.populateParameterControls();
    fileTable=app.buildParameterFileTable(); keys=string(fileTable.Name);
    marker=keys=="installation_size_convention";
    verifyEqual(testCase,string(fileTable.Value(marker)),"full_length");
    dimensionRows=ismember(keys,["install_face_X","install_boundary_L","install_boundary_W"]);
    verifyEqual(testCase,str2double(string(fileTable.Value(dimensionRows))),[4000;1200;1200]);
    app.applyParameterFileTable(fileTable);
    cfg=app.readGASettings(); verifyEqual(testCase,[cfg.x_face,cfg.y_max,cfg.z_max],[2,.6,.6]);
    verifyEqual(testCase,app.currentBodyHalfSize(),[2,.6,.6],'AbsTol',1e-12);
    % 无口径标记的旧mm文件保存半尺寸。
    old=fileTable;
    for index=find(dimensionRows)'
        old.Value{index}=num2str(str2double(string(old.Value{index}))/2,17);
    end
    old(marker,:)=[];
    app.applyParameterFileTable(old);
    cfg=app.readGASettings(); verifyEqual(testCase,[cfg.x_face,cfg.y_max,cfg.z_max],[2,.6,.6]);
    % 同时兼容更早的米单位半尺寸文件，最小间距不应乘2。
    oldKeys=string(old.Name);
    rows=ismember(oldKeys,["install_face_X","install_boundary_L","install_boundary_W","min_install_distance"]);
    for index=find(rows)'
        old.Value{index}=num2str(str2double(string(old.Value{index}))/1000,17);
        old.Unit{index}='m';
    end
    app.applyParameterFileTable(old);
    cfg=app.readGASettings(); verifyEqual(testCase,[cfg.x_face,cfg.y_max,cfg.z_max],[2,.6,.6]);
    verifyEqual(testCase,app.FmaxField_4.Value,4000);
    verifyEqual(testCase,app.NumericEditField1_2.Value,1200);
    verifyEqual(testCase,app.NumericEditField2_4.Value,1200);
end

function testReconfigurationJudgmentLabelsColumnsAndOrder(testCase)
    app=testCase.TestData.App;
    verifyEqual(testCase,app.Label8.Text,'可重构性判断准则');
    verifyEqual(testCase,string({app.JudgmentViewTabGroup.Children.Title}),["可重构性判断","不同布局对比"]);
    verifyEqual(testCase,app.EvaluationTable.ColumnName, ...
        {'故障编号';'理论力裕度/N';'理论力矩裕度/Nm';'可重构判断'});
    p=app.readParamsFromUI(); B=[eye(6),-eye(6)];
    results=app.evaluateReconfigJudgment('测试',B,p,{[],1});
    data=app.judgmentToCell(results);
    verifySize(testCase,data,[2,4]);
    verifyEqual(testCase,data(:,4),{'可重构';'不可重构'});
    verifyEqual(testCase,cell2mat(data(:,2:3)),[results.HardwareForce;results.HardwareTorque]');
    layouts=struct('name','测试','B',B,'r',zeros(3,12));
    summary=RCPlotter.reconfigSummaryData(p,layouts,[0,1]);
    verifyEqual(testCase,summary.ColumnNames{4},'可重构数');
    verifyFalse(testCase,any(contains(string(summary.Data(:,3)),'硬件')));
    app.FmaxField_5.Value=0; app.EvaluateButtonPushed([]);
    verifySize(testCase,app.EvaluationTable.Data,[1,4]);
    verifyEqual(testCase,app.JudgmentViewTabGroup.SelectedTab,app.JudgmentDetailTab);
    app.navigateToPage('可重构判断'); drawnow;
    exportapp(app.UIFigure,fullfile(testCase.TestData.Root,'artifacts','reconfig_judgment_ui.png'));
end
