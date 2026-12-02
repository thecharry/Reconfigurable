classdef RCDesignerPrototype < matlab.apps.AppBase
    % RC-Designer图形界面及各模块交互。

    properties (Access = public)
        UIFigure                        matlab.ui.Figure
        RootGrid                        matlab.ui.container.GridLayout
        HeaderPanel                     matlab.ui.container.Panel
        GridLayout1                     matlab.ui.container.GridLayout
        Label1                          matlab.ui.control.Label
        OpenButton                      matlab.ui.control.Button
        ImportButton                    matlab.ui.control.Button
        BodyGrid                        matlab.ui.container.GridLayout
        NavigationPanel                 matlab.ui.container.Panel
        GridLayout3                     matlab.ui.container.GridLayout
        NavigationList                  matlab.ui.control.ListBox
        Button1                         matlab.ui.control.Button
        PageHostPanel                   matlab.ui.container.Panel
        TabGroup                        matlab.ui.container.TabGroup
        SimulationTab                   matlab.ui.container.Tab
        GridLayout10                    matlab.ui.container.GridLayout
        StartOptimizationButton_11      matlab.ui.control.Button
        StartOptimizationButton_10      matlab.ui.control.Button
        GenerateAllocationButton_2      matlab.ui.control.Button
        SimulationViewTabGroup          matlab.ui.container.TabGroup
        SimulationScheduleTab           matlab.ui.container.Tab
        SimulationScheduleGrid          matlab.ui.container.GridLayout
        SimulationScheduleControlGrid   matlab.ui.container.GridLayout
        SimulationScheduleCycleCountField  matlab.ui.control.NumericEditField
        SimulationScheduleCycleCountLabel  matlab.ui.control.Label
        SimulationScheduleStartTimeField  matlab.ui.control.NumericEditField
        SimulationScheduleStartTimeLabel  matlab.ui.control.Label
        SimulationScheduleAxes          matlab.ui.control.UIAxes
        SimulationPulseTab              matlab.ui.container.Tab
        SimulationPulseGrid             matlab.ui.container.GridLayout
        SimulationPulsePlaceholderAxes  matlab.ui.control.UIAxes
        SimulationTrajectoryTab         matlab.ui.container.Tab
        SimulationTrajectoryGrid        matlab.ui.container.GridLayout
        SimulationTrajectoryCaseTabGroup  matlab.ui.container.TabGroup
        SimulationNominalTrajectoryTab  matlab.ui.container.Tab
        SimulationNominalTrajectoryGrid  matlab.ui.container.GridLayout
        SimulationNominalTrajectoryYZAxes  matlab.ui.control.UIAxes
        SimulationNominalTrajectoryXZAxes  matlab.ui.control.UIAxes
        SimulationNominalTrajectoryXYAxes  matlab.ui.control.UIAxes
        SimulationNominalTrajectory3DAxes  matlab.ui.control.UIAxes
        SimulationCommandTab            matlab.ui.container.Tab
        SimulationCommandGrid           matlab.ui.container.GridLayout
        SimulationCommandCaseTabGroup   matlab.ui.container.TabGroup
        SimulationNominalCommandTab     matlab.ui.container.Tab
        SimulationNominalCommandGrid    matlab.ui.container.GridLayout
        SimulationTorqueZAxes           matlab.ui.control.UIAxes
        SimulationTorqueYAxes           matlab.ui.control.UIAxes
        SimulationTorqueXAxes           matlab.ui.control.UIAxes
        SimulationForceZAxes            matlab.ui.control.UIAxes
        SimulationForceYAxes            matlab.ui.control.UIAxes
        SimulationForceXAxes            matlab.ui.control.UIAxes
        SimulationPositionCaseTabGroup matlab.ui.container.TabGroup
        SimulationNominalPositionTab matlab.ui.container.Tab
        SimulationPositionHostGrid matlab.ui.container.GridLayout
        SimulationPulseCaseTabGroup matlab.ui.container.TabGroup
        SimulationNominalPulseTab matlab.ui.container.Tab
        SimulationPulseHostGrid matlab.ui.container.GridLayout
        SimulationScheduleCaseTabGroup matlab.ui.container.TabGroup
        SimulationNominalScheduleTab matlab.ui.container.Tab
        SimulationNominalScheduleGrid matlab.ui.container.GridLayout
        SimulationPositionTab           matlab.ui.container.Tab
        SimulationPositionGrid          matlab.ui.container.GridLayout
        SimulationAttitudeErrorAxes     matlab.ui.control.UIAxes
        SimulationPositionErrorAxes     matlab.ui.control.UIAxes
        SimulationAttitudeAxes          matlab.ui.control.UIAxes
        SimulationAxes                  matlab.ui.control.UIAxes
        Label10                         matlab.ui.control.Label
        AllocationTab                   matlab.ui.container.Tab
        GridLayout9                     matlab.ui.container.GridLayout
        StartOptimizationButton_9       matlab.ui.control.Button
        StartOptimizationButton_8       matlab.ui.control.Button
        GenerateAllocationButton        matlab.ui.control.Button
        AllocationViewTabGroup          matlab.ui.container.TabGroup
        AllocationStrategyTab           matlab.ui.container.Tab
        AllocationStrategyGrid          matlab.ui.container.GridLayout
        AllocationStrategyTable         matlab.ui.control.Table
        Label9                          matlab.ui.control.Label
        ReconfigDesignTab               matlab.ui.container.Tab
        GridLayout25                    matlab.ui.container.GridLayout
        StartOptimizationButton_7       matlab.ui.control.Button
        StartOptimizationButton_6       matlab.ui.control.Button
        MetricsViewTabGroup             matlab.ui.container.TabGroup
        MetricsPolicyTab                matlab.ui.container.Tab
        MetricsPolicyGrid               matlab.ui.container.GridLayout
        PolicyDetailTable               matlab.ui.control.Table
        PolicyInfoLabel                 matlab.ui.control.Label
        MetricsSingleFaultTab           matlab.ui.container.Tab
        MetricsSingleFaultGrid          matlab.ui.container.GridLayout
        SingleFaultTable                matlab.ui.control.Table
        SingleFaultInfoLabel            matlab.ui.control.Label
        MetricsChartsTab                matlab.ui.container.Tab
        MetricsChartsGrid               matlab.ui.container.GridLayout
        MetricsJfAxes                   matlab.ui.control.UIAxes
        MetricsJtAxes                   matlab.ui.control.UIAxes
        MetricsJoAxes                   matlab.ui.control.UIAxes
        MetricsJcAxes                   matlab.ui.control.UIAxes
        MetricsAnglesTab                matlab.ui.container.Tab
        MetricsAnglesGrid               matlab.ui.container.GridLayout
        MetricsAngleAxes3               matlab.ui.control.UIAxes
        MetricsAngleAxes2               matlab.ui.control.UIAxes
        MetricsAngleAxes1               matlab.ui.control.UIAxes
        MetricsControlTab               matlab.ui.container.Tab
        MetricsControlGrid              matlab.ui.container.GridLayout
        MetricsForceAxes                matlab.ui.control.UIAxes
        MetricsTorqueAxes               matlab.ui.control.UIAxes
        Label41                         matlab.ui.control.Label
        MetricsEvaluateButton           matlab.ui.control.Button
        EvaluationTab                   matlab.ui.container.Tab
        GridLayout8                     matlab.ui.container.GridLayout
        StartOptimizationButton_5       matlab.ui.control.Button
        StartOptimizationButton_4       matlab.ui.control.Button
        StartOptimizationButton_2       matlab.ui.control.Button
        Label8                          matlab.ui.control.Label
        JudgmentViewTabGroup            matlab.ui.container.TabGroup
        JudgmentSummaryTab              matlab.ui.container.Tab
        JudgmentSummaryGrid             matlab.ui.container.GridLayout
        JudgmentSummaryTable            matlab.ui.control.Table
        JudgmentDetailTab               matlab.ui.container.Tab
        JudgmentDetailGrid              matlab.ui.container.GridLayout
        EvaluationTable                 matlab.ui.control.Table
        OptimizationTab                 matlab.ui.container.Tab
        GridLayout7                     matlab.ui.container.GridLayout
        ParameterFileGrid_3             matlab.ui.container.GridLayout
        StartOptimizationButton_3       matlab.ui.control.Button
        DeleteLayoutButton              matlab.ui.control.Button
        Label7                          matlab.ui.control.Label
        ThrusterPanel_2                 matlab.ui.container.Panel
        ThrusterGrid_2                  matlab.ui.container.GridLayout
        Label34_4                       matlab.ui.control.Label
        NumericEditField2_4             matlab.ui.control.NumericEditField
        Label33_2                       matlab.ui.control.Label
        NumericEditField1_2             matlab.ui.control.NumericEditField
        FmaxField_2                     matlab.ui.control.NumericEditField
        Label49_2                       matlab.ui.control.Label
        Label24_19                      matlab.ui.control.Label
        Label24_20                      matlab.ui.control.Label
        Label24_22                      matlab.ui.control.Label
        Label24_23                      matlab.ui.control.Label
        Label34_5                       matlab.ui.control.Label
        NumericEditField2_5             matlab.ui.control.NumericEditField
        Label24_24                      matlab.ui.control.Label
        Label34_6                       matlab.ui.control.Label
        NumericEditField2_6             matlab.ui.control.NumericEditField
        Label24_25                      matlab.ui.control.Label
        Label49_4                       matlab.ui.control.Label
        FmaxField_4                     matlab.ui.control.NumericEditField
        Label24_33                      matlab.ui.control.Label
        PositionStepField               matlab.ui.control.NumericEditField
        AngleStepField                  matlab.ui.control.NumericEditField
        PositionStepLabel               matlab.ui.control.Label
        AngleStepLabel                  matlab.ui.control.Label
        PositionStepUnitLabel           matlab.ui.control.Label
        AngleStepUnitLabel              matlab.ui.control.Label
        Panel10_3                       matlab.ui.container.Panel
        GridLayout21_3                  matlab.ui.container.GridLayout
        Label35_3                       matlab.ui.control.Label
        PopulationField                 matlab.ui.control.NumericEditField
        Label36_3                       matlab.ui.control.Label
        GenerationField_3               matlab.ui.control.NumericEditField
        FunctionToleranceField        matlab.ui.control.NumericEditField
        FunctionToleranceLabel        matlab.ui.control.Label
        Label37                         matlab.ui.control.Label
        DropDown1                       matlab.ui.control.DropDown
        LayoutViewTabGroup              matlab.ui.container.TabGroup
        LayoutParametersTab             matlab.ui.container.Tab
        LayoutParametersGrid            matlab.ui.container.GridLayout
        LayoutTable                     matlab.ui.control.Table
        Layout3DTab                     matlab.ui.container.Tab
        Layout3DGrid                    matlab.ui.container.GridLayout
        LayoutAxes                      matlab.ui.control.UIAxes
        ApplyLayoutButton_2             matlab.ui.control.Button
        LayoutTemplateDropDown          matlab.ui.control.DropDown
        ParameterTab                    matlab.ui.container.Tab
        GridLayout5                     matlab.ui.container.GridLayout
        ThrusterPanel_4                 matlab.ui.container.Panel
        ThrusterGrid_4                  matlab.ui.container.GridLayout
        FmaxField_6                     matlab.ui.control.NumericEditField
        Label50_5                       matlab.ui.control.Label
        MinPulseField_5                 matlab.ui.control.NumericEditField
        Label50_4                       matlab.ui.control.Label
        FmaxField_5                     matlab.ui.control.NumericEditField
        Label49_5                       matlab.ui.control.Label
        Label24_40                      matlab.ui.control.Label
        Label24_39                      matlab.ui.control.Label
        Label4                          matlab.ui.control.Label
        ControllerPanel                 matlab.ui.container.Panel
        ControllerGrid                  matlab.ui.container.GridLayout
        Label47_12                      matlab.ui.control.Label
        FmaxField_12                    matlab.ui.control.NumericEditField
        FmaxField_11                    matlab.ui.control.NumericEditField
        FmaxField_10                    matlab.ui.control.NumericEditField
        FmaxField_9                     matlab.ui.control.NumericEditField
        FmaxField_8                     matlab.ui.control.NumericEditField
        FmaxField_7                     matlab.ui.control.NumericEditField
        Label47_11                      matlab.ui.control.Label
        Label47_10                      matlab.ui.control.Label
        Label47_9                       matlab.ui.control.Label
        Label47_8                       matlab.ui.control.Label
        Label47_7                       matlab.ui.control.Label
        ControlPeriodField              matlab.ui.control.NumericEditField
        Label47                         matlab.ui.control.Label
        Label24_11                      matlab.ui.control.Label
        SpacecraftPanel                 matlab.ui.container.Panel
        SpacecraftGrid                  matlab.ui.container.GridLayout
        JzzField                        matlab.ui.control.NumericEditField
        Label46                         matlab.ui.control.Label
        JyyField                        matlab.ui.control.NumericEditField
        Label45                         matlab.ui.control.Label
        JxxField                        matlab.ui.control.NumericEditField
        Label44                         matlab.ui.control.Label
        MassField                       matlab.ui.control.NumericEditField
        Label43                         matlab.ui.control.Label
        Label24_7                       matlab.ui.control.Label
        Label24_8                       matlab.ui.control.Label
        Label24_9                       matlab.ui.control.Label
        Label24_10                      matlab.ui.control.Label
        Panel8                          matlab.ui.container.Panel
        GridLayout19                    matlab.ui.container.GridLayout
        AllocationModeDropDown_2        matlab.ui.control.DropDown
        Label50_6                       matlab.ui.control.Label
        Label38                         matlab.ui.control.Label
        SimulationTimeField             matlab.ui.control.NumericEditField
        Label24                         matlab.ui.control.Label
        EditField1                      matlab.ui.control.EditField
        Label25                         matlab.ui.control.Label
        EditField2                      matlab.ui.control.EditField
        Label26                         matlab.ui.control.Label
        EditField3                      matlab.ui.control.EditField
        Label27                         matlab.ui.control.Label
        EditField4                      matlab.ui.control.EditField
        Label24_2                       matlab.ui.control.Label
        Label24_3                       matlab.ui.control.Label
        Label24_4                       matlab.ui.control.Label
        Label24_5                       matlab.ui.control.Label
        Label24_6                       matlab.ui.control.Label
        Label38_5                       matlab.ui.control.Label
        Label24_32                      matlab.ui.control.Label
        MinPulseField_4                 matlab.ui.control.NumericEditField
        ThrusterPanel_3                 matlab.ui.container.Panel
        ThrusterGrid_3                  matlab.ui.container.GridLayout
        MinPulseField_3                 matlab.ui.control.NumericEditField
        Label50_3                       matlab.ui.control.Label
        FmaxField_3                     matlab.ui.control.NumericEditField
        Label49_3                       matlab.ui.control.Label
        Label24_26                      matlab.ui.control.Label
        Label24_27                      matlab.ui.control.Label
        Label24_28                      matlab.ui.control.Label
        ParameterFileGrid_2             matlab.ui.container.GridLayout
        Button2_2                       matlab.ui.control.Button
        Button2_4                       matlab.ui.control.Button
        HomeTab                         matlab.ui.container.Tab
        GridLayout4                     matlab.ui.container.GridLayout
        Label3                          matlab.ui.control.Label
        Panel2                          matlab.ui.container.Panel
        GridLayout13                    matlab.ui.container.GridLayout
        Label12                         matlab.ui.control.Label
        Label13                         matlab.ui.control.Label
        Panel3                          matlab.ui.container.Panel
        GridLayout14                    matlab.ui.container.GridLayout
        Label14                         matlab.ui.control.Label
        Label15                         matlab.ui.control.Label
        Panel5                          matlab.ui.container.Panel
        GridLayout16                    matlab.ui.container.GridLayout
        Label18                         matlab.ui.control.Label
        Label19                         matlab.ui.control.Label
        Panel6                          matlab.ui.container.Panel
        GridLayout17                    matlab.ui.container.GridLayout
        Label20                         matlab.ui.control.Label
        Label21                         matlab.ui.control.Label
        Panel7                          matlab.ui.container.Panel
        GridLayout18                    matlab.ui.container.GridLayout
        Label22                         matlab.ui.control.Label
        Label23                         matlab.ui.control.Label
        HomeSimulationPanel             matlab.ui.container.Panel
        HomeSimulationGrid              matlab.ui.container.GridLayout
        HomeSimulationDesc              matlab.ui.control.Label
        HomeSimulationTitle             matlab.ui.control.Label
        Panel1                          matlab.ui.container.Panel
        GridLayout2                     matlab.ui.container.GridLayout
        StatusLabel                     matlab.ui.control.Label
    end

    properties (Access = private)
        ProjectRoot
        CurrentParams
        ReferenceB
        ReferenceR
        CurrentB
        CurrentR
        OptimResult
        OptimizationRunning = false
        ReconfigJudgmentResult
        EvaluationResult
        SimulationLog
        SimulationCaseViews = struct('Tab', {}, 'Grid', {}, 'Axes', {}, 'Rendered', {})
        AllocationFaultRows = []

        SimulationActualVerificationTab       matlab.ui.container.Tab
        SimulationActualVerificationGrid      matlab.ui.container.GridLayout
        SimulationActualVerificationSummaryLabel matlab.ui.control.Label
        SimulationActualVerificationTable     matlab.ui.control.Table
        LastParameterFile = ''
        ReportLines = {}
        LayoutEntries = struct('Name', {}, 'B', {}, 'r', {}, 'Kind', {})
        ImportedLayoutCount = 0
        OptimizedLayoutCount = 0
        MetricsDiagnosticDynamicAxes = gobjects(0)
        SimulationPulseDynamicAxes = gobjects(0)
    end

    methods (Access = private)

        function initializeApp(app)
            % 初始化软件界面。
            app.ProjectRoot = app.resolveProjectRoot();
            addpath(app.ProjectRoot, '-begin');
            app.createActualInvocationVerificationTab();
            app.wireCallbacks();
            app.refreshNavigationItems();
            app.loadDefaultState();
            [navigationLabels, navigationTabs] = app.availableNavigationTabs();
            if ~isempty(navigationLabels)
                app.NavigationList.Value = navigationLabels{1};
                app.TabGroup.SelectedTab = navigationTabs{1};
            end
            app.resizeMainTabGroup();
        end

        function projectRoot = resolveProjectRoot(app)
            % 定位试用软件所在目录。
            sourcePath = fileparts(mfilename('fullpath'));
            candidates = {fileparts(sourcePath), sourcePath, pwd, fileparts(pwd)};
            projectRoot = pwd;
            for index = 1:numel(candidates)
                candidate = candidates{index};
                if isfolder(candidate) && isfile(fullfile(candidate, 'Get_params.m'))
                    projectRoot = candidate;
                    return;
                end
            end
        end

        function [labels, tabs] = availableNavigationTabs(app)
            % 获取可用的导航页面。
            candidates = { ...
                '项目首页', 'HomeTab'; ...
                '输入条件', 'ParameterTab'; ...
                '配置优化', 'OptimizationTab'; ...
                '可重构判断', 'EvaluationTab'; ...
                '可重构评价', 'ReconfigDesignTab'; ...
                '调用策略', 'AllocationTab'; ...
                '闭环仿真', 'SimulationTab'; ...
                '结果报告', 'ReportTab'};
            labels = {};
            tabs = {};
            for index = 1:size(candidates, 1)
                propertyName = candidates{index, 2};
                if ~isprop(app, propertyName)
                    continue;
                end
                tab = app.(propertyName);
                if isempty(tab) || ~isvalid(tab)
                    continue;
                end
                labels{end + 1} = candidates{index, 1};
                tabs{end + 1} = tab;
            end
        end

        function refreshNavigationItems(app)
            % 刷新导航选项。
            [labels, ~] = app.availableNavigationTabs();
            app.NavigationList.Items = labels;
            if isempty(labels)
                return;
            end
            if ~any(strcmp(labels, app.NavigationList.Value))
                app.NavigationList.Value = labels{1};
            end
        end

        function navigateToPage(app, pageLabel)
            % 切换到指定页面。
            [labels, tabs] = app.availableNavigationTabs();
            index = find(strcmp(labels, pageLabel), 1, 'first');
            if isempty(index)
                return;
            end
            app.NavigationList.Value = labels{index};
            app.TabGroup.SelectedTab = tabs{index};
            if strcmp(labels{index}, '配置优化')
                app.drawLayout();
            end
        end

        function wireCallbacks(app)
            % 绑定界面交互回调。
            app.NavigationList.ValueChangedFcn = createCallbackFcn(app, @NavigationListValueChanged, true);
            app.OpenButton.ButtonPushedFcn = createCallbackFcn(app, @OpenButtonPushed, true);
            app.ImportButton.ButtonPushedFcn = createCallbackFcn(app, @ImportButtonPushed, true);
            app.Button1.ButtonPushedFcn = createCallbackFcn(app, @HelpButtonPushed, true);
            app.Button2_2.ButtonPushedFcn = createCallbackFcn(app, @ResetParameterButtonPushed, true);
            app.Button2_4.ButtonPushedFcn = createCallbackFcn(app, @LoadParameterButtonPushed, true);
            app.NumericEditField1_2.ValueChangedFcn = createCallbackFcn(app, @LayoutBoundaryValueChanged, true);
            app.NumericEditField2_4.ValueChangedFcn = createCallbackFcn(app, @LayoutBoundaryValueChanged, true);
            app.LayoutTemplateDropDown.ValueChangedFcn = createCallbackFcn(app, @LayoutTemplateDropDownValueChanged, true);
            app.LayoutTable.CellEditCallback = createCallbackFcn(app, @ApplyLayoutButtonPushed, true);
            app.PositionStepField.ValueChangedFcn=createCallbackFcn(app,@ResolutionDisplayChanged,true);
            app.AngleStepField.ValueChangedFcn=createCallbackFcn(app,@ResolutionDisplayChanged,true);
            app.ApplyLayoutButton_2.ButtonPushedFcn = createCallbackFcn(app, @ImportLayoutButtonPushed, true);
            app.DeleteLayoutButton.ButtonPushedFcn = createCallbackFcn(app, @DeleteLayoutButtonPushed, true);
            app.StartOptimizationButton_3.ButtonPushedFcn = createCallbackFcn(app, @StartOptimizationButtonPushed, true);
            app.StartOptimizationButton_2.ButtonPushedFcn = createCallbackFcn(app, @EvaluateButtonPushed, true);
            app.MetricsEvaluateButton.ButtonPushedFcn = createCallbackFcn(app, @MetricsEvaluateButtonPushed, true);
            app.GenerateAllocationButton.ButtonPushedFcn = createCallbackFcn(app, @GenerateAllocationButtonPushed, true);

            app.GenerateAllocationButton_2.ButtonPushedFcn = createCallbackFcn(app, @RunSimulationButtonPushed, true);
            conditionButtons = {'StartOptimizationButton_5', 'StartOptimizationButton_7', ...
                'StartOptimizationButton_9', 'StartOptimizationButton_11'};
            layoutButtons = {'StartOptimizationButton_4', 'StartOptimizationButton_6', ...
                'StartOptimizationButton_8', 'StartOptimizationButton_10'};
            for index = 1:numel(conditionButtons)
                app.(conditionButtons{index}).ButtonPushedFcn = createCallbackFcn(app, @NavigateToParameterButtonPushed, true);
                app.(layoutButtons{index}).ButtonPushedFcn = createCallbackFcn(app, @NavigateToOptimizationButtonPushed, true);
            end
            app.PageHostPanel.SizeChangedFcn = createCallbackFcn(app, @PageHostPanelSizeChanged, true);
        end

        function loadDefaultState(app)
            % 载入默认参数与界面状态。
            try
                app.CurrentParams = Get_params();
            catch ME
                uialert(app.UIFigure, ['默认参数加载失败：', ME.message], '参数错误');
                rethrow(ME);
            end
            app.ReferenceB = app.CurrentParams.B_all;
            app.ReferenceR = app.CurrentParams.r_all;
            app.CurrentB = app.CurrentParams.B_all;
            app.CurrentR = app.CurrentParams.r_all;
            app.LayoutEntries = struct('Name', '原布局', ...
                'B', app.ReferenceB, 'r', app.ReferenceR, 'Kind', 'original');
            app.ImportedLayoutCount = 0;
            app.OptimizedLayoutCount = 0;
            app.OptimResult = [];
            app.ReconfigJudgmentResult = [];
            app.EvaluationResult = [];
            app.SimulationLog = [];
            app.resetSimulationComparisonViews();
            if ~isempty(app.SimulationPulseDynamicAxes)
                delete(app.SimulationPulseDynamicAxes( ...
                    isgraphics(app.SimulationPulseDynamicAxes)));
            end
            app.SimulationPulseDynamicAxes = gobjects(0);
            if isgraphics(app.SimulationPulsePlaceholderAxes)
                cla(app.SimulationPulsePlaceholderAxes, 'reset');
                app.SimulationPulsePlaceholderAxes.Visible = 'off';
            end
            app.populateParameterControls();
            app.refreshLayoutDropDown('原布局');
            app.prepareDiagnosticAxes(1);
            app.populateLayoutTable(app.CurrentB, app.CurrentR);
            app.drawLayout();
            app.updateAllocationStrategyTable([]);
            app.updateActualInvocationVerification([]);
            app.updateReport("已载入默认参数和原始推力器布局。");
            app.setStatus('就绪｜已载入默认参数');
        end

        function populateParameterControls(app)
            % 将参数填入界面控件。
            app.resetMetricsComparisonTabs();
            params = app.CurrentParams;
            app.MassField.Value = params.m;
            app.JxxField.Value = params.J(1, 1);
            app.JyyField.Value = params.J(2, 2);
            app.JzzField.Value = params.J(3, 3);
            app.ControlPeriodField.Value = params.T;
            app.FmaxField_2.Value = params.Num;
            app.FmaxField_3.Value = params.F_max;
            app.MinPulseField_3.Value = params.t_min;

            app.EditField1.Value = '[0,15,55]';
            app.EditField2.Value = '[5,25,35]';
            app.EditField3.Value = '[0,15,55]';
            app.EditField4.Value = '[5,25,35]';
            app.SimulationTimeField.Value = 2000;
            app.MinPulseField_4.Value = 0.005;
            app.FmaxField_7.Value = app.paramOrDefault(params, 'Kp_pos', 10);
            app.FmaxField_8.Value = app.paramOrDefault(params, 'Kd_pos', 300);
            app.FmaxField_9.Value = app.paramOrDefault(params, 'Kp_att', 400);
            app.FmaxField_10.Value = app.paramOrDefault(params, 'Ki_att', 20);
            app.FmaxField_11.Value = app.paramOrDefault(params, 'Kd_att', 3200);
            app.FmaxField_4.Value = 4000;
            app.FmaxField_4.Tooltip='两个安装面之间的完整距离X，安装坐标为±X/2，单位mm。';
            app.NumericEditField1_2.Value = 1200;
            app.NumericEditField1_2.Tooltip='Y方向完整边界长度L，坐标范围为±L/2，单位mm。';
            app.NumericEditField2_4.Value = 1200;
            app.NumericEditField2_4.Tooltip='Z方向完整边界长度W，坐标范围为±W/2，单位mm。';
            app.NumericEditField2_5.Value = 0;
            app.NumericEditField2_6.Value = 0;
            app.PositionStepField.Value = 1;
            app.AngleStepField.Value = 1;
            app.PopulationField.Value = 500;
            app.GenerationField_3.Value = 100;
            app.FunctionToleranceField.Value = 1e-4;
            app.FunctionToleranceField.Enable = 'on';
            app.FmaxField_5.Value = 1;
            app.FmaxField_6.Value = 1;
            app.MinPulseField_5.Value = 1000;

            app.syncAllocationStrategyControl();
        end

        function params = readParamsFromUI(app)
            % 从界面读取输入参数。
            if isempty(app.CurrentParams)
                params = Get_params();
            else
                params = app.CurrentParams;
            end

            params.m = app.MassField.Value;
            params.J(1, 1) = app.JxxField.Value;
            params.J(2, 2) = app.JyyField.Value;
            params.J(3, 3) = app.JzzField.Value;
            params.Num = round(app.FmaxField_2.Value);
            params.F_max = app.FmaxField_3.Value;
            params.T = app.ControlPeriodField.Value;
            params.t_min = app.MinPulseField_3.Value;
            params.alloc_mode = app.mapAllocationMode('联合优化复用');
            params.allocation_strategy = 'joint_optimization';
            params.evaluation_reference_length = 2;
            params.R_earth = app.paramOrDefault(params, 'R_earth', 6371000);
            params.h_orbit = app.paramOrDefault(params, 'h_orbit', 400000);
            params.mu = app.paramOrDefault(params, 'mu', 3.986e14);
            params.n = sqrt(params.mu / (params.R_earth + params.h_orbit)^3);
            params.Kp_pos = app.FmaxField_7.Value;
            params.Kd_pos = app.FmaxField_8.Value;
            params.Kp_att = app.FmaxField_9.Value;
            params.Ki_att = app.FmaxField_10.Value;
            params.Kd_att = app.FmaxField_11.Value;

            if ~isempty(app.CurrentB) && size(app.CurrentB, 2) == params.Num
                params.B_all = app.CurrentB;
                params.r_all = app.CurrentR;
            elseif ~isempty(app.ReferenceB) && size(app.ReferenceB, 2) == params.Num
                params.B_all = app.ReferenceB;
                params.r_all = app.ReferenceR;
            end

            if isstruct(app.OptimResult) && isfield(app.OptimResult,'feasible') && app.OptimResult.feasible && ...
                    isfield(app.OptimResult,'B_opt') && isfield(app.OptimResult,'constraints') && ...
                    all(isfield(app.OptimResult.constraints,{'x_face','pure_tolerance','min_axis_capacity','max_group_size'})) && ...
                    isfield(params,'B_all') && isequal(params.B_all,app.OptimResult.B_opt)
                cfg = app.OptimResult.constraints;
                params.strict_group_contract = struct('row_reference',params.F_max*[ones(3,1);cfg.x_face*ones(3,1)], ...
                    'reference_length',cfg.x_face,'pure_tolerance',cfg.pure_tolerance, ...
                    'min_axis_capacity',cfg.min_axis_capacity,'max_group_size',cfg.max_group_size);
                params.strict_contract_matrix = params.B_all;
            elseif isfield(params,'strict_group_contract') && (~isfield(params,'strict_contract_matrix') || ...
                    ~isfield(params,'B_all') || ~isequal(params.B_all,params.strict_contract_matrix))
                params = rmfield(params,'strict_group_contract');
                if isfield(params,'strict_contract_matrix'), params = rmfield(params,'strict_contract_matrix'); end
            end
            if isfield(params,'strict_group_contract') && isfield(params.strict_group_contract,'reference_length')
                params.strict_group_contract.row_reference = params.F_max*[ones(3,1);params.strict_group_contract.reference_length*ones(3,1)];
            end
            app.CurrentParams = params;
        end

        function value = paramOrDefault(app, params, fieldName, defaultValue)
            % 读取参数或使用默认值。
            value = defaultValue;
            if isstruct(params) && isfield(params, fieldName) && ...
                    isnumeric(params.(fieldName)) && isscalar(params.(fieldName)) && ...
                    isfinite(params.(fieldName))
                value = params.(fieldName);
            end
        end

        function populateLayoutTable(app, B, r)
            % 将布局数据填入参数表。
            if isempty(B) || isempty(r)
                return;
            end
            nThruster = size(B, 2);
            app.setLayoutTableData([(1:nThruster)', r', B(1:3, :)']);
        end

        function setLayoutTableData(app, numericData)
            % 设置布局参数表数据。

            numericData=double(numericData(:,1:7));
            numericData(:,1)=round(numericData(:,1));
            directions=numericData(:,5:7); lengths=vecnorm(directions,2,2);
            if any(lengths<1e-12) || any(~isfinite(numericData),'all')
                error('RCDesigner:InvalidLayoutTable','布局数据须有限，方向向量不能为零。');
            end
            directions=directions./lengths;
            alpha=mod(atan2d(directions(:,3),directions(:,2)),360);
            alpha(abs(alpha-360)<1e-8 | vecnorm(directions(:,2:3),2,2)<1e-12)=0;
            inward=ones(size(alpha)); inward(numericData(:,2)<0)=-1;
            beta=acosd(max(-1,min(1,-inward.*directions(:,1))));
            displayData=numericData; displayData(:,2:4)=displayData(:,2:4)*1000;
            fullValues=[displayData,alpha,beta];
            places=[0,repmat(app.stepDecimalPlaces(app.PositionStepField.Value),1,3), ...
                3,3,3,repmat(app.stepDecimalPlaces(app.AngleStepField.Value),1,2)];
            tableData=cell(size(fullValues));
            for row=1:size(fullValues,1)
                tableData{row,1}=uint32(fullValues(row,1));
                for col=2:9
                    value=fullValues(row,col);
                    if abs(value)<.5*10^(-places(col)), value=0; end
                    tableData{row,col}=sprintf('%.*f',places(col),value);
                end
            end
            app.LayoutTable.Data=tableData;
            app.LayoutTable.ColumnFormat=repmat({'char'},1,9);

            app.LayoutTable.UserData=struct('FullValues',fullValues,'RenderedData',{tableData});
        end

        function places=stepDecimalPlaces(app,step)
            % 根据精度计算显示小数位数。
            places=0;
            for count=0:12
                scaled=step*10^count;
                if abs(scaled-round(scaled))<=1e-9*max(abs(scaled),realmin)
                    places=count; return;
                end
            end
            places=12;
        end

        function ResolutionDisplayChanged(app,event)
            % 更新精度变化后的数值显示。
            if isempty(app.LayoutTable.Data), return; end
            values=app.layoutTableNumericData();
            app.setLayoutTableData(values(:,1:7));
        end

        function data = layoutTableNumericData(app)
            % 提取布局参数表的数值数据。
            rawData = app.LayoutTable.Data;
            if istable(rawData)
                rawData = table2cell(rawData);
            end
            if ~iscell(rawData)
                data = double(rawData);
                data(:,2:4)=data(:,2:4)/1000;
                return;
            end

            data = zeros(size(rawData));
            for row = 1:size(rawData, 1)
                for column = 1:size(rawData, 2)
                    value = rawData{row, column};
                    cached=app.LayoutTable.UserData;
                    if isstruct(cached) && isfield(cached,'FullValues') && ...
                            isequal(size(cached.FullValues),size(rawData)) && ...
                            isequaln(value,cached.RenderedData{row,column})
                        data(row,column)=cached.FullValues(row,column);
                        continue;
                    end
                    if (isnumeric(value) || islogical(value)) && isscalar(value)
                        data(row, column) = double(value);
                    elseif (ischar(value) || (isstring(value) && isscalar(value)))
                        parsedValue = str2double(string(value));
                        if ~isfinite(parsedValue)
                            error('布局表第 %d 行第 %d 列不是有效数值。', row, column);
                        end
                        data(row, column) = parsedValue;
                    else
                        error('布局表第 %d 行第 %d 列不是有效标量数值。', row, column);
                    end
                end
            end
            data(:,2:4)=data(:,2:4)/1000;
        end

        function [B, r] = readLayoutFromTable(app)
            % 从参数表读取布局。
            data = app.layoutTableNumericData();
            r = data(:, 2:4)';
            d = data(:, 5:7)';
            for index = 1:size(d, 2)
                nrm = norm(d(:, index));
                if nrm < 1e-12
                    error('第 %d 台推力器方向向量不能为零。', index);
                end
                d(:, index) = d(:, index) / nrm;
            end
            B = zeros(6, size(data, 1));
            B(1:3, :) = d;
            for index = 1:size(data, 1)
                B(4:6, index) = cross(r(:, index), d(:, index));
            end
        end

        function drawLayout(app)
            % 绘制当前布局。
            if isempty(app.CurrentB) || isempty(app.CurrentR)
                return;
            end
            bodyHalfSize = app.currentBodyHalfSize();
            options = struct('BodyHalfSize', bodyHalfSize, ...
                'BodyFaceColor', [0.8, 0.8, 0.8], ...
                'BodyFaceAlpha', 0.18, 'BodyLineWidth', 1.6);
            RCPlotter.plotLayout3D( ...
                app.LayoutAxes, app.CurrentB, app.CurrentR, options);
            app.validateLayout();
        end

        function bodyHalfSize = currentBodyHalfSize(app)
            % 获取当前飞行器半尺寸。
            xHalf = 2;
            if ~isempty(app.CurrentR)
                currentX = max(abs(app.CurrentR(1, :)));
                if isfinite(currentX) && currentX > 1e-9
                    xHalf = currentX;
                end
            end
            yHalf = max(app.NumericEditField1_2.Value/2000, 1e-6);
            zHalf = max(app.NumericEditField2_4.Value/2000, 1e-6);
            bodyHalfSize = [xHalf, yHalf, zHalf];
        end

        function layoutSet = buildLayoutSet(app)
            % 构建布局集合。
            layoutSet = app.buildCompatibleLayoutSet(3, size(app.CurrentB, 2));
        end

        function layoutSet = buildAllCompatibleLayoutSet(app, targetCount)
            % 构建全部台数兼容的布局集合。
            if nargin < 2 || isempty(targetCount)
                targetCount = size(app.CurrentB, 2);
            end
            layoutSet = app.buildCompatibleLayoutSet(inf, targetCount);
        end

        function layoutSet = buildCompatibleLayoutSet(app, maximumLayouts, targetCount)
            % 构建台数兼容的布局集合。
            entries = app.LayoutEntries;
            if isempty(entries)
                entries = struct('Name', '原布局', ...
                    'B', app.ReferenceB, 'r', app.ReferenceR, 'Kind', 'original');
            end
            compatible = arrayfun(@(entry)size(entry.B, 2) == targetCount && ...
                size(entry.r, 2) == targetCount, entries);
            entries = entries(compatible);
            if isempty(entries)
                entries = struct('Name', app.LayoutTemplateDropDown.Value, ...
                    'B', app.CurrentB, 'r', app.CurrentR, 'Kind', 'current');
            end
            if isfinite(maximumLayouts)
                entries = entries(1:min(maximumLayouts, numel(entries)));
            end
            layoutSet = repmat(struct('name', '', 'B', [], 'r', []), 1, numel(entries));
            for index = 1:numel(entries)
                layoutSet(index) = struct('name', entries(index).Name, ...
                    'B', entries(index).B, 'r', entries(index).r);
            end
        end

        function axesList = prepareDiagnosticAxes(app, layoutCount)
            % 准备可诊断性绘图坐标轴。
            if layoutCount < 1
                error('可诊断性页至少需要一个布局。');
            end
            if ~isempty(app.MetricsDiagnosticDynamicAxes)
                validAxes = app.MetricsDiagnosticDynamicAxes( ...
                    isgraphics(app.MetricsDiagnosticDynamicAxes));
                if ~isempty(validAxes)
                    delete(validAxes);
                end
            end
            app.MetricsDiagnosticDynamicAxes = gobjects(0);

            baseAxes = [app.MetricsAngleAxes1, app.MetricsAngleAxes2, ...
                app.MetricsAngleAxes3];
            for index = 1:numel(baseAxes)
                baseAxes(index).Visible = 'off';
                baseAxes(index).Layout.Row = 1;
                baseAxes(index).Layout.Column = 1;
            end

            if layoutCount <= 3
                columnCount = layoutCount;
                rowCount = 1;
            else
                columnCount = ceil(sqrt(layoutCount));
                rowCount = ceil(layoutCount / columnCount);
            end
            app.MetricsAnglesGrid.ColumnWidth = repmat({'1x'}, 1, columnCount);
            app.MetricsAnglesGrid.RowHeight = repmat({'1x'}, 1, rowCount);

            extraCount = max(0, layoutCount - numel(baseAxes));
            dynamicAxes = gobjects(1, extraCount);
            for index = 1:extraCount
                dynamicAxes(index) = uiaxes(app.MetricsAnglesGrid);
            end
            app.MetricsDiagnosticDynamicAxes = dynamicAxes;
            axesList = [baseAxes(1:min(layoutCount, numel(baseAxes))), dynamicAxes];
            for index = 1:layoutCount
                axesList(index).Visible = 'on';
                axesList(index).Layout.Row = ceil(index / columnCount);
                axesList(index).Layout.Column = mod(index - 1, columnCount) + 1;
            end
        end

        function axesList = prepareThrusterPulseAxes(app, thrusterCount)
            % 准备推力器脉宽绘图坐标轴。
            if thrusterCount < 1
                error('脉宽显示至少需要一台推力器。');
            end
            if ~isempty(app.SimulationPulseDynamicAxes)
                validAxes = app.SimulationPulseDynamicAxes( ...
                    isgraphics(app.SimulationPulseDynamicAxes));
                if ~isempty(validAxes)
                    delete(validAxes);
                end
            end
            app.SimulationPulseDynamicAxes = gobjects(0);

            columnCount = min(3, thrusterCount);
            rowCount = ceil(thrusterCount / columnCount);
            app.SimulationPulseGrid.ColumnWidth = ...
                repmat({'1x'}, 1, columnCount);
            if isprop(app.SimulationPulseGrid, 'Scrollable')
                app.SimulationPulseGrid.Scrollable = 'on';
                app.SimulationPulseGrid.RowHeight = repmat({210}, 1, rowCount);
            else
                app.SimulationPulseGrid.RowHeight = ...
                    repmat({'1x'}, 1, rowCount);
            end

            axesList = gobjects(1, thrusterCount);
            axesList(1) = app.SimulationPulsePlaceholderAxes;
            axesList(1).Visible = 'on';
            extraAxes = gobjects(1, max(0, thrusterCount - 1));
            for index = 2:thrusterCount
                extraAxes(index - 1) = uiaxes(app.SimulationPulseGrid);
                axesList(index) = extraAxes(index - 1);
            end
            app.SimulationPulseDynamicAxes = extraAxes;
            for index = 1:thrusterCount
                axesList(index).Layout.Row = ceil(index / columnCount);
                axesList(index).Layout.Column = mod(index - 1, columnCount) + 1;
                axesList(index).Visible = 'on';
            end
        end

        function refreshLayoutDropDown(app, selectedName)
            % 刷新布局下拉选项。
            if isempty(app.LayoutEntries)
                names = {'原布局'};
                selectedName = '原布局';
                app.updateLayoutSelectors(names, selectedName);
                return;
            end
            names = {app.LayoutEntries.Name};
            if nargin < 2 || ~any(strcmp(names, selectedName))
                selectedName = names{1};
            end
            app.updateLayoutSelectors(names, selectedName);
        end

        function updateLayoutSelectors(app, names, selectedName)
            % 更新各模块布局选择控件。
            selectorNames = {'LayoutTemplateDropDown'};
            for selectorIndex = 1:numel(selectorNames)
                propertyName = selectorNames{selectorIndex};
                if ~isprop(app, propertyName)
                    continue;
                end
                selector = app.(propertyName);
                if isempty(selector) || ~isvalid(selector)
                    continue;
                end
                previousValue = char(string(selector.Value));
                selector.Items = names;
                if any(strcmp(names, selectedName))
                    selector.Value = selectedName;
                elseif any(strcmp(names, previousValue))
                    selector.Value = previousValue;
                else
                    selector.Value = names{1};
                end
            end
        end

        function selectedName = selectedLayoutName(app, selectorName)
            % 获取当前选中布局名称。
            selectedName = app.LayoutTemplateDropDown.Value;
            if isprop(app, selectorName)
                selector = app.(selectorName);
                if ~isempty(selector) && isvalid(selector)
                    selectedName = selector.Value;
                end
            end
        end

        function layout = selectedJudgmentLayout(app)
            % 获取可重构判断所选布局。
            selectedName = app.selectedLayoutName('LayoutTemplateDropDown');
            index = find(strcmp({app.LayoutEntries.Name}, selectedName), 1, 'first');
            if isempty(index)
                error('未找到配置优化页选择的布局“%s”。', selectedName);
            end
            layout = struct('name', app.LayoutEntries(index).Name, ...
                'B', app.LayoutEntries(index).B, 'r', app.LayoutEntries(index).r);
        end

        function layout = selectedAllocationLayout(app)
            % 获取调用策略所选布局。
            selectedName = app.selectedLayoutName('LayoutTemplateDropDown');
            index = find(strcmp({app.LayoutEntries.Name}, selectedName), 1, 'first');
            if isempty(index)
                error('未找到配置优化页选择的布局“%s”。', selectedName);
            end
            layout = struct('name', app.LayoutEntries(index).Name, ...
                'B', app.LayoutEntries(index).B, 'r', app.LayoutEntries(index).r);
        end

        function layoutSet = buildComparisonLayoutSet(app, selectedLayout)
            % 构建参与对比的布局集合。
            layoutSet = struct('name', '原布局', 'B', app.ReferenceB, 'r', app.ReferenceR);
            if ~strcmp(selectedLayout.name, '原布局')
                layoutSet(end + 1) = selectedLayout;
            end
        end

        function label = comparisonCaseLabel(app, layoutName, faultSet)
            % 生成对比工况标签。
            if isempty(faultSet)
                condition = '标况';
            else
                condition = ['故障', app.faultSetText(faultSet)];
            end
            if ~contains(layoutName, '布局'), layoutName = [layoutName, '布局']; end
            label = sprintf('%s（%s）', condition, layoutName);
        end

        function layout = selectedSimulationLayout(app)
            % 获取闭环仿真所选布局。
            selectedName = app.selectedLayoutName('LayoutTemplateDropDown');
            index = find(strcmp({app.LayoutEntries.Name}, selectedName), 1, 'first');
            if isempty(index)
                error('未找到配置优化页选择的布局“%s”。', selectedName);
            end
            layout = struct('name', app.LayoutEntries(index).Name, ...
                'B', app.LayoutEntries(index).B, 'r', app.LayoutEntries(index).r);
        end

        function name = addLayoutEntry(app, kind, B, r)
            % 新增布局条目。
            [B, r] = app.normalizeLayoutData(B, r);
            switch lower(kind)
                case 'imported'
                    app.ImportedLayoutCount = app.ImportedLayoutCount + 1;
                    name = sprintf('导入布局%d', app.ImportedLayoutCount);
                case 'optimized'
                    app.OptimizedLayoutCount = app.OptimizedLayoutCount + 1;
                    name = sprintf('优化布局%d', app.OptimizedLayoutCount);
                case 'diagnostic'
                    app.ImportedLayoutCount = app.ImportedLayoutCount + 1;
                    name = sprintf('待验证候选%d', app.ImportedLayoutCount);
                otherwise
                    error('未知布局类型：%s', kind);
            end
            entry = struct('Name', name, 'B', B, 'r', r, 'Kind', lower(kind));
            app.LayoutEntries(end + 1) = entry;
            app.CurrentB = B;
            app.CurrentR = r;
            app.CurrentParams.Num = size(B, 2);
            app.FmaxField_2.Value = size(B, 2);
            app.refreshLayoutDropDown(name);
            app.populateLayoutTable(B, r);
            app.drawLayout();
        end

        function replaceOriginalLayout(app, B, r)
            % 替换原布局数据。
            [B, r] = app.normalizeLayoutData(B, r);
            app.ReferenceB = B;
            app.ReferenceR = r;
            if isempty(app.LayoutEntries)
                app.LayoutEntries = struct('Name', '原布局', ...
                    'B', B, 'r', r, 'Kind', 'original');
            else
                app.LayoutEntries(1) = struct('Name', '原布局', ...
                    'B', B, 'r', r, 'Kind', 'original');
            end
            app.CurrentB = B;
            app.CurrentR = r;
            app.refreshLayoutDropDown('原布局');
        end

        function updateSelectedLayoutEntry(app)
            % 更新当前选中布局条目。
            selected = app.LayoutTemplateDropDown.Value;
            index = find(strcmp({app.LayoutEntries.Name}, selected), 1, 'first');
            if isempty(index)
                return;
            end
            app.LayoutEntries(index).B = app.CurrentB;
            app.LayoutEntries(index).r = app.CurrentR;
            if index == 1
                app.ReferenceB = app.CurrentB;
                app.ReferenceR = app.CurrentR;
            end
        end

        function [B, r] = normalizeLayoutData(app, B, r)
            % 规范布局数据格式。
            B = double(B);
            r = double(r);
            if size(r, 1) ~= 3 && size(r, 2) == 3
                r = r';
            end
            if size(B, 1) ~= 3 && size(B, 1) ~= 6 && ...
                    (size(B, 2) == 3 || size(B, 2) == 6)
                B = B';
            end
            if size(r, 1) ~= 3 || size(B, 2) ~= size(r, 2) || ...
                    ~ismember(size(B, 1), [3 6])
                error('布局数据尺寸应为 r=3×N，B=3×N 或 6×N。');
            end
            directions = B(1:3, :);
            norms = vecnorm(directions, 2, 1);
            if any(norms < 1e-12) || any(~isfinite(B(:))) || any(~isfinite(r(:)))
                error('布局数据包含非法数值或零方向向量。');
            end
            directions = directions ./ norms;
            fullB = zeros(6, size(r, 2));
            fullB(1:3, :) = directions;
            for index = 1:size(r, 2)
                fullB(4:6, index) = cross(r(:, index), directions(:, index));
            end
            B = fullB;
        end

        function [B, r, note] = readLayoutFile(app, filePath)
            % 读取布局文件。
            note = "";
            [~, ~, ext] = fileparts(filePath);
            if strcmpi(ext, '.mat')
                data = load(filePath);
                if isfield(data, 'B_opt') && isfield(data, 'r_opt') && ~isempty(data.B_opt) && ~isempty(data.r_opt)
                    B = data.B_opt;
                    r = data.r_opt;
                elseif isfield(data, 'B') && isfield(data, 'r')
                    B = data.B;
                    r = data.r;
                elseif isfield(data, 'B_all') && isfield(data, 'r_all')
                    B = data.B_all;
                    r = data.r_all;
                elseif isfield(data, 'B_all') && isfield(data, 'r')
                    B = data.B_all;
                    r = data.r;
                else
                    error('MAT 文件中未找到 B/r、B_opt/r_opt 或 B_all/r_all。');
                end
            else
                tableData = readtable(filePath, 'TextType', 'string');
                if width(tableData) < 6
                    error('布局表至少需要 X、Y、Z、Dx、Dy、Dz 六列。');
                end
                names=regexprep(lower(string(tableData.Properties.VariableNames)),'[^a-z0-9]','');
                required=["x","y","z","dx","dy","dz"]; columns=zeros(1,6);
                for ci=1:6
                    found=find(names==required(ci) | (ci<=3 & names==required(ci)+"mm"),1);
                    if ~isempty(found), columns(ci)=found; end
                end
                if any(columns==0)
                    if width(tableData)==6, columns=1:6;
                    elseif width(tableData)==7 || width(tableData)==9, columns=2:7;
                    else, error('布局表须提供X、Y、Z、Dx、Dy、Dz列名。'); end
                end
                numericData = zeros(height(tableData), 6);
                for row = 1:height(tableData)
                    for column = 1:6
                        value = tableData{row, columns(column)};
                        numericData(row, column) = app.toScalar(value, NaN);
                    end
                end
                if any(~isfinite(numericData(:)))
                    error('布局表的位置和方向列必须全部为有效数值。');
                end
                mmColumns=endsWith(names(columns(1:3)),"mm");
                if any(mmColumns) && ~all(mmColumns), error('X/Y/Z长度单位须一致。'); end
                if all(mmColumns), numericData(:,1:3)=numericData(:,1:3)/1000; end
                r = numericData(:, 1:3)';
                B = numericData(:, 4:6)';
            end
            [B, r] = app.normalizeLayoutData(B, r);
        end

        function validateLayout(app)
            % 检查布局数据是否合法。
            if isempty(app.CurrentR)
                return;
            end
            boundaryY = app.NumericEditField1_2.Value/2000;
            boundaryZ = app.NumericEditField2_4.Value/2000;
            minDistance = app.NumericEditField2_5.Value/1000;
            minAngleDeg = app.NumericEditField2_6.Value;
            r = app.CurrentR;
            isInside = all(abs(r(2, :)) <= boundaryY + 1e-9) && ...
                all(abs(r(3, :)) <= boundaryZ + 1e-9);
            actualMinDistance = inf;
            actualMinAngleDeg = inf;
            directions = app.CurrentB(1:3, :);
            directions = directions ./ max(vecnorm(directions, 2, 1), 1e-12);
            for i = 1:size(r, 2)
                for j = (i + 1):size(r, 2)
                    actualMinDistance = min(actualMinDistance, norm(r(:, i) - r(:, j)));
                    directionCosine = min(1, max(-1, dot(directions(:, i), directions(:, j))));
                    actualMinAngleDeg = min(actualMinAngleDeg, acosd(directionCosine));
                end
            end
            isSeparated = minDistance <= 0 || actualMinDistance >= minDistance - 1e-9;
            isAngleValid = minAngleDeg <= 0 || actualMinAngleDeg >= minAngleDeg - 1e-9;

            if isprop(app, 'LayoutStatusLamp') && isprop(app, 'LayoutStatusLabel')
                if isInside && isSeparated && isAngleValid
                    app.LayoutStatusLamp.Color = [0.2 0.65 0.4];
                    app.LayoutStatusLabel.Text = sprintf('满足约束｜间距 %.3f mm｜夹角 %.2f°', ...
                        actualMinDistance*1000, actualMinAngleDeg);
                else
                    app.LayoutStatusLamp.Color = [0.9 0.25 0.2];
                    app.LayoutStatusLabel.Text = sprintf('存在约束风险｜间距 %.3f mm｜夹角 %.2f°', ...
                        actualMinDistance*1000, actualMinAngleDeg);
                end
            end
        end

        function simCfg = readSimulationConfig(app)
            % 读取仿真配置。
            simCfg = struct();
            simCfg.r0 = app.parseVector(app.EditField1.Value, 3);
            simCfg.rt = app.parseVector(app.EditField2.Value, 3);
            simCfg.euler0 = deg2rad(app.parseVector(app.EditField3.Value, 3));
            simCfg.eulert = deg2rad(app.parseVector(app.EditField4.Value, 3));
            simCfg.Kp_pos = app.FmaxField_7.Value;
            simCfg.Kd_pos = app.FmaxField_8.Value;
            simCfg.Kp_att = app.FmaxField_9.Value;
            simCfg.Ki_att = app.FmaxField_10.Value;
            simCfg.Kd_att = app.FmaxField_11.Value;
            simCfg.T_sim = app.SimulationTimeField.Value;
            simCfg.faulty_time = app.MinPulseField_5.Value;

            noFaultCase = app.requestedFaultCount() == 0;
            if ~noFaultCase && (~isfinite(simCfg.faulty_time) || simCfg.faulty_time < 0 || ...
                    simCfg.faulty_time > simCfg.T_sim)
                error('故障时刻应为0至仿真时间 %.3g s之间的数值。', simCfg.T_sim);
            end
            if noFaultCase
                simCfg.faulty_time = Inf;
            end
            simCfg.dt = max(eps, app.MinPulseField_4.Value);
            simCfg.true_faults = app.parseIndexList(app.FmaxField_6.Value);
        end

        function tableData = buildParameterFileTable(app)
            % 生成参数文件表格。
            app.readParamsFromUI();
            params = app.CurrentParams;
            simCfg = app.readSimulationConfig();
            layoutData = app.layoutTableNumericData();

            rows = {};
            rows = app.addParameterRow(rows, '飞行器参数', 'm', params.m, 'kg', '飞行器质量');
            rows = app.addParameterRow(rows, '飞行器参数', 'Jxx', params.J(1, 1), 'kg*m^2', 'X轴转动惯量');
            rows = app.addParameterRow(rows, '飞行器参数', 'Jyy', params.J(2, 2), 'kg*m^2', 'Y轴转动惯量');
            rows = app.addParameterRow(rows, '飞行器参数', 'Jzz', params.J(3, 3), 'kg*m^2', 'Z轴转动惯量');
            rows = app.addParameterRow(rows, '推力器参数', 'Num', params.Num, '台', '推力器数量（应为4n）');
            rows = app.addParameterRow(rows, '推力器参数', 'F_max', params.F_max, 'N', '单台推力器最大推力');
            rows = app.addParameterRow(rows, '推力器参数', 't_min', params.t_min, 's', '最小脉宽');
            rows = app.addParameterRow(rows, '控制器参数', 'T', params.T, 's', '控制周期');
            rows = app.addParameterRow(rows, '控制器参数', 'Kp_pos', simCfg.Kp_pos, '', '位置比例系数');
            rows = app.addParameterRow(rows, '控制器参数', 'Kd_pos', simCfg.Kd_pos, '', '位置微分系数');
            rows = app.addParameterRow(rows, '控制器参数', 'Kp_att', simCfg.Kp_att, '', '姿态比例系数');
            rows = app.addParameterRow(rows, '控制器参数', 'Ki_att', simCfg.Ki_att, '', '姿态积分系数');
            rows = app.addParameterRow(rows, '控制器参数', 'Kd_att', simCfg.Kd_att, '', '姿态微分系数');
            rows = app.addParameterRow(rows, '任务场景', 'r0', mat2str(simCfg.r0(:)', 8), 'm', '初始位置');
            rows = app.addParameterRow(rows, '任务场景', 'rt', mat2str(simCfg.rt(:)', 8), 'm', '目标位置');
            rows = app.addParameterRow(rows, '任务场景', 'euler0_deg', mat2str(rad2deg(simCfg.euler0(:)'), 8), 'deg', '初始姿态角');
            rows = app.addParameterRow(rows, '任务场景', 'eulert_deg', mat2str(rad2deg(simCfg.eulert(:)'), 8), 'deg', '目标姿态角');
            rows = app.addParameterRow(rows, '任务场景', 'T_sim', simCfg.T_sim, 's', '仿真时长');
            rows = app.addParameterRow(rows, '任务场景', 'dt', simCfg.dt, 's', '仿真步长');
            rows = app.addParameterRow(rows, '故障设置', 'fault_condition', ...
                app.faultCountControlValue(), '', '故障数量');
            rows = app.addParameterRow(rows, '故障设置', 'fault_indices', ...
                app.FmaxField_6.Value, '', '故障推力器编号');
            rows = app.addParameterRow(rows, '故障设置', 'fault_time', ...
                simCfg.faulty_time, 's', '故障发生时刻');
            rows = app.addParameterRow(rows, '调用策略', 'reuse_strategy', ...
                '联合优化复用', '', '推力器复用策略');
            rows = app.addParameterRow(rows, '轨道参数', 'n', params.n, 'rad/s', '轨道角速度');
            rows = app.addParameterRow(rows, '轨道参数', 'R_earth', params.R_earth, 'm', '地球半径');
            rows = app.addParameterRow(rows, '轨道参数', 'h_orbit', params.h_orbit, 'm', '轨道高度');
            rows = app.addParameterRow(rows, '轨道参数', 'mu', params.mu, 'm^3/s^2', '地球引力常数');
            rows = app.addParameterRow(rows, '安装与优化参数', 'installation_size_convention', 'full_length', '', 'X/L/W均保存完整长度');
            rows = app.addParameterRow(rows, '安装与优化参数', 'install_face_X', app.FmaxField_4.Value, 'mm', '两安装面的完整间距X');
            rows = app.addParameterRow(rows, '安装与优化参数', 'install_boundary_L', app.NumericEditField1_2.Value, 'mm', 'Y方向完整安装长度L');
            rows = app.addParameterRow(rows, '安装与优化参数', 'install_boundary_W', app.NumericEditField2_4.Value, 'mm', 'Z方向完整安装宽度W');
            rows = app.addParameterRow(rows, '安装与优化参数', 'min_install_distance', app.NumericEditField2_5.Value, 'mm', '最小安装间距');
            rows = app.addParameterRow(rows, '安装与优化参数', 'min_install_angle_deg', app.NumericEditField2_6.Value, 'deg', '最小安装夹角');

            rows=app.addParameterRow(rows,'安装与优化参数','position_step_mm',app.PositionStepField.Value,'mm','位置精度');
            rows=app.addParameterRow(rows,'安装与优化参数','angle_step_deg',app.AngleStepField.Value,'deg','方向精度');

            for index = 1:size(layoutData, 1)
                key = sprintf('thruster_%02d', index);
                rows = app.addParameterRow(rows, '推力器布局', key, ...
                    mat2str(layoutData(index, 2:7), 17), ...
                    '[x y z dx dy dz]', sprintf('第%d台推力器的位置与方向', index));
            end

            tableData = cell2table(rows, 'VariableNames', ...
                {'Module', 'Name', 'Value', 'Unit', 'Description'});
        end

        function rows = addParameterRow(app, rows, moduleName, name, value, unit, description)
            % 添加参数表格行。
            if isnumeric(value)
                if isscalar(value)
                    valueText = sprintf('%.12g', value);
                else
                    valueText = mat2str(value, 8);
                end
            else
                valueText = char(string(value));
            end
            rows(end + 1, :) = {char(moduleName), char(name), valueText, ...
                char(unit), char(description)};
        end

        function [names, values, units, modules, descriptions] = ...
                parameterFileColumns(app, tableData)
            % 识别参数文件列。
            if isempty(tableData) || ~istable(tableData) || width(tableData) < 2
                error('参数文件格式错误：至少需要参数名称和参数值两列。');
            end

            headers = lower(string(tableData.Properties.VariableNames));
            nameIndex = find(ismember(headers, lower(["name", "parameter", ...
                "参数名称", "参数名"])), 1, 'first');
            valueIndex = find(ismember(headers, lower(["value", ...
                "参数值", "数值"])), 1, 'first');
            moduleIndex = find(ismember(headers, lower(["module", ...
                "section", "模块", "参数模块"])), 1, 'first');
            unitIndex = find(ismember(headers, lower(["unit", "单位"])), 1, 'first');
            descriptionIndex = find(ismember(headers, lower(["description", ...
                "说明", "含义"])), 1, 'first');

            if isempty(nameIndex) || isempty(valueIndex)
                if width(tableData) >= 5
                    moduleIndex = 1;
                    nameIndex = 2;
                    valueIndex = 3;
                    unitIndex = 4;
                    descriptionIndex = 5;
                else
                    nameIndex = 1;
                    valueIndex = 2;
                    if width(tableData) >= 3
                        unitIndex = 3;
                    end
                end
            end

            names = string(tableData{:, nameIndex});
            values = string(tableData{:, valueIndex});
            units = strings(height(tableData), 1);
            modules = repmat("参数", height(tableData), 1);
            descriptions = strings(height(tableData), 1);
            if ~isempty(unitIndex)
                units = string(tableData{:, unitIndex});
            end
            if ~isempty(moduleIndex)
                modules = string(tableData{:, moduleIndex});
            end
            if ~isempty(descriptionIndex)
                descriptions = string(tableData{:, descriptionIndex});
            end
            names(ismissing(names)) = "";
            values(ismissing(values)) = "";
            units(ismissing(units)) = "";
            modules(ismissing(modules) | strlength(strtrim(modules)) == 0) = "参数";
            descriptions(ismissing(descriptions)) = "";
        end

        function applyParameterFileTable(app, tableData)
            % 应用参数文件中的设置。
            if isempty(tableData)
                return;
            end
            if ~istable(tableData)
                error('参数文件格式错误：应为包含 Name/Value 列的表格。');
            end
            [names, values, units] = app.parameterFileColumns(tableData);
            params = app.CurrentParams;
            if isempty(params)
                params = Get_params();
            end

            params.m = app.getParameterValue(names, values, 'm', params.m);
            params.J(1, 1) = app.getParameterValue(names, values, 'Jxx', params.J(1, 1));
            params.J(2, 2) = app.getParameterValue(names, values, 'Jyy', params.J(2, 2));
            params.J(3, 3) = app.getParameterValue(names, values, 'Jzz', params.J(3, 3));
            params.Num = round(app.getParameterValue(names, values, 'Num', params.Num));
            params.F_max = app.getParameterValue(names, values, 'F_max', params.F_max);
            params.T = app.getParameterValue(names, values, 'T', params.T);
            params.t_min = app.getParameterValue(names, values, 't_min', params.t_min);
            params.n = app.getParameterValue(names, values, 'n', params.n);
            params.R_earth = app.getParameterValue(names, values, 'R_earth', ...
                app.paramOrDefault(params, 'R_earth', 6371000));
            params.h_orbit = app.getParameterValue(names, values, 'h_orbit', ...
                app.paramOrDefault(params, 'h_orbit', 400000));
            params.mu = app.getParameterValue(names, values, 'mu', ...
                app.paramOrDefault(params, 'mu', 3.986e14));
            params.Kp_pos = app.getParameterValue(names, values, 'Kp_pos', ...
                app.paramOrDefault(params, 'Kp_pos', 10));
            params.Kd_pos = app.getParameterValue(names, values, 'Kd_pos', ...
                app.paramOrDefault(params, 'Kd_pos', 300));
            params.Kp_att = app.getParameterValue(names, values, 'Kp_att', ...
                app.paramOrDefault(params, 'Kp_att', 400));
            params.Ki_att = app.getParameterValue(names, values, 'Ki_att', ...
                app.paramOrDefault(params, 'Ki_att', 20));
            params.Kd_att = app.getParameterValue(names, values, 'Kd_att', ...
                app.paramOrDefault(params, 'Kd_att', 3200));
            app.CurrentParams = params;
            app.populateParameterControls();

            app.EditField1.Value = app.getParameterText(names, values, 'r0', app.EditField1.Value);
            app.EditField2.Value = app.getParameterText(names, values, 'rt', app.EditField2.Value);
            app.EditField3.Value = app.getParameterText(names, values, 'euler0_deg', app.EditField3.Value);
            app.EditField4.Value = app.getParameterText(names, values, 'eulert_deg', app.EditField4.Value);
            app.SimulationTimeField.Value = app.getParameterValue(names, values, 'T_sim', app.SimulationTimeField.Value);
            app.MinPulseField_4.Value = app.getParameterValue(names, values, 'dt', app.MinPulseField_4.Value);
            app.FmaxField_6.Value = app.getParameterValue(names, values, ...
                'fault_indices', app.FmaxField_6.Value);
            faultCondition = app.getParameterText(names, values, ...
                'fault_condition', app.faultCountControlValue());
            switch char(string(faultCondition))
                case '单台故障'
                    faultCondition = '1';
                case '两台故障'
                    faultCondition = '2';
                case '自定义故障组合'
                    faultCondition = string(max(0, numel( ...
                        app.parseIndexList(app.FmaxField_6.Value))));
            end
            app.setFaultCountControlValue(faultCondition);
            app.MinPulseField_5.Value = app.getParameterValue(names, values, ...
                'fault_time', app.MinPulseField_5.Value);
            sizeConvention=app.getParameterText(names,values,'installation_size_convention','half_length');
            if strcmp(sizeConvention,'full_length')
                sizeFactor=1;
            elseif strcmp(sizeConvention,'half_length')
                sizeFactor=2;
            else
                error('未知安装尺寸口径：%s。',sizeConvention);
            end
            app.FmaxField_4.Value=sizeFactor*app.getLengthParameterMM(names,values,units,'install_face_X',app.FmaxField_4.Value/sizeFactor);
            app.PositionStepField.Value=app.getParameterValue(names,values,'position_step_mm',app.PositionStepField.Value);
            app.AngleStepField.Value=app.getParameterValue(names,values,'angle_step_deg',app.AngleStepField.Value);
            app.NumericEditField1_2.Value=sizeFactor*app.getLengthParameterMM(names,values,units,'install_boundary_L', ...
                app.getLengthParameterMM(names,values,units,'install_boundary',app.NumericEditField1_2.Value/sizeFactor));
            app.NumericEditField2_4.Value=sizeFactor*app.getLengthParameterMM(names,values,units,'install_boundary_W',app.NumericEditField2_4.Value/sizeFactor);
            app.NumericEditField2_5.Value=app.getLengthParameterMM(names,values,units,'min_install_distance',app.NumericEditField2_5.Value);
            app.NumericEditField2_6.Value = app.getParameterValue(names, values, 'min_install_angle_deg', app.NumericEditField2_6.Value);

            thrusterRows = startsWith(names, "thruster_");
            if any(thrusterRows)
                thrusterNames = names(thrusterRows);
                thrusterValues = values(thrusterRows);
                [~, order] = sort(thrusterNames);
                layoutData = zeros(numel(order), 7);
                for localIndex = 1:numel(order)
                    vec = app.parseVector(thrusterValues(order(localIndex)), 6);
                    layoutData(localIndex, :) = [localIndex, vec(:)'];
                end
                app.setLayoutTableData(layoutData);
                [app.CurrentB, app.CurrentR] = app.readLayoutFromTable();
                app.CurrentParams.Num = size(app.CurrentB, 2);
                app.FmaxField_2.Value = app.CurrentParams.Num;
                app.replaceOriginalLayout(app.CurrentB, app.CurrentR);
                app.drawLayout();
            end
        end

        function value=getLengthParameterMM(app,names,values,units,key,defaultValue)
            % 读取以毫米表示的长度参数。
            index=find(names==string(key),1); value=defaultValue;
            if isempty(index), return; end
            value=app.toScalar(values(index),NaN);
            if ~isfinite(value), error('参数%s不是有效长度。',key); end
            unit=lower(strtrim(string(units(index))));
            if unit=="mm" || unit=="毫米"
                return;
            elseif unit=="m" || unit=="米" || unit=="" || (strcmp(key,'install_face_X') && any(unit==["个","面"]))
                value=value*1000;
            else
                error('参数%s的长度单位须为mm或m。',key);
            end
        end

        function value = getParameterValue(app, names, values, key, defaultValue)
            % 读取数值参数。
            textValue = app.getParameterText(names, values, key, '');
            if isempty(textValue)
                value = defaultValue;
            else
                value = app.toScalar(textValue, defaultValue);
            end
        end

        function textValue = getParameterText(app, names, values, key, defaultValue)
            % 读取文本参数。
            index = find(names == string(key), 1, 'first');
            if isempty(index) || ismissing(values(index))
                textValue = defaultValue;
            else
                textValue = char(values(index));
            end
        end

        function LoadParameterFile(app, filePath)
            % 加载参数文件。
            [~, ~, ext] = fileparts(filePath);
            switch lower(ext)
                case '.txt'

                    importOptions = detectImportOptions(filePath, ...
                        'FileType', 'text', 'Delimiter', '\t');
                    importOptions = setvartype(importOptions, ...
                        importOptions.VariableNames, 'string');
                    tableData = readtable(filePath, importOptions);
                case '.csv'
                    importOptions = detectImportOptions(filePath, ...
                        'FileType', 'text', 'Delimiter', ',');
                    importOptions = setvartype(importOptions, ...
                        importOptions.VariableNames, 'string');
                    tableData = readtable(filePath, importOptions);
                case {'.xlsx', '.xls'}
                    importOptions = detectImportOptions(filePath);
                    importOptions = setvartype(importOptions, ...
                        importOptions.VariableNames, 'string');
                    tableData = readtable(filePath, importOptions);
                otherwise
                    error('不支持的参数文件类型：%s', ext);
            end
            if width(tableData) < 2
                error('参数文件至少需要两列：Name 和 Value。');
            end
            app.applyParameterFileTable(tableData);
            app.LastParameterFile = filePath;
            app.updateReport("已加载参数文件：" + string(filePath));
            app.setStatus(['已加载参数文件｜', filePath]);
        end

        function lines = parameterTableToText(app, tableData, heading)
            % 将参数表转换为文本。
            [names, values, units, modules, descriptions] = ...
                app.parameterFileColumns(tableData);
            lines = [string(heading); "------------------------------"];
            previousModule = "";
            for row = 1:height(tableData)
                moduleName = strtrim(modules(row));
                if moduleName ~= previousModule
                    lines(end + 1, 1) = "";
                    lines(end + 1, 1) = "【" + moduleName + "】";
                    previousModule = moduleName;
                end
                line = names(row) + " = " + values(row);
                if strlength(strtrim(units(row))) > 0
                    line = line + "  [" + units(row) + "]";
                end
                if strlength(strtrim(descriptions(row))) > 0
                    line = line + "  - " + descriptions(row);
                end
                if strlength(strtrim(names(row))) > 0
                    lines(end + 1, 1) = line;
                else
                    lines(end + 1, 1) = "";
                end
            end
        end

        function SaveParameterFile(app, filePath)
            % 保存参数文件。
            tableData = app.buildParameterFileTable();
            [~, ~, ext] = fileparts(filePath);
            switch lower(ext)
                case {'.xlsx', '.xls'}
                    writetable(tableData, filePath);
                case '.csv'
                    writetable(tableData, filePath);
                case '.txt'
                    writetable(tableData, filePath, 'Delimiter', '\t', 'FileType', 'text');
                otherwise
                    error('不支持的参数文件类型：%s', ext);
            end
            app.LastParameterFile = filePath;
            app.updateReport("已保存参数文件：" + string(filePath));
            app.setStatus(['已保存参数文件｜', filePath]);
        end

        function SaveButtonPushed(app, event)
            % 处理保存按钮操作。
            app.SaveParameterButtonPushed(event);
        end

        function SaveParameterButtonPushed(app, event)
            % 处理参数保存操作。
            [file, path] = uiputfile({'*.xlsx', 'Excel 工作簿 (*.xlsx)'; '*.txt', '文本文件 (*.txt)'; '*.csv', 'CSV 文件 (*.csv)'}, ...
                '保存参数文件', fullfile(app.ProjectRoot, 'RCDesigner_parameters.xlsx'));
            if isequal(file, 0)
                return;
            end
            try
                app.SaveParameterFile(fullfile(path, file));
            catch ME
                app.showError('参数保存失败', ME);
            end
        end

        function ExportDataButtonPushed(app, event)
            % 处理结果数据导出操作。
            [file, path] = uiputfile({'*.mat', 'MAT 数据文件 (*.mat)'; '*.csv', 'CSV 摘要文件 (*.csv)'}, ...
                '导出设计数据', fullfile(app.ProjectRoot, 'RCDesigner_result.mat'));
            if isequal(file, 0)
                return;
            end
            try
                filePath = fullfile(path, file);
                [~, ~, ext] = fileparts(filePath);
                params = app.readParamsFromUI();
                B = app.CurrentB;
                r = app.CurrentR;
                optimResult = app.OptimResult;
                reconfigJudgmentResult = app.ReconfigJudgmentResult;
                evaluationResult = app.EvaluationResult;
                simulationLog = app.SimulationLog;
                if strcmpi(ext, '.csv')
                    if isempty(evaluationResult)
                        app.MetricsEvaluateButtonPushed(event);
                        evaluationResult = app.EvaluationResult;
                    end
                    summaryTable = cell2table(app.summaryToCell(evaluationResult), ...
                        'VariableNames', {'CaseName', 'ForceMargin_N', 'TorqueMargin_Nm', 'Jo_rad'});
                    writetable(summaryTable, filePath);
                else
                    save(filePath, 'params', 'B', 'r', 'optimResult', ...
                        'reconfigJudgmentResult', 'evaluationResult', 'simulationLog');
                end
                app.setStatus(['结果数据已导出｜', filePath]);
            catch ME
                app.showError('数据导出失败', ME);
            end
        end

        function GenerateReportButtonPushed(app, event)
            % 处理报告生成操作。
            [file, path] = uiputfile({'*.txt', '文本报告 (*.txt)'}, ...
                '生成报告文本', fullfile(app.ProjectRoot, 'RCDesigner_report.txt'));
            if isequal(file, 0)
                return;
            end
            try
                filePath = fullfile(path, file);
                lines = app.ReportLines;
                if isempty(lines)
                    app.updateReport("软件当前状态。");
                    lines = app.ReportLines;
                end
                fid = fopen(filePath, 'w', 'n', 'UTF-8');
                if fid < 0
                    error('无法写入报告文件：%s', filePath);
                end
                cleanup = onCleanup(@()fclose(fid));
                for index = 1:numel(lines)
                    fprintf(fid, '%s\n', lines{index});
                end
                clear cleanup;
                app.setStatus(['报告文本已生成｜', filePath]);
            catch ME
                app.showError('报告生成失败', ME);
            end
        end

        function faultSets = getFaultCases(app, params, faultValue, faultCount)
            % 获取故障工况集合。
            if nargin < 3
                faultValue = app.FmaxField_6.Value;
            end
            if nargin < 4 || isempty(faultCount)
                faultCount = app.requestedFaultCount(params.Num);
            end

            if faultCount == 0
                faultSets = {[]};
                return;
            end
            rawFaults = app.parseVector(faultValue, []);

            if isscalar(rawFaults) && rawFaults == 0
                faultSets = [{[]}, num2cell(1:params.Num)];
                return;
            end
            typedFaults = app.parseIndexList(faultValue);
            if any(typedFaults > params.Num)
                error('故障编号不能大于当前布局的推力器总数 %d。', params.Num);
            end

            if numel(typedFaults) == faultCount
                faultSets = {typedFaults};
                return;
            end

            if faultCount > params.Num
                error('故障数量不能大于推力器总数。');
            end
            combs = nchoosek(1:params.Num, faultCount);
            faultSets = mat2cell(combs, ones(size(combs, 1), 1), faultCount);
        end

        function results = evaluateReconfigJudgment(app, layoutName, B, params, faultSets)
            % 执行可重构性判断计算。
            layoutParams = params;
            layoutParams.Num = size(B, 2);
            layoutParams.evaluation_model = 'hardware_judgment';
            template = struct('LayoutName', '', 'FaultSet', '', ...
                'JcForce', NaN, 'JcTorque', NaN, 'Jc6D', NaN, ...
                'PolicyReconfigurable', false, 'HardwareForce',0,'HardwareTorque',0, ...
                'AxisCount',0,'StrictCount',0,'ReferencePass',0,'Conclusion', '');
            results = repmat(template, 0, 1);
            faultCounts = unique(cellfun(@numel, faultSets));

            for countIndex = 1:numel(faultCounts)
                faultCount = faultCounts(countIndex);
                selected = find(cellfun(@numel, faultSets) == faultCount);
                [Z, Jc1, ~, Jc] = Reconfig_eval(layoutParams, B, faultCount);
                for localIndex = 1:numel(selected)
                    faultSet = sort(faultSets{selected(localIndex)});
                    row = app.findFaultSetRow(Z.FaultSets, faultSet);
                    if isempty(row)
                        continue;
                    end
                    forceMargin = Jc1(row, 1);
                    torqueMargin = Jc1(row, 2);
                    jointMargin = Jc(row);
                    policyReconfigurable = isfield(Z, 'Invocation') && ...
                        Z.Invocation(row).policy_reconfigurable;
                    isReconfig = policyReconfigurable;
                    item = template;
                    item.LayoutName = char(layoutName);
                    item.FaultSet = app.faultSetText(faultSet);
                    item.JcForce = forceMargin;
                    item.JcTorque = torqueMargin;
                    item.Jc6D = jointMargin;
                    item.PolicyReconfigurable = policyReconfigurable;
                    item.HardwareForce = Z.Hardware(row).force_capacity;
                    item.HardwareTorque = Z.Hardware(row).torque_capacity;
                    item.AxisCount = nnz(Z.Invocation(row).axis_callable);

                    if isReconfig
                        item.Conclusion = '可重构';
                    else
                        item.Conclusion = '不可重构';
                    end
                    results(end + 1, 1) = item;
                end
            end
        end

        function row = findFaultSetRow(app, allFaultSets, faultSet)
            % 查找指定故障集合对应的数据行。
            row = [];
            for index = 1:numel(allFaultSets)
                candidate = sort(allFaultSets{index});
                if isequal(candidate(:)', faultSet(:)')
                    row = index;
                    return;
                end
            end
        end

        function text = faultSetText(app, faultSet)
            % 将故障集合转换为文本。
            if isempty(faultSet)
                text = '标况';
            else
                text = mat2str(faultSet);
            end
        end

        function data = judgmentToCell(app, results)
            % 将判断结果转换为表格数据。

            data = cell(numel(results), 4);
            for index = 1:numel(results)
                r = results(index);

                data(index,:) = {r.FaultSet,r.HardwareForce,r.HardwareTorque,r.Conclusion};
            end
        end

        function highlightUnreconfigurableRows(app, results)
            % 突出显示不可重构工况行。

            try
                removeStyle(app.EvaluationTable);
                if isempty(results)
                    return;
                end
                conclusions = string({results.Conclusion});

                rowNumbers = find(~[results.PolicyReconfigurable]);
                if isempty(rowNumbers)
                    return;
                end
                warningStyle = uistyle( ...
                    'BackgroundColor', [1.00 0.84 0.84], ...
                    'FontColor', [0.72 0.05 0.05], ...
                    'FontWeight', 'bold');
                addStyle(app.EvaluationTable, warningStyle, 'row', rowNumbers);
            catch

            end
        end

        function data = summaryToCell(app, summaries)
            % 将汇总结果转换为表格数据。
            data=cell(numel(summaries),4);
            for index=1:numel(summaries)
                data(index,:)={summaries(index).Name,summaries(index).JcForce, ...
                    summaries(index).JcTorque,summaries(index).Jo};
            end
        end

        function updateAllocationStrategyTable(app, strategy)
            % 更新调用策略表格。
            if isempty(strategy)
                axesText = repmat({'+X'; '-X'; '+Y'; '-Y'; '+Z'; '-Z'}, 2, 1);
                types = [repmat({'轨道控制'}, 6, 1); repmat({'姿态控制'}, 6, 1)];
                strategy.ColumnNames = {'控制类型', '标况下调用（原布局）', ...
                    '故障下调用（原布局）', '调用状态（原布局）','复用状态（原布局）'};
                strategy.Data = [cellstr(strcat(string(types), string(axesText))), ...
                    repmat({'等待生成'}, 12, 4)];
                strategy.FaultRows = false(12, 1);
            end
            if ~isfield(strategy, 'FaultRows')
                strategy.FaultRows = false(size(strategy.Data, 1), 1);
            end
            app.AllocationStrategyTable.ColumnName = strategy.ColumnNames;
            app.AllocationStrategyTable.ColumnWidth = ...
                [{130}, repmat({'auto'}, 1, numel(strategy.ColumnNames) - 1)];
            app.AllocationStrategyTable.Data = strategy.Data;
            app.AllocationFaultRows = strategy.FaultRows;
            app.applyAllocationControlColors();
        end

        function strategy = buildAllocationStrategyComparison(app, params, layoutSet, faultCases)
            % 生成调用策略对比数据。
            if ~iscell(faultCases), faultCases = {faultCases}; end
            strategy = [];
            for caseIndex = 1:numel(faultCases)
                caseResult = RCPlotter.allocationComparisonData(params, layoutSet, faultCases{caseIndex});
                if numel(faultCases) > 1
                    if isempty(faultCases{caseIndex})
                        condition = '标况';
                    else
                        condition = ['故障', app.faultSetText(faultCases{caseIndex})];
                    end

                    heading = repmat({''}, 1, numel(caseResult.ColumnNames));
                    heading{1} = condition;
                    caseResult.Data = [heading; caseResult.Data];
                    caseResult.FaultRows = [false; caseResult.FaultRows(:)];
                end
                if isempty(strategy)
                    strategy = caseResult;
                else
                    strategy.Data = [strategy.Data; caseResult.Data];
                    strategy.FaultRows = [strategy.FaultRows; caseResult.FaultRows];
                end
            end
        end

        function applyAllocationControlColors(app)
            % 设置调用策略表格行颜色。
            removeStyle(app.AllocationStrategyTable);
            data = app.AllocationStrategyTable.Data;
            if isempty(data), return; end
            controlTypes = string(data(:, 1));
            attitudeRows = find(startsWith(controlTypes, "姿态控制"));
            if ~isempty(attitudeRows)
                addStyle(app.AllocationStrategyTable, ...
                    uistyle('BackgroundColor', [0.90 0.91 0.92]), 'row', attitudeRows);
            end
            faultRows = find(app.AllocationFaultRows);
            if ~isempty(faultRows)
                addStyle(app.AllocationStrategyTable, ...
                    uistyle('BackgroundColor', [1 0.83 0.83], ...
                    'FontColor', [0.78 0.04 0.04]), 'row', faultRows);
            end
        end

        function resetSimulationComparisonViews(app)
            % 重置仿真对比视图。
            groups = {app.SimulationPositionCaseTabGroup, app.SimulationCommandCaseTabGroup, ...
                app.SimulationTrajectoryCaseTabGroup, app.SimulationPulseCaseTabGroup};
            for index = 1:numel(groups)
                group = groups{index};
                group.SelectionChangedFcn = [];
                tabs = group.Children;
                for tabIndex = 1:numel(tabs)
                    if strcmp(tabs(tabIndex).Tag, 'RCComparisonRuntime')
                        delete(tabs(tabIndex));
                    else
                        tabs(tabIndex).Title = '标况（原布局）';
                    end
                end
                axesList = findall(group, 'Type', 'axes');
                for axisIndex = 1:numel(axesList), cla(axesList(axisIndex), 'reset'); end
            end
            app.SimulationCaseViews = struct('Tab', {}, 'Grid', {}, 'Axes', {}, 'Rendered', {});
        end

        function plotSimulationResult(app, logs, labels, varargin)
            % 绘制仿真结果。

            if numel(varargin) >= 2 && iscell(varargin{1}) && iscell(varargin{2})
                logs = varargin{1};
                labels = varargin{2};
            end
            groups = {app.SimulationPositionCaseTabGroup, ...
                app.SimulationCommandCaseTabGroup, app.SimulationTrajectoryCaseTabGroup, ...
                app.SimulationPulseCaseTabGroup};
            baseTabs = {app.SimulationNominalPositionTab, app.SimulationNominalCommandTab, ...
                app.SimulationNominalTrajectoryTab, app.SimulationNominalPulseTab};
            baseGrids = {app.SimulationPositionGrid, app.SimulationNominalCommandGrid, ...
                app.SimulationNominalTrajectoryGrid, app.SimulationPulseGrid};
            baseAxes = {[app.SimulationAxes, app.SimulationAttitudeAxes, ...
                app.SimulationPositionErrorAxes, app.SimulationAttitudeErrorAxes], ...
                [app.SimulationForceXAxes, app.SimulationForceYAxes, app.SimulationForceZAxes, ...
                app.SimulationTorqueXAxes, app.SimulationTorqueYAxes, app.SimulationTorqueZAxes], ...
                [app.SimulationNominalTrajectory3DAxes, app.SimulationNominalTrajectoryXYAxes, ...
                app.SimulationNominalTrajectoryXZAxes, app.SimulationNominalTrajectoryYZAxes], ...
                app.SimulationPulsePlaceholderAxes};
            emptyView = struct('Tab', [], 'Grid', [], 'Axes', [], 'Rendered', false);
            app.SimulationCaseViews = repmat(emptyView, 4, numel(logs));
            for viewIndex = 1:4
                group = groups{viewIndex};
                group.SelectionChangedFcn = [];
                tabs = group.Children;
                for tabIndex = 1:numel(tabs)
                    if ~isequal(tabs(tabIndex), baseTabs{viewIndex}), delete(tabs(tabIndex)); end
                end
                for caseIndex = 1:numel(logs)
                    if caseIndex == 1
                        caseTab = baseTabs{viewIndex};
                        grid = baseGrids{viewIndex};
                        axesList = baseAxes{viewIndex};
                        for ax = axesList
                            cla(ax, 'reset');
                        end
                    else
                        caseTab = uitab(group, 'Tag', 'RCComparisonRuntime');
                        grid = [];
                        axesList = [];
                    end
                    caseTab.Title = labels{caseIndex};
                    caseTab.UserData = caseIndex;
                    app.SimulationCaseViews(viewIndex, caseIndex) = ...
                        struct('Tab', caseTab, 'Grid', grid, 'Axes', axesList, 'Rendered', false);
                end
                group.SelectedTab = baseTabs{viewIndex};
                group.SelectionChangedFcn = @(~, event) ...
                    app.renderSimulationCase(viewIndex, event.NewValue.UserData);
            end
            app.SimulationViewTabGroup.Children = [ ...
                app.SimulationPositionTab; app.SimulationTrajectoryTab; ...
                app.SimulationCommandTab; app.SimulationPulseTab; app.SimulationActualVerificationTab];
            for viewIndex = 1:4
                app.renderSimulationCase(viewIndex, 1);
            end
        end

        function renderSimulationCase(app, viewIndex, caseIndex)
            % 绘制指定仿真工况。
            if isempty(app.SimulationCaseViews) || isempty(app.SimulationLog), return; end
            caseView = app.SimulationCaseViews(viewIndex, caseIndex);
            if caseView.Rendered, return; end
            logData = app.SimulationLog.ComparisonLogs{caseIndex};
            counts = [4, 6, 4, size(logData.Pulse_Widths, 1)];
            columns = [2, 3, 2, min(3, counts(4))];
            if isempty(caseView.Grid) || ~isvalid(caseView.Grid)
                caseView.Grid = uigridlayout(caseView.Tab);
                caseView.Grid.Padding = [8 8 8 8];
            end
            grid = caseView.Grid;
            grid.ColumnWidth = repmat({'1x'}, 1, columns(viewIndex));
            rowCount = ceil(counts(viewIndex) / columns(viewIndex));
            grid.RowHeight = repmat({'1x'}, 1, rowCount);
            if viewIndex == 4
                grid.Scrollable = 'on';
                grid.RowHeight = repmat({210}, 1, rowCount);
                if caseIndex == 1
                    caseView.Axes = app.prepareThrusterPulseAxes(counts(4));
                end
            end
            if isempty(caseView.Axes)
                axesList = gobjects(1, counts(viewIndex));
                for axisIndex = 1:numel(axesList)
                    axesList(axisIndex) = uiaxes(grid);
                    axesList(axisIndex).Layout.Row = ceil(axisIndex / columns(viewIndex));
                    axesList(axisIndex).Layout.Column = mod(axisIndex - 1, columns(viewIndex)) + 1;
                end
                caseView.Axes = axesList;
            end
            axesList = caseView.Axes;
            showFault = isfield(logData, 'faulty_thrusters') && ~isempty(logData.faulty_thrusters);
            options = struct('ShowLegend', true, 'ShowFaultTime', showFault, 'HideCasePrefix', true);
            switch viewIndex
                case 1
                    RCPlotter.plotResponseComponents(axesList(1), logData, {''}, 'pos', options);
                    RCPlotter.plotResponseComponents(axesList(2), logData, {''}, 'att', options);
                    RCPlotter.plotErrorNorm(axesList(3), logData, {''}, 'pos', options);
                    RCPlotter.plotErrorNorm(axesList(4), logData, {''}, 'att', options);
                case 2
                    RCPlotter.plotBodyWrenchHistory(axesList, logData, '', options);
                case 3
                    options.BodyHalfSize = app.currentBodyHalfSize();
                    if isfield(app.SimulationLog, 'CaseBodyHalfSizes')
                        options.BodyHalfSize = app.SimulationLog.CaseBodyHalfSizes{caseIndex};
                    end
                    options.SnapshotCount = 9;
                    options.AutoScaleBody = true;
                    RCPlotter.plotTrajectoryViews(axesList, logData, '', options);
                case 4
                    options.UseControlHistory = true;
                    options.LayoutName = '';
                    RCPlotter.plotThrusterPulseWidths(axesList, logData, options);
            end
            caseView.Rendered = true;
            app.SimulationCaseViews(viewIndex, caseIndex) = caseView;
        end

        function createActualInvocationVerificationTab(app)
            % 创建实际调用验证页面。

            if ~isempty(app.SimulationActualVerificationTab) && ...
                    isvalid(app.SimulationActualVerificationTab)
                return;
            end
            app.SimulationActualVerificationTab = ...
                uitab(app.SimulationViewTabGroup);
            app.SimulationActualVerificationTab.Title = '实际干扰对比';
            app.SimulationActualVerificationGrid = uigridlayout( ...
                app.SimulationActualVerificationTab);
            app.SimulationActualVerificationGrid.ColumnWidth = {'1x'};
            app.SimulationActualVerificationGrid.RowHeight = {36, '1x'};
            app.SimulationActualVerificationGrid.Padding = [12 12 12 12];
            app.SimulationActualVerificationSummaryLabel = uilabel( ...
                app.SimulationActualVerificationGrid);
            app.SimulationActualVerificationSummaryLabel.FontWeight = 'bold';
            app.SimulationActualVerificationSummaryLabel.FontColor = ...
                [0.10 0.27 0.42];
            app.SimulationActualVerificationSummaryLabel.Layout.Row = 1;
            app.SimulationActualVerificationSummaryLabel.Layout.Column = 1;
            app.SimulationActualVerificationTable = uitable( ...
                app.SimulationActualVerificationGrid);
            app.SimulationActualVerificationTable.ColumnWidth = 'auto';
            app.SimulationActualVerificationTable.RowName = {};
            app.SimulationActualVerificationTable.Layout.Row = 2;
            app.SimulationActualVerificationTable.Layout.Column = 1;
            app.updateActualInvocationVerification([]);
            app.SimulationViewTabGroup.Children = [ ...
                app.SimulationPositionTab; app.SimulationTrajectoryTab; ...
                app.SimulationCommandTab; app.SimulationPulseTab; app.SimulationActualVerificationTab];
        end

        function updateActualInvocationVerification(app, verification)
            % 更新实际调用验证结果。
            if isempty(verification)
                app.SimulationActualVerificationSummaryLabel.Text = ...
                    '等待闭环仿真';
                app.SimulationActualVerificationTable.ColumnName = { ...
                    '工况', '标况平均相对控制残差', ...
                    '故障后平均相对控制残差', '轨控最大干扰力矩', ...
                    '姿控最大干扰力', '脉宽超控制周期次数'};
                app.SimulationActualVerificationTable.Data = { ...
                    '等待仿真', '-', '-', '-', '-', '-'};
                return;
            end
            app.SimulationActualVerificationSummaryLabel.Text = ...
                verification.Summary;
            app.SimulationActualVerificationTable.ColumnName = ...
                verification.ColumnNames;
            app.SimulationActualVerificationTable.Data = verification.Data;
            app.SimulationActualVerificationSummaryLabel.Tooltip = [ ...
                '三策略均比较实际输出在请求力/力矩方向之外的瞬时分量（含多轴分时波动）。', ...
                '超限：任一轴方向外分量超过该策略空闲健康成员的反向纯轴连续补偿能力。', ...
                '异步故障按逐轴伪逆和逐台截取计算单轴补偿；不代表任意多轴补偿能力。', ...
                '方向外分量包含正常多轴分时波动；沿指令方向的欠控制须看控制残差。', ...
                '连续超限计一次，时间按喷气事件区间累计；不代表闭环不可控。', ...
                '能力不含最小脉宽及未来排程限制，未确定区间不计为已通过。'];
        end

        function verification = buildActualInvocationVerification(~, ...
                matrixConf, logs, labels)
            % 生成实际调用验证数据。

            rowCount = numel(logs);
            data = cell(rowCount, 14);
            for caseIndex = 1:rowCount
                logData = logs{caseIndex};
                cycleCount = min([numel(logData.Control_Time), ...
                    size(logData.Requested_Wrench_History, 2), ...
                    size(logData.Actual_Wrench_History, 2)]);
                if cycleCount < 1
                    data(caseIndex, :) = {labels{caseIndex}, '-', '-', ...
                        '-', '-', 0, '-', '-', '-', '-', '-', '-', '-', '未评估'};
                    continue;
                end

                requested = logData.Requested_Wrench_History(:, 1:cycleCount);
                actual = logData.Actual_Wrench_History(:, 1:cycleCount);
                if iscell(matrixConf)
                    caseMatrix = matrixConf{caseIndex};
                else
                    caseMatrix = matrixConf;
                end
                rowScale = max(abs(caseMatrix), [], 2);
                rowScale(rowScale < 1e-12) = 1;
                requestedMagnitude = sqrt(sum( ...
                    bsxfun(@rdivide, requested, rowScale).^2, 1));
                residualMagnitude = sqrt(sum( ...
                    bsxfun(@rdivide, requested - actual, rowScale).^2, 1));
                activeCycles = requestedMagnitude > 1e-9;
                isFaultCase = isfield(logData, 'faulty_thrusters') && ...
                    ~isempty(logData.faulty_thrusters);
                if isfield(logData,'configured_faults')
                    isFaultCase=~isempty(logData.configured_faults);
                end
                evaluatedCycles = true(1, cycleCount);
                if isFaultCase && isfield(logData, 'faulty_time')
                    evaluatedCycles = logData.Control_Time(1:cycleCount) >= ...
                        logData.faulty_time;
                end
                residualCycles = activeCycles & evaluatedCycles;
                nominalResidualText = '-';
                faultResidualText = '-';
                if any(residualCycles)
                    meanResidual = mean(residualMagnitude(residualCycles) ./ ...
                        requestedMagnitude(residualCycles));
                    if isFaultCase
                        faultResidualText = sprintf('%.3e', meanResidual);
                    else
                        nominalResidualText = sprintf('%.3e', meanResidual);
                    end
                end

                isJoint = isfield(logData, 'Alloc_Mode_History') && ...
                    any(strcmpi(string(logData.Alloc_Mode_History(1:cycleCount)), ...
                    'joint_optimization'));
                if isJoint
                    orbitCrossTorqueText = '联合优化';
                    attitudeCrossForceText = '联合优化';
                else
                    controlPeriod = max(logData.Control_Period, eps);
                    orbitWrench = caseMatrix * ...
                        (logData.Pulse_Orbit_History(:, 1:cycleCount) / controlPeriod);
                    attitudeWrench = caseMatrix * ...
                        (logData.Pulse_Att_History(:, 1:cycleCount) / controlPeriod);
                    orbitCrossTorque = sqrt(sum(orbitWrench(4:6, :).^2, 1));
                    attitudeCrossForce = sqrt(sum(attitudeWrench(1:3, :).^2, 1));
                    if any(evaluatedCycles)
                        orbitCrossTorqueText = sprintf('%.3e N m', ...
                            max(orbitCrossTorque(evaluatedCycles)));
                        attitudeCrossForceText = sprintf('%.3e N', ...
                            max(attitudeCrossForce(evaluatedCycles)));
                    else
                        orbitCrossTorqueText = '-';
                        attitudeCrossForceText = '-';
                    end
                end

                if isfield(logData, 'Raw_Max_Pulse_History')
                    rawMaxPulse = logData.Raw_Max_Pulse_History(1:cycleCount);
                else
                    rawMaxPulse = max(logData.Pulse_Command_History(:, ...
                        1:cycleCount), [], 1);
                end
                rawPulseOverPeriodCount = sum(rawMaxPulse(evaluatedCycles) > ...
                    logData.Control_Period + 1e-9);
                extra={'-','-','-','-','-','-','-'};
                if isfield(logData,'Actual_Interference')
                    stats=logData.Actual_Interference.nominal;
                    if isFaultCase, stats=logData.Actual_Interference.fault; end
                    if stats.evaluated_duration>0
                        extra={sprintf('%.3e N',stats.peak_force),sprintf('%.3e N m',stats.peak_torque), ...
                            stats.force_count,stats.force_duration,stats.torque_count, ...
                            stats.torque_duration,stats.unknown_duration};
                    else
                        extra={'未进入该工况','未进入该工况','-','-','-','-','-'};
                    end
                end
                tableStatus='未记录';
                if isJoint
                    tableStatus='联合分配（全部健康推力器可用）';
                elseif isFaultCase && isfield(logData,'Alloc_Mode_History') && ...
                        any(strcmpi(string(logData.Alloc_Mode_History(1:cycleCount)),'asynchronous_time_division'))
                    tableStatus='故障后全轴同向效率伪逆分配';
                elseif isfield(logData,'Table_Selection_History')
                    used=logData.Table_Selection_History(evaluatedCycles);
                    flags={};
                    for ti=1:numel(used)
                        diag=used{ti}; if isempty(diag), continue; end
                        if ~diag.valid
                            text='调用表不可行';
                            if ~strcmp(diag.status,'infeasible'), text='选组未确定'; end
                            if isfinite(diag.minimum_required_max_axis_reuse)
                                text=sprintf('%s（至少复用%d轴）',text,diag.minimum_required_max_axis_reuse);
                            end
                        elseif ~diag.complete_directions
                            text='部分方向有纯控制组，其余方向不可调用';
                        else
                            text='12向纯控制组可用（不要求全台覆盖）';
                            if isfield(diag,'priority_tiers') && any(diag.priority_tiers(:)>=2)
                                text='12向调用组可用（含周期平均备用）';
                            end
                        end
                        flags{end+1}=text;
                    end
                    if ~isempty(flags), tableStatus=strjoin(unique(flags,'stable'),'；'); end
                end
                data(caseIndex, :) = [{labels{caseIndex}, nominalResidualText, ...
                    faultResidualText, orbitCrossTorqueText, ...
                    attitudeCrossForceText, rawPulseOverPeriodCount},extra,{tableStatus}];
            end
            verification.Data = data;
            verification.ColumnNames = {'工况', '标况平均相对控制残差', ...
                '故障后平均相对控制残差', '轨控最大干扰力矩', ...
                '姿控周期平均干扰力峰值', '脉宽超控制周期次数', ...
                '瞬时方向外干扰力峰值','瞬时方向外干扰力矩峰值', ...
                '干扰力超限次数','干扰力超限累计时间(s)', ...
                '干扰力矩超限次数','干扰力矩超限累计时间(s)','能力未确定时间(s)','调用表状态'};
            verification.ColumnNames{4}='轨控周期平均干扰力矩峰值';
            verification.Summary = '实际干扰对比';
        end

        function logData = runClosedloopCase(app, params, B, simCfg, faultSet)
            % 运行指定工况的闭环仿真。
            layoutParams = params;
            layoutParams.Num = size(B, 2);
            layoutParams.B_all = B;
            simCfg.true_faults = faultSet;
            layoutParams.true_faults = faultSet;
            evalc('logData = Closedloop_sim(layoutParams, B, simCfg);');
        end

        function [faultSets, labels] = simulationFaultCases(app, ~, configuredFaultCases)
            % 获取仿真故障工况。
            faultSets = {[]};
            labels = {'标况'};
            for index = 1:numel(configuredFaultCases)
                faultSet = configuredFaultCases{index};
                if isempty(faultSet) || ~isempty(app.findFaultSetRow(faultSets, faultSet))
                    continue;
                end
                faultSets{end + 1} = faultSet;
                labels{end + 1} = ['故障', app.faultSetText(faultSet)];
            end
        end

        function faultNumbers = selectedSummaryFaultNumbers(app, maximumFaults)
            % 获取汇总对比所选故障数量。
            faultCount = app.requestedFaultCount(maximumFaults);
            rawFaults = app.parseVector(app.FmaxField_6.Value, []);
            if faultCount == 0
                faultNumbers = 0;
            elseif isscalar(rawFaults) && rawFaults == 0
                faultNumbers = [0, 1];
            else
                faultNumbers = faultCount;
            end
        end

        function faultLevel = getFaultLevel(app)
            % 获取故障数量设置。
            faultLevel = app.requestedFaultCount();
        end

        function [faultyIndices, faultCases] = selectedMetricsFaultSet(app, maximumIndex)
            % 获取指标评价所选故障集合。
            expectedCount = app.requestedFaultCount(maximumIndex);
            rawFaults = app.parseVector(app.FmaxField_6.Value, []);
            if expectedCount == 0 || (isscalar(rawFaults) && rawFaults == 0)
                params = struct('Num', maximumIndex);
                faultCases = app.getFaultCases(params, app.FmaxField_6.Value, expectedCount);
                faultyIndices = [];
                return;
            end
            faultyIndices = app.parseIndexList(app.FmaxField_6.Value);
            if isempty(faultyIndices)
                error('请输入评价图使用的故障推力器编号，例如1或[1 3]。');
            end
            if any(faultyIndices > maximumIndex)
                error('故障编号不能大于当前布局的推力器总数 %d。', ...
                    maximumIndex);
            end
            if numel(faultyIndices) ~= expectedCount
                error('%d台故障需要输入%d个故障编号，当前输入了%d个。', ...
                    expectedCount, expectedCount, ...
                    numel(faultyIndices));
            end
            faultCases = {faultyIndices};
        end

        function mode = mapAllocationMode(~, displayMode)
            % 映射调用策略模式。
            switch char(string(displayMode))
                case '异步分时复用'
                    mode = 'asynchronous_time_division';
                case '同步分时复用'
                    mode = 'synchronous_time_division';
                case '联合优化复用'
                    mode = 'joint_optimization';
                otherwise
                    mode = 'asynchronous_time_division';
            end
        end

        function syncAllocationStrategyControl(app)
            % 同步调用策略控件设置。

        end

        function AllocationModeDropDownValueChanged(app, event)
            % 处理调用策略选择变化。
            app.syncAllocationStrategyControl();
            app.ReconfigJudgmentResult = [];
            app.EvaluationResult = [];
            app.EvaluationTable.Data = {};
            app.JudgmentSummaryTable.Data = {};

            app.resetMetricsComparisonTabs();

            app.setStatus('调用策略已改变：旧评价已清除，请重新计算。');
        end

        function value = faultCountControlValue(app)
            % 读取故障台数控件值。
            value = sprintf('%d', max(0, round(app.FmaxField_5.Value)));
        end

        function setFaultCountControlValue(app, value)
            % 设置故障台数控件值。
            count = app.toScalar(value, 1);
            app.FmaxField_5.Value = max(0, round(count));
        end

        function faultCount = requestedFaultCount(app, maximumFaults)
            % 获取请求的故障数量。
            rawValue = strtrim(app.faultCountControlValue());
            switch rawValue
                case {'单台故障', '1台故障'}
                    faultCount = 1;
                case {'两台故障', '2台故障'}
                    faultCount = 2;
                case '自定义故障组合'
                    faultCount = numel(app.parseIndexList( ...
                        app.FmaxField_6.Value));
                otherwise
                    faultCount = str2double(rawValue);
            end
            if ~isscalar(faultCount) || ~isfinite(faultCount) || ...
                    faultCount < 0 || floor(faultCount) ~= faultCount
                error('故障数量应为大于等于0的整数。');
            end
            if nargin >= 2 && ~isempty(maximumFaults) && ...
                    faultCount > maximumFaults
                error('故障数量不能大于推力器总数 %d。', maximumFaults);
            end
            app.setFaultCountControlValue(sprintf('%d', faultCount));
        end

        function text = faultConditionText(app)
            % 生成故障条件说明。
            faultCount = app.requestedFaultCount();
            rawFaults = app.parseVector(app.FmaxField_6.Value, []);
            if faultCount == 0
                text = '标况';
            elseif isscalar(rawFaults) && rawFaults == 0
                text = '标况及全部单台故障';
            else
                text = sprintf('%d台故障', faultCount);
            end
        end

        function indices = parseIndexList(app, value)
            % 解析推力器编号列表。
            nums = app.parseVector(value, []);
            nums = nums(:)';
            nums = nums(nums >= 1 & floor(nums) == nums);
            indices = unique(nums);
        end

        function vec = parseVector(app, value, expectedLength)
            % 解析向量输入。
            if isnumeric(value)
                vec = value(:);
            else
                text = char(string(value));
                text = strrep(text, '[', ' ');
                text = strrep(text, ']', ' ');
                text = strrep(text, ',', ' ');
                text = strrep(text, ';', ' ');
                vec = sscanf(text, '%f');
            end
            if nargin >= 3 && ~isempty(expectedLength) && numel(vec) ~= expectedLength
                error('参数 "%s" 应包含 %d 个数值。', char(string(value)), expectedLength);
            end
        end

        function range = parseMathRange(app, value, fieldLabel)
            % 解析数值范围表达式。
            textValue = char(string(value));
            textValue = strrep(textValue, '[', ' ');
            textValue = strrep(textValue, ']', ' ');
            parts = regexp(strtrim(textValue), '[,;\s]+', 'split');
            parts = parts(~cellfun('isempty', parts));
            if numel(parts) ~= 2
                error('%s应输入两个边界值，例如 [0,0.6] 或 [0,2π]。', fieldLabel);
            end
            range = [app.parseMathScalar(parts{1}, fieldLabel), ...
                app.parseMathScalar(parts{2}, fieldLabel)];
            if range(1) > range(2)
                error('%s的下限不能大于上限。', fieldLabel);
            end
        end

        function value = parseMathScalar(app, inputText, fieldLabel)
            % 解析标量表达式。
            token = lower(strtrim(char(string(inputText))));
            token = strrep(token, 'π', 'pi');
            token = strrep(token, '*', '');
            if contains(token, 'pi')
                coefficientText = strrep(token, 'pi', '');
                if isempty(coefficientText) || strcmp(coefficientText, '+')
                    coefficient = 1;
                elseif strcmp(coefficientText, '-')
                    coefficient = -1;
                else
                    coefficient = str2double(coefficientText);
                end
                value = coefficient * pi;
            else
                value = str2double(token);
            end
            if ~isfinite(value)
                error('%s中的“%s”不是有效数值。', fieldLabel, inputText);
            end
        end

        function value = toScalar(app, value, defaultValue)
            % 将输入转换为标量。
            vec = app.parseVector(value, []);
            if isempty(vec)
                value = defaultValue;
            else
                value = vec(1);
            end
        end

        function setBusy(app, message)
            % 设置界面忙碌状态。
            app.setStatus(message);
            drawnow;
        end

        function setStatus(app, message)
            % 更新底部状态提示。
            app.StatusLabel.Text = char(message);
        end

        function cfg = readGASettings(app)
            % 读取遗传算法设置。
            cfg=struct('x_face',app.FmaxField_4.Value/2000, ...
                'population_size',round(app.PopulationField.Value), ...
                'max_generations',round(app.GenerationField_3.Value), ...
                'function_tolerance',app.FunctionToleranceField.Value, ...
                'position_step_mm',app.PositionStepField.Value,'angle_step_deg',app.AngleStepField.Value, ...
                'y_max',app.NumericEditField1_2.Value/2000,'z_max',app.NumericEditField2_4.Value/2000, ...
                'min_install_distance',app.NumericEditField2_5.Value/1000, ...
                'min_install_angle_deg',app.NumericEditField2_6.Value, ...
                'save_result',true,'output_dir',app.ProjectRoot,'use_parallel',false);
        end

        function setOptimizationControls(app, enabled)
            % 设置优化控件的可用状态。
            value=matlab.lang.OnOffSwitchState(enabled);
            controls={'StartOptimizationButton_3','DropDown1','PopulationField','GenerationField_3', ...
                'FunctionToleranceField','PositionStepField','AngleStepField', ...
                'FmaxField_4','FmaxField_2','NumericEditField1_2','NumericEditField2_4', ...
                'NumericEditField2_5','NumericEditField2_6','OpenButton','ImportButton'};
            for k=1:numel(controls), app.(controls{k}).Enable=value; end
        end

        function releaseOptimization(app)
            % 恢复优化结束后的界面状态。
            if ~isvalid(app), return; end
            app.OptimizationRunning=false; app.setOptimizationControls(true);
        end

        function updateGAStatus(app, info)
            % 更新遗传算法进度提示。
            if strcmp(info.Stage,'restart')
                app.setStatus(sprintf('遗传算法停滞后重新探索｜累计%d/%d代｜第%d次｜最好目标值%.6g', ...
                    info.Generation,info.MaxGenerations,info.RestartCount,info.Best));
            else
                app.setStatus(sprintf('遗传算法计算中｜累计%d/%d代｜已重新探索%d次｜最好目标值%.6g', ...
                    info.Generation,info.MaxGenerations,info.RestartCount,info.Best));
            end
            drawnow limitrate;
        end

        function updateReport(app, message)
            % 更新报告内容。
            params = app.CurrentParams;
            if isempty(params)
                paramsText = '参数尚未加载';
            else
                paramsText = sprintf('推力器数量：%d，最大推力：%.3g N，控制周期：%.3g s', ...
                    params.Num, params.F_max, params.T);
            end
            if isempty(app.CurrentB)
                layoutText = '布局尚未加载';
            else
                layoutText = sprintf('当前布局：%d 台推力器，位置/方向表已更新', size(app.CurrentB, 2));
            end
            app.ReportLines = {
                '设计结果摘要';
                '';
                ['当前状态：', char(string(message))];
                paramsText;
                layoutText;
                '';
                '软件输入：任务场景、飞行器参数、控制器参数、推力器参数、故障状态和配置优化参数。';
                '软件输出：配置矩阵、三维布局图、优化布局、可重构判断、可重构设计指标、调用策略、喷气脉宽、闭环响应曲线和结果数据。';
                '参数文件：支持 txt、csv、xls、xlsx 格式，可保存当前参数和推力器布局。'};
        end

        function showError(app, titleText, ME)
            % 显示错误提示。
            app.setStatus(['错误｜', ME.message]);
            uialert(app.UIFigure, ME.message, titleText);
        end

        function resizeMainTabGroup(app)
            % 调整主页面区域尺寸。
            if isempty(app.PageHostPanel) || isempty(app.TabGroup) || ...
                    ~isvalid(app.PageHostPanel) || ~isvalid(app.TabGroup)
                return;
            end

            figurePosition = app.UIFigure.InnerPosition;
            rootPadding = app.RootGrid.Padding;
            rootRowHeight = app.RootGrid.RowHeight;
            fixedRootHeight = 0;
            for index = 1:numel(rootRowHeight)
                if isnumeric(rootRowHeight{index})
                    fixedRootHeight = fixedRootHeight + rootRowHeight{index};
                end
            end
            bodyHeight = figurePosition(4) - rootPadding(2) - ...
                rootPadding(4) - fixedRootHeight - ...
                app.RootGrid.RowSpacing * (numel(rootRowHeight) - 1);

            bodyPadding = app.BodyGrid.Padding;
            bodyColumns = app.BodyGrid.ColumnWidth;
            fixedBodyWidth = 0;
            for index = 1:numel(bodyColumns)
                if isnumeric(bodyColumns{index})
                    fixedBodyWidth = fixedBodyWidth + bodyColumns{index};
                end
            end
            bodyWidth = figurePosition(3) - rootPadding(1) - rootPadding(3);
            hostWidth = bodyWidth - bodyPadding(1) - bodyPadding(3) - ...
                fixedBodyWidth - app.BodyGrid.ColumnSpacing * ...
                (numel(bodyColumns) - 1);
            hostHeight = bodyHeight - bodyPadding(2) - bodyPadding(4);

            tabBarHeight = 31;
            app.TabGroup.Units = 'pixels';
            app.TabGroup.Position = [0, -tabBarHeight, ...
                max(1, hostWidth), max(1, hostHeight) + tabBarHeight];
        end

        function NewButtonPushed(app, event)
            % 处理新建按钮操作。
            app.LoadParameterButtonPushed(event);
        end

        function ExportButtonPushed(app, event)
            % 处理导出按钮操作。
            app.GenerateReportButtonPushed(event);
        end

        function ApplyLayoutButtonPushed(app, event)
            % 应用布局参数表的修改。
            try
                if ~isempty(event) && ((isobject(event) && isprop(event,'Indices')) || ...
                        (isstruct(event) && isfield(event,'Indices')))
                    index=event.Indices; cached=app.LayoutTable.UserData;
                    if numel(index)==2 && isstruct(cached) && isfield(cached,'FullValues')
                        value=app.toScalar(app.LayoutTable.Data{index(1),index(2)},NaN);
                        if ~isfinite(value), error('编辑值必须为有效数值。'); end
                        cached.FullValues(index(1),index(2))=value;
                        cached.RenderedData{index(1),index(2)}=app.LayoutTable.Data{index(1),index(2)};
                        app.LayoutTable.UserData=cached;
                    end
                end
                [app.CurrentB, app.CurrentR] = app.readLayoutFromTable();
                params = app.readParamsFromUI();
                params.Num = size(app.CurrentB, 2);
                app.FmaxField_2.Value = params.Num;
                app.CurrentParams = params;
                app.updateSelectedLayoutEntry();
                app.populateLayoutTable(app.CurrentB,app.CurrentR);
                app.drawLayout();
                app.updateReport("已应用当前推力器布局。");
                app.setStatus('布局已应用并刷新');
            catch ME
                app.showError('布局应用失败', ME);
            end
        end

    end

    methods (Access = private)

        function startupFcn(app)
            % 初始化软件路径、模块和默认状态。
            app.initializeApp();
        end

        function NavigationListValueChanged(app, event)
            % 处理功能导航选择变化。
            [labels, tabs] = app.availableNavigationTabs();
            index = find(strcmp(labels, app.NavigationList.Value), 1, 'first');
            if ~isempty(index)
                app.TabGroup.SelectedTab = tabs{index};
                if strcmp(labels{index}, '配置优化')
                    app.drawLayout();
                end
            end
        end

        function PageHostPanelSizeChanged(app, event)
            % 处理页面容器尺寸变化。
            app.resizeMainTabGroup();
        end

        function LoadParameterButtonPushed(app, event)
            % 处理加载参数按钮操作。
            [file, path] = uigetfile({'*.xlsx;*.xls;*.csv;*.txt', '参数文件 (*.xlsx,*.xls,*.csv,*.txt)'}, ...
                '加载参数文件', app.ProjectRoot);
            if isequal(file, 0)
                return;
            end
            try
                app.LoadParameterFile(fullfile(path, file));
            catch ME
                app.showError('参数加载失败', ME);
            end
        end

        function OpenButtonPushed(app, event)
            % 处理顶部参数导出操作。
            app.SaveParameterButtonPushed(event);
        end

        function ImportButtonPushed(app, event)
            % 处理顶部布局导出操作。
            [file, path] = uiputfile({'*.mat', 'MAT 布局文件 (*.mat)'; ...
                '*.xlsx', 'Excel 布局表 (*.xlsx)'; ...
                '*.txt', '文本布局表 (*.txt)'; ...
                '*.csv', 'CSV 布局表 (*.csv)'}, ...
                '导出当前布局', fullfile(app.ProjectRoot, 'RCDesigner_layout.mat'));
            if isequal(file, 0)
                return;
            end
            filePath = fullfile(path, file);
            try
                [~, ~, ext] = fileparts(filePath);
                if strcmpi(ext, '.mat')
                    B = app.CurrentB;
                    r = app.CurrentR;
                    layoutName = app.LayoutTemplateDropDown.Value;
                    save(filePath, 'B', 'r', 'layoutName');
                else
                    data = app.layoutTableNumericData();
                    layoutTable = array2table(data, 'VariableNames', ...
                        {'No', 'X', 'Y', 'Z', 'Dx', 'Dy', 'Dz', 'Alpha_deg', 'Beta_deg'});
                    if strcmpi(ext, '.txt')
                        writetable(layoutTable, filePath, 'Delimiter', '\t', 'FileType', 'text');
                    else
                        writetable(layoutTable, filePath);
                    end
                end
                app.updateReport("已导出当前布局：" + string(filePath));
                app.setStatus(['已导出布局｜', filePath]);
            catch ME
                app.showError('布局导出失败', ME);
            end
        end

        function HelpButtonPushed(app, event)
            % 处理使用说明按钮操作。

        end

        function ResetParameterButtonPushed(app, event)
            % 处理恢复默认设置操作。
            app.loadDefaultState();
        end

        function LayoutBoundaryValueChanged(app, event)
            % 处理安装边界参数变化。
            if ~isempty(app.CurrentB) && ~isempty(app.CurrentR)
                app.drawLayout();
                app.setStatus('安装边界已更新｜布局外形已刷新');
            end
        end

        function LayoutTemplateDropDownValueChanged(app, event)
            % 处理布局下拉选项变化。
            try
                index = find(strcmp({app.LayoutEntries.Name}, ...
                    app.LayoutTemplateDropDown.Value), 1, 'first');
                if isempty(index)
                    error('未找到所选布局数据。');
                end
                app.CurrentB = app.LayoutEntries(index).B;
                app.CurrentR = app.LayoutEntries(index).r;
                app.CurrentParams.Num = size(app.CurrentB, 2);
                app.FmaxField_2.Value = size(app.CurrentB, 2);
                app.populateLayoutTable(app.CurrentB, app.CurrentR);
                app.drawLayout();
                app.setStatus(['已切换布局｜', app.LayoutTemplateDropDown.Value]);
            catch ME
                app.showError('布局切换失败', ME);
            end
        end

        function SimulationScheduleWindowValueChanged(app, event)
            % 处理仿真时序窗口设置变化。

        end

        function ImportLayoutButtonPushed(app, event)
            % 处理布局导入操作。
            [file, path] = uigetfile({'*.mat;*.xlsx;*.xls;*.csv;*.txt', ...
                '布局文件 (*.mat,*.xlsx,*.xls,*.csv,*.txt)'}, ...
                '导入推力器布局', app.ProjectRoot);
            if isequal(file, 0)
                return;
            end
            filePath = fullfile(path, file);
            try
                [B, r, note] = app.readLayoutFile(filePath);
                if strlength(note) > 0
                    name = app.addLayoutEntry('diagnostic', B, r);
                else
                    name = app.addLayoutEntry('imported', B, r);
                end
                app.updateReport("已导入" + string(name) + "：" + string(filePath) + "｜" + note);
                app.setStatus(['已导入布局｜', name]);
            catch ME
                app.showError('布局导入失败', ME);
            end
        end

        function DeleteLayoutButtonPushed(app, event)
            % 处理布局删除操作。
            try
                selectedName = app.LayoutTemplateDropDown.Value;
                index = find(strcmp({app.LayoutEntries.Name}, selectedName), ...
                    1, 'first');
                if isempty(index)
                    error('未找到当前选择的布局。');
                end
                if index == 1 || strcmpi(app.LayoutEntries(index).Kind, 'original')
                    error('“原布局”是基础布局，不能删除。');
                end

                deletedName = app.LayoutEntries(index).Name;
                app.LayoutEntries(index) = [];
                fallbackIndex = min(max(1, index - 1), numel(app.LayoutEntries));
                fallback = app.LayoutEntries(fallbackIndex);
                app.CurrentB = fallback.B;
                app.CurrentR = fallback.r;
                app.CurrentParams.Num = size(fallback.B, 2);
                app.CurrentParams.B_all = fallback.B;
                app.CurrentParams.r_all = fallback.r;
                app.FmaxField_2.Value = size(fallback.B, 2);
                app.refreshLayoutDropDown(fallback.Name);
                app.populateLayoutTable(fallback.B, fallback.r);
                app.drawLayout();

                if ~any(strcmpi({app.LayoutEntries.Kind}, 'optimized'))
                    app.OptimResult = [];
                end
                app.updateReport("已删除布局：" + string(deletedName));
                app.setStatus(['已删除布局｜', deletedName, ...
                    '｜当前布局：', fallback.Name]);
            catch ME
                app.showError('删除布局失败', ME);
            end
        end

        function StartOptimizationButtonPushed(app, event)
            % 处理布局优化启动操作。
            if app.OptimizationRunning, return; end
            try
                params=app.readParamsFromUI(); cfg=app.readGASettings();
                app.OptimizationRunning=true; app.setOptimizationControls(false);
                cleanup=onCleanup(@()app.releaseOptimization());
                app.setBusy('正在进行遗传算法布局优化…');
                cfg.progress_callback=@(info)app.updateGAStatus(info);
                result=Optim_Algorithm(params,cfg);
                app.OptimResult=result;
                params.Num=size(result.B_opt,2); params.B_all=result.B_opt; params.r_all=result.r_opt;
                app.CurrentParams=params;
                name=app.addLayoutEntry('optimized',result.B_opt,result.r_opt);
                app.LayoutViewTabGroup.SelectedTab=app.Layout3DTab;
                app.updateReport("遗传算法布局："+string(name)+"｜目标值："+string(result.fval)+ ...
                    "｜结果文件："+string(result.output_file)+"｜"+result.message);
                app.setStatus(sprintf('遗传算法完成｜累计%d代｜重新探索%d次｜耗时%.1f秒｜请执行可重构判断复核', ...
                    result.output.generations,result.restart_count,result.elapsed_time));
            catch ME
                app.releaseOptimization();
                app.showError('遗传算法布局优化失败',ME);
            end
        end

        function EvaluateButtonPushed(app, event)
            % 处理可重构判断按钮操作。
            try
                app.setBusy('正在进行故障可重构判断...');
                params = app.readParamsFromUI();
                selectedLayout = app.selectedJudgmentLayout();
                params.Num = size(selectedLayout.B, 2);
                faultSets = app.getFaultCases(params);
                results = app.evaluateReconfigJudgment( ...
                    selectedLayout.name, selectedLayout.B, params, faultSets);
                app.ReconfigJudgmentResult = results;
                app.EvaluationTable.Data = app.judgmentToCell(results);
                app.highlightUnreconfigurableRows(results);

                comparisonLayouts = app.buildAllCompatibleLayoutSet(params.Num);
                faultNumbers = app.selectedSummaryFaultNumbers(params.Num);
                summary = RCPlotter.reconfigSummaryData( ...
                    params, comparisonLayouts, faultNumbers);
                app.JudgmentSummaryTable.ColumnName = summary.ColumnNames;
                app.JudgmentSummaryTable.Data = summary.Data;
                app.JudgmentViewTabGroup.SelectedTab = app.JudgmentDetailTab;
                app.updateReport("可重构判断完成：选择布局为" + ...
                    string(selectedLayout.name) + "，对比布局数量为" + ...
                    string(numel(comparisonLayouts)) + "。");
                app.setStatus(sprintf('可重构判断完成｜选择布局：%s｜对比%d个布局', ...
                    selectedLayout.name, numel(comparisonLayouts)));
            catch ME
                app.showError('可重构判断失败', ME);
            end
        end

        function MetricsEvaluateButtonPushed(app, event)
            % 处理可重构评价按钮操作。
            try
                app.setBusy('正在计算可重构设计指标...');
                params = app.readParamsFromUI();
                layoutSet = app.buildAllCompatibleLayoutSet(size(app.CurrentB, 2));
                params.Num = size(layoutSet(1).B, 2);
                [~, faultCases] = app.selectedMetricsFaultSet(params.Num);
                comparison=RCPlotter.hardwareMetricComparisonData(params,layoutSet,faultCases);
                summaries=repmat(struct('Name','','JcForce',0,'JcTorque',0,'Jo',0,'HardwareEvaluation',struct()),numel(layoutSet),1);
                for layoutIndex=1:numel(layoutSet)
                    evaluation=comparison.Evaluations{layoutIndex};
                    summaries(layoutIndex).Name=char(string(layoutSet(layoutIndex).name));
                    summaries(layoutIndex).JcForce=min(evaluation.Jc(:,1));
                    summaries(layoutIndex).JcTorque=min(evaluation.Jc(:,2));
                    summaries(layoutIndex).Jo=min(evaluation.Jo);
                    summaries(layoutIndex).HardwareEvaluation=evaluation;
                end
                app.EvaluationResult=summaries;
                app.resetMetricsComparisonTabs();
                parentTabs = {app.MetricsChartsTab, ...
                    app.MetricsControlTab, app.MetricsAnglesTab};
                baseGrids = {app.MetricsChartsGrid, ...
                    app.MetricsControlGrid, app.MetricsAnglesGrid};
                caseGroups = cell(1, numel(parentTabs));
                for groupIndex = 1:numel(parentTabs)
                    host = uigridlayout(parentTabs{groupIndex}, [1, 1]);
                    host.Padding = [0, 0, 0, 0];
                    host.Tag = 'RCMetricsComparisonHost';
                    caseGroups{groupIndex} = uitabgroup(host);
                    caseGroups{groupIndex}.Tag = 'RCComparisonRuntime';
                end
                baseAngleAxes = app.prepareDiagnosticAxes(numel(layoutSet));

                for caseIndex = 1:numel(faultCases)
                    faultyIndices = faultCases{caseIndex};
                    if isempty(faultyIndices)
                        conditionText = '标况';
                    else
                        conditionText = ['故障', app.faultSetText(faultyIndices)];
                    end
                    app.StatusLabel.Text = sprintf('正在绘制可重构评价｜%s｜%d/%d', ...
                        conditionText, caseIndex, numel(faultCases));
                    caseGrids = cell(1, numel(caseGroups));
                    for groupIndex = 1:numel(caseGroups)
                        caseTab = uitab(caseGroups{groupIndex}, 'Title', conditionText);
                        if caseIndex == 1
                            caseGrids{groupIndex} = baseGrids{groupIndex};
                            caseGrids{groupIndex}.Parent = caseTab;
                        else
                            caseGrids{groupIndex} = uigridlayout(caseTab);
                        end
                    end
                    if caseIndex == 1

                        metricAxes = [app.MetricsJcAxes, app.MetricsJoAxes];
                        controlAxes = [app.MetricsForceAxes, app.MetricsTorqueAxes];
                        angleAxes = baseAngleAxes;
                    else
                        caseGrids{1}.RowHeight = {'1x'};
                        caseGrids{1}.ColumnWidth = {'1x', '1x'};
                        metricAxes = gobjects(1, 2);
                        for metricIndex = 1:2
                            metricAxes(metricIndex) = uiaxes(caseGrids{1});
                            metricAxes(metricIndex).Layout.Row = ceil(metricIndex / 2);
                            metricAxes(metricIndex).Layout.Column = mod(metricIndex - 1, 2) + 1;
                        end
                        caseGrids{2}.RowHeight = {'1x'};
                        caseGrids{2}.ColumnWidth = {'1x', '1x'};
                        controlAxes = gobjects(1, 2);
                        for axesIndex = 1:2
                            controlAxes(axesIndex) = uiaxes(caseGrids{2});
                            controlAxes(axesIndex).Layout.Row = 1;
                            controlAxes(axesIndex).Layout.Column = axesIndex;
                        end
                        columnCount = min(3, numel(layoutSet));
                        rowCount = ceil(numel(layoutSet) / columnCount);
                        caseGrids{3}.ColumnWidth = repmat({'1x'}, 1, columnCount);
                        caseGrids{3}.RowHeight = repmat({'1x'}, 1, rowCount);
                        angleAxes = gobjects(1, numel(layoutSet));
                        for layoutIndex = 1:numel(layoutSet)
                            angleAxes(layoutIndex) = uiaxes(caseGrids{3});
                            angleAxes(layoutIndex).Layout.Row = ceil(layoutIndex / columnCount);
                            angleAxes(layoutIndex).Layout.Column = mod(layoutIndex - 1, columnCount) + 1;
                        end
                    end
                    selectedComparison=comparison;
                    selectedComparison.MetricValues=comparison.MetricValues(caseIndex,:,:);
                    selectedComparison.FaultLabels=comparison.FaultLabels(caseIndex);
                    for metricIndex=1:2
                        RCPlotter.plotMetricBars(metricAxes(metricIndex),selectedComparison,metricIndex);
                    end
                    RCPlotter.plotControlEnvelopeComparison( ...
                        controlAxes(1), controlAxes(2), params, layoutSet, faultyIndices);
                    for layoutIndex = 1:numel(layoutSet)
                        options = struct('Title', sprintf('%s｜%s：6维向量夹角', ...
                            layoutSet(layoutIndex).name, conditionText));
                        RCPlotter.plotDirectionAngleMatrix( ...
                            angleAxes(layoutIndex), layoutSet(layoutIndex).B, ...
                            faultyIndices, options);
                    end
                    drawnow limitrate nocallbacks;
                end

                app.MetricsViewTabGroup.SelectedTab = app.MetricsControlTab;
                faultText = app.faultConditionText();
                app.updateReport("可重构设计指标计算完成：" + ...
                    string(faultText) + "，已对比" + string(numel(layoutSet)) + ...
                    "个布局的控制能力和可诊断性。");
                app.setStatus(sprintf('可重构设计指标计算完成｜%s｜%d个布局', ...
                    faultText, numel(layoutSet)));
            catch ME
                app.showError('设计指标计算失败', ME);
            end
        end

        function resetMetricsComparisonTabs(app)
            % 重置评价指标对比页面。
            parentTabs = {app.MetricsChartsTab, ...
                app.MetricsControlTab, app.MetricsAnglesTab};
            baseGrids = {app.MetricsChartsGrid, ...
                app.MetricsControlGrid, app.MetricsAnglesGrid};
            for index = 1:numel(parentTabs)

                baseGrids{index}.Parent = parentTabs{index};
                baseGrids{index}.Visible = 'on';
                runtimeHosts = findall(parentTabs{index}, ...
                    'Tag', 'RCMetricsComparisonHost');
                if ~isempty(runtimeHosts)
                    delete(runtimeHosts);
                end
            end
        end

        function GenerateAllocationButtonPushed(app, event)
            % 处理调用策略生成操作。
            try
                app.setBusy('正在生成推力器调用策略...');
                params = app.readParamsFromUI();
                layout = app.selectedAllocationLayout();
                params.Num = size(layout.B, 2);
                params.alloc_mode = app.mapAllocationMode('联合优化复用');
                params.allocation_strategy = 'joint_optimization';
                faultValue = app.FmaxField_6.Value;
                faultInputText = strtrim(char(string(faultValue)));
                explicitFaultCount = app.requestedFaultCount(params.Num);
                faultCases = app.getFaultCases( ...
                    params, faultValue, explicitFaultCount);
                if isempty(faultInputText) || numel(faultCases) > 1
                    faultDescription = sprintf('%s（%d种工况）', ...
                        app.faultConditionText(), numel(faultCases));
                else
                    faultDescription = app.faultSetText(faultCases{1});
                end
                strategy = app.buildAllocationStrategyComparison( ...
                    params, app.buildComparisonLayoutSet(layout), faultCases);
                app.updateAllocationStrategyTable(strategy);
                app.AllocationViewTabGroup.SelectedTab = ...
                    app.AllocationStrategyTab;
                app.updateReport(sprintf(['调用策略生成完成：布局=%s，故障=%s，', ...
                    '复用策略=%s。'], layout.name, faultDescription, ...
                    '联合优化复用'));
                if numel(faultCases) > 1
                    app.setStatus(sprintf('调用策略生成完成｜%s｜%d种工况', ...
                        app.faultConditionText(), numel(faultCases)));
                else
                    app.setStatus('调用策略生成完成');
                end
            catch ME
                app.showError('调用策略生成失败', ME);
            end
        end

        function RunSimulationButtonPushed(app, event)
            % 处理闭环仿真启动操作。
            try
                app.setBusy('正在运行闭环仿真...');
                params = app.readParamsFromUI();
                params.alloc_mode = app.mapAllocationMode('联合优化复用');
                params.allocation_strategy = 'joint_optimization';
                selectedLayout = app.selectedSimulationLayout();
                layoutSet = app.buildComparisonLayoutSet(selectedLayout);
                simCfg = app.readSimulationConfig();
                logs = {};
                labels = {};
                allFaultSets = {};
                matrices = {};
                bodySizes = {};
                layoutIndices = [];
                caseSets = cell(1, numel(layoutSet));
                for layoutIndex = 1:numel(layoutSet)
                    layoutParams = params;
                    layoutParams.Num = size(layoutSet(layoutIndex).B, 2);
                    configured = app.getFaultCases(layoutParams);
                    caseSets{layoutIndex} = app.simulationFaultCases(layoutParams, configured);
                end
                totalCases = sum(cellfun(@numel, caseSets));
                for layoutIndex = 1:numel(layoutSet)
                    layout = layoutSet(layoutIndex);
                    faultSets = caseSets{layoutIndex};
                    for caseIndex = 1:numel(faultSets)
                        label = app.comparisonCaseLabel(layout.name, faultSets{caseIndex});
                        app.setBusy(sprintf('正在仿真 %d/%d｜%s', numel(logs) + 1, totalCases, label));
                        logs{end + 1} = app.runClosedloopCase(params, layout.B, simCfg, faultSets{caseIndex});
                        labels{end + 1} = label;
                        allFaultSets{end + 1} = faultSets{caseIndex};
                        matrices{end + 1} = params.F_max * layout.B;
                        halfSize = app.currentBodyHalfSize();
                        halfSize(1) = max(max(abs(layout.r(1, :))), 1e-6);
                        bodySizes{end + 1} = halfSize;
                        layoutIndices(end + 1) = layoutIndex;
                    end
                end
                app.SimulationLog = struct( ...
                    'LayoutSet', layoutSet, 'SelectedLayoutName', selectedLayout.name, ...
                    'SelectedFaults', {allFaultSets}, 'FaultTime', simCfg.faulty_time, ...
                    'ReuseStrategy', '联合优化复用', ...
                    'AllocationStrategy', '最简主备分配', ...
                    'Controller', struct('Kp_pos', simCfg.Kp_pos, 'Kd_pos', simCfg.Kd_pos, ...
                        'Kp_att', simCfg.Kp_att, 'Ki_att', simCfg.Ki_att, 'Kd_att', simCfg.Kd_att), ...
                    'StateLog', logs{1}, 'ComparisonLogs', {logs}, 'ComparisonLabels', {labels}, ...
                    'CaseLayoutIndices', layoutIndices, 'CaseBodyHalfSizes', {bodySizes}, ...
                    'FaultSets', {allFaultSets}, 'FaultLogs', {logs}, 'FaultLabels', {labels});
                app.plotSimulationResult(logs, labels);

                modes={'synchronous_time_division','asynchronous_time_division','joint_optimization'};
                modeNames={'同步分时复用','异步分时复用','联合优化复用'};
                strategyLogs={}; strategyLabels={}; strategyMatrices={};
                for modeIndex=1:numel(modes)
                    for logIndex=1:numel(logs)
                        if strcmpi(params.alloc_mode,modes{modeIndex})
                            caseLog=logs{logIndex};
                        else
                            comparisonParams=params; comparisonParams.alloc_mode=modes{modeIndex};
                            comparisonParams.allocation_strategy='primary_backup';
                            caseLayout=layoutSet(layoutIndices(logIndex));
                            app.setBusy(sprintf('正在对比实际干扰｜%s｜%s',modeNames{modeIndex},labels{logIndex}));
                            caseLog=app.runClosedloopCase(comparisonParams,caseLayout.B,simCfg,allFaultSets{logIndex});
                        end

                        highRate={'Time','Y','Y_euler','R','V','E','O','Pulse_Widths'};
                        highRate=intersect(highRate,fieldnames(caseLog));
                        strategyLogs{end+1}=rmfield(caseLog,highRate);
                        strategyLabels{end+1}=[modeNames{modeIndex},'｜',labels{logIndex}];
                        strategyMatrices{end+1}=matrices{logIndex};
                    end
                end
                app.SimulationLog.StrategyComparisonLogs=strategyLogs;
                app.SimulationLog.StrategyComparisonLabels=strategyLabels;
                verification = app.buildActualInvocationVerification(strategyMatrices, strategyLogs, strategyLabels);
                app.SimulationLog.ActualInterferenceComparison=verification;
                app.updateActualInvocationVerification(verification);
                app.SimulationViewTabGroup.SelectedTab = app.SimulationPositionTab;
                app.updateReport(sprintf('闭环仿真完成：%d个布局，%d个工况；故障时刻=%.3g s，响应页策略=%s；实际干扰已完成三策略对比。', ...
                    numel(layoutSet), numel(logs), simCfg.faulty_time, '联合优化复用'));
                app.setStatus(sprintf('闭环仿真完成｜%d个布局｜%d个工况｜三策略干扰对比', numel(layoutSet), numel(logs)));
            catch ME
                app.showError('闭环仿真失败', ME);
            end
        end

        function NavigateToParameterButtonPushed(app, event)
            % 跳转到输入条件页面。
            app.navigateToPage('输入条件');
        end

        function NavigateToOptimizationButtonPushed(app, event)
            % 跳转到配置优化页面。
            app.navigateToPage('配置优化');
        end
    end

    methods (Access = private)

        function createComponents(app)
            % 创建软件界面组件。

            app.UIFigure = uifigure('Visible', 'off');
            app.UIFigure.Color = [0.96 0.97 0.98];
            app.UIFigure.Position = [70 70 1280 800];
            app.UIFigure.Name = 'RC-Designer 可重构性设计软件';

            app.RootGrid = uigridlayout(app.UIFigure);
            app.RootGrid.ColumnWidth = {'1x'};
            app.RootGrid.RowHeight = {72, '1x', 34};
            app.RootGrid.RowSpacing = 0;
            app.RootGrid.Padding = [0 0 0 0];

            app.Panel1 = uipanel(app.RootGrid);
            app.Panel1.BorderType = 'none';
            app.Panel1.BackgroundColor = [0.9 0.93 0.95];
            app.Panel1.Layout.Row = 3;
            app.Panel1.Layout.Column = 1;

            app.GridLayout2 = uigridlayout(app.Panel1);
            app.GridLayout2.ColumnWidth = {'1x'};
            app.GridLayout2.RowHeight = {'1x'};
            app.GridLayout2.RowSpacing = 3;
            app.GridLayout2.Padding = [18 5 18 5];

            app.StatusLabel = uilabel(app.GridLayout2);
            app.StatusLabel.Layout.Row = 1;
            app.StatusLabel.Layout.Column = 1;
            app.StatusLabel.Text = '就绪｜已载入默认参数';

            app.BodyGrid = uigridlayout(app.RootGrid);
            app.BodyGrid.ColumnWidth = {185, '1x'};
            app.BodyGrid.RowHeight = {'1x'};
            app.BodyGrid.ColumnSpacing = 12;
            app.BodyGrid.Padding = [12 12 12 10];
            app.BodyGrid.Layout.Row = 2;
            app.BodyGrid.Layout.Column = 1;
            app.BodyGrid.BackgroundColor = [0.96 0.97 0.98];

            app.PageHostPanel = uipanel(app.BodyGrid);
            app.PageHostPanel.AutoResizeChildren = 'off';
            app.PageHostPanel.BorderType = 'none';
            app.PageHostPanel.BackgroundColor = [0.96 0.97 0.98];
            app.PageHostPanel.SizeChangedFcn = createCallbackFcn(app, @PageHostPanelSizeChanged, true);
            app.PageHostPanel.Layout.Row = 1;
            app.PageHostPanel.Layout.Column = 2;

            app.TabGroup = uitabgroup(app.PageHostPanel);
            app.TabGroup.TabLocation = 'bottom';
            app.TabGroup.Position = [0 -31 1059 699];

            app.SimulationTab = uitab(app.TabGroup);
            app.SimulationTab.Title = '闭环仿真';

            app.GridLayout10 = uigridlayout(app.SimulationTab);
            app.GridLayout10.ColumnWidth = {'1x', 104, 104, 200};
            app.GridLayout10.RowHeight = {55, '1x'};
            app.GridLayout10.Padding = [22 18 22 18];

            app.Label10 = uilabel(app.GridLayout10);
            app.Label10.FontSize = 22;
            app.Label10.FontWeight = 'bold';
            app.Label10.FontColor = [0.1 0.27 0.42];
            app.Label10.Layout.Row = 1;
            app.Label10.Layout.Column = 1;
            app.Label10.Text = '闭环仿真验证';

            app.SimulationViewTabGroup = uitabgroup(app.GridLayout10);
            app.SimulationViewTabGroup.Layout.Row = 2;
            app.SimulationViewTabGroup.Layout.Column = [1 4];

            app.SimulationPulseTab = uitab(app.SimulationViewTabGroup);
            app.SimulationPulseTab.Title = '推力器实际脉宽对比';

            app.SimulationPulseHostGrid = uigridlayout(app.SimulationPulseTab, [1 1]);
            app.SimulationPulseHostGrid.Padding = [0 0 0 0];
            app.SimulationPulseCaseTabGroup = uitabgroup(app.SimulationPulseHostGrid);
            app.SimulationNominalPulseTab = uitab(app.SimulationPulseCaseTabGroup);
            app.SimulationNominalPulseTab.Title = '标况（原布局）';
            app.SimulationPulseGrid = uigridlayout(app.SimulationNominalPulseTab);
            app.SimulationPulseGrid.ColumnWidth = {'1x'};
            app.SimulationPulseGrid.RowHeight = {'1x'};
            app.SimulationPulseGrid.Padding = [8 8 8 8];
            app.SimulationPulseGrid.Scrollable = 'on';

            app.SimulationPulsePlaceholderAxes = uiaxes(app.SimulationPulseGrid);
            app.SimulationPulsePlaceholderAxes.Layout.Row = 1;
            app.SimulationPulsePlaceholderAxes.Layout.Column = 1;
            app.SimulationPulsePlaceholderAxes.Visible = 'off';

            app.SimulationTrajectoryTab = uitab(app.SimulationViewTabGroup);
            app.SimulationTrajectoryTab.Title = '位置姿态视图对比';

            app.SimulationTrajectoryGrid = uigridlayout(app.SimulationTrajectoryTab);
            app.SimulationTrajectoryGrid.ColumnWidth = {'1x'};
            app.SimulationTrajectoryGrid.RowHeight = {'1x'};
            app.SimulationTrajectoryGrid.Padding = [0 0 0 0];

            app.SimulationTrajectoryCaseTabGroup = uitabgroup(app.SimulationTrajectoryGrid);
            app.SimulationTrajectoryCaseTabGroup.Layout.Row = 1;
            app.SimulationTrajectoryCaseTabGroup.Layout.Column = 1;

            app.SimulationNominalTrajectoryTab = uitab(app.SimulationTrajectoryCaseTabGroup);
            app.SimulationNominalTrajectoryTab.Title = '标况（原布局）';

            app.SimulationNominalTrajectoryGrid = uigridlayout(app.SimulationNominalTrajectoryTab);
            app.SimulationNominalTrajectoryGrid.Padding = [8 8 8 8];

            app.SimulationNominalTrajectory3DAxes = uiaxes(app.SimulationNominalTrajectoryGrid);
            app.SimulationNominalTrajectory3DAxes.Layout.Row = 1;
            app.SimulationNominalTrajectory3DAxes.Layout.Column = 1;

            app.SimulationNominalTrajectoryXYAxes = uiaxes(app.SimulationNominalTrajectoryGrid);
            app.SimulationNominalTrajectoryXYAxes.Layout.Row = 1;
            app.SimulationNominalTrajectoryXYAxes.Layout.Column = 2;

            app.SimulationNominalTrajectoryXZAxes = uiaxes(app.SimulationNominalTrajectoryGrid);
            app.SimulationNominalTrajectoryXZAxes.Layout.Row = 2;
            app.SimulationNominalTrajectoryXZAxes.Layout.Column = 1;

            app.SimulationNominalTrajectoryYZAxes = uiaxes(app.SimulationNominalTrajectoryGrid);
            app.SimulationNominalTrajectoryYZAxes.Layout.Row = 2;
            app.SimulationNominalTrajectoryYZAxes.Layout.Column = 2;

            app.SimulationCommandTab = uitab(app.SimulationViewTabGroup);
            app.SimulationCommandTab.Title = '推力器实际输出对比';

            app.SimulationCommandGrid = uigridlayout(app.SimulationCommandTab);
            app.SimulationCommandGrid.ColumnWidth = {'1x'};
            app.SimulationCommandGrid.RowHeight = {'1x'};
            app.SimulationCommandGrid.Padding = [0 0 0 0];

            app.SimulationCommandCaseTabGroup = uitabgroup(app.SimulationCommandGrid);
            app.SimulationCommandCaseTabGroup.Layout.Row = 1;
            app.SimulationCommandCaseTabGroup.Layout.Column = 1;

            app.SimulationNominalCommandTab = uitab(app.SimulationCommandCaseTabGroup);
            app.SimulationNominalCommandTab.Title = '标况（原布局）';

            app.SimulationNominalCommandGrid = uigridlayout(app.SimulationNominalCommandTab);
            app.SimulationNominalCommandGrid.ColumnWidth = {'1x', '1x', '1x'};
            app.SimulationNominalCommandGrid.Padding = [8 8 8 8];

            app.SimulationForceXAxes = uiaxes(app.SimulationNominalCommandGrid);
            app.SimulationForceXAxes.Layout.Row = 1;
            app.SimulationForceXAxes.Layout.Column = 1;

            app.SimulationForceYAxes = uiaxes(app.SimulationNominalCommandGrid);
            app.SimulationForceYAxes.Layout.Row = 1;
            app.SimulationForceYAxes.Layout.Column = 2;

            app.SimulationForceZAxes = uiaxes(app.SimulationNominalCommandGrid);
            app.SimulationForceZAxes.Layout.Row = 1;
            app.SimulationForceZAxes.Layout.Column = 3;

            app.SimulationTorqueXAxes = uiaxes(app.SimulationNominalCommandGrid);
            app.SimulationTorqueXAxes.Layout.Row = 2;
            app.SimulationTorqueXAxes.Layout.Column = 1;

            app.SimulationTorqueYAxes = uiaxes(app.SimulationNominalCommandGrid);
            app.SimulationTorqueYAxes.Layout.Row = 2;
            app.SimulationTorqueYAxes.Layout.Column = 2;

            app.SimulationTorqueZAxes = uiaxes(app.SimulationNominalCommandGrid);
            app.SimulationTorqueZAxes.Layout.Row = 2;
            app.SimulationTorqueZAxes.Layout.Column = 3;

            app.SimulationPositionTab = uitab(app.SimulationViewTabGroup);
            app.SimulationPositionTab.Title = '状态响应对比';

            app.SimulationPositionHostGrid = uigridlayout(app.SimulationPositionTab, [1 1]);
            app.SimulationPositionHostGrid.Padding = [0 0 0 0];
            app.SimulationPositionCaseTabGroup = uitabgroup(app.SimulationPositionHostGrid);
            app.SimulationNominalPositionTab = uitab(app.SimulationPositionCaseTabGroup);
            app.SimulationNominalPositionTab.Title = '标况（原布局）';
            app.SimulationPositionGrid = uigridlayout(app.SimulationNominalPositionTab);
            app.SimulationPositionGrid.Padding = [8 8 8 8];

            app.SimulationAxes = uiaxes(app.SimulationPositionGrid);
            app.SimulationAxes.Layout.Row = 1;
            app.SimulationAxes.Layout.Column = 1;

            app.SimulationAttitudeAxes = uiaxes(app.SimulationPositionGrid);
            app.SimulationAttitudeAxes.Layout.Row = 1;
            app.SimulationAttitudeAxes.Layout.Column = 2;

            app.SimulationPositionErrorAxes = uiaxes(app.SimulationPositionGrid);
            app.SimulationPositionErrorAxes.Layout.Row = 2;
            app.SimulationPositionErrorAxes.Layout.Column = 1;

            app.SimulationAttitudeErrorAxes = uiaxes(app.SimulationPositionGrid);
            app.SimulationAttitudeErrorAxes.Layout.Row = 2;
            app.SimulationAttitudeErrorAxes.Layout.Column = 2;

            app.GenerateAllocationButton_2 = uibutton(app.GridLayout10, 'push');
            app.GenerateAllocationButton_2.Layout.Row = 1;
            app.GenerateAllocationButton_2.Layout.Column = 4;
            app.GenerateAllocationButton_2.Text = '运行闭环仿真';

            app.StartOptimizationButton_10 = uibutton(app.GridLayout10, 'push');
            app.StartOptimizationButton_10.Layout.Row = 1;
            app.StartOptimizationButton_10.Layout.Column = 3;
            app.StartOptimizationButton_10.Text = '布局选择';

            app.StartOptimizationButton_11 = uibutton(app.GridLayout10, 'push');
            app.StartOptimizationButton_11.Layout.Row = 1;
            app.StartOptimizationButton_11.Layout.Column = 2;
            app.StartOptimizationButton_11.Text = '条件设置';

            app.AllocationTab = uitab(app.TabGroup);
            app.AllocationTab.Title = '调用策略';

            app.GridLayout9 = uigridlayout(app.AllocationTab);
            app.GridLayout9.ColumnWidth = {'1x', 104, 104, 200};
            app.GridLayout9.RowHeight = {55, '1x'};
            app.GridLayout9.Padding = [22 18 22 18];

            app.Label9 = uilabel(app.GridLayout9);
            app.Label9.FontSize = 22;
            app.Label9.FontWeight = 'bold';
            app.Label9.FontColor = [0.1 0.27 0.42];
            app.Label9.Layout.Row = 1;
            app.Label9.Layout.Column = 1;
            app.Label9.Text = '推力器调用策略';

            app.AllocationViewTabGroup = uitabgroup(app.GridLayout9);
            app.AllocationViewTabGroup.Layout.Row = 2;
            app.AllocationViewTabGroup.Layout.Column = [1 4];

            app.AllocationStrategyTab = uitab(app.AllocationViewTabGroup);
            app.AllocationStrategyTab.Title = '六轴推力器分配';

            app.AllocationStrategyGrid = uigridlayout(app.AllocationStrategyTab);
            app.AllocationStrategyGrid.ColumnWidth = {'1x'};
            app.AllocationStrategyGrid.RowHeight = {'1x'};

            app.AllocationStrategyTable = uitable(app.AllocationStrategyGrid);
            app.AllocationStrategyTable.ColumnName = {'控制类型'; '标况下调用（原布局）'; '故障下调用（原布局）'; '调用状态（原布局）'};
            app.AllocationStrategyTable.RowName = {};
            app.AllocationStrategyTable.Layout.Row = 1;
            app.AllocationStrategyTable.Layout.Column = 1;

            app.GenerateAllocationButton = uibutton(app.GridLayout9, 'push');
            app.GenerateAllocationButton.ButtonPushedFcn = createCallbackFcn(app, @GenerateAllocationButtonPushed, true);
            app.GenerateAllocationButton.Layout.Row = 1;
            app.GenerateAllocationButton.Layout.Column = 4;
            app.GenerateAllocationButton.Text = '执行调用策略';

            app.StartOptimizationButton_8 = uibutton(app.GridLayout9, 'push');
            app.StartOptimizationButton_8.Layout.Row = 1;
            app.StartOptimizationButton_8.Layout.Column = 3;
            app.StartOptimizationButton_8.Text = '布局选择';

            app.StartOptimizationButton_9 = uibutton(app.GridLayout9, 'push');
            app.StartOptimizationButton_9.Layout.Row = 1;
            app.StartOptimizationButton_9.Layout.Column = 2;
            app.StartOptimizationButton_9.Text = '条件设置';

            app.ReconfigDesignTab = uitab(app.TabGroup);
            app.ReconfigDesignTab.Title = '可重构评价';

            app.GridLayout25 = uigridlayout(app.ReconfigDesignTab);
            app.GridLayout25.ColumnWidth = {'1.1x', 104, 104, 200};
            app.GridLayout25.RowHeight = {55, '1x'};
            app.GridLayout25.Padding = [22 18 22 18];

            app.MetricsEvaluateButton = uibutton(app.GridLayout25, 'push');
            app.MetricsEvaluateButton.ButtonPushedFcn = createCallbackFcn(app, @MetricsEvaluateButtonPushed, true);
            app.MetricsEvaluateButton.Layout.Row = 1;
            app.MetricsEvaluateButton.Layout.Column = 4;
            app.MetricsEvaluateButton.Text = '可重构性评价';

            app.Label41 = uilabel(app.GridLayout25);
            app.Label41.FontSize = 22;
            app.Label41.FontWeight = 'bold';
            app.Label41.FontColor = [0.1 0.27 0.42];
            app.Label41.Layout.Row = 1;
            app.Label41.Layout.Column = 1;
            app.Label41.Text = '可重构性评价指标';

            app.MetricsViewTabGroup = uitabgroup(app.GridLayout25);
            app.MetricsViewTabGroup.Layout.Row = 2;
            app.MetricsViewTabGroup.Layout.Column = [1 4];

            app.MetricsChartsTab = uitab(app.MetricsViewTabGroup);
            app.MetricsChartsTab.Title = '归一化指标';

            app.MetricsChartsGrid = uigridlayout(app.MetricsChartsTab);
            app.MetricsChartsGrid.Padding = [8 8 8 8];
            app.MetricsChartsGrid.RowHeight = {'1x'};
            app.MetricsChartsGrid.ColumnWidth = {'1x','1x'};

            app.MetricsJcAxes = uiaxes(app.MetricsChartsGrid);
            app.MetricsJcAxes.Layout.Row = 1;
            app.MetricsJcAxes.Layout.Column = 1;

            app.MetricsJoAxes = uiaxes(app.MetricsChartsGrid);
            app.MetricsJoAxes.Layout.Row = 1;
            app.MetricsJoAxes.Layout.Column = 2;

            app.MetricsAnglesTab = uitab(app.MetricsViewTabGroup);
            app.MetricsAnglesTab.Title = '可诊断性';

            app.MetricsAnglesGrid = uigridlayout(app.MetricsAnglesTab);
            app.MetricsAnglesGrid.ColumnWidth = {'1x'};
            app.MetricsAnglesGrid.RowHeight = {'1x'};
            app.MetricsAnglesGrid.Padding = [8 8 8 8];

            app.MetricsAngleAxes1 = uiaxes(app.MetricsAnglesGrid);
            app.MetricsAngleAxes1.Layout.Row = 1;
            app.MetricsAngleAxes1.Layout.Column = 1;

            app.MetricsAngleAxes2 = uiaxes(app.MetricsAnglesGrid);
            app.MetricsAngleAxes2.Layout.Row = 1;
            app.MetricsAngleAxes2.Layout.Column = 1;
            app.MetricsAngleAxes2.Visible = 'off';

            app.MetricsAngleAxes3 = uiaxes(app.MetricsAnglesGrid);
            app.MetricsAngleAxes3.Layout.Row = 1;
            app.MetricsAngleAxes3.Layout.Column = 1;
            app.MetricsAngleAxes3.Visible = 'off';

            app.MetricsControlTab = uitab(app.MetricsViewTabGroup);
            app.MetricsControlTab.Title = '控制能力';

            app.MetricsControlGrid = uigridlayout(app.MetricsControlTab);
            app.MetricsControlGrid.RowHeight = {'1x'};
            app.MetricsControlGrid.Padding = [8 8 8 8];

            app.MetricsTorqueAxes = uiaxes(app.MetricsControlGrid);
            app.MetricsTorqueAxes.Layout.Row = 1;
            app.MetricsTorqueAxes.Layout.Column = 2;

            app.MetricsForceAxes = uiaxes(app.MetricsControlGrid);
            app.MetricsForceAxes.Layout.Row = 1;
            app.MetricsForceAxes.Layout.Column = 1;

            app.MetricsViewTabGroup.Children = [app.MetricsControlTab;app.MetricsAnglesTab;app.MetricsChartsTab];
            app.MetricsViewTabGroup.SelectedTab = app.MetricsControlTab;

            app.StartOptimizationButton_6 = uibutton(app.GridLayout25, 'push');
            app.StartOptimizationButton_6.Layout.Row = 1;
            app.StartOptimizationButton_6.Layout.Column = 3;
            app.StartOptimizationButton_6.Text = '布局选择';

            app.StartOptimizationButton_7 = uibutton(app.GridLayout25, 'push');
            app.StartOptimizationButton_7.Layout.Row = 1;
            app.StartOptimizationButton_7.Layout.Column = 2;
            app.StartOptimizationButton_7.Text = '条件设置';

            app.EvaluationTab = uitab(app.TabGroup);
            app.EvaluationTab.Title = '可重构判断';

            app.GridLayout8 = uigridlayout(app.EvaluationTab);
            app.GridLayout8.ColumnWidth = {'1x', 104, 104, 200};
            app.GridLayout8.RowHeight = {55, '1x'};
            app.GridLayout8.Padding = [22 18 22 18];

            app.JudgmentViewTabGroup = uitabgroup(app.GridLayout8);
            app.JudgmentViewTabGroup.Layout.Row = 2;
            app.JudgmentViewTabGroup.Layout.Column = [1 4];

            app.JudgmentDetailTab = uitab(app.JudgmentViewTabGroup);
            app.JudgmentDetailTab.Title = '可重构性判断';

            app.JudgmentDetailGrid = uigridlayout(app.JudgmentDetailTab);
            app.JudgmentDetailGrid.ColumnWidth = {'1x'};
            app.JudgmentDetailGrid.RowHeight = {'1x'};

            app.EvaluationTable = uitable(app.JudgmentDetailGrid);

            app.EvaluationTable.ColumnName = {'故障编号'; '理论力裕度/N'; '理论力矩裕度/Nm'; '可重构判断'};
            app.EvaluationTable.RowName = {};
            app.EvaluationTable.Layout.Row = 1;
            app.EvaluationTable.Layout.Column = 1;

            app.JudgmentSummaryTab = uitab(app.JudgmentViewTabGroup);
            app.JudgmentSummaryTab.Title = '不同布局对比';

            app.JudgmentSummaryGrid = uigridlayout(app.JudgmentSummaryTab);
            app.JudgmentSummaryGrid.ColumnWidth = {'1x'};
            app.JudgmentSummaryGrid.RowHeight = {'1x'};

            app.JudgmentSummaryTable = uitable(app.JudgmentSummaryGrid);
            app.JudgmentSummaryTable.ColumnName = {'布局方案'; '故障数量'; '故障状态'; '可重构数'; '不可重构数'};
            app.JudgmentSummaryTable.RowName = {};
            app.JudgmentSummaryTable.Layout.Row = 1;
            app.JudgmentSummaryTable.Layout.Column = 1;

            app.JudgmentViewTabGroup.SelectedTab = app.JudgmentDetailTab;

            app.Label8 = uilabel(app.GridLayout8);
            app.Label8.FontSize = 22;
            app.Label8.FontWeight = 'bold';
            app.Label8.FontColor = [0.1 0.27 0.42];
            app.Label8.Layout.Row = 1;
            app.Label8.Layout.Column = 1;
            app.Label8.Text = '可重构性判断准则';

            app.StartOptimizationButton_2 = uibutton(app.GridLayout8, 'push');
            app.StartOptimizationButton_2.ButtonPushedFcn = createCallbackFcn(app, @EvaluateButtonPushed, true);
            app.StartOptimizationButton_2.Layout.Row = 1;
            app.StartOptimizationButton_2.Layout.Column = 4;
            app.StartOptimizationButton_2.Text = '可重构性判断';

            app.StartOptimizationButton_4 = uibutton(app.GridLayout8, 'push');
            app.StartOptimizationButton_4.Layout.Row = 1;
            app.StartOptimizationButton_4.Layout.Column = 3;
            app.StartOptimizationButton_4.Text = '布局选择';

            app.StartOptimizationButton_5 = uibutton(app.GridLayout8, 'push');
            app.StartOptimizationButton_5.Layout.Row = 1;
            app.StartOptimizationButton_5.Layout.Column = 2;
            app.StartOptimizationButton_5.Text = '条件设置';

            app.OptimizationTab = uitab(app.TabGroup);
            app.OptimizationTab.Title = '配置优化';

            app.GridLayout7 = uigridlayout(app.OptimizationTab);
            app.GridLayout7.ColumnWidth = {400, '1x', 104, 104};
            app.GridLayout7.RowHeight = {55, 260, 'fit', 55};
            app.GridLayout7.Padding = [22 18 22 18];

            app.LayoutTemplateDropDown = uidropdown(app.GridLayout7);
            app.LayoutTemplateDropDown.Items = {'原布局'};
            app.LayoutTemplateDropDown.ValueChangedFcn = createCallbackFcn(app, @LayoutTemplateDropDownValueChanged, true);
            app.LayoutTemplateDropDown.Layout.Row = 1;
            app.LayoutTemplateDropDown.Layout.Column = [3 4];
            app.LayoutTemplateDropDown.Value = '原布局';

            app.ApplyLayoutButton_2 = uibutton(app.GridLayout7, 'push');
            app.ApplyLayoutButton_2.ButtonPushedFcn = createCallbackFcn(app, @ImportLayoutButtonPushed, true);
            app.ApplyLayoutButton_2.Layout.Row = 4;
            app.ApplyLayoutButton_2.Layout.Column = 3;
            app.ApplyLayoutButton_2.Text = '导入布局';

            app.LayoutViewTabGroup = uitabgroup(app.GridLayout7);
            app.LayoutViewTabGroup.Layout.Row = [2 3];
            app.LayoutViewTabGroup.Layout.Column = [2 4];

            app.Layout3DTab = uitab(app.LayoutViewTabGroup);
            app.Layout3DTab.Title = '当前布局';

            app.Layout3DGrid = uigridlayout(app.Layout3DTab);
            app.Layout3DGrid.ColumnWidth = {'1x'};
            app.Layout3DGrid.RowHeight = {'1x'};

            app.LayoutAxes = uiaxes(app.Layout3DGrid);
            app.LayoutAxes.Layout.Row = 1;
            app.LayoutAxes.Layout.Column = 1;

            app.LayoutParametersTab = uitab(app.LayoutViewTabGroup);
            app.LayoutParametersTab.Title = '布局参数';

            app.LayoutParametersGrid = uigridlayout(app.LayoutParametersTab);
            app.LayoutParametersGrid.ColumnWidth = {'1x'};
            app.LayoutParametersGrid.RowHeight = {'1x'};
            app.LayoutParametersGrid.Padding = [8 8 8 8];

            app.LayoutTable = uitable(app.LayoutParametersGrid);
            app.LayoutTable.ColumnName = {'编号'; 'X/mm'; 'Y/mm'; 'Z/mm'; 'Dx'; 'Dy'; 'Dz'; 'α'; 'β'};
            app.LayoutTable.ColumnWidth = {40,58,58,58,58,58,58,80,80};
            app.LayoutTable.RowName = {};
            app.LayoutTable.ColumnEditable = [false true true true true true true false false];
            app.LayoutTable.Tooltip='α=atan2(Dz,Dy)，绕X轴的YZ方位角；β为相对所在安装面向内X轴的夹角，单位度。角度由方向自动计算。';
            app.LayoutTable.Layout.Row = 1;
            app.LayoutTable.Layout.Column = 1;

            app.Panel10_3 = uipanel(app.GridLayout7);
            app.Panel10_3.Title = '遗传算法设置';
            app.Panel10_3.Layout.Row = 3;
            app.Panel10_3.Layout.Column = 1;

            app.GridLayout21_3 = uigridlayout(app.Panel10_3);
            app.GridLayout21_3.RowHeight = {26, 38, 26, 38};

            app.DropDown1 = uidropdown(app.GridLayout21_3);
            app.DropDown1.Items = {'遗传算法（GA）'};
            app.DropDown1.Layout.Row = 4;
            app.DropDown1.Layout.Column = 1;
            app.DropDown1.Value = '遗传算法（GA）';

            app.Label37 = uilabel(app.GridLayout21_3);
            app.Label37.Layout.Row = 3;
            app.Label37.Layout.Column = 1;
            app.Label37.Text = '优化算法';

            app.FunctionToleranceLabel = uilabel(app.GridLayout21_3);
            app.FunctionToleranceLabel.Layout.Row = 3;
            app.FunctionToleranceLabel.Layout.Column = 2;
            app.FunctionToleranceLabel.Text = '函数收敛容差';

            app.FunctionToleranceField = uieditfield(app.GridLayout21_3, 'numeric');
            app.FunctionToleranceField.Limits = [1e-12 1];
            app.FunctionToleranceField.Layout.Row = 4;
            app.FunctionToleranceField.Layout.Column = 2;
            app.FunctionToleranceField.Value = 1e-4;
            app.FunctionToleranceField.Enable = 'on';
            app.FunctionToleranceField.Tooltip = '遗传算法目标函数的收敛容差。';

            app.GenerationField_3 = uieditfield(app.GridLayout21_3, 'numeric');
            app.GenerationField_3.Limits = [1 10000];
            app.GenerationField_3.HorizontalAlignment = 'left';
            app.GenerationField_3.Layout.Row = 2;
            app.GenerationField_3.Layout.Column = 2;
            app.GenerationField_3.Value = 100;

            app.Label36_3 = uilabel(app.GridLayout21_3);
            app.Label36_3.Layout.Row = 1;
            app.Label36_3.Layout.Column = 2;
            app.Label36_3.Text = '最大迭代代数';
            app.GenerationField_3.Tooltip = '遗传算法最多演化的代数。';

            app.PopulationField = uieditfield(app.GridLayout21_3, 'numeric');
            app.PopulationField.Limits = [4 10000];
            app.PopulationField.HorizontalAlignment = 'left';
            app.PopulationField.Layout.Row = 2;
            app.PopulationField.Layout.Column = 1;
            app.PopulationField.Value = 500;

            app.Label35_3 = uilabel(app.GridLayout21_3);
            app.Label35_3.Layout.Row = 1;
            app.Label35_3.Layout.Column = 1;
            app.Label35_3.Text = '种群大小';

            app.ThrusterPanel_2 = uipanel(app.GridLayout7);
            app.ThrusterPanel_2.Title = '安装约束';
            app.ThrusterPanel_2.Layout.Row = 2;
            app.ThrusterPanel_2.Layout.Column = 1;

            app.ThrusterGrid_2 = uigridlayout(app.ThrusterPanel_2);
            app.ThrusterGrid_2.ColumnWidth = {67, 70, '1x', 67, 70, '1x'};
            app.ThrusterGrid_2.RowHeight = {34, 34, 34, 34};

            app.PositionStepLabel=uilabel(app.ThrusterGrid_2);
            app.PositionStepLabel.Layout.Row=4; app.PositionStepLabel.Layout.Column=1;
            app.PositionStepLabel.Text='位置精度';
            app.PositionStepField=uieditfield(app.ThrusterGrid_2,'numeric');
            app.PositionStepField.Layout.Row=4; app.PositionStepField.Layout.Column=2;
            app.PositionStepField.Limits=[eps Inf]; app.PositionStepField.Value=1;
            app.PositionStepField.Tooltip='位置分辨率，单位mm。优化位置为该步长的整数倍；X固定坐标也须匹配。';
            app.PositionStepUnitLabel=uilabel(app.ThrusterGrid_2);
            app.PositionStepUnitLabel.Layout.Row=4; app.PositionStepUnitLabel.Layout.Column=3;
            app.PositionStepUnitLabel.Text='mm';
            app.AngleStepLabel=uilabel(app.ThrusterGrid_2);
            app.AngleStepLabel.Layout.Row=4; app.AngleStepLabel.Layout.Column=4;
            app.AngleStepLabel.Text='方向精度';
            app.AngleStepField=uieditfield(app.ThrusterGrid_2,'numeric');
            app.AngleStepField.Layout.Row=4; app.AngleStepField.Layout.Column=5;
            app.AngleStepField.Limits=[eps 90]; app.AngleStepField.Value=1;
            app.AngleStepField.Tooltip='方向角与俯仰角的分辨率，单位度；步长需整除180度以保持对称映射。';
            app.AngleStepUnitLabel=uilabel(app.ThrusterGrid_2);
            app.AngleStepUnitLabel.Layout.Row=4; app.AngleStepUnitLabel.Layout.Column=6;
            app.AngleStepUnitLabel.Text='deg';

            app.Label24_33 = uilabel(app.ThrusterGrid_2);
            app.Label24_33.Layout.Row = 1;
            app.Label24_33.Layout.Column = 6;
            app.Label24_33.Text = 'mm';

            app.FmaxField_4 = uieditfield(app.ThrusterGrid_2, 'numeric');
            app.FmaxField_4.Limits = [eps Inf];
            app.FmaxField_4.Layout.Row = 1;
            app.FmaxField_4.Layout.Column = 5;
            app.FmaxField_4.Value = 4000;
            app.FmaxField_4.Tooltip='两个安装面之间的完整距离X，安装坐标为±X/2，单位mm。';

            app.Label49_4 = uilabel(app.ThrusterGrid_2);
            app.Label49_4.Layout.Row = 1;
            app.Label49_4.Layout.Column = 4;
            app.Label49_4.Text = '安装间距X';

            app.Label24_25 = uilabel(app.ThrusterGrid_2);
            app.Label24_25.Layout.Row = 3;
            app.Label24_25.Layout.Column = 6;
            app.Label24_25.Text = 'deg';

            app.NumericEditField2_6 = uieditfield(app.ThrusterGrid_2, 'numeric');
            app.NumericEditField2_6.Limits = [0 180];
            app.NumericEditField2_6.Layout.Row = 3;
            app.NumericEditField2_6.Layout.Column = 5;

            app.Label34_6 = uilabel(app.ThrusterGrid_2);
            app.Label34_6.Layout.Row = 3;
            app.Label34_6.Layout.Column = 4;
            app.Label34_6.Text = '最小夹角θ';

            app.Label24_24 = uilabel(app.ThrusterGrid_2);
            app.Label24_24.Layout.Row = 3;
            app.Label24_24.Layout.Column = 3;
            app.Label24_24.Text = 'mm';

            app.NumericEditField2_5 = uieditfield(app.ThrusterGrid_2, 'numeric');
            app.NumericEditField2_5.Limits = [0 Inf];
            app.NumericEditField2_5.Layout.Row = 3;
            app.NumericEditField2_5.Layout.Column = 2;

            app.Label34_5 = uilabel(app.ThrusterGrid_2);
            app.Label34_5.Layout.Row = 3;
            app.Label34_5.Layout.Column = 1;
            app.Label34_5.Text = '最小间距d';

            app.Label24_23 = uilabel(app.ThrusterGrid_2);
            app.Label24_23.Layout.Row = 2;
            app.Label24_23.Layout.Column = 3;
            app.Label24_23.Text = 'mm';

            app.Label24_22 = uilabel(app.ThrusterGrid_2);
            app.Label24_22.Layout.Row = 2;
            app.Label24_22.Layout.Column = 6;
            app.Label24_22.Text = 'mm';

            app.Label24_20 = uilabel(app.ThrusterGrid_2);
            app.Label24_20.Layout.Row = 1;
            app.Label24_20.Layout.Column = 3;
            app.Label24_20.Text = '台';

            app.Label24_19 = uilabel(app.ThrusterGrid_2);
            app.Label24_19.Layout.Row = 1;
            app.Label24_19.Layout.Column = 3;
            app.Label24_19.Text = '';

            app.Label49_2 = uilabel(app.ThrusterGrid_2);
            app.Label49_2.Layout.Row = 1;
            app.Label49_2.Layout.Column = 1;
            app.Label49_2.Text = '总台数Num';

            app.FmaxField_2 = uieditfield(app.ThrusterGrid_2, 'numeric');
            app.FmaxField_2.Limits = [0 Inf];
            app.FmaxField_2.Layout.Row = 1;
            app.FmaxField_2.Layout.Column = 2;
            app.FmaxField_2.Value = 12;

            app.NumericEditField1_2 = uieditfield(app.ThrusterGrid_2, 'numeric');
            app.NumericEditField1_2.Limits = [0 Inf];
            app.NumericEditField1_2.ValueChangedFcn = createCallbackFcn(app, @LayoutBoundaryValueChanged, true);
            app.NumericEditField1_2.Layout.Row = 2;
            app.NumericEditField1_2.Layout.Column = 5;
            app.NumericEditField1_2.Value = 1200;
            app.NumericEditField1_2.Tooltip='Y方向完整边界长度L，坐标范围为±L/2，单位mm。';

            app.Label33_2 = uilabel(app.ThrusterGrid_2);
            app.Label33_2.Layout.Row = 2;
            app.Label33_2.Layout.Column = 4;
            app.Label33_2.Text = '安装边界L';

            app.NumericEditField2_4 = uieditfield(app.ThrusterGrid_2, 'numeric');
            app.NumericEditField2_4.Limits = [0 Inf];
            app.NumericEditField2_4.ValueChangedFcn = createCallbackFcn(app, @LayoutBoundaryValueChanged, true);
            app.NumericEditField2_4.Layout.Row = 2;
            app.NumericEditField2_4.Layout.Column = 2;
            app.NumericEditField2_4.Value = 1200;
            app.NumericEditField2_4.Tooltip='Z方向完整边界长度W，坐标范围为±W/2，单位mm。';

            app.Label34_4 = uilabel(app.ThrusterGrid_2);
            app.Label34_4.Layout.Row = 2;
            app.Label34_4.Layout.Column = 1;
            app.Label34_4.Text = '安装边界W';

            app.Label7 = uilabel(app.GridLayout7);
            app.Label7.FontSize = 22;
            app.Label7.FontWeight = 'bold';
            app.Label7.FontColor = [0.1 0.27 0.42];
            app.Label7.Layout.Row = 1;
            app.Label7.Layout.Column = 1;
            app.Label7.Text = '布局配置优化';

            app.DeleteLayoutButton = uibutton(app.GridLayout7, 'push');
            app.DeleteLayoutButton.ButtonPushedFcn = createCallbackFcn(app, @DeleteLayoutButtonPushed, true);
            app.DeleteLayoutButton.Layout.Row = 4;
            app.DeleteLayoutButton.Layout.Column = 4;
            app.DeleteLayoutButton.Text = '删除布局';

            app.ParameterFileGrid_3 = uigridlayout(app.GridLayout7);
            app.ParameterFileGrid_3.ColumnWidth = {'1x', 146};
            app.ParameterFileGrid_3.RowHeight = {55};
            app.ParameterFileGrid_3.Padding = [0 6 0 0];
            app.ParameterFileGrid_3.Layout.Row = 4;
            app.ParameterFileGrid_3.Layout.Column = 1;

            app.StartOptimizationButton_3 = uibutton(app.ParameterFileGrid_3, 'push');
            app.StartOptimizationButton_3.ButtonPushedFcn = createCallbackFcn(app, @StartOptimizationButtonPushed, true);
            app.StartOptimizationButton_3.Layout.Row = 1;
            app.StartOptimizationButton_3.Layout.Column = 2;
            app.StartOptimizationButton_3.Text = '优化布局';

            app.ParameterTab = uitab(app.TabGroup);
            app.ParameterTab.Title = '输入条件';

            app.GridLayout5 = uigridlayout(app.ParameterTab);
            app.GridLayout5.ColumnWidth = {'1x', '1x', '1x'};
            app.GridLayout5.RowHeight = {55, 'fit', 'fit', 'fit'};
            app.GridLayout5.ColumnSpacing = 16;
            app.GridLayout5.Padding = [24 18 24 18];

            app.ParameterFileGrid_2 = uigridlayout(app.GridLayout5);
            app.ParameterFileGrid_2.ColumnWidth = {'1x', 104, 104};
            app.ParameterFileGrid_2.RowHeight = {55};
            app.ParameterFileGrid_2.Padding = [0 6 0 0];
            app.ParameterFileGrid_2.Layout.Row = 4;
            app.ParameterFileGrid_2.Layout.Column = 3;

            app.Button2_4 = uibutton(app.ParameterFileGrid_2, 'push');
            app.Button2_4.ButtonPushedFcn = createCallbackFcn(app, @LoadParameterButtonPushed, true);
            app.Button2_4.Layout.Row = 1;
            app.Button2_4.Layout.Column = 3;
            app.Button2_4.Text = '加载参数文件';

            app.Button2_2 = uibutton(app.ParameterFileGrid_2, 'push');
            app.Button2_2.ButtonPushedFcn = createCallbackFcn(app, @ResetParameterButtonPushed, true);
            app.Button2_2.Layout.Row = 1;
            app.Button2_2.Layout.Column = 2;
            app.Button2_2.Text = '恢复默认设置';

            app.ThrusterPanel_3 = uipanel(app.GridLayout5);
            app.ThrusterPanel_3.Title = '推力器';
            app.ThrusterPanel_3.Layout.Row = 3;
            app.ThrusterPanel_3.Layout.Column = 2;

            app.ThrusterGrid_3 = uigridlayout(app.ThrusterPanel_3);
            app.ThrusterGrid_3.ColumnWidth = {67, 70, 55};
            app.ThrusterGrid_3.RowHeight = {34, 34};

            app.Label24_28 = uilabel(app.ThrusterGrid_3);
            app.Label24_28.Layout.Row = 2;
            app.Label24_28.Layout.Column = 3;
            app.Label24_28.Text = 's';

            app.Label24_27 = uilabel(app.ThrusterGrid_3);
            app.Label24_27.Layout.Row = 1;
            app.Label24_27.Layout.Column = 3;
            app.Label24_27.Text = 'N';

            app.Label24_26 = uilabel(app.ThrusterGrid_3);
            app.Label24_26.Layout.Row = 1;
            app.Label24_26.Layout.Column = 3;
            app.Label24_26.Text = '';

            app.Label49_3 = uilabel(app.ThrusterGrid_3);
            app.Label49_3.Layout.Row = 1;
            app.Label49_3.Layout.Column = 1;
            app.Label49_3.Text = '标称推力F';

            app.FmaxField_3 = uieditfield(app.ThrusterGrid_3, 'numeric');
            app.FmaxField_3.Limits = [0 Inf];
            app.FmaxField_3.Layout.Row = 1;
            app.FmaxField_3.Layout.Column = 2;
            app.FmaxField_3.Value = 10;

            app.Label50_3 = uilabel(app.ThrusterGrid_3);
            app.Label50_3.Layout.Row = 2;
            app.Label50_3.Layout.Column = 1;
            app.Label50_3.Text = '最小脉宽t';

            app.MinPulseField_3 = uieditfield(app.ThrusterGrid_3, 'numeric');
            app.MinPulseField_3.Limits = [0 Inf];
            app.MinPulseField_3.Layout.Row = 2;
            app.MinPulseField_3.Layout.Column = 2;
            app.MinPulseField_3.Value = 0.02;

            app.Panel8 = uipanel(app.GridLayout5);
            app.Panel8.Title = '任务场景';
            app.Panel8.Layout.Row = [2 3];
            app.Panel8.Layout.Column = 1;

            app.GridLayout19 = uigridlayout(app.Panel8);
            app.GridLayout19.ColumnWidth = {'fit', 70, 55};
            app.GridLayout19.RowHeight = {34, 34, 34, 34, 34, 34};

            app.MinPulseField_4 = uieditfield(app.GridLayout19, 'numeric');
            app.MinPulseField_4.Limits = [0 Inf];
            app.MinPulseField_4.Layout.Row = 6;
            app.MinPulseField_4.Layout.Column = 2;
            app.MinPulseField_4.Value = 0.005;

            app.Label24_32 = uilabel(app.GridLayout19);
            app.Label24_32.Layout.Row = 6;
            app.Label24_32.Layout.Column = 3;
            app.Label24_32.Text = 's';

            app.Label38_5 = uilabel(app.GridLayout19);
            app.Label38_5.Layout.Row = 6;
            app.Label38_5.Layout.Column = 1;
            app.Label38_5.Text = '时间步长dt';

            app.Label24_6 = uilabel(app.GridLayout19);
            app.Label24_6.Layout.Row = 5;
            app.Label24_6.Layout.Column = 3;
            app.Label24_6.Text = 's';

            app.Label24_5 = uilabel(app.GridLayout19);
            app.Label24_5.Layout.Row = 4;
            app.Label24_5.Layout.Column = 3;
            app.Label24_5.Text = 'deg';

            app.Label24_4 = uilabel(app.GridLayout19);
            app.Label24_4.Layout.Row = 3;
            app.Label24_4.Layout.Column = 3;
            app.Label24_4.Text = 'deg';

            app.Label24_3 = uilabel(app.GridLayout19);
            app.Label24_3.Layout.Row = 2;
            app.Label24_3.Layout.Column = 3;
            app.Label24_3.Text = 'm';

            app.Label24_2 = uilabel(app.GridLayout19);
            app.Label24_2.Layout.Row = 1;
            app.Label24_2.Layout.Column = 3;
            app.Label24_2.Text = 'm';

            app.EditField4 = uieditfield(app.GridLayout19, 'text');
            app.EditField4.HorizontalAlignment = 'right';
            app.EditField4.Layout.Row = 4;
            app.EditField4.Layout.Column = 2;
            app.EditField4.Value = '[5,25,35]';

            app.Label27 = uilabel(app.GridLayout19);
            app.Label27.Layout.Row = 4;
            app.Label27.Layout.Column = 1;
            app.Label27.Text = '目标姿态et';

            app.EditField3 = uieditfield(app.GridLayout19, 'text');
            app.EditField3.HorizontalAlignment = 'right';
            app.EditField3.Layout.Row = 3;
            app.EditField3.Layout.Column = 2;
            app.EditField3.Value = '[0,15,55]';

            app.Label26 = uilabel(app.GridLayout19);
            app.Label26.Layout.Row = 3;
            app.Label26.Layout.Column = 1;
            app.Label26.Text = '初始姿态e0';

            app.EditField2 = uieditfield(app.GridLayout19, 'text');
            app.EditField2.HorizontalAlignment = 'right';
            app.EditField2.Layout.Row = 2;
            app.EditField2.Layout.Column = 2;
            app.EditField2.Value = '[5,25,35]';

            app.Label25 = uilabel(app.GridLayout19);
            app.Label25.Layout.Row = 2;
            app.Label25.Layout.Column = 1;
            app.Label25.Text = '目标位置rt';

            app.EditField1 = uieditfield(app.GridLayout19, 'text');
            app.EditField1.HorizontalAlignment = 'right';
            app.EditField1.Layout.Row = 1;
            app.EditField1.Layout.Column = 2;
            app.EditField1.Value = '[0,15,55]';

            app.Label24 = uilabel(app.GridLayout19);
            app.Label24.Layout.Row = 1;
            app.Label24.Layout.Column = 1;
            app.Label24.Text = '初始位置r0';

            app.SimulationTimeField = uieditfield(app.GridLayout19, 'numeric');
            app.SimulationTimeField.Limits = [1 Inf];
            app.SimulationTimeField.Layout.Row = 5;
            app.SimulationTimeField.Layout.Column = 2;
            app.SimulationTimeField.Value = 2000;

            app.Label38 = uilabel(app.GridLayout19);
            app.Label38.Layout.Row = 5;
            app.Label38.Layout.Column = 1;
            app.Label38.Text = '仿真时间Ts';

            app.SpacecraftPanel = uipanel(app.GridLayout5);
            app.SpacecraftPanel.Title = '飞行器';
            app.SpacecraftPanel.Layout.Row = 2;
            app.SpacecraftPanel.Layout.Column = 2;

            app.SpacecraftGrid = uigridlayout(app.SpacecraftPanel);
            app.SpacecraftGrid.ColumnWidth = {67, 70, '1x'};
            app.SpacecraftGrid.RowHeight = {34, 34, 34, 34};

            app.Label24_10 = uilabel(app.SpacecraftGrid);
            app.Label24_10.Layout.Row = 4;
            app.Label24_10.Layout.Column = 3;
            app.Label24_10.Text = 'kg·m^2';

            app.Label24_9 = uilabel(app.SpacecraftGrid);
            app.Label24_9.Layout.Row = 3;
            app.Label24_9.Layout.Column = 3;
            app.Label24_9.Text = 'kg·m^2';

            app.Label24_8 = uilabel(app.SpacecraftGrid);
            app.Label24_8.Layout.Row = 2;
            app.Label24_8.Layout.Column = 3;
            app.Label24_8.Text = 'kg·m^2';

            app.Label24_7 = uilabel(app.SpacecraftGrid);
            app.Label24_7.Layout.Row = 1;
            app.Label24_7.Layout.Column = 3;
            app.Label24_7.Text = 'kg';

            app.Label43 = uilabel(app.SpacecraftGrid);
            app.Label43.Layout.Row = 1;
            app.Label43.Layout.Column = 1;
            app.Label43.Text = '质量m';

            app.MassField = uieditfield(app.SpacecraftGrid, 'numeric');
            app.MassField.Limits = [0 Inf];
            app.MassField.ValueDisplayFormat = '%.0f';
            app.MassField.Layout.Row = 1;
            app.MassField.Layout.Column = 2;
            app.MassField.Value = 3700;

            app.Label44 = uilabel(app.SpacecraftGrid);
            app.Label44.Layout.Row = 2;
            app.Label44.Layout.Column = 1;
            app.Label44.Text = '主惯量Ixx';

            app.JxxField = uieditfield(app.SpacecraftGrid, 'numeric');
            app.JxxField.Limits = [0 Inf];
            app.JxxField.ValueDisplayFormat = '%.0f';
            app.JxxField.Layout.Row = 2;
            app.JxxField.Layout.Column = 2;
            app.JxxField.Value = 10000;

            app.Label45 = uilabel(app.SpacecraftGrid);
            app.Label45.Layout.Row = 3;
            app.Label45.Layout.Column = 1;
            app.Label45.Text = '主惯量Iyy';

            app.JyyField = uieditfield(app.SpacecraftGrid, 'numeric');
            app.JyyField.Limits = [0 Inf];
            app.JyyField.ValueDisplayFormat = '%.0f';
            app.JyyField.Layout.Row = 3;
            app.JyyField.Layout.Column = 2;
            app.JyyField.Value = 6000;

            app.Label46 = uilabel(app.SpacecraftGrid);
            app.Label46.Layout.Row = 4;
            app.Label46.Layout.Column = 1;
            app.Label46.Text = '主惯量Izz';

            app.JzzField = uieditfield(app.SpacecraftGrid, 'numeric');
            app.JzzField.Limits = [0 Inf];
            app.JzzField.ValueDisplayFormat = '%.0f';
            app.JzzField.Layout.Row = 4;
            app.JzzField.Layout.Column = 2;
            app.JzzField.Value = 13000;

            app.ControllerPanel = uipanel(app.GridLayout5);
            app.ControllerPanel.Title = '控制器';
            app.ControllerPanel.Layout.Row = [2 3];
            app.ControllerPanel.Layout.Column = 3;

            app.ControllerGrid = uigridlayout(app.ControllerPanel);
            app.ControllerGrid.ColumnWidth = {67, 70, '1x'};
            app.ControllerGrid.RowHeight = {34, 34, 34, 34, 34, 34, 34};

            app.Label24_11 = uilabel(app.ControllerGrid);
            app.Label24_11.Layout.Row = 1;
            app.Label24_11.Layout.Column = 3;
            app.Label24_11.Text = 's';

            app.Label47 = uilabel(app.ControllerGrid);
            app.Label47.Layout.Row = 1;
            app.Label47.Layout.Column = 1;
            app.Label47.Text = '控制周期T';

            app.ControlPeriodField = uieditfield(app.ControllerGrid, 'numeric');
            app.ControlPeriodField.Limits = [0 Inf];
            app.ControlPeriodField.Layout.Row = 1;
            app.ControlPeriodField.Layout.Column = 2;
            app.ControlPeriodField.Value = 0.4;

            app.Label47_7 = uilabel(app.ControllerGrid);
            app.Label47_7.Layout.Row = 2;
            app.Label47_7.Layout.Column = 1;
            app.Label47_7.Text = '位置参数Kp';

            app.Label47_8 = uilabel(app.ControllerGrid);
            app.Label47_8.Layout.Row = 4;
            app.Label47_8.Layout.Column = 1;
            app.Label47_8.Text = '位置参数Kd';

            app.Label47_9 = uilabel(app.ControllerGrid);
            app.Label47_9.Layout.Row = 5;
            app.Label47_9.Layout.Column = 1;
            app.Label47_9.Text = '姿态参数Kp';

            app.Label47_10 = uilabel(app.ControllerGrid);
            app.Label47_10.Layout.Row = 6;
            app.Label47_10.Layout.Column = 1;
            app.Label47_10.Text = '姿态参数Ki';

            app.Label47_11 = uilabel(app.ControllerGrid);
            app.Label47_11.Layout.Row = 7;
            app.Label47_11.Layout.Column = 1;
            app.Label47_11.Text = '姿态参数Kd';

            app.FmaxField_7 = uieditfield(app.ControllerGrid, 'numeric');
            app.FmaxField_7.Limits = [0 Inf];
            app.FmaxField_7.Layout.Row = 2;
            app.FmaxField_7.Layout.Column = 2;
            app.FmaxField_7.Value = 10;

            app.FmaxField_8 = uieditfield(app.ControllerGrid, 'numeric');
            app.FmaxField_8.Limits = [0 Inf];
            app.FmaxField_8.Layout.Row = 4;
            app.FmaxField_8.Layout.Column = 2;
            app.FmaxField_8.Value = 300;

            app.FmaxField_9 = uieditfield(app.ControllerGrid, 'numeric');
            app.FmaxField_9.Limits = [0 Inf];
            app.FmaxField_9.Layout.Row = 5;
            app.FmaxField_9.Layout.Column = 2;
            app.FmaxField_9.Value = 400;

            app.FmaxField_10 = uieditfield(app.ControllerGrid, 'numeric');
            app.FmaxField_10.Limits = [0 Inf];
            app.FmaxField_10.Layout.Row = 6;
            app.FmaxField_10.Layout.Column = 2;
            app.FmaxField_10.Value = 20;

            app.FmaxField_11 = uieditfield(app.ControllerGrid, 'numeric');
            app.FmaxField_11.Limits = [0 Inf];
            app.FmaxField_11.Layout.Row = 7;
            app.FmaxField_11.Layout.Column = 2;
            app.FmaxField_11.Value = 3200;

            app.FmaxField_12 = uieditfield(app.ControllerGrid, 'numeric');
            app.FmaxField_12.Limits = [0 Inf];
            app.FmaxField_12.Layout.Row = 3;
            app.FmaxField_12.Layout.Column = 2;

            app.Label47_12 = uilabel(app.ControllerGrid);
            app.Label47_12.Layout.Row = 3;
            app.Label47_12.Layout.Column = 1;
            app.Label47_12.Text = '位置参数Ki';

            app.Label4 = uilabel(app.GridLayout5);
            app.Label4.FontSize = 22;
            app.Label4.FontWeight = 'bold';
            app.Label4.FontColor = [0.1 0.27 0.42];
            app.Label4.Layout.Row = 1;
            app.Label4.Layout.Column = 1;
            app.Label4.Text = '输入条件设置';

            app.ThrusterPanel_4 = uipanel(app.GridLayout5);
            app.ThrusterPanel_4.Title = '故障状态';
            app.ThrusterPanel_4.Layout.Row = 4;
            app.ThrusterPanel_4.Layout.Column = 1;

            app.ThrusterGrid_4 = uigridlayout(app.ThrusterPanel_4);
            app.ThrusterGrid_4.ColumnWidth = {67, 70, '1x'};
            app.ThrusterGrid_4.RowHeight = {34, 34, 34};

            app.Label24_39 = uilabel(app.ThrusterGrid_4);
            app.Label24_39.Layout.Row = 2;
            app.Label24_39.Layout.Column = 3;
            app.Label24_39.Text = 's';

            app.Label24_40 = uilabel(app.ThrusterGrid_4);
            app.Label24_40.Layout.Row = 1;
            app.Label24_40.Layout.Column = 3;
            app.Label24_40.Text = '台';

            app.Label49_5 = uilabel(app.ThrusterGrid_4);
            app.Label49_5.Layout.Row = 1;
            app.Label49_5.Layout.Column = 1;
            app.Label49_5.Text = '故障台数';

            app.FmaxField_5 = uieditfield(app.ThrusterGrid_4, 'numeric');
            app.FmaxField_5.Limits = [0 Inf];
            app.FmaxField_5.Layout.Row = 1;
            app.FmaxField_5.Layout.Column = 2;
            app.FmaxField_5.Value = 1;

            app.Label50_4 = uilabel(app.ThrusterGrid_4);
            app.Label50_4.Layout.Row = 2;
            app.Label50_4.Layout.Column = 1;
            app.Label50_4.Text = '故障时间';

            app.MinPulseField_5 = uieditfield(app.ThrusterGrid_4, 'numeric');
            app.MinPulseField_5.Limits = [0 Inf];
            app.MinPulseField_5.Layout.Row = 2;
            app.MinPulseField_5.Layout.Column = 2;
            app.MinPulseField_5.Value = 1000;

            app.Label50_5 = uilabel(app.ThrusterGrid_4);
            app.Label50_5.Layout.Row = 3;
            app.Label50_5.Layout.Column = 1;
            app.Label50_5.Text = '故障编号';

            app.FmaxField_6 = uieditfield(app.ThrusterGrid_4, 'numeric');
            app.FmaxField_6.Limits = [0 Inf];
            app.FmaxField_6.Layout.Row = 3;
            app.FmaxField_6.Layout.Column = 2;
            app.FmaxField_6.Value = 1;

            app.HomeTab = uitab(app.TabGroup);
            app.HomeTab.Title = '项目首页';

            app.GridLayout4 = uigridlayout(app.HomeTab);
            app.GridLayout4.ColumnWidth = {'1x', '1x', '1x'};
            app.GridLayout4.RowHeight = {80, 125, 125, 125};
            app.GridLayout4.ColumnSpacing = 16;
            app.GridLayout4.RowSpacing = 16;
            app.GridLayout4.Padding = [26 20 26 20];

            app.HomeSimulationPanel = uipanel(app.GridLayout4);
            app.HomeSimulationPanel.BackgroundColor = [0.96 0.96 0.96];
            app.HomeSimulationPanel.Layout.Row = 3;
            app.HomeSimulationPanel.Layout.Column = 3;

            app.HomeSimulationGrid = uigridlayout(app.HomeSimulationPanel);
            app.HomeSimulationGrid.ColumnWidth = {'1x'};
            app.HomeSimulationGrid.RowHeight = {38, '1x'};
            app.HomeSimulationGrid.Padding = [16 12 16 12];

            app.HomeSimulationTitle = uilabel(app.HomeSimulationGrid);
            app.HomeSimulationTitle.FontSize = 17;
            app.HomeSimulationTitle.FontWeight = 'bold';
            app.HomeSimulationTitle.FontColor = [0.1 0.27 0.42];
            app.HomeSimulationTitle.Layout.Row = 1;
            app.HomeSimulationTitle.Layout.Column = 1;
            app.HomeSimulationTitle.Text = '闭环仿真';

            app.HomeSimulationDesc = uilabel(app.HomeSimulationGrid);
            app.HomeSimulationDesc.FontSize = 13;
            app.HomeSimulationDesc.FontColor = [0.2 0.27 0.33];
            app.HomeSimulationDesc.Layout.Row = 2;
            app.HomeSimulationDesc.Layout.Column = 1;
            app.HomeSimulationDesc.Text = '位置响应｜姿态响应';

            app.Panel7 = uipanel(app.GridLayout4);
            app.Panel7.BackgroundColor = [0.96 0.96 0.96];
            app.Panel7.Layout.Row = 3;
            app.Panel7.Layout.Column = 2;

            app.GridLayout18 = uigridlayout(app.Panel7);
            app.GridLayout18.ColumnWidth = {'1x'};
            app.GridLayout18.RowHeight = {38, '1x'};
            app.GridLayout18.Padding = [16 12 16 12];

            app.Label23 = uilabel(app.GridLayout18);
            app.Label23.FontSize = 13;
            app.Label23.FontColor = [0.2 0.27 0.33];
            app.Label23.Layout.Row = 2;
            app.Label23.Layout.Column = 1;
            app.Label23.Text = '复用策略｜分配策略';

            app.Label22 = uilabel(app.GridLayout18);
            app.Label22.FontSize = 17;
            app.Label22.FontWeight = 'bold';
            app.Label22.FontColor = [0.1 0.27 0.42];
            app.Label22.Layout.Row = 1;
            app.Label22.Layout.Column = 1;
            app.Label22.Text = '调用策略';

            app.Panel6 = uipanel(app.GridLayout4);
            app.Panel6.BackgroundColor = [0.96 0.96 0.96];
            app.Panel6.Layout.Row = 3;
            app.Panel6.Layout.Column = 1;

            app.GridLayout17 = uigridlayout(app.Panel6);
            app.GridLayout17.ColumnWidth = {'1x'};
            app.GridLayout17.RowHeight = {38, '1x'};
            app.GridLayout17.Padding = [16 12 16 12];

            app.Label21 = uilabel(app.GridLayout17);
            app.Label21.WordWrap = 'on';
            app.Label21.FontSize = 13;
            app.Label21.FontColor = [0.2 0.27 0.33];
            app.Label21.Layout.Row = 2;
            app.Label21.Layout.Column = 1;
            app.Label21.Text = '控制能力｜可诊断性';

            app.Label20 = uilabel(app.GridLayout17);
            app.Label20.FontSize = 17;
            app.Label20.FontWeight = 'bold';
            app.Label20.FontColor = [0.1 0.27 0.42];
            app.Label20.Layout.Row = 1;
            app.Label20.Layout.Column = 1;
            app.Label20.Text = '可重构评价';

            app.Panel5 = uipanel(app.GridLayout4);
            app.Panel5.BackgroundColor = [0.96 0.96 0.96];
            app.Panel5.Layout.Row = 2;
            app.Panel5.Layout.Column = 3;

            app.GridLayout16 = uigridlayout(app.Panel5);
            app.GridLayout16.ColumnWidth = {'1x'};
            app.GridLayout16.RowHeight = {38, '1x'};
            app.GridLayout16.Padding = [16 12 16 12];

            app.Label19 = uilabel(app.GridLayout16);
            app.Label19.FontSize = 13;
            app.Label19.FontColor = [0.2 0.27 0.33];
            app.Label19.Layout.Row = 2;
            app.Label19.Layout.Column = 1;
            app.Label19.Text = '标况｜单台故障｜多台故障';

            app.Label18 = uilabel(app.GridLayout16);
            app.Label18.FontSize = 17;
            app.Label18.FontWeight = 'bold';
            app.Label18.FontColor = [0.1 0.27 0.42];
            app.Label18.Layout.Row = 1;
            app.Label18.Layout.Column = 1;
            app.Label18.Text = '可重构判断';

            app.Panel3 = uipanel(app.GridLayout4);
            app.Panel3.BackgroundColor = [0.96 0.96 0.96];
            app.Panel3.Layout.Row = 2;
            app.Panel3.Layout.Column = 2;

            app.GridLayout14 = uigridlayout(app.Panel3);
            app.GridLayout14.ColumnWidth = {'1x'};
            app.GridLayout14.RowHeight = {38, '1x'};
            app.GridLayout14.Padding = [16 12 16 12];

            app.Label15 = uilabel(app.GridLayout14);
            app.Label15.FontSize = 13;
            app.Label15.FontColor = [0.2 0.27 0.33];
            app.Label15.Layout.Row = 2;
            app.Label15.Layout.Column = 1;
            app.Label15.Text = '安装约束｜优化算法｜布局显示';

            app.Label14 = uilabel(app.GridLayout14);
            app.Label14.FontSize = 17;
            app.Label14.FontWeight = 'bold';
            app.Label14.FontColor = [0.1 0.27 0.42];
            app.Label14.Layout.Row = 1;
            app.Label14.Layout.Column = 1;
            app.Label14.Text = '配置优化';

            app.Panel2 = uipanel(app.GridLayout4);
            app.Panel2.BackgroundColor = [0.96 0.96 0.96];
            app.Panel2.Layout.Row = 2;
            app.Panel2.Layout.Column = 1;

            app.GridLayout13 = uigridlayout(app.Panel2);
            app.GridLayout13.ColumnWidth = {'1x'};
            app.GridLayout13.RowHeight = {38, '1x'};
            app.GridLayout13.Padding = [16 12 16 12];

            app.Label13 = uilabel(app.GridLayout13);
            app.Label13.FontSize = 13;
            app.Label13.FontColor = [0.2 0.27 0.33];
            app.Label13.Layout.Row = 2;
            app.Label13.Layout.Column = 1;
            app.Label13.Text = '任务场景｜参数设置';

            app.Label12 = uilabel(app.GridLayout13);
            app.Label12.FontSize = 17;
            app.Label12.FontWeight = 'bold';
            app.Label12.FontColor = [0.1 0.27 0.42];
            app.Label12.Layout.Row = 1;
            app.Label12.Layout.Column = 1;
            app.Label12.Text = '输入条件';

            app.Label3 = uilabel(app.GridLayout4);
            app.Label3.HorizontalAlignment = 'center';
            app.Label3.FontSize = 24;
            app.Label3.FontWeight = 'bold';
            app.Label3.FontColor = [0.1 0.27 0.42];
            app.Label3.Layout.Row = 1;
            app.Label3.Layout.Column = [1 3];
            app.Label3.Text = {'机动飞行器姿轨耦合复用推力器'; '故障下的可重构性设计'};

            app.NavigationPanel = uipanel(app.BodyGrid);
            app.NavigationPanel.Title = '功能导航';
            app.NavigationPanel.BackgroundColor = [0.93 0.95 0.97];
            app.NavigationPanel.Layout.Row = 1;
            app.NavigationPanel.Layout.Column = 1;

            app.GridLayout3 = uigridlayout(app.NavigationPanel);
            app.GridLayout3.ColumnWidth = {'1x'};
            app.GridLayout3.RowHeight = {'1x', 55};
            app.GridLayout3.Padding = [8 12 8 8];

            app.Button1 = uibutton(app.GridLayout3, 'push');
            app.Button1.ButtonPushedFcn = createCallbackFcn(app, @HelpButtonPushed, true);
            app.Button1.Layout.Row = 2;
            app.Button1.Layout.Column = 1;
            app.Button1.Text = '使用说明';

            app.NavigationList = uilistbox(app.GridLayout3);
            app.NavigationList.Items = {'项目首页', '输入条件', '配置优化', '可重构判断', '可重构评价', '调用策略', '闭环仿真'};
            app.NavigationList.ValueChangedFcn = createCallbackFcn(app, @NavigationListValueChanged, true);
            app.NavigationList.FontSize = 15;
            app.NavigationList.Layout.Row = 1;
            app.NavigationList.Layout.Column = 1;
            app.NavigationList.Value = '项目首页';

            app.HeaderPanel = uipanel(app.RootGrid);
            app.HeaderPanel.BorderType = 'none';
            app.HeaderPanel.Layout.Row = 1;
            app.HeaderPanel.Layout.Column = 1;

            app.GridLayout1 = uigridlayout(app.HeaderPanel);
            app.GridLayout1.ColumnWidth = {'1x', 104, 104, 104, 15};
            app.GridLayout1.RowHeight = {55};
            app.GridLayout1.Padding = [20 10 12 10];
            app.GridLayout1.BackgroundColor = [0.075 0.2 0.32];

            app.ImportButton = uibutton(app.GridLayout1, 'push');
            app.ImportButton.ButtonPushedFcn = createCallbackFcn(app, @ImportButtonPushed, true);
            app.ImportButton.Layout.Row = 1;
            app.ImportButton.Layout.Column = 4;
            app.ImportButton.Text = '导出布局';

            app.OpenButton = uibutton(app.GridLayout1, 'push');
            app.OpenButton.ButtonPushedFcn = createCallbackFcn(app, @OpenButtonPushed, true);
            app.OpenButton.Layout.Row = 1;
            app.OpenButton.Layout.Column = 3;
            app.OpenButton.Text = '导出参数';

            app.Label1 = uilabel(app.GridLayout1);
            app.Label1.FontSize = 22;
            app.Label1.FontWeight = 'bold';
            app.Label1.FontColor = [1 1 1];
            app.Label1.Layout.Row = 1;
            app.Label1.Layout.Column = 1;
            app.Label1.Text = 'RC-Designer  可重构性设计软件';

            app.UIFigure.Visible = 'on';
        end
    end

    methods (Access = public)

        function app = RCDesignerPrototype
            % 创建软件界面实例。

            createComponents(app)

            registerApp(app, app.UIFigure)

            runStartupFcn(app, @startupFcn)

            if nargout == 0
                clear app
            end
        end

        function delete(app)
            % 关闭界面并释放资源。

            delete(app.UIFigure)
        end
    end
end
