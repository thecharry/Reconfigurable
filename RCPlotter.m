classdef RCPlotter
    % RC-Designer图形界面及各模块交互。

    methods (Static)

        function evaluation = reconfigStatus(evaluation)
            % 生成可重构状态说明。

            structural=[];
            if isfield(evaluation,'ContinuousJudgment')
                structural=evaluation.ContinuousJudgment;
            elseif isfield(evaluation,'JudgmentModel') && any(strcmp(evaluation.JudgmentModel,{'continuous_origin_interior','hardware_force_torque_hull'}))
                structural=evaluation;
            end
            if ~isempty(structural)
                evaluation.IsReconfig=reshape([structural.Invocation.origin_interior],[],1);
                evaluation.Status=repmat("不可重构：理论力或力矩包络原点裕度为零",numel(structural.FaultSets),1);
                evaluation.Status(evaluation.IsReconfig)="可重构：理论力和力矩包络原点裕度均为正";

                if isfield(evaluation,'Score') && isfield(evaluation,'Invocation') && isfield(evaluation.Invocation,'reference_commands_callable')
                    evaluation.Score(~[evaluation.Invocation.reference_commands_callable])=NaN;
                end
                return;
            end
            count=numel(evaluation.FaultSets);
            evaluation.IsReconfig=false(count,1);
            evaluation.Status=repmat("策略12向未证实",count,1);
            if ~isfield(evaluation,'Invocation'), return; end
            for row=1:count
                v=evaluation.Invocation(row);
                evaluation.IsReconfig(row)=v.policy_reconfigurable;
                if v.policy_reconfigurable && v.reference_commands_callable
                    evaluation.Status(row)="12向及参考指令通过";
                elseif v.policy_reconfigurable
                    evaluation.Status(row)="12向可用；参考指令未全通过";
                elseif isfield(evaluation,'Hardware') && ~evaluation.Hardware(row).reconfigurable
                    evaluation.Status(row)="硬件纯轴能力不足";
                end
                if isfield(evaluation,'Score') && ~v.reference_commands_callable
                    evaluation.Score(row)=NaN;
                end
            end
        end

        function plotLayout3D(ax, B, r, options)
            % 绘制三维推力器布局。

            if nargin < 4 || isempty(options)
                options = struct();
            end
            RCPlotter.validateLayoutInputs(ax, B, r);

            thrusterCount = size(r, 2);

            faulty = 0;
            healthy = setdiff(1:thrusterCount, faulty);
            directions = B(1:3, :);

            cla(ax, 'reset');
            hold(ax, 'on');
            grid(ax, 'on');
            box(ax, 'on');

            bodyHalfSize = RCPlotter.getOption(options, ...
                'BodyHalfSize', [2, 0.6, 0.6]);
            RCPlotter.plotBodyCuboid3D(ax, bodyHalfSize, options);

            RCPlotter.plotThrusterGroup3D(ax, r, directions, healthy, ...
                [0.20, 0.70, 1.00], [0.85, 0.15, 0.15], '-');

            if RCPlotter.getOption(options, 'ShowLabels', true)
                for index = 1:thrusterCount
                    labelColor = [0.1, 0.1, 0.1];
                    if ismember(index, faulty)
                        labelColor = [0.55, 0.10, 0.10];
                    end
                    text(ax, r(1, index), r(2, index), r(3, index), ...
                        sprintf(' %d', index), 'FontSize', RCPlotter.getOption(options,'ThrusterLabelFontSize',9), ...
                        'FontWeight', 'bold', 'Color', labelColor);
                end
            end

            if RCPlotter.getOption(options,'ShowBodyAxes',false)
                axisLength=.65*min(bodyHalfSize(bodyHalfSize>0));
                colors=eye(3);names={'x_b','y_b','z_b'};
                for bodyAxis=1:3
                    vector=zeros(1,3);vector(bodyAxis)=axisLength;
                    quiver3(ax,0,0,0,vector(1),vector(2),vector(3),0, ...
                        'Color',colors(bodyAxis,:),'LineWidth',2,'MaxHeadSize',.4, ...
                        'HandleVisibility','off','Tag',['BodyAxis',num2str(bodyAxis)]);
                    text(ax,1.18*vector(1),1.18*vector(2),1.18*vector(3),names{bodyAxis}, ...
                        'Color',colors(bodyAxis,:),'FontSize',12,'FontWeight','bold', ...
                        'HandleVisibility','off');
                end
                plot3(ax,0,0,0,'k.','MarkerSize',12,'HandleVisibility','off');
            end

            xlabel(ax, RCPlotter.getOption(options, 'XLabel', 'X / m'));
            ylabel(ax, RCPlotter.getOption(options, 'YLabel', 'Y / m'));
            zlabel(ax, RCPlotter.getOption(options, 'ZLabel', 'Z / m'));
            title(ax,'');
            axis(ax, 'equal');
            viewAngles = RCPlotter.getOption(options, 'View', [35, 25]);
            view(ax, viewAngles(1), viewAngles(2));
            hold(ax, 'off');
        end




        function plotResponseComponents(ax, logData, labels, dataType, options)
            % 绘制状态响应分量。

            if nargin < 5 || isempty(options)
                options = struct();
            end
            logs = RCPlotter.normalizeLogs(logData);
            labels = RCPlotter.normalizeLabels(labels, numel(logs));
            RCPlotter.validateAxes(ax);

            cla(ax, 'reset');
            view(ax, 2);
            hold(ax, 'on');
            grid(ax, 'on');
            componentColors = lines(3);
            lineStyles = {'-', '--', ':', '-.'};
            lineWidths = [1.2, 1.3, 1.7, 1.3];
            if any(strcmpi(dataType,{'att','attitude'}))
                componentNames = {'phi', 'theta', 'psi'};
                defaultTitle = '姿态响应';
                defaultUnit = 'deg';
            else
                componentNames = {'x', 'y', 'z'};
                defaultTitle = '位置响应';
                defaultUnit = 'm';
            end

            handles = gobjects(1, numel(logs) * 3);
            legendText = cell(1, numel(handles));
            handleIndex = 0;
            for layoutIndex = 1:numel(logs)
                RCPlotter.validateSimulationLog(logs{layoutIndex});
                data = RCPlotter.responseData(logs{layoutIndex}, dataType);
                if any(strcmpi(dataType,{'att','attitude'})),data=rad2deg(data);end
                for componentIndex = 1:3
                    handleIndex = handleIndex + 1;
                    handles(handleIndex) = plot(ax, logs{layoutIndex}.Time, ...
                        data(componentIndex, :), ...
                        lineStyles{min(layoutIndex, numel(lineStyles))}, ...
                        'Color', componentColors(componentIndex, :), ...
                        'LineWidth', lineWidths(min(layoutIndex, numel(lineWidths))));
                    if isempty(labels{layoutIndex})
                        legendText{handleIndex} = componentNames{componentIndex};
                    else
                        legendText{handleIndex} = ...
                            [labels{layoutIndex}, '-', componentNames{componentIndex}];
                    end
                end
            end
            RCPlotter.drawFaultLine(ax, logs, options);
            title(ax,'');
            xlabel(ax, '时间 / s');
            ylabel(ax, RCPlotter.getOption(options, 'YLabel', defaultUnit));
            if RCPlotter.getOption(options, 'ShowLegend', true)
                legend(ax, handles, legendText, 'Location', 'best');
            end
            hold(ax, 'off');
        end

        function plotErrorNorm(ax, logData, labels, dataType, options)
            % 绘制状态误差范数。

            if nargin < 5 || isempty(options)
                options = struct();
            end
            logs = RCPlotter.normalizeLogs(logData);
            labels = RCPlotter.normalizeLabels(labels, numel(logs));
            RCPlotter.validateAxes(ax);

            cla(ax, 'reset');
            view(ax, 2);
            hold(ax, 'on');
            grid(ax, 'on');
            componentColors = lines(3);
            lineStyles = {'-', '--', ':', '-.'};
            lineWidths = [1.2, 1.3, 1.7, 1.3];
            if strcmpi(dataType, 'att') || strcmpi(dataType, 'attitude')
                componentNames = {'phi', 'theta', 'psi'};
                defaultTitle = '姿态三轴误差范数';
                defaultYLabel = '|e_{phi}|, |e_{theta}|, |e_{psi}| / deg';
            else
                componentNames = {'x', 'y', 'z'};
                defaultTitle = '位置三轴误差范数';
                defaultYLabel = '|e_x|, |e_y|, |e_z| / m';
            end
            handles = gobjects(1, numel(logs) * 3);
            legendText = cell(1, numel(handles));
            handleIndex = 0;
            for layoutIndex = 1:numel(logs)
                errorData = RCPlotter.errorData(logs{layoutIndex}, dataType);
                if any(strcmpi(dataType,{'att','attitude'})),errorData=rad2deg(errorData);end
                for componentIndex = 1:3
                    handleIndex = handleIndex + 1;
                    handles(handleIndex) = plot(ax, logs{layoutIndex}.Time, ...
                        abs(errorData(componentIndex, :)), ...
                        lineStyles{min(layoutIndex, numel(lineStyles))}, ...
                        'Color', componentColors(componentIndex, :), ...
                        'LineWidth', lineWidths(min(layoutIndex, numel(lineWidths))));
                    if isempty(labels{layoutIndex})
                        legendText{handleIndex} = componentNames{componentIndex};
                    else
                        legendText{handleIndex} = ...
                            [labels{layoutIndex}, '-', componentNames{componentIndex}];
                    end
                end
            end
            RCPlotter.drawFaultLine(ax, logs, options);
            title(ax,'');
            xlabel(ax, '时间 / s');
            ylabel(ax, RCPlotter.getOption(options, 'YLabel', defaultYLabel));
            if RCPlotter.getOption(options, 'ShowLegend', true)
                legend(ax, handles, legendText, 'Location', 'best');
            end
            hold(ax, 'off');
        end


        function plotThrusterPulseWidths(axesList, logData, options)
            % 绘制推力器实际脉宽。

            if nargin < 3 || isempty(options)
                options = struct();
            end
            if ~isstruct(logData) || ...
                    ~isfield(logData, 'Pulse_Widths') || isempty(logData.Pulse_Widths)
                error('RCPlotter:InvalidPulseLog', ...
                    '闭环仿真结果中缺少 Pulse_Widths 数据。');
            end
            thrusterCount = size(logData.Pulse_Widths, 1);
            if numel(axesList) < thrusterCount
                error('RCPlotter:InsufficientPulseAxes', ...
                    '脉宽图需要%d个坐标轴，当前只有%d个。', ...
                    thrusterCount, numel(axesList));
            end

            useControlHistory = RCPlotter.getOption( ...
                options, 'UseControlHistory', true);
            hasControlHistory = useControlHistory && ...
                isfield(logData, 'Control_Time') && ...
                isfield(logData, 'Pulse_History') && ...
                ~isempty(logData.Control_Time) && ...
                size(logData.Pulse_History, 1) == thrusterCount;
            if hasControlHistory
                sampleCount = min(numel(logData.Control_Time), ...
                    size(logData.Pulse_History, 2));
                time = logData.Control_Time(1:sampleCount);
                pulse = logData.Pulse_History(:, 1:sampleCount);
            else
                sampleCount = min(numel(logData.Time), ...
                    size(logData.Pulse_Widths, 2));
                time = logData.Time(1:sampleCount);
                pulse = logData.Pulse_Widths(:, 1:sampleCount);
            end

            lineColor = RCPlotter.getOption(options, ...
                'LineColor', [0.12, 0.45, 0.78]);
            layoutName = char(string(RCPlotter.getOption( ...
                options, 'LayoutName', '')));
            for thrusterIndex = 1:thrusterCount
                ax = axesList(thrusterIndex);
                RCPlotter.validateAxes(ax);
                cla(ax, 'reset');
                view(ax, 2);
                hold(ax, 'on');
                grid(ax, 'on');
                box(ax, 'on');
                stairs(ax, time, pulse(thrusterIndex, :), ...
                    'Color', lineColor, 'LineWidth', 1.05);
                RCPlotter.drawFaultLine(ax, {logData}, options);
                if isempty(layoutName)
                    title(ax,'');
                else
                    title(ax,'');
                end
                xlabel(ax, '时间 / s');
                ylabel(ax, '脉宽 / s');
                pulseMaximum = max(pulse(thrusterIndex, :), [], 'omitnan');
                if isempty(pulseMaximum) || ~isfinite(pulseMaximum) || ...
                        pulseMaximum <= 0
                    pulseMaximum = 1;
                end
                ylim(ax, [0, 1.12 * pulseMaximum]);
                hold(ax, 'off');
            end
        end


        function [startTime, startIndex] = ...
                selectFullPeriodScheduleStart(logData)
            % 选择完整控制周期的调度起点。

            startTime = 0;
            startIndex = 1;
            required = {'Control_Time', 'Pulse_History'};
            if ~isstruct(logData) || ~all(cellfun( ...
                    @(name)isfield(logData, name), required)) || ...
                    isempty(logData.Control_Time) || ...
                    isempty(logData.Pulse_History)
                return;
            end

            controlTime = double(logData.Control_Time(:)');
            pulseHistory = double(logData.Pulse_History);
            controlCount = min(numel(controlTime), size(pulseHistory, 2));
            if isfield(logData, 'Pulse_Schedule_History')
                controlCount = min(controlCount, ...
                    numel(logData.Pulse_Schedule_History));
            end
            if controlCount < 1 || size(pulseHistory, 1) < 1
                return;
            end
            controlTime = controlTime(1:controlCount);
            pulseHistory = pulseHistory(:, 1:controlCount);
            pulseHistory(~isfinite(pulseHistory)) = 0;
            controlPeriod = RCPlotter.getStructField(logData, ...
                'Control_Period', []);
            if ~isscalar(controlPeriod) || ~isfinite(controlPeriod) || ...
                    controlPeriod <= 0
                return;
            end
            fullPulseTolerance = 1e-9 * max(1, controlPeriod);
            fullPulseCount = sum(abs(pulseHistory - controlPeriod) ...
                <= fullPulseTolerance, 1);
            [maximumCount, startIndex] = max(fullPulseCount);
            if maximumCount == 0
                startIndex = 1;
            end
            startTime = controlTime(startIndex);
        end

        function plotBodyWrenchHistory(axesList, logData, label, options)
            % 绘制本体系合成力与力矩历程。

            if nargin < 4 || isempty(options)
                options = struct();
            end
            if numel(axesList) < 6
                error('RCPlotter:InsufficientWrenchAxes', ...
                    '六维推力器输出图需要6个坐标轴。');
            end
            wrench = RCPlotter.loggedWrench(logData);
            sampleCount = min(numel(logData.Control_Time), ...
                size(wrench, 2));
            componentNames = {'F_x', 'F_y', 'F_z', 'M_x', 'M_y', 'M_z'};
            componentUnits = {'N', 'N', 'N', 'N·m', 'N·m', 'N·m'};
            lineColor = RCPlotter.getOption( ...
                options, 'LineColor', [0.10, 0.42, 0.76]);
            label = char(string(label));
            if RCPlotter.getOption(options, 'HideCasePrefix', false)
                label = '';
            end

            for componentIndex = 1:6
                ax = axesList(componentIndex);
                RCPlotter.validateAxes(ax);
                cla(ax, 'reset');
                ax.Visible = 'on';
                view(ax, 2);
                hold(ax, 'on');
                grid(ax, 'on');
                box(ax, 'on');
                stairs(ax, logData.Control_Time(1:sampleCount), ...
                    wrench(componentIndex, 1:sampleCount), ...
                    'Color', lineColor, 'LineWidth', 1.15);
                RCPlotter.drawFaultLine(ax, {logData}, options);
                title(ax,'');
                xlabel(ax, '时间 / s');
                ylabel(ax, sprintf('%s / %s', ...
                    componentNames{componentIndex}, ...
                    componentUnits{componentIndex}));
                hold(ax, 'off');
            end
        end

        function plotTrajectoryViews(axesList, logData, label, options)
            % 绘制轨迹及姿态视图。

            if nargin < 4 || isempty(options)
                options = struct();
            end
            if numel(axesList) < 4
                error('RCPlotter:InsufficientTrajectoryAxes', ...
                    '轨迹姿态页需要4个坐标轴。');
            end
            RCPlotter.validateSimulationLog(logData);
            [actual, reference, sampleCount] = ...
                RCPlotter.trajectorySeries(logData);
            bodyHalfSize = RCPlotter.scaledTrajectoryBodyHalfSize( ...
                actual, reference, options);
            snapshotCount = max(2, round(RCPlotter.getOption( ...
                options, 'SnapshotCount', 9)));
            snapshotIndices = RCPlotter.trajectorySnapshotIndices( ...
                actual, snapshotCount);
            label = char(string(label));
            if RCPlotter.getOption(options, 'HideCasePrefix', false)
                label = '';
            end

            RCPlotter.drawTrajectory3D(axesList(1), logData, ...
                actual, reference, sampleCount, snapshotIndices, ...
                bodyHalfSize, label);
            viewDefinitions = struct( ...
                'name', {'XY', 'XZ', 'YZ'}, ...
                'indices', {[1, 2], [3, 1], [2, 3]}, ...
                'xlabel', {'X / m', 'Z / m', 'Y / m'}, ...
                'ylabel', {'Y / m', 'X / m', 'Z / m'});
            for viewIndex = 1:numel(viewDefinitions)
                RCPlotter.drawTrajectoryProjection(axesList(viewIndex + 1), ...
                    logData, actual, reference, sampleCount, ...
                    snapshotIndices, bodyHalfSize, label, ...
                    viewDefinitions(viewIndex));
            end
        end

        function plotDirectionAngleMatrix(ax, B, faultyIndices, options)
            % 绘制推力器特征向量夹角矩阵。

            if nargin < 3 || isempty(faultyIndices)
                faultyIndices = [];
            end
            if nargin < 4 || isempty(options)
                options = struct();
            end
            RCPlotter.validateAxes(ax);
            healthy = setdiff(1:size(B, 2), ...
                RCPlotter.validIndices(faultyIndices, size(B, 2)));
            referenceLength = RCPlotter.getOption(options, 'ReferenceLength', 2);
            matrix = B(:, healthy)./[ones(3,1);referenceLength*ones(3,1)];
            matrix = matrix ./ max(vecnorm(matrix, 2, 1), 1e-12);
            cosine = min(max(matrix' * matrix, -1), 1);
            angleMatrix = acosd(cosine);

            cla(ax, 'reset');
            view(ax, 2);
            imagesc(ax, angleMatrix, [0, 180]);
            axis(ax, 'image');
            colormap(ax, jet);
            colorbar(ax);
            xticks(ax, 1:numel(healthy));
            yticks(ax, 1:numel(healthy));
            xticklabels(ax, string(healthy));
            yticklabels(ax, string(healthy));
            xlabel(ax, '推力器编号');
            ylabel(ax, '推力器编号');
            title(ax,'');
        end

        function plotMetricBars(ax, comparison, metricIndex, options)
            % 绘制评价指标柱状图。

            if nargin < 4 || isempty(options)
                options = struct();
            end
            RCPlotter.validateAxes(ax);
            metricNames = {'控制能力 J_c', '可诊断性 J_o', ...
                '参考指令跟踪 J_t', '完成同任务的耗量 J_f'};
            if metricIndex < 1 || metricIndex > numel(metricNames)
                error('RCPlotter:InvalidMetric', '评价指标索引必须为1至4。');
            end
            cla(ax, 'reset');
            view(ax, 2);
            values = comparison.MetricValues(:, :, metricIndex);
            colors = [0.42, 0.72, 0.46; 0.92, 0.43, 0.39; ...
                0.36, 0.58, 0.86; 0.65, 0.48, 0.78];
            singleCase = size(values, 1) == 1;
            if singleCase
                handles = bar(ax, 1:numel(values), values, ...
                    'FaceColor', 'flat', 'EdgeColor', [0.35, 0.35, 0.35]);
                colorIndices = mod(0:numel(values) - 1, size(colors, 1)) + 1;
                handles.CData = colors(colorIndices, :);
                xticks(ax, 1:numel(comparison.LayoutNames));
                xticklabels(ax, comparison.LayoutNames);
            else
                handles = bar(ax, values, 'grouped');
                for index = 1:min(numel(handles), size(colors, 1))
                    handles(index).FaceColor = colors(index, :);
                    handles(index).EdgeColor = [0.35, 0.35, 0.35];
                end
                xticks(ax, 1:numel(comparison.FaultLabels));
                xticklabels(ax, comparison.FaultLabels);
                legend(ax, handles, comparison.LayoutNames, 'Location', 'best');
            end
            grid(ax, 'on');
            ylim(ax, [0, 1.05]);
            xtickangle(ax, 45);
            ylabel(ax, '归一化值');
            title(ax,'');
        end

        function plotControlEnvelopeComparison(forceAxes,torqueAxes,params,layoutSet,faultyIndices)
            % 绘制控制能力包络对比。
            if nargin<5, faultyIndices=[]; end
            if isempty(layoutSet), error('RCPlotter:EmptyLayoutSet','At least one layout is required.'); end
            colors=lines(numel(layoutSet)); axesList=[forceAxes,torqueAxes];
            for ax=axesList, cla(ax,'reset'); hold(ax,'on'); end
            for k=1:numel(layoutSet)
                theory=Reconfig_eval('switch_envelope',params,layoutSet(k).B,faultyIndices,true);
                for kind=1:2
                    rows=(1:3)+3*(kind-1);
                    h=RCPlotter.drawContinuousPieces(axesList(kind),{unique(theory.Points(:,rows),'rows')}, ...
                        colors(k,:),[char(string(layoutSet(k).name)),'控制能力']);
                    h.Tag='TheorySwitchEnvelope';
                    h.UserData=struct('Convex',true,'CombinationCount',theory.CombinationCount,'Model',theory.Model);
                    setappdata(h,'SwitchEnvelopeCapability',theory);
                end
            end
            for kind=1:2
                ax=axesList(kind); plot3(ax,0,0,0,'ko','MarkerFaceColor','k','HandleVisibility','off');
                if kind==1, labels={'F_x / N','F_y / N','F_z / N'}; name='力';
                else, labels={'M_x / (N·m)','M_y / (N·m)','M_z / (N·m)'}; name='力矩'; end
                xlabel(ax,labels{1}); ylabel(ax,labels{2}); zlabel(ax,labels{3});
                title(ax,'');
                subtitle(ax,'');
                legend(ax,'show','Location','best'); axis(ax,'equal'); view(ax,3); hold(ax,'off');
            end
        end




        function comparison=hardwareMetricComparisonData(params,layoutSet,faultCases)
            % 生成硬件评价指标对比数据。

            count=numel(faultCases); layoutCount=numel(layoutSet);
            evaluations=cell(layoutCount,1); values=zeros(count,layoutCount,2);
            raw=zeros(count,layoutCount,3); labels=cell(1,count);
            for k=1:layoutCount
                jc=zeros(count,2); jo=zeros(count,1);
                for f=1:count
                    c=Reconfig_eval('hardware_metrics',params,layoutSet(k).B,faultCases{f});
                    jc(f,:)=[c.ForceMargin,c.TorqueMargin]; jo(f)=c.Jo;
                    labels{f}=RCPlotter.faultLabel(faultCases{f});
                end
                raw(:,k,1:2)=reshape(jc,count,1,2); raw(:,k,3)=jo;
                evaluations{k}=struct('FaultSets',{faultCases},'Jc',jc,'Jo',jo);
            end
            forceRef=max(raw(:,:,1),[],'all'); torqueRef=max(raw(:,:,2),[],'all');
            angleRef=max(raw(:,:,3),[],'all');
            values(:,:,1)=min(raw(:,:,1)/max(forceRef,eps),raw(:,:,2)/max(torqueRef,eps));
            values(:,:,2)=raw(:,:,3)/max(angleRef,eps);
            for k=1:layoutCount, evaluations{k}.MetricRaw=reshape(values(:,k,:),count,2); end
            comparison=struct('MetricValues',values,'FaultLabels',{labels}, ...
                'LayoutNames',{arrayfun(@(x)char(string(x.name)),layoutSet,'UniformOutput',false)}, ...
                'Evaluations',{evaluations});
        end



        function result = allocationComparisonData(params, layoutSet, faultyThrusters)
            % 生成推力器分配对比数据。

            if isempty(layoutSet) || numel(layoutSet) > 2 || ...
                    ~isstruct(layoutSet) || ~isfield(layoutSet, 'B') || ...
                    any(arrayfun(@(layout)isempty(layout.B), layoutSet))
                error('RCPlotter:InvalidAllocationLayout', ...
                    '调用策略比较需要原布局及最多一个其他有效布局方案。');
            end
            axisNames = {'X', 'Y', 'Z'};
            rows = cell(12, 1 + 4 * numel(layoutSet));
            faultRows = false(12, 1);
            faultCells = false(size(rows));
            columnNames = {'控制类型'};
            for layoutIndex = 1:numel(layoutSet)
                if layoutIndex == 1
                    layoutName = '原布局';
                else
                    layoutName = char(string(layoutSet(layoutIndex).name));
                    layoutName = regexprep(strtrim(layoutName), '(布局){2,}', '布局');
                    if ~contains(layoutName, '布局')
                        layoutName = sprintf('%s布局', layoutName);
                    end
                end
                columnNames = [columnNames, ...
                    {['标况下调用（', layoutName, '）'], ...
                     ['故障下调用（', layoutName, '）'], ...
                     ['调用状态（', layoutName, '）'],['复用状态（', layoutName, '）']}];
            end
            nominalUse=cell(1,numel(layoutSet)); faultUse=nominalUse;
            for li=1:numel(layoutSet)
                nominalUse{li}=false(size(layoutSet(li).B,2),6); faultUse{li}=nominalUse{li};
            end
            rowIndex = 0;
            for isOrbit = [true, false]
                if isOrbit
                    controlType = '轨道控制';
                else
                    controlType = '姿态控制';
                end
                for axisIndex = 1:3
                    for direction = [1, -1]
                        rowIndex = rowIndex + 1;
                        if direction > 0
                            directionText = '+';
                        else
                            directionText = '-';
                        end
                        rows{rowIndex, 1} = ...
                            [controlType, directionText, axisNames{axisIndex}];
                        for layoutIndex = 1:numel(layoutSet)
                            matrix = params.F_max * layoutSet(layoutIndex).B;
                            layoutFaults = RCPlotter.validIndices( ...
                                faultyThrusters, size(matrix, 2));
                            nominal = RCPlotter.axisStrategyIndices(params, matrix, ...
                                [], axisIndex, direction, isOrbit);
                            [faulty, faultyDetail] = RCPlotter.axisStrategyIndices( ...
                                params, matrix, layoutFaults, axisIndex, direction, isOrbit);
                            columns = (2:4) + 4 * (layoutIndex - 1);
                            physicalAxis=axisIndex+3*~isOrbit;
                            nominalUse{layoutIndex}(nominal,physicalAxis)=true;
                            faultUse{layoutIndex}(faulty,physicalAxis)=true;
                            affected=any(ismember(nominal,layoutFaults));
                            faultText='';
                            if isempty(nominal)
                                stateText='无标况固定推力器组，该通道不可调用';
                            elseif ~affected
                                stateText='标况调用固定推力器组';
                            elseif any(strcmp(faultyDetail.status,{'fault_joint_fallback','joint_optimization'}))
                                stateText='无备用推力器组，推力器联合优化调用';
                            elseif any(strcmp(faultyDetail.status,{'fault_paired_backup_group', ...
                                    'fault_even_average_backup','command_paired_backup_group','command_even_average_backup'}))
                                stateText='故障调用备用推力器组';
                                faultText=RCPlotter.indexListText(faulty);
                            else
                                stateText=RCPlotter.faultSwitchText(faultyDetail);
                            end
                            rows(rowIndex, columns) = { ...
                                RCPlotter.indexListText(nominal),faultText,stateText};
                            faultRows(rowIndex)=faultRows(rowIndex) || affected;
                            if affected,faultCells(rowIndex,[1,columns,5+4*(layoutIndex-1)])=true;end
                        end
                    end
                end
            end
            for li=1:numel(layoutSet)
                text=sprintf('标况最多复用%d个轴，故障最多复用%d个轴', ...
                    max(sum(nominalUse{li},2)),max(sum(faultUse{li},2)));
                rows(:,5+4*(li-1))=repmat({text},12,1);
            end
            result = struct('Data', {rows}, 'ColumnNames', {columnNames}, ...
                'FaultRows', faultRows,'FaultCells',faultCells);
        end

        function result = reconfigSummaryData(params, layoutSet, faultNumbers)
            % 汇总可重构判断数据。

            faultNumbers = unique(round(faultNumbers(:)'));
            faultNumbers = faultNumbers(faultNumbers >= 0 & faultNumbers <= params.Num);

            evalGrid=cell(numel(layoutSet),numel(faultNumbers));
            p=params; p.evaluation_model='continuous_judgment';
            for i=1:numel(layoutSet)
                for j=1:numel(faultNumbers)
                    evalGrid{i,j}=Reconfig_eval(p,layoutSet(i).B,faultNumbers(j));
                end
            end
            columnNames = {'布局方案', '故障数量', '故障状态', ...
                '可重构数', '不可重构数'};
            data = cell(numel(layoutSet) * numel(faultNumbers), 5);
            rowIndex = 0;
            for layoutIndex = 1:numel(layoutSet)
                layoutName = char(string(layoutSet(layoutIndex).name));
                for faultIndex = 1:numel(faultNumbers)
                    evaluation = RCPlotter.applyReconfigStatus( ...
                        evalGrid{layoutIndex, faultIndex});
                    rows = 2:numel(evaluation.FaultSets);
                    if faultNumbers(faultIndex) == 0
                        rows = 1;
                    end
                    reconfigurable = sum(evaluation.IsReconfig(rows));
                    nonreconfigurable = numel(rows) - reconfigurable;
                    if faultNumbers(faultIndex) == 0
                        status = '标况';
                    elseif nonreconfigurable == 0
                        status = '全部工况可重构';
                    elseif reconfigurable == 0
                        status = '全部工况不可重构';
                    else
                        status = '部分工况可重构';
                    end
                    rowIndex = rowIndex + 1;
                    data(rowIndex, :) = {layoutName, faultNumbers(faultIndex), ...
                        status, reconfigurable, nonreconfigurable};
                end
            end
            result = struct('Data', {data}, 'ColumnNames', {columnNames}, ...
                'Evaluations', {evalGrid});
        end

        function handle=drawContinuousPieces(ax,pieces,color,name)
            % 绘制连续能力区域的各个分片。

            vertices=zeros(0,3); faces=zeros(0,3); segments=zeros(0,3);
            for k=1:numel(pieces)
                points=pieces{k}; centered=points-mean(points,1);
                dimension=rank(centered,1e-8);
                if dimension>=3
                    triangles=convhulln(points);
                elseif dimension==2
                    [~,~,basis]=svd(centered,0); projected=centered*basis(:,1:2);
                    boundary=convhull(projected(:,1),projected(:,2)); boundary(end)=[];
                    triangles=[repmat(boundary(1),numel(boundary)-2,1),boundary(2:end-1),boundary(3:end)];
                else
                    if dimension==1
                        [~,~,basis]=svd(centered,0); coordinate=centered*basis(:,1);
                        [~,lo]=min(coordinate); [~,hi]=max(coordinate);
                        segments=[segments;points(lo,:);points(hi,:);nan(1,3)];
                    else
                        segments=[segments;points;nan(1,3)];
                    end
                    continue;
                end
                faces=[faces;triangles+size(vertices,1)]; vertices=[vertices;points];
            end
            if ~isempty(faces)

                tol=1e-9*max(1,max(abs(vertices),[],'all'));
                [vertices,~,indices]=unique(round(vertices/tol)*tol,'rows');
                faces=reshape(indices(faces),size(faces));
                [~,uniqueFaces]=unique(sort(faces,2),'rows'); faces=faces(uniqueFaces,:);
                handle=patch(ax,'Vertices',vertices,'Faces',faces, ...
                    'FaceColor',color,'FaceAlpha',0.24,'EdgeColor',color, ...
                    'LineWidth',1.1,'DisplayName',name,'Tag','ActualContinuousEnvelope');
                if ~isempty(segments)
                    plot3(ax,segments(:,1),segments(:,2),segments(:,3),'Color',color, ...
                        'LineWidth',2,'HandleVisibility','off');
                end
            else
                if isempty(segments), segments=zeros(1,3); end
                if size(segments,1)>1 && all(isnan(segments(end,:))), segments(end,:)=[]; end
                handle=plot3(ax,segments(:,1),segments(:,2),segments(:,3), ...
                    'Color',color,'LineWidth',2,'Marker','.', ...
                    'DisplayName',name,'Tag','ActualContinuousEnvelope');
            end
        end






    end

    methods (Static, Access = private)



        function wrench = loggedWrench(logData)
            % 读取日志中的合成力与力矩。
            if ~isstruct(logData) || ...
                    ~isfield(logData, 'Actual_Wrench_History') || ...
                    isempty(logData.Actual_Wrench_History) || ...
                    size(logData.Actual_Wrench_History, 1) < 6 || ...
                    ~isfield(logData, 'Control_Time') || ...
                    isempty(logData.Control_Time)
                error('RCPlotter:MissingWrenchHistory', ...
                    '仿真结果缺少推力器实际输出历史。');
            end
            wrench = double(logData.Actual_Wrench_History(1:6, :));
        end

        function [actual, reference, sampleCount] = trajectorySeries(logData)
            % 提取轨迹数据序列。
            sampleCount = min([size(logData.Y, 2), size(logData.R, 2), ...
                size(logData.Y_euler, 2), numel(logData.Time)]);
            if sampleCount < 1
                error('RCPlotter:EmptyTrajectory', ...
                    '仿真结果中没有可绘制的轨迹数据。');
            end
            actual = double(logData.Y(1:3, 1:sampleCount));
            reference = double(logData.R(1:3, 1:sampleCount));
        end

        function bodyHalfSize = scaledTrajectoryBodyHalfSize( ...
                actual, reference, options)
            % 缩放轨迹视图中的飞行器半尺寸。
            bodyHalfSize = double(RCPlotter.getOption( ...
                options, 'BodyHalfSize', [2, 0.6, 0.6]));
            bodyHalfSize = bodyHalfSize(:)';
            if numel(bodyHalfSize) ~= 3 || any(~isfinite(bodyHalfSize)) || ...
                    any(bodyHalfSize <= 0)
                bodyHalfSize = [2, 0.6, 0.6];
            end
            if ~RCPlotter.getOption(options, 'AutoScaleBody', true)
                return;
            end
            allPositions = [actual, reference];
            trajectoryExtent = max(allPositions, [], 2) - ...
                min(allPositions, [], 2);
            trajectoryScale = norm(trajectoryExtent);
            bodyDiameter = 2 * norm(bodyHalfSize);
            if isfinite(trajectoryScale) && trajectoryScale > 1e-9 && ...
                    bodyDiameter > 1e-12
                maximumBodyDiameter = 0.16 * trajectoryScale;
                scaleFactor = min(1, maximumBodyDiameter / bodyDiameter);
                bodyHalfSize = bodyHalfSize * max(scaleFactor, 0.02);
            end
        end

        function vertices = trajectoryBodyVertices(bodyHalfSize)
            % 生成轨迹视图中的飞行器顶点。
            x = bodyHalfSize(1);
            y = bodyHalfSize(2);
            z = bodyHalfSize(3);
            vertices = [ ...
                -x, -y, -z;  x, -y, -z;  x,  y, -z; -x,  y, -z; ...
                -x, -y,  z;  x, -y,  z;  x,  y,  z; -x,  y,  z]';
        end

        function drawTrajectory3D(ax, logData, actual, reference, ...
                sampleCount, snapshotIndices, bodyHalfSize, label)
            % 绘制三维运动轨迹。
            RCPlotter.validateAxes(ax);
            cla(ax, 'reset');
            ax.Visible = 'on';
            hold(ax, 'on');
            grid(ax, 'on');
            box(ax, 'on');
            referenceHandle = plot3(ax, reference(1, :), reference(2, :), ...
                reference(3, :), '--', 'Color', [0.48, 0.52, 0.56], ...
                'LineWidth', 1.1);
            actualHandle = plot3(ax, actual(1, :), actual(2, :), ...
                actual(3, :), '-', 'Color', [0.05, 0.43, 0.73], ...
                'LineWidth', 1.7);
            startHandle = plot3(ax, actual(1, 1), actual(2, 1), ...
                actual(3, 1), 'o', 'MarkerFaceColor', [0.20, 0.68, 0.40], ...
                'MarkerEdgeColor', 'none', 'MarkerSize', 6);
            targetHandle = plot3(ax, reference(1, end), reference(2, end), ...
                reference(3, end), 'p', ...
                'MarkerFaceColor', [0.94, 0.56, 0.10], ...
                'MarkerEdgeColor', 'none', 'MarkerSize', 8);

            baseVertices = RCPlotter.trajectoryBodyVertices(bodyHalfSize);
            edges = [1 2; 2 3; 3 4; 4 1; 5 6; 6 7; ...
                7 8; 8 5; 1 5; 2 6; 3 7; 4 8];
            frontEdges = [2 3; 3 7; 7 6; 6 2];
            for snapshotIndex = snapshotIndices
                rotation = RCPlotter.eulerRotationMatrix( ...
                    logData.Y_euler(:, snapshotIndex));
                vertices = rotation * baseVertices + actual(:, snapshotIndex);
                plot3(ax, actual(1, snapshotIndex), ...
                    actual(2, snapshotIndex), actual(3, snapshotIndex), ...
                    'o', 'Color', [0.36, 0.42, 0.47], ...
                    'MarkerSize', 3, 'HandleVisibility', 'off');
                for edgeIndex = 1:size(edges, 1)
                    edge = edges(edgeIndex, :);
                    plot3(ax, vertices(1, edge), vertices(2, edge), ...
                        vertices(3, edge), '-', ...
                        'Color', [0.45, 0.52, 0.58], ...
                        'LineWidth', 0.65, 'HandleVisibility', 'off');
                end
                for edgeIndex = 1:size(frontEdges, 1)
                    edge = frontEdges(edgeIndex, :);
                    plot3(ax, vertices(1, edge), vertices(2, edge), ...
                        vertices(3, edge), '-', ...
                        'Color', [0.08, 0.10, 0.12], ...
                        'LineWidth', 2.0, 'HandleVisibility', 'off');
                end
            end
            faultSample = RCPlotter.trajectoryFaultSample( ...
                logData, sampleCount);
            if ~isempty(faultSample)
                plot3(ax, actual(1, faultSample), actual(2, faultSample), ...
                    actual(3, faultSample), 'd', ...
                    'MarkerFaceColor', [0.86, 0.12, 0.16], ...
                    'MarkerEdgeColor', 'w', 'MarkerSize', 7, ...
                    'HandleVisibility', 'off');
            end
            xlabel(ax, 'X / m');
            ylabel(ax, 'Y / m');
            zlabel(ax, 'Z / m');
            title(ax,'');
            axis(ax, 'equal');
            view(ax, 35, 25);
            legend(ax, [actualHandle, referenceHandle, ...
                startHandle, targetHandle], ...
                {'实际轨迹', '参考轨迹', '起点', '目标点'}, ...
                'Location', 'best');
            hold(ax, 'off');
        end

        function drawTrajectoryProjection(ax, logData, actual, reference, ...
                sampleCount, snapshotIndices, bodyHalfSize, label, definition)
            % 绘制运动轨迹平面投影。
            RCPlotter.validateAxes(ax);
            axesIndices = definition.indices;
            cla(ax, 'reset');
            ax.Visible = 'on';
            view(ax, 2);
            hold(ax, 'on');
            grid(ax, 'on');
            box(ax, 'on');
            plot(ax, reference(axesIndices(1), :), ...
                reference(axesIndices(2), :), '--', ...
                'Color', [0.48, 0.52, 0.56], 'LineWidth', 1.1);
            plot(ax, actual(axesIndices(1), :), ...
                actual(axesIndices(2), :), '-', ...
                'Color', [0.05, 0.43, 0.73], 'LineWidth', 1.7);
            plot(ax, actual(axesIndices(1), 1), ...
                actual(axesIndices(2), 1), 'o', ...
                'MarkerFaceColor', [0.20, 0.68, 0.40], ...
                'MarkerEdgeColor', 'none', 'MarkerSize', 6);
            plot(ax, reference(axesIndices(1), end), ...
                reference(axesIndices(2), end), 'p', ...
                'MarkerFaceColor', [0.94, 0.56, 0.10], ...
                'MarkerEdgeColor', 'none', 'MarkerSize', 8);

            baseVertices = RCPlotter.trajectoryBodyVertices(bodyHalfSize);
            frontFace = [2, 3, 7, 6, 2];
            for snapshotIndex = snapshotIndices
                rotation = RCPlotter.eulerRotationMatrix( ...
                    logData.Y_euler(:, snapshotIndex));
                vertices = rotation * baseVertices + actual(:, snapshotIndex);
                projected = vertices(axesIndices, :);
                uniquePoints = unique(projected', 'rows', 'stable');
                if size(uniquePoints, 1) >= 3
                    hull = convhull(uniquePoints(:, 1), uniquePoints(:, 2));
                    patch(ax, uniquePoints(hull, 1), uniquePoints(hull, 2), ...
                        [0.68, 0.76, 0.83], 'FaceAlpha', 0.06, ...
                        'EdgeColor', [0.45, 0.52, 0.58], ...
                        'LineWidth', 0.75, 'HandleVisibility', 'off');
                end
                plot(ax, projected(1, frontFace), ...
                    projected(2, frontFace), '-', ...
                    'Color', [0.08, 0.10, 0.12], ...
                    'LineWidth', 2.0, 'HandleVisibility', 'off');
                plot(ax, actual(axesIndices(1), snapshotIndex), ...
                    actual(axesIndices(2), snapshotIndex), 'o', ...
                    'Color', [0.36, 0.42, 0.47], 'MarkerSize', 3, ...
                    'HandleVisibility', 'off');
            end
            faultSample = RCPlotter.trajectoryFaultSample( ...
                logData, sampleCount);
            if ~isempty(faultSample)
                plot(ax, actual(axesIndices(1), faultSample), ...
                    actual(axesIndices(2), faultSample), 'd', ...
                    'MarkerFaceColor', [0.86, 0.12, 0.16], ...
                    'MarkerEdgeColor', 'w', 'MarkerSize', 7, ...
                    'HandleVisibility', 'off');
            end
            xlabel(ax, definition.xlabel);
            ylabel(ax, definition.ylabel);
            title(ax,'');
            axis(ax, 'equal');
            hold(ax, 'off');
        end

        function sampleIndex = trajectoryFaultSample(logData, sampleCount)
            % 定位轨迹中的故障时刻样本。
            sampleIndex = [];
            if isfield(logData, 'faulty_thrusters') && ...
                    ~isempty(logData.faulty_thrusters) && ...
                    isfield(logData, 'faulty_time') && ...
                    isnumeric(logData.faulty_time) && ...
                    isscalar(logData.faulty_time) && ...
                    isfinite(logData.faulty_time)
                [~, sampleIndex] = min(abs( ...
                    double(logData.Time(1:sampleCount)) - ...
                    double(logData.faulty_time)));
            end
        end

        function indices = trajectorySnapshotIndices(position, count)
            % 选择轨迹姿态快照的采样索引。
            sampleCount = size(position, 2);
            if sampleCount <= count
                indices = 1:sampleCount;
                return;
            end
            increments = vecnorm(diff(position, 1, 2), 2, 1);
            distance = [0, cumsum(increments)];
            totalDistance = distance(end);
            if ~isfinite(totalDistance) || totalDistance <= 1e-12
                indices = unique(round(linspace(1, sampleCount, count)), ...
                    'stable');
                return;
            end
            targets = linspace(0, totalDistance, count);
            indices = zeros(1, count);
            for targetIndex = 1:count
                [~, indices(targetIndex)] = min(abs( ...
                    distance - targets(targetIndex)));
            end
            indices = unique(indices, 'stable');
        end

        function rotation = eulerRotationMatrix(euler)
            % 根据欧拉角计算旋转矩阵。
            euler = double(euler(:));
            if numel(euler) < 3 || any(~isfinite(euler(1:3)))
                rotation = eye(3);
                return;
            end
            phi = euler(1);
            theta = euler(2);
            psi = euler(3);
            cPhi = cos(phi); sPhi = sin(phi);
            cTheta = cos(theta); sTheta = sin(theta);
            cPsi = cos(psi); sPsi = sin(psi);
            rotation = [ ...
                cPsi*cTheta, ...
                cPsi*sTheta*sPhi - sPsi*cPhi, ...
                cPsi*sTheta*cPhi + sPsi*sPhi; ...
                sPsi*cTheta, ...
                sPsi*sTheta*sPhi + cPsi*cPhi, ...
                sPsi*sTheta*cPhi - cPsi*sPhi; ...
                -sTheta, cTheta*sPhi, cTheta*cPhi];
        end





        function logs = normalizeLogs(logData)
            % 统一仿真日志格式。
            if iscell(logData)
                logs = logData(:)';
            elseif isstruct(logData) && numel(logData) > 1
                logs = num2cell(logData(:)');
            else
                logs = {logData};
            end
            if isempty(logs)
                error('RCPlotter:EmptyLog', '闭环仿真结果不能为空。');
            end
            for index = 1:numel(logs)
                RCPlotter.validateSimulationLog(logs{index});
            end
        end

        function labels = normalizeLabels(labels, count)
            % 统一图例标签格式。
            if nargin < 1 || isempty(labels)
                labels = {};
            elseif isstring(labels)
                labels = cellstr(labels(:)');
            elseif ischar(labels)
                labels = {labels};
            else
                labels = labels(:)';
            end
            for index = (numel(labels) + 1):count
                labels{index} = sprintf('结果%d', index);
            end
            labels = labels(1:count);
            labels = cellfun(@(value)char(string(value)), labels, ...
                'UniformOutput', false);
        end

        function data = responseData(logData, dataType)
            % 提取状态响应数据。
            if strcmpi(dataType, 'att') || strcmpi(dataType, 'attitude')
                data = logData.Y_euler;
            else
                data = logData.Y(1:3, :);
            end
            if size(data, 1) < 3
                error('RCPlotter:InvalidResponse', '闭环响应数据至少需要三个分量。');
            end
            data = data(1:3, :);
        end

        function data = errorData(logData, dataType)
            % 提取状态误差数据。
            RCPlotter.validateSimulationLog(logData);
            if strcmpi(dataType, 'att') || strcmpi(dataType, 'attitude')
                data = mod((logData.Y_euler - logData.E) + pi, 2*pi) - pi;
            else
                data = logData.Y(1:3, :) - logData.R;
            end
        end

        function drawFaultLine(ax, logs, options)
            % 绘制故障发生时刻标线。
            if ~RCPlotter.getOption(options, 'ShowFaultTime', true)
                return;
            end
            faultTime = RCPlotter.getOption(options, 'FaultTime', []);
            if isempty(faultTime) && isfield(logs{1}, 'faulty_time')
                faultTime = logs{1}.faulty_time;
            end
            if ~isempty(faultTime) && isnumeric(faultTime) && ...
                    isscalar(faultTime) && isfinite(faultTime)
                xline(ax, faultTime, '--r', '故障时刻', ...
                    'HandleVisibility', 'off');
            end
        end

        function titleText = caseTitle(label, plotTitle)
            % 生成工况标题。
            if isempty(label)
                titleText = plotTitle;
            else
                titleText = [label, '｜', plotTitle];
            end
        end











        function label = faultLabel(faultSet)
            % 生成故障工况标签。
            if isempty(faultSet)
                label = '标况';
            elseif numel(faultSet) == 1
                label = sprintf('故障%d', faultSet);
            else
                label = ['故障[', strjoin(cellstr(string(faultSet)), ','), ']'];
            end
        end


        function [indices, detail] = axisStrategyIndices(params, matrix, faultyThrusters, ...
                axisIndex, direction, isOrbit)
            % 提取各轴调用策略的推力器编号。

            mode='synchronous_time_division';
            if isfield(params,'alloc_mode'), mode=char(string(params.alloc_mode)); end
            if (strcmpi(mode,'asynchronous_time_division') || strcmpi(mode,'task_book')) && ~isempty(faultyThrusters) && ...
                    ~(isfield(params,'allocation_strategy') && strcmpi(params.allocation_strategy,'joint_optimization'))
                faultyThrusters=RCPlotter.validIndices(faultyThrusters,size(matrix,2));
                row=axisIndex+3*~isOrbit; healthy=setdiff(1:size(matrix,2),faultyThrusters);
                query=params; query.axis_distribution_only=true;
                query.query_axis=row; query.query_direction=direction;
                [~,rule]=Thruster_invocation(zeros(3,1),zeros(3,1),matrix,faultyThrusters,query);
                indices=rule.thrusters;
                detail=struct('status','fault_axiswise_pseudoinverse','reconfigured',true);
                if isempty(indices), detail.status='no_axis_authority'; end
                return;
            end
            joint=strcmpi(mode,'joint_optimization') || ...
                (isfield(params,'allocation_strategy') && strcmpi(params.allocation_strategy,'joint_optimization'));
            if joint
                [indices,detail]=RCPlotter.axisStrategyIndicesLegacy(params,matrix,faultyThrusters,axisIndex,direction,isOrbit);
                return;
            end
            cp=params; cp.continuous_capability_only=true;
            if any(strcmpi(mode,{'asynchronous_time_division','task_book'}))

                cp.alloc_mode='synchronous_time_division'; cp.disable_synchronous_tiers=true;
            end
            faultyThrusters=RCPlotter.validIndices(faultyThrusters,size(matrix,2));
            [~,domain]=Thruster_invocation(zeros(3,1),zeros(3,1),matrix,faultyThrusters,cp);
            indices=[]; detail=struct('status','unreconfigurable_fault','reconfigured',false);
            if ~domain.table_selection.valid
                detail.status='table_selection_infeasible';
                if ~strcmp(domain.table_selection.status,'infeasible')
                    detail.status='table_selection_undetermined';
                end
                return;
            end
            row=axisIndex+3*~isOrbit;
            mask=arrayfun(@(g)g.axis==row && g.direction==direction,domain.groups);
            groups=domain.groups(mask);
            if isempty(groups)
                if ~isempty(faultyThrusters) && isfield(domain.table_selection,'local_fault_replacement') && ...
                        domain.table_selection.local_fault_replacement && ...
                        ~domain.table_selection.fault_affected_directions(row,1+(direction>0))
                    detail.status='no_nominal_primary';
                end
                return;
            end
            indices=unique([groups.thrusters]);
            detail.status='nominal_paired_instantaneous_group';
            if ~isempty(faultyThrusters)
                [~,nominal]=Thruster_invocation(zeros(3,1),zeros(3,1),matrix,[],cp);
                mask=arrayfun(@(g)g.axis==row && g.direction==direction,nominal.groups);
                old=nominal.groups(mask);
                detail.reconfigured=~isequal(indices,unique([old.thrusters]));
                if detail.reconfigured
                    if any(ismember(unique([old.thrusters]),faultyThrusters))
                        detail.status='fault_paired_backup_group';
                    else
                        detail.status='command_paired_backup_group';
                    end
                end
            end
            if isfield(groups,'priority_tier')
                if any([groups.priority_tier]==2), detail.status='fault_periodic_zero_moment'; end
                if any([groups.priority_tier]==3), detail.status='fault_periodic_min_pose'; end
            end
        end

        function [indices, detail] = axisStrategyIndicesLegacy(params, matrix, faultyThrusters, ...
                axisIndex, direction, isOrbit)
            % 按旧版规则提取各轴调用推力器编号。
            detail = struct('status', 'unknown', 'reconfigured', false);
            forceCommand = zeros(3, 1);
            torqueCommand = zeros(3, 1);
            if isOrbit
                level = 0.5 * max(abs(matrix(axisIndex, :)));
                forceCommand(axisIndex) = direction * level;
            else
                level = 0.5 * max(abs(matrix(axisIndex + 3, :)));
                torqueCommand(axisIndex) = direction * level;
            end
            if level <= 1e-12
                indices = [];
                detail.status = 'no_axis_authority';
                return;
            end
            layoutParams = params;
            layoutParams.Num = size(matrix, 2);
            faultyThrusters = RCPlotter.validIndices( ...
                faultyThrusters, layoutParams.Num);
            [~, info] = Thruster_invocation( ...
                forceCommand, torqueCommand, matrix, ...
                faultyThrusters, layoutParams);
            if isOrbit
                indices = find(info.Prop_F > 1e-12)';
            else
                indices = find(info.Prop_T > 1e-12)';
            end
            if isempty(indices) && isfield(info, 'Prop_6D') && ...
                    any(info.Prop_6D > 1e-12)
                indices = find(info.Prop_6D > 1e-12)';
                detail.status = 'joint_optimization';
            end
            if isfield(info, 'axis_strategy')
                if isOrbit
                    strategy = info.axis_strategy{1, axisIndex};
                else
                    strategy = info.axis_strategy{2, axisIndex};
                end
                if isstruct(strategy)
                    if isfield(strategy, 'status')
                        detail.status = strategy.status;
                    end
                    if isfield(strategy, 'reconfigured')
                        detail.reconfigured = strategy.reconfigured;
                    end
                end
            end
        end

        function text = faultSwitchText(detail)
            % 生成故障切换说明。
            text = RCPlotter.allocationStatusText(detail.status);
        end

        function text = allocationStatusText(status)
            % 生成推力器分配状态说明。
            switch char(string(status))
                case 'below_minimum_pulse'
                    text = '低于最小脉宽';
                case 'attitude_priority_suppressed'
                    text = '姿控饱和，本周期暂停轨控';
                case 'peak_constraint_suppressed'
                    text = '瞬时耦合超限，已停用该轨控轴';
                case 'no_axis_authority'
                    text = '该轴无控制能力';
                case 'nominal_paired_instantaneous_group'
                    text = '使用标况最简成对瞬时纯控制组';
                case 'nominal_even_average_group'
                    text = '使用标况完整偶数平均纯控制组';
                case 'fault_paired_backup_group'
                    text = '故障主份整组退出，切换成对瞬时备份';
                case 'fault_even_average_backup'
                    text = '故障主份整组退出，切换完整偶数备份';
                case 'fault_periodic_zero_moment'
                    text = '第二层备用：净冲量及平方项抵消（近似模型）';
                case 'fault_periodic_min_pose'
                    text = '第三层备用：净冲量抵消，优化残留位姿误差';
                case 'fault_axiswise_pseudoinverse'
                    text = '故障后全轴同向效率伪逆分配';
                case 'async_direct_clipped'
                    text = '姿控优先逐台直接截取';
                case 'command_paired_backup_group'
                    text = '切换成对瞬时备用组';
                case 'command_even_average_backup'
                    text = '切换完整偶数平均备用组';
                case 'pulse_limited_group'
                    text = '受最小/最大脉宽限制';
                case 'table_selection_infeasible'
                    text = '当前候选范围内没有瞬时纯控制调用组';
                case 'table_selection_undetermined'
                    text = '联合选组未确定，请检查求解器状态';
                case 'no_nominal_primary'
                    text = '标况无主份，该方向保持不可调用';
                case 'unreconfigurable_fault'
                    text = '该故障下无完整成对瞬时备份';
                case 'empty'
                    text = '无指令';
                case 'fault_joint_fallback'
                    text = '无固定备用组，使用空闲时间窗联合优化补足';
                case 'joint_optimization'
                    text = '联合六维优化分配';
                otherwise
                    text = char(string(status));
            end
        end

        function text = indexListText(indices)
            % 将编号列表转换为文本。
            indices = unique(round(double(indices(:)')));
            if isempty(indices)
                text = '-';
            else
                text = strjoin(cellstr(string(indices)), ', ');
            end
        end

        function evaluation = applyReconfigStatus(evaluation)
            % 应用可重构状态显示设置。
            evaluation = RCPlotter.reconfigStatus(evaluation);
        end




        function validateAxes(ax)
            % 检查绘图坐标轴是否有效。
            if isempty(ax) || ~isscalar(ax) || ~isgraphics(ax)
                error('RCPlotter:InvalidAxes', ...
                    '第一个输入必须是有效的 MATLAB Axes 或 UIAxes。');
            end
        end

        function validateLayoutInputs(ax, B, r)
            % 检查布局输入数据。
            RCPlotter.validateAxes(ax);
            if ~isnumeric(B) || ~isnumeric(r) || ...
                    size(B, 1) < 3 || size(r, 1) ~= 3 || ...
                    size(B, 2) ~= size(r, 2)
                error('RCPlotter:InvalidLayout', ...
                    'B 应至少为 3×N，r 应为 3×N，且推力器数量一致。');
            end
        end

        function validateSimulationLog(logData)
            % 检查仿真日志数据。
            requiredFields = {'Time', 'Y', 'R', 'Y_euler', 'E'};
            if ~isstruct(logData) || ...
                    ~all(cellfun(@(name)isfield(logData, name), requiredFields))
                error('RCPlotter:InvalidLog', ...
                    '仿真结果缺少 Time、Y、R、Y_euler 或 E 字段。');
            end
        end

        function plotThrusterGroup3D(ax, r, directions, indices, ...
                markerColor, arrowColor, lineStyle)
            % 绘制推力器组的三维位置与方向。
            if isempty(indices)
                return;
            end
            plot3(ax, r(1, indices), r(2, indices), r(3, indices), 'o', ...
                'MarkerSize', 6, 'MarkerFaceColor', markerColor, ...
                'MarkerEdgeColor', 'k');
            quiver3(ax, r(1, indices), r(2, indices), r(3, indices), ...
                directions(1, indices), directions(2, indices), ...
                directions(3, indices), 0.35, 'Color', arrowColor, ...
                'LineWidth', 1.1, 'LineStyle', lineStyle, ...
                'MaxHeadSize', 0.8);
        end

        function plotBodyCuboid3D(ax, halfSize, options)
            % 绘制飞行器三维长方体。
            halfSize = double(halfSize(:)');
            if numel(halfSize) ~= 3 || any(~isfinite(halfSize)) || ...
                    any(halfSize <= 0)
                error('RCPlotter:InvalidBodySize', ...
                    '立方体半尺寸必须是3个大于0的有限数值。');
            end
            x = halfSize(1);
            y = halfSize(2);
            z = halfSize(3);
            vertices = [ ...
                -x, -y, -z;  x, -y, -z;  x,  y, -z; -x,  y, -z; ...
                -x, -y,  z;  x, -y,  z;  x,  y,  z; -x,  y,  z];
            faces = [1 2 3 4; 5 6 7 8; 1 2 6 5; ...
                2 3 7 6; 3 4 8 7; 4 1 5 8];
            faceColor = RCPlotter.getOption(options, ...
                'BodyFaceColor', [0.8, 0.8, 0.8]);
            faceAlpha = RCPlotter.getOption(options, 'BodyFaceAlpha', 0.18);
            edgeColor = RCPlotter.getOption(options, ...
                'BodyEdgeColor', [0.10, 0.18, 0.25]);
            lineWidth = RCPlotter.getOption(options, 'BodyLineWidth', 1.6);

            patch(ax, 'Vertices', vertices, 'Faces', faces, ...
                'FaceColor', faceColor, 'FaceAlpha', faceAlpha, ...
                'EdgeColor', 'none', 'HandleVisibility', 'off');

            edges = [1 2; 2 3; 3 4; 4 1; 5 6; 6 7; ...
                7 8; 8 5; 1 5; 2 6; 3 7; 4 8];
            for edgeIndex = 1:size(edges, 1)
                points = vertices(edges(edgeIndex, :), :);
                plot3(ax, points(:, 1), points(:, 2), points(:, 3), '-', ...
                    'Color', edgeColor, 'LineWidth', lineWidth, ...
                    'HandleVisibility', 'off');
            end
        end





        function indices = validIndices(indices, maximumIndex)
            % 筛选有效索引。
            if isempty(indices)
                indices = [];
                return;
            end
            indices = unique(round(double(indices(:)')));
            indices = indices(indices >= 1 & indices <= maximumIndex);
        end

        function value = getOption(options, name, defaultValue)
            % 读取绘图选项。
            if isstruct(options) && isfield(options, name) && ...
                    ~isempty(options.(name))
                value = options.(name);
            else
                value = defaultValue;
            end
        end


    end
end
