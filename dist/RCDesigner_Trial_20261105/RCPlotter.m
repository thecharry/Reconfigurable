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
                        sprintf(' %d', index), 'FontSize', 9, ...
                        'FontWeight', 'bold', 'Color', labelColor);
                end
            end

            xlabel(ax, RCPlotter.getOption(options, 'XLabel', 'X / m'));
            ylabel(ax, RCPlotter.getOption(options, 'YLabel', 'Y / m'));
            zlabel(ax, RCPlotter.getOption(options, 'ZLabel', 'Z / m'));
            title(ax, RCPlotter.getOption(options, 'Title', ...
                '推力器安装位置与推力方向'));
            axis(ax, 'equal');
            viewAngles = RCPlotter.getOption(options, 'View', [35, 25]);
            view(ax, viewAngles(1), viewAngles(2));
            hold(ax, 'off');
        end

        function plotLayoutProjection(ax, B, r, viewDefinition, options)
            % 绘制布局平面投影。

            if nargin < 4 || isempty(viewDefinition)
                viewDefinition = struct('name', 'YZ正视图', ...
                    'axes', [2, 3], 'xlabel', 'Y', 'ylabel', 'Z', ...
                    'xlim', [-1, 1], 'ylim', [-1, 1], ...
                    'xdir', 'normal', 'ydir', 'reverse');
            end
            if nargin < 5 || isempty(options)
                options = struct();
            end
            RCPlotter.validateLayoutInputs(ax, B, r);

            projectionAxes = viewDefinition.axes;
            if numel(projectionAxes) ~= 2 || ...
                    any(~ismember(projectionAxes, 1:3))
                error('RCPlotter:InvalidProjection', ...
                    '投影坐标轴必须是 1至3 中的两个不同索引。');
            end

            thrusterCount = size(r, 2);

            faulty = 0;
            healthy = setdiff(1:thrusterCount, faulty);
            directions = B(1:3, :);

            cla(ax, 'reset');
            view(ax, 2);
            hold(ax, 'on');
            grid(ax, 'on');
            box(ax, 'on');
            RCPlotter.plotBodyProjection(ax, projectionAxes, ...
                RCPlotter.getOption(options, 'BodyHalfSize', [2, 0.6, 0.6]));
            RCPlotter.plotThrusterGroup2D(ax, r, directions, healthy, ...
                projectionAxes, [0.20, 0.70, 1.00], [0.85, 0.15, 0.15], '-');

            if RCPlotter.getOption(options, 'ShowLabels', false)
                RCPlotter.plotProjectionLabels(ax, r, projectionAxes, ...
                    viewDefinition.xlim, viewDefinition.ylim);
            end

            xlabel(ax, viewDefinition.xlabel);
            ylabel(ax, viewDefinition.ylabel);
            axis(ax, 'equal');
            xlim(ax, viewDefinition.xlim);
            ylim(ax, viewDefinition.ylim);
            set(ax, 'XDir', viewDefinition.xdir, 'YDir', viewDefinition.ydir);

            layoutName = RCPlotter.getOption(options, 'LayoutName', '');
            showTitle = RCPlotter.getOption(options, 'ShowTitle', false);
            if showTitle
                viewName = RCPlotter.getStructField(viewDefinition, 'name', '');
                title(ax, strtrim([char(layoutName), ' ', char(viewName)]));
            end
            hold(ax, 'off');
        end

        function plotTrackingErrors(ax, logData, options)
            % 绘制控制跟踪误差。

            if nargin < 3 || isempty(options)
                options = struct();
            end
            if ~iscell(logData)
                logs = {logData};
            else
                logs = logData;
            end
            if isempty(logs)
                error('RCPlotter:EmptyLog', '闭环仿真结果不能为空。');
            end
            RCPlotter.validateAxes(ax);

            labels = RCPlotter.getOption(options, 'Labels', {});
            if isstring(labels)
                labels = cellstr(labels);
            elseif ischar(labels)
                labels = {labels};
            end
            if numel(labels) < numel(logs)
                labels = arrayfun(@(index)sprintf('结果%d', index), ...
                    1:numel(logs), 'UniformOutput', false);
            end

            colors = lines(max(1, numel(logs)));
            positionHandles = gobjects(1, numel(logs));
            attitudeHandles = gobjects(1, numel(logs));
            legendText = cell(1, 2 * numel(logs));

            cla(ax, 'reset');
            view(ax, 2);
            yyaxis(ax, 'left');
            hold(ax, 'on');
            for index = 1:numel(logs)
                logItem = logs{index};
                RCPlotter.validateSimulationLog(logItem);
                positionError = vecnorm(logItem.Y(1:3, :) - logItem.R, 2, 1);
                positionHandles(index) = plot(ax, logItem.Time, positionError, ...
                    '-', 'Color', colors(index, :), 'LineWidth', 1.25);
                legendText{index} = [labels{index}, '-位置误差'];
            end
            ylabel(ax, '位置误差 / m');

            yyaxis(ax, 'right');
            hold(ax, 'on');
            for index = 1:numel(logs)
                logItem = logs{index};
                attitudeDifference = mod( ...
                    (logItem.Y_euler - logItem.E) + pi, 2*pi) - pi;
                attitudeError = rad2deg(vecnorm(attitudeDifference, 2, 1));
                attitudeHandles(index) = plot(ax, logItem.Time, attitudeError, ...
                    '--', 'Color', colors(index, :), 'LineWidth', 1.25);
                legendText{numel(logs) + index} = ...
                    [labels{index}, '-姿态误差'];
            end
            ylabel(ax, '姿态误差 / deg');
            xlabel(ax, '时间 / s');
            title(ax, RCPlotter.getOption(options, 'Title', ...
                '闭环仿真跟踪误差'));
            grid(ax, 'on');

            showFaultTime = RCPlotter.getOption(options, 'ShowFaultTime', true);
            if showFaultTime
                faultTime = RCPlotter.getOption(options, 'FaultTime', []);
                if isempty(faultTime) && isfield(logs{1}, 'faulty_time')
                    faultTime = logs{1}.faulty_time;
                end
                if ~isempty(faultTime) && isfinite(faultTime)
                    xline(ax, faultTime, '--r', '故障时刻', ...
                        'HandleVisibility', 'off');
                end
            end

            if RCPlotter.getOption(options, 'ShowLegend', numel(logs) > 1)
                legend(ax, [positionHandles, attitudeHandles], legendText, ...
                    'Location', 'best');
            end
            hold(ax, 'off');
        end

        function plotOptimizationResult(ax, result, options)
            % 绘制布局优化结果。

            if nargin < 3 || isempty(options)
                options = struct();
            end
            RCPlotter.validateAxes(ax);
            cla(ax, 'reset');
            view(ax, 2);
            if isstruct(result) && isfield(result, 'x_opt') && ...
                    ~isempty(result.x_opt)
                bar(ax, result.x_opt);
                xlabel(ax, '优化变量序号');
                ylabel(ax, '变量值');
                objectiveValue = RCPlotter.getStructField(result, 'fval', NaN);
                if isfinite(objectiveValue)
                    defaultTitle = sprintf('优化结果：fval = %.4g', objectiveValue);
                else
                    defaultTitle = '优化结果';
                end
                title(ax, RCPlotter.getOption(options, 'Title', defaultTitle));
                grid(ax, 'on');
            else
                messageText = RCPlotter.getStructField(result, 'message', ...
                    '暂无可绘制的优化结果');
                text(ax, 0.5, 0.5, char(string(messageText)), ...
                    'HorizontalAlignment', 'center', ...
                    'VerticalAlignment', 'middle');
                axis(ax, 'off');
            end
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
            if strcmpi(dataType, 'att')
                componentNames = {'phi', 'theta', 'psi'};
                defaultTitle = '姿态响应';
                defaultUnit = 'rad';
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
            title(ax, RCPlotter.getOption(options, 'Title', defaultTitle));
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
                defaultYLabel = '|e_{phi}|, |e_{theta}|, |e_{psi}| / rad';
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
            title(ax, RCPlotter.getOption(options, 'Title', defaultTitle));
            xlabel(ax, '时间 / s');
            ylabel(ax, RCPlotter.getOption(options, 'YLabel', defaultYLabel));
            if RCPlotter.getOption(options, 'ShowLegend', true)
                legend(ax, handles, legendText, 'Location', 'best');
            end
            hold(ax, 'off');
        end

        function plotFaultCaseComponent(ax, logData, labels, dataType, componentIndex, options)
            % 绘制故障工况的响应分量。

            if nargin < 6 || isempty(options)
                options = struct();
            end
            logs = RCPlotter.normalizeLogs(logData);
            labels = RCPlotter.normalizeLabels(labels, numel(logs));
            RCPlotter.validateAxes(ax);
            if componentIndex < 1 || componentIndex > 3
                error('RCPlotter:InvalidComponent', '响应分量索引必须为1至3。');
            end

            cla(ax, 'reset');
            view(ax, 2);
            hold(ax, 'on');
            grid(ax, 'on');
            colors = lines(max(1, numel(logs)));
            handles = gobjects(1, numel(logs));
            for caseIndex = 1:numel(logs)
                data = RCPlotter.responseData(logs{caseIndex}, dataType);
                lineWidth = 0.9;
                if caseIndex == 1
                    lineWidth = 1.8;
                end
                handles(caseIndex) = plot(ax, logs{caseIndex}.Time, ...
                    data(componentIndex, :), 'Color', colors(caseIndex, :), ...
                    'LineWidth', lineWidth);
            end
            RCPlotter.drawFaultLine(ax, logs, options);
            if strcmpi(dataType, 'att')
                names = {'phi', 'theta', 'psi'};
                unit = 'rad';
            else
                names = {'x', 'y', 'z'};
                unit = 'm';
            end
            xlabel(ax, '时间 / s');
            ylabel(ax, sprintf('%s / %s', names{componentIndex}, unit));
            title(ax, RCPlotter.getOption(options, 'Title', ...
                [names{componentIndex}, '响应']));
            if RCPlotter.getOption(options, 'ShowLegend', componentIndex == 1)
                legend(ax, handles, labels, 'Location', 'best');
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
                    title(ax, sprintf('推力器 %d', thrusterIndex));
                else
                    title(ax, sprintf('%s｜推力器 %d', ...
                        layoutName, thrusterIndex));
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

        function plotThrusterSchedule(ax, logData, options)
            % 绘制推力器喷气时序。

            if nargin < 3 || isempty(options)
                options = struct();
            end
            RCPlotter.validateAxes(ax);
            required = {'Control_Time', 'Pulse_Schedule_History'};
            if ~isstruct(logData) || ~all(cellfun( ...
                    @(name)isfield(logData, name), required)) || ...
                    isempty(logData.Control_Time)
                error('RCPlotter:InvalidScheduleLog', ...
                    '闭环仿真结果中缺少控制时刻或调用时序记录。');
            end

            control_count = min(numel(logData.Control_Time), ...
                numel(logData.Pulse_Schedule_History));
            if control_count < 1
                error('RCPlotter:EmptyScheduleLog', '调用时序记录为空。');
            end
            cycle_start = double(logData.Control_Time(1:control_count));
            control_period = RCPlotter.getStructField(logData, ...
                'Control_Period', []);
            if ~isscalar(control_period) || ~isfinite(control_period) || ...
                    control_period <= 0
                control_period = RCPlotter.getOption( ...
                    options, 'ControlPeriod', []);
            end
            if ~isscalar(control_period) || ~isfinite(control_period) || ...
                    control_period <= 0
                if control_count > 1
                    control_period = median(diff(cycle_start));
                else
                    control_period = 1;
                end
            end

            requested_start = RCPlotter.getOption(options, 'StartTime', ...
                cycle_start(1));
            if ~isscalar(requested_start) || ~isfinite(requested_start)
                requested_start = cycle_start(1);
            end
            requested_count = RCPlotter.getOption(options, 'CycleCount', ...
                control_count);
            if ~isscalar(requested_count) || ~isfinite(requested_count)
                requested_count = control_count;
            end
            requested_count = max(1, round(requested_count));
            first_cycle = find(cycle_start >= requested_start - 1e-12, ...
                1, 'first');
            if isempty(first_cycle)
                first_cycle = control_count;
            end
            last_cycle = min(control_count, first_cycle + requested_count - 1);
            cycle_indices = first_cycle:last_cycle;
            displayed_count = numel(cycle_indices);

            thruster_count = RCPlotter.scheduleThrusterCount(logData, ...
                control_count);
            if thruster_count < 1
                error('RCPlotter:InvalidScheduleLog', ...
                    '调用时序记录中没有有效的推力器编号。');
            end

            axis_labels = {'F_x', 'F_y', 'F_z', 'M_x', 'M_y', 'M_z'};
            axis_colors = [ ...
                0.05 0.42 0.72; ...
                0.86 0.33 0.10; ...
                0.23 0.60 0.28; ...
                0.72 0.16 0.22; ...
                0.35 0.24 0.61; ...
                0.10 0.60 0.59];
            joint_color = [0.28 0.30 0.33];
            line_width = RCPlotter.getOption(options, 'LineWidth', 1.8);

            segments = zeros(thruster_count * displayed_count * 6, 4);
            segment_count = 0;
            boundary_x = zeros(thruster_count * displayed_count * 2, 1);
            boundary_y = zeros(thruster_count * displayed_count * 2, 1);
            boundary_count = 0;
            uses_joint_segment = false;
            for cycle_index = cycle_indices
                schedule = logData.Pulse_Schedule_History{cycle_index};
                for thruster_index = 1:thruster_count
                    boundary_count = boundary_count + 1;
                    boundary_x(boundary_count) = cycle_start(cycle_index);
                    boundary_y(boundary_count) = thruster_index;
                    boundary_count = boundary_count + 1;
                    boundary_x(boundary_count) = cycle_start(cycle_index) + ...
                        control_period;
                    boundary_y(boundary_count) = thruster_index;

                    intervals = RCPlotter.axisIntervalsForThruster( ...
                        schedule, thruster_index);
                    for interval_index = 1:size(intervals, 1)
                        start_time = intervals(interval_index, 1);
                        end_time = intervals(interval_index, 2);
                        axis_id = round(intervals(interval_index, 3));
                        if ~isfinite(start_time) || ~isfinite(end_time) || ...
                                end_time <= start_time + 1e-12
                            continue;
                        end
                        if axis_id < 1 || axis_id > 6
                            axis_id = 0;
                            uses_joint_segment = true;
                        end
                        segment_count = segment_count + 1;
                        segments(segment_count, :) = [ ...
                            cycle_start(cycle_index) + start_time, ...
                            cycle_start(cycle_index) + end_time, ...
                            thruster_index, axis_id];
                    end
                end
            end
            segments = segments(1:segment_count, :);
            boundary_x = boundary_x(1:boundary_count);
            boundary_y = boundary_y(1:boundary_count);

            cla(ax, 'reset');
            ax.Visible = 'on';
            view(ax, 2);
            hold(ax, 'on');
            grid(ax, 'on');
            box(ax, 'on');
            handles = gobjects(6, 1);
            for axis_index = 1:6
                selected = segments(:, 4) == axis_index;
                if any(selected)
                    x_data = reshape([segments(selected, 1), ...
                        segments(selected, 2), nan(sum(selected), 1)]', [], 1);
                    y_data = reshape([segments(selected, 3), ...
                        segments(selected, 3), nan(sum(selected), 1)]', [], 1);
                    handles(axis_index) = plot(ax, x_data, y_data, ...
                        'Color', axis_colors(axis_index, :), ...
                        'LineWidth', line_width);
                else
                    handles(axis_index) = plot(ax, nan, nan, ...
                        'Color', axis_colors(axis_index, :), ...
                        'LineWidth', line_width);
                end
            end
            joint_selected = segments(:, 4) == 0;
            if any(joint_selected)
                x_data = reshape([segments(joint_selected, 1), ...
                    segments(joint_selected, 2), ...
                    nan(sum(joint_selected), 1)]', [], 1);
                y_data = reshape([segments(joint_selected, 3), ...
                    segments(joint_selected, 3), ...
                    nan(sum(joint_selected), 1)]', [], 1);
                plot(ax, x_data, y_data, 'Color', joint_color, ...
                    'LineWidth', line_width, 'HandleVisibility', 'off');
            end
            if ~isempty(boundary_x)
                plot(ax, boundary_x, boundary_y, '.', 'Color', ...
                    [0.30 0.33 0.36], 'MarkerSize', ...
                    max(6, 4 * line_width), 'HandleVisibility', 'off');
            end
            RCPlotter.drawFaultLine(ax, {logData}, options);
            xlabel(ax, '仿真时间 / s');
            ylabel(ax, '推力器编号');
            title(ax, RCPlotter.getOption(options, 'Title', '推力器调用时序'));
            yticks(ax, 1:thruster_count);
            ylim(ax, [0.5, thruster_count + 0.5]);
            x_min = cycle_start(cycle_indices(1));
            x_max = cycle_start(cycle_indices(end)) + control_period;
            if x_max <= x_min
                x_max = x_min + 1;
            end
            xlim(ax, [x_min, x_max]);
            legend(ax, handles, axis_labels, 'Location', 'northeast', ...
                'Box', 'on');
            if uses_joint_segment
                text(ax, 0.01, 0.02, '灰色：联合六维脉冲', ...
                    'Units', 'normalized', 'Color', joint_color, ...
                    'FontSize', 10, 'VerticalAlignment', 'bottom');
            end
            hold(ax, 'off');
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
                title(ax, RCPlotter.caseTitle(label, ...
                    sprintf('%s 周期平均实际输出', ...
                    componentNames{componentIndex})));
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
            title(ax, RCPlotter.getOption(options, 'Title', ...
                '6维控制向量夹角 / deg'));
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
            title(ax, RCPlotter.getOption(options, 'Title', ...
                metricNames{metricIndex}));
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
                title(ax,[RCPlotter.faultLabel(faultyIndices),'：',name,'空间包络']);
                subtitle(ax,'');
                legend(ax,'show','Location','best'); axis(ax,'equal'); view(ax,3); hold(ax,'off');
            end
        end

        function plotControlEnvelopeComparisonLegacy(forceAxes, torqueAxes, ...
                params, layoutSet, faultyIndices)
            % 绘制旧版控制能力包络对比。

            if nargin < 5 || isempty(faultyIndices)
                faultyIndices = [];
            end
            if isempty(layoutSet)
                error('RCPlotter:EmptyLayoutSet', '至少需要一个布局方案。');
            end
            RCPlotter.validateAxes(forceAxes);
            RCPlotter.validateAxes(torqueAxes);
            comparisonSet = layoutSet;
            for layoutIndex = 1:numel(comparisonSet)
                thrusterCount = size(comparisonSet(layoutIndex).B, 2);
                faulty = RCPlotter.validIndices(faultyIndices, thrusterCount);
                healthy = setdiff(1:thrusterCount, faulty);
                comparisonSet(layoutIndex).B = ...
                    comparisonSet(layoutIndex).B(:, healthy);
                comparisonSet(layoutIndex).name = [char(string(layoutSet(layoutIndex).name)), ' 理论控制能力'];
            end
            conditionText = RCPlotter.faultLabel(faultyIndices);
            colors = lines(numel(layoutSet));
            RCPlotter.drawControlEnvelopeAxis(forceAxes, params, comparisonSet, ...
                1:3, colors, [conditionText, '：力空间包络对比'], ...
                {'F_x / N', 'F_y / N', 'F_z / N'});
            RCPlotter.drawControlEnvelopeAxis(torqueAxes, params, comparisonSet, ...
                4:6, colors, [conditionText, '：力矩空间包络对比'], ...
                {'M_x / (N·m)', 'M_y / (N·m)', 'M_z / (N·m)'});
            axesList=[forceAxes,torqueAxes];
            for k=1:numel(layoutSet)
                capability=Reconfig_eval('continuous_capability',params,layoutSet(k).B,faultyIndices);
                for kind=1:2
                    ax=axesList(kind); rows=(1:3)+3*(kind-1); hold(ax,'on');
                    name=[char(string(layoutSet(k).name)),' 实际控制能力'];
                    color=0.7*colors(k,:);
                    if strcmp(capability.Model,'independent_continuous')
                        points=RCPlotter.controlEnvelopePoints(capability.TheoryGenerators(rows,:));
                        if size(points,1)>=4 && rank(points-mean(points,1),1e-9)>=3
                            faces=convhulln(points);
                            handle=patch(ax,'Vertices',points,'Faces',faces, ...
                                'FaceColor','none','EdgeColor',color,'LineWidth',1.2, ...
                                'LineStyle','--','DisplayName',[name,'（与理论重合）'], ...
                                'Tag','ActualContinuousEnvelope');
                        else
                            handle=scatter3(ax,points(:,1),points(:,2),points(:,3),25,color, ...
                                'filled','DisplayName',[name,'（与理论重合）'], ...
                                'Tag','ActualContinuousEnvelope');
                        end
                        note='独立连续分配：实际控制能力与理论控制能力重合';
                    else
                        projection=Reconfig_eval('continuous_projection',capability,rows);
                        handle=RCPlotter.drawContinuousPieces(ax,projection.Pieces,color,name);
                        handle.UserData=projection;
                        if projection.Convex
                            note='多轴固定比例联动；共用推力器的总占空比不超过1';
                        else
                            note='多轴联动分区包络；备用组选互斥，不跨分区填补空隙';
                        end
                    end
                    setappdata(handle,'ContinuousCapability',capability);
                    subtitle(ax,{'连续占空比；不计最小脉宽和调度时间',note},'FontSize',9);
                    legend(ax,'show','Location','best');
                    axis(ax,'equal'); view(ax,3); hold(ax,'off');
                end
            end
        end

        function plotControlCommandComparison(qualityAxes, errorAxes, ...
                comparison, faultyIndices)
            % 绘制控制指令对比。

            selected = RCPlotter.selectedFaultMetricCase( ...
                comparison, faultyIndices);
            conditionText = RCPlotter.faultLabel(faultyIndices);
            RCPlotter.drawLayoutMetricAxis(qualityAxes, ...
                selected.LayoutNames, selected.Original(:, 4), ...
                [conditionText, '：控制指令跟踪质量（越大越好）'], ...
                'J_t', true);
            if size(selected.Original, 2) >= 6
                errorValues = selected.Original(:, 6);
            else
                errorValues = max(0, 1 ./ max(selected.Original(:, 4), eps) - 1);
            end
            RCPlotter.drawLayoutMetricAxis(errorAxes, ...
                selected.LayoutNames, errorValues, ...
                [conditionText, '：平均相对指令误差（越小越好）'], ...
                '相对误差', false);
        end

        function plotEnergyConsumptionComparison(pulseAxes, scoreAxes, ...
                comparison, faultyIndices)
            % 绘制控制耗量对比。

            selected = RCPlotter.selectedFaultMetricCase( ...
                comparison, faultyIndices);
            conditionText = RCPlotter.faultLabel(faultyIndices);
            RCPlotter.drawLayoutMetricAxis(pulseAxes, ...
                selected.LayoutNames, selected.Original(:, 5), ...
                [conditionText, '：平均累计脉宽（越小越好）'], ...
                'J_f / s', false);
            RCPlotter.drawLayoutMetricAxis(scoreAxes, ...
                selected.LayoutNames, selected.Normalized(:, 4), ...
                [conditionText, '：归一化能量利用评价（越大越好）'], ...
                '归一化 J_f', true);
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

        function comparison = metricComparisonData(params, layoutSet, faultNumber, exactFaultSet)
            % 生成评价指标对比数据。

            faultNumber = max(0, min(round(faultNumber), params.Num));
            if nargin >= 4
                exactFaultSet = RCPlotter.normalizeFaultSet( ...
                    exactFaultSet, params.Num);
                faultNumber = numel(exactFaultSet);
            end
            [evalGrid, ~] = RCPlotter.evaluateGrid(params, layoutSet, faultNumber);
            evalSet = evalGrid(:, 1);
            referenceFaults = evalSet{1}.FaultSets;
            if nargin >= 4
                referenceFaults = {exactFaultSet};
            end
            caseCount = numel(referenceFaults);
            metricValues = zeros(caseCount, numel(layoutSet), 4);
            faultLabels = cell(1, caseCount);
            for caseIndex = 1:caseCount
                faultSet = RCPlotter.normalizeFaultSet( ...
                    referenceFaults{caseIndex}, params.Num);
                faultLabels{caseIndex} = RCPlotter.faultLabel(faultSet);
                for layoutIndex = 1:numel(layoutSet)
                    row = RCPlotter.findFaultRow( ...
                        evalSet{layoutIndex}.FaultSets, faultSet, params.Num);
                    if ~isempty(row)
                        metricValues(caseIndex, layoutIndex, :) = ...
                            evalSet{layoutIndex}.MetricRaw(row, :);
                    end
                end
            end
            comparison = struct();
            comparison.MetricValues = metricValues;
            comparison.FaultLabels = faultLabels;
            comparison.LayoutNames = arrayfun( ...
                @(item)char(string(item.name)), layoutSet, ...
                'UniformOutput', false);
            comparison.Evaluations = evalSet;
        end

        function result = allocationStrategyData(params, layoutSet, faultyThrusters)
            % 生成调用策略表格数据。

            axisNames = {'X', 'Y', 'Z'};
            rows = cell(0, 5);
            for layoutIndex = 1:numel(layoutSet)
                matrix = params.F_max * layoutSet(layoutIndex).B;
                for isOrbit = [true, false]
                    if isOrbit
                        controlType = '轨道控制';
                    else
                        controlType = '姿态控制';
                    end
                    for axisIndex = 1:3
                        for direction = [1, -1]
                            indices = RCPlotter.axisStrategyIndices(params, matrix, ...
                                faultyThrusters, axisIndex, direction, isOrbit);
                            if direction > 0
                                directionText = '+';
                            else
                                directionText = '-';
                            end
                            rows(end + 1, :) = {char(string(layoutSet(layoutIndex).name)), ...
                                controlType, [directionText, axisNames{axisIndex}], ...
                                mat2str(indices), numel(indices)};
                        end
                    end
                end
            end
            result = struct('Data', {rows}, 'ColumnNames', ...
                {{'布局方案', '控制类型', '轴向', '调用推力器', '台数'}});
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
                            rows(rowIndex, columns) = { ...
                                RCPlotter.indexListText(nominal), ...
                                RCPlotter.indexListText(faulty), ...
                                RCPlotter.faultSwitchText(faultyDetail)};
                            faultRows(rowIndex) = faultRows(rowIndex) || ...
                                any(ismember([nominal(:); faulty(:)], layoutFaults));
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
                'FaultRows', faultRows);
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

        function endpoints=continuousUnionEndpoints(endpoints)
            % 提取连续能力区域并集的端点。

            if isempty(endpoints), return; end
            tolerance=1e-9*max(1,max(abs(endpoints),[],'all'));
            endpoints(abs(endpoints)<tolerance)=0;
            lengths=vecnorm(endpoints);
            endpoints=endpoints(:,lengths>tolerance); lengths=lengths(lengths>tolerance);
            if isempty(endpoints), return; end
            directions=endpoints./lengths;
            [~,~,classes]=unique(round(directions'/1e-8),'rows');
            selected=zeros(1,max(classes));
            for j=1:max(classes)
                indices=find(classes==j); [~,longest]=max(lengths(indices));
                selected(j)=indices(longest);
            end
            endpoints=endpoints(:,selected);
        end

        function label = policyModeLabel(mode)
            % 生成调用策略名称。
            switch char(mode)
                case 'joint_optimization', label='联合优化复用';
                case {'asynchronous_time_division','task_book'}, label='异步分时复用';
                otherwise, label='同步分时复用';
            end
        end

        function result = policyComparisonData(params, layoutSet, faultCases)
            % 生成调用策略对比数据。

            columns={'布局','故障','调用策略','干扰力峰值/N','干扰力矩峰值/Nm', ...
                '力干扰/反向能力/%','力矩干扰/反向能力/%','力干扰是否超限','力矩干扰是否超限', ...
                '周期末干扰冲量/Ns','周期末干扰角冲量/Nms'};
            data=cell(3*numel(layoutSet)*numel(faultCases),numel(columns));
            evaluations=cell(numel(layoutSet),numel(faultCases)); row=0;
            for k=1:numel(layoutSet)
                for f=1:numel(faultCases)
                    report=Reconfig_eval('interference_comparison',params,layoutSet(k).B,faultCases{f});
                    evaluations{k,f}=report;
                    for strategy=1:3
                        v=report.Modes(strategy); row=row+1;
                        data(row,:)={char(string(layoutSet(k).name)),RCPlotter.faultLabel(faultCases{f}), ...
                            RCPlotter.policyModeLabel(v.Mode),v.ForcePeak,v.TorquePeak, ...
                            100*v.ForceRatio,100*v.TorqueRatio,v.ForceJudgment,v.TorqueJudgment, ...
                            v.EndForceImpulse,v.EndTorqueImpulse};
                    end
                end
            end

            order=[1:5,8,9,6,7,10,11]; columns=columns(order); data=data(:,order);
            result=struct('Data',{data},'ColumnNames',{columns},'Evaluations',{evaluations});
        end

        function result = legacyPolicyComparisonData(params, layoutSet, faultCases)
            % 生成旧版调用策略对比数据。
            [evalSet,~]=RCPlotter.evaluationCasesData(params,layoutSet,faultCases);
            columns={'布局','故障','调用策略','理论单轴力/N','理论单轴力矩/Nm', ...
                '时序验证力/N','时序验证力矩/Nm','时序验证方向/12','瞬时纯方向/12', ...
                '等脉宽2/4/6方向/12','参考通过/%','干扰力峰值/N', ...
                '干扰矩峰值/Nm','末端干扰冲量/Ns','末端干扰角冲量/Nms', ...
                '干扰力一阶矩/Ns²','干扰矩一阶矩/Nms²','平均总脉宽/s','耗量可比','实际单轴力/N','实际单轴力矩/Nm'};
            data=cell(numel(layoutSet)*numel(faultCases),numel(columns)); row=0;
            for k=1:numel(layoutSet)
                z=evalSet{k};
                for f=1:numel(faultCases)
                    row=row+1; v=z.Invocation(f); h=z.Hardware(f);
                    continuous=Reconfig_eval('switch_envelope',params,layoutSet(k).B,faultCases{f});
                    data(row,:)={char(string(layoutSet(k).name)),RCPlotter.faultLabel(faultCases{f}), ...
                        RCPlotter.policyModeLabel(z.PolicyMode),h.force_capacity,h.torque_capacity,v.force_capacity, ...
                        v.torque_capacity,nnz(v.axis_callable),nnz(v.strict_axis), ...
                        nnz(v.strict_equal_axis),100*v.reference_pass_rate, ...
                        v.peak_cross_force,v.peak_cross_torque,v.end_cross_force_impulse, ...
                        v.end_cross_torque_impulse,v.cross_force_first_moment, ...
                        v.cross_torque_first_moment,z.Jf(f),v.energy_valid, ...
                        continuous.ForceCapacity,continuous.TorqueCapacity};
                end
            end
            order=[1,2,3,20,4,21,5,8,11,9,10,6,7,12:19];
            columns=columns(order); data=data(:,order);
            result=struct('Data',{data},'ColumnNames',{columns},'Evaluations',{evalSet});
        end

        function result = singleFaultEvaluationData(params, layoutSet, faultCases)
            % 生成单台故障评价数据。

            if nargin < 3
                faultCases = [{[]}, num2cell(1:params.Num)];
                [evalGrid, raw] = RCPlotter.evaluateGrid(params, layoutSet, 1);
                evalSet = evalGrid(:, 1);
            else
                if ~iscell(faultCases)
                    faultCases = num2cell(faultCases(:)');
                end
                if isempty(faultCases)
                    faultCases = {[]};
                end
                faultCases = cellfun(@(item)RCPlotter.normalizeFaultSet( ...
                    item, params.Num), faultCases(:)', 'UniformOutput', false);
                [evalSet, raw] = RCPlotter.evaluationCasesData( ...
                    params, layoutSet, faultCases);
            end
            weights = RCPlotter.combinedWeight(raw, ...
                RCPlotter.ahpWeight(params, 4), RCPlotter.entropyWeight(raw));
            for layoutIndex = 1:numel(evalSet)
                evaluation = evalSet{layoutIndex};
                evaluation.Score = evaluation.MetricRaw * weights;
                evaluation.Weight = weights;
                evaluation = RCPlotter.applyReconfigStatus(evaluation);
                evalSet{layoutIndex} = evaluation;
            end

            columnNames = {'故障推力器编号'};
            for layoutIndex = 1:numel(layoutSet)
                columnNames{end + 1} = ...
                    [char(string(layoutSet(layoutIndex).name)), '-综合评价'];
            end
            data = cell(numel(faultCases) + 1, numel(columnNames));
            averages = zeros(1, numel(layoutSet));
            for layoutIndex = 1:numel(layoutSet)
                averages(layoutIndex) = mean(evalSet{layoutIndex}.Score, 'omitnan');
            end
            for rowIndex = 1:numel(faultCases)
                target = faultCases{rowIndex};
                if isempty(target)
                    data{rowIndex, 1} = uint32(0);
                elseif numel(target) == 1
                    data{rowIndex, 1} = uint32(target);
                else
                    data{rowIndex, 1} = RCPlotter.indexListText(target);
                end
                for layoutIndex = 1:numel(layoutSet)
                    row = RCPlotter.findFaultRow( ...
                        evalSet{layoutIndex}.FaultSets, target, params.Num);
                    if ~isempty(row)
                        data{rowIndex, layoutIndex + 1} = ...
                            evalSet{layoutIndex}.Score(row);
                    end
                end
            end
            averageRow = numel(faultCases) + 1;
            data{averageRow, 1} = '平均值';
            for layoutIndex = 1:numel(layoutSet)
                data{averageRow, layoutIndex + 1} = averages(layoutIndex);
            end
            weightText = sprintf( ...
                '组合权重：控制 %.3f，诊断 %.3f，跟踪 %.3f，能耗 %.3f', ...
                weights(1), weights(2), weights(3), weights(4));
            averageItems = arrayfun(@(index)sprintf('%s %.4f', ...
                char(string(layoutSet(index).name)), averages(index)), ...
                1:numel(layoutSet), 'UniformOutput', false);
            result = struct('Data', {data}, 'ColumnNames', {columnNames}, ...
                'Weight', weights, 'WeightText', weightText, ...
                'AverageText', strjoin(averageItems, ' | '), ...
                'Evaluations', {evalSet});
        end
    end

    methods (Static, Access = private)

        function count = scheduleThrusterCount(logData, controlCount)
            % 统计调度中的推力器数量。
            count = 0;
            if isfield(logData, 'Pulse_History') && ...
                    ~isempty(logData.Pulse_History)
                count = size(logData.Pulse_History, 1);
            end
            if count > 0
                return;
            end
            for cycleIndex = 1:controlCount
                schedule = logData.Pulse_Schedule_History{cycleIndex};
                if ~isstruct(schedule)
                    continue;
                end
                if isfield(schedule, 'axis_intervals') && ...
                        iscell(schedule.axis_intervals)
                    count = max(count, numel(schedule.axis_intervals));
                elseif isfield(schedule, 'intervals') && ...
                        iscell(schedule.intervals)
                    count = max(count, numel(schedule.intervals));
                end
            end
        end

        function intervals = axisIntervalsForThruster(schedule, thrusterIndex)
            % 提取指定推力器各轴的喷气区间。
            intervals = zeros(0, 3);
            if ~isstruct(schedule)
                return;
            end
            if isfield(schedule, 'axis_intervals') && ...
                    iscell(schedule.axis_intervals) && ...
                    numel(schedule.axis_intervals) >= thrusterIndex
                tagged = schedule.axis_intervals{thrusterIndex};
                if isnumeric(tagged) && size(tagged, 2) >= 3
                    intervals = tagged(:, 1:3);
                    return;
                end
            end

            if isfield(schedule, 'intervals') && ...
                    iscell(schedule.intervals) && ...
                    numel(schedule.intervals) >= thrusterIndex
                total = schedule.intervals{thrusterIndex};
                if isnumeric(total) && size(total, 2) >= 2
                    intervals = [total(:, 1:2), zeros(size(total, 1), 1)];
                end
            end
        end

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
            title(ax, RCPlotter.caseTitle(label, '3D轨迹与姿态'));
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
            title(ax, RCPlotter.caseTitle(label, ...
                [definition.name, '轨迹与姿态']));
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

        function selected = selectedFaultMetricCase(comparison, faultyIndices)
            % 提取选定故障工况的指标。
            if ~isstruct(comparison) || ...
                    ~isfield(comparison, 'Evaluations') || ...
                    isempty(comparison.Evaluations)
                error('RCPlotter:InvalidMetricComparison', ...
                    '评价结果中缺少不同布局的指标数据。');
            end
            targetFaults = unique(round(double(faultyIndices(:)')));
            targetFaults = targetFaults(targetFaults >= 1);
            layoutCount = numel(comparison.Evaluations);
            original = zeros(layoutCount, 6);
            normalized = zeros(layoutCount, 4);
            for layoutIndex = 1:layoutCount
                evaluation = comparison.Evaluations{layoutIndex};
                targetRow = [];
                for rowIndex = 1:numel(evaluation.FaultSets)
                    candidate = unique(round(double( ...
                        evaluation.FaultSets{rowIndex}(:)')));
                    candidate = candidate(candidate >= 1);
                    if isequal(candidate, targetFaults)
                        targetRow = rowIndex;
                        break;
                    end
                end
                if isempty(targetRow)
                    error('RCPlotter:MetricCaseMissing', ...
                        '评价结果中未找到故障工况“%s”。', ...
                        RCPlotter.faultLabel(targetFaults));
                end
                columnCount = min(size(evaluation.MetricOriginal, 2), 6);
                original(layoutIndex, 1:columnCount) = ...
                    evaluation.MetricOriginal(targetRow, 1:columnCount);
                normalized(layoutIndex, :) = ...
                    evaluation.MetricRaw(targetRow, 1:4);
            end
            selected = struct('LayoutNames', {comparison.LayoutNames}, ...
                'Original', original, 'Normalized', normalized);
        end

        function drawLayoutMetricAxis(ax, layoutNames, values, ...
                titleText, yLabelText, unitInterval)
            % 绘制布局评价指标坐标轴。
            RCPlotter.validateAxes(ax);
            values = double(values(:));
            layoutCount = numel(values);
            layoutNames = RCPlotter.normalizeLabels(layoutNames, layoutCount);
            cla(ax, 'reset');
            view(ax, 2);
            grid(ax, 'on');
            box(ax, 'on');
            colors = lines(max(1, layoutCount));
            barHandle = bar(ax, 1:layoutCount, values, 0.62, ...
                'FaceColor', 'flat', 'EdgeColor', [0.35, 0.35, 0.35]);
            barHandle.CData = colors(1:layoutCount, :);
            xticks(ax, 1:layoutCount);
            xticklabels(ax, layoutNames);
            xtickangle(ax, 15);
            xlim(ax, [0.35, max(1.65, layoutCount + 0.65)]);
            ylabel(ax, yLabelText);
            title(ax, titleText);
            finiteValues = values(isfinite(values) & values >= 0);
            if unitInterval
                ylim(ax, [0, 1.05]);
                labelOffset = 0.025;
            elseif isempty(finiteValues) || max(finiteValues) <= 0
                ylim(ax, [0, 1]);
                labelOffset = 0.025;
            else
                upperLimit = 1.18 * max(finiteValues);
                ylim(ax, [0, upperLimit]);
                labelOffset = 0.025 * upperLimit;
            end
            for index = 1:layoutCount
                if isfinite(values(index))
                    text(ax, index, values(index) + labelOffset, ...
                        sprintf('%.4g', values(index)), ...
                        'HorizontalAlignment', 'center', 'FontSize', 9);
                end
            end
        end

        function drawControlEnvelopeAxis(ax, params, layoutSet, ...
                componentRows, colors, titleText, axisLabels)
            % 绘制控制能力包络坐标轴。
            cla(ax, 'reset');
            hold(ax, 'on');
            grid(ax, 'on');
            box(ax, 'on');
            plotHandles = gobjects(1, numel(layoutSet));
            layoutNames = cell(1, numel(layoutSet));
            for layoutIndex = 1:numel(layoutSet)
                matrix = params.F_max * layoutSet(layoutIndex).B(componentRows, :);
                points = RCPlotter.controlEnvelopePoints(matrix);
                color = colors(layoutIndex, :);
                layoutNames{layoutIndex} = char(string(layoutSet(layoutIndex).name));
                centered = points - mean(points, 1);
                if size(points, 1) >= 4 && rank(centered, 1e-9) >= 3
                    try
                        faces = convhulln(points);
                    catch
                        faces = convhulln(points, {'QJ'});
                    end
                    plotHandles(layoutIndex) = patch(ax, ...
                        'Vertices', points, 'Faces', faces, ...
                        'FaceColor', color, 'FaceAlpha', 0.14, ...
                        'EdgeColor', color, 'EdgeAlpha', 0.45, ...
                        'LineWidth', 0.8, 'DisplayName', layoutNames{layoutIndex});
                else
                    plotHandles(layoutIndex) = scatter3(ax, ...
                        points(:, 1), points(:, 2), points(:, 3), 18, color, ...
                        'filled', 'DisplayName', layoutNames{layoutIndex});
                end
            end
            plot3(ax, 0, 0, 0, 'ko', 'MarkerSize', 4, ...
                'MarkerFaceColor', 'k', 'HandleVisibility', 'off');
            xlabel(ax, axisLabels{1});
            ylabel(ax, axisLabels{2});
            zlabel(ax, axisLabels{3});
            title(ax, titleText);
            axis(ax, 'equal');
            view(ax, 3);
            legend(ax, plotHandles, layoutNames, 'Location', 'best');
            hold(ax, 'off');
        end

        function points = controlEnvelopePoints(matrix)
            % 生成控制能力包络点。
            thrusterCount = size(matrix, 2);
            if thrusterCount == 0, points=zeros(1,size(matrix,1)); return; end
            if thrusterCount <= 16
                states = dec2bin(0:(2^thrusterCount - 1)) - '0';
                points = (matrix * states')';
            else
                sampleCount = max(1800, 120 * thrusterCount);
                sampleIndex = (0:(sampleCount - 1))';
                z = 1 - 2 * (sampleIndex + 0.5) / sampleCount;
                azimuth = pi * (3 - sqrt(5)) * sampleIndex;
                radius = sqrt(max(0, 1 - z.^2));
                directions = [radius .* cos(azimuth), ...
                    radius .* sin(azimuth), z];
                active = directions * matrix >= 0;
                points = (matrix * double(active)')';
                points = [points; zeros(1, 3); sum(matrix, 2)'];
            end
            tolerance = max(1, max(abs(points), [], 'all')) * 1e-10;
            points = unique(round(points / tolerance) * tolerance, 'rows');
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

        function [evalSet, raw] = evaluationCasesData(params, layoutSet, faultCases)
            % 提取各评价工况的数据。
            faultNumbers = unique(cellfun(@numel, faultCases));
            if any(faultNumbers > 0)
                faultNumbers = faultNumbers(faultNumbers > 0);
            end
            [evalGrid, ~] = RCPlotter.evaluateGrid(params, layoutSet, faultNumbers);
            evalSet = cell(numel(layoutSet), 1);
            caseCount = numel(faultCases);
            for layoutIndex = 1:numel(layoutSet)
                original = zeros(caseCount, 6);
                controlSix = zeros(caseCount, 1);
                pickedInv=cell(caseCount,1); pickedHardware=cell(caseCount,1);
                pickedContinuous=cell(caseCount,1);
                for caseIndex = 1:caseCount
                    target = faultCases{caseIndex};
                    faultIndex = find(faultNumbers == numel(target), 1);
                    if isempty(target)
                        faultIndex = 1;
                    end
                    evaluation = evalGrid{layoutIndex, faultIndex};
                    row = RCPlotter.findFaultRow( ...
                        evaluation.FaultSets, target, params.Num);
                    if isempty(row)
                        error('RCPlotter:MissingFaultCase', ...
                            '布局“%s”缺少%s评价。', ...
                            char(string(layoutSet(layoutIndex).name)), ...
                            RCPlotter.faultLabel(target));
                    end
                    original(caseIndex, :) = evaluation.MetricOriginal(row, :);
                    pickedInv{caseIndex}=evaluation.Invocation(row);
                    pickedHardware{caseIndex}=evaluation.Hardware(row);
                    pickedContinuous{caseIndex}=evaluation.ContinuousJudgment.Invocation(row);
                    if isfield(evaluation, 'Jc6')
                        controlSix(caseIndex) = evaluation.Jc6(row);
                    end
                end
                selected = struct();
                selected.FaultSets = faultCases(:);
                selected.Jc = original(:, 1:2);
                selected.Jo = original(:, 3);
                selected.Jt = original(:, 4);
                selected.Jf = original(:, 5);
                selected.Jc6 = controlSix;
                selected.Invocation=vertcat(pickedInv{:});
                selected.Hardware=vertcat(pickedHardware{:});
                selected.ContinuousJudgment=struct('FaultSets',{faultCases(:)}, ...
                    'Invocation',vertcat(pickedContinuous{:}));
                selected.PolicyMode=evaluation.PolicyMode;
                selected.ReferenceScale=evaluation.ReferenceScale;
                selected.Raw = struct('JcForce', original(:, 1), ...
                    'JcTorque', original(:, 2), 'JoAngle', original(:, 3), ...
                    'JtQuality', original(:, 4), 'JfPulse', original(:, 5), ...
                    'JtError', original(:, 6));
                evalSet{layoutIndex} = selected;
            end
            [evalSet, raw] = RCPlotter.normalizeEvalSet(evalSet, params.Num);
        end

        function [evalGrid, raw] = evaluateGrid(params, layoutSet, faultNumbers)
            % 计算布局与故障组合的评价数据。
            if isempty(layoutSet)
                error('RCPlotter:EmptyLayoutSet', '至少需要一个布局方案。');
            end
            faultNumbers = unique(round(faultNumbers(:)'));
            faultNumbers = faultNumbers(faultNumbers >= 0 & faultNumbers <= params.Num);
            if isempty(faultNumbers)
                error('RCPlotter:InvalidFaultNumber', ...
                    '故障数量必须在0至推力器总数之间。');
            end

            evalGrid = cell(numel(layoutSet), numel(faultNumbers));
            raw = zeros(0, 4);
            for faultIndex = 1:numel(faultNumbers)
                faultNumber = faultNumbers(faultIndex);
                evalSet = cell(numel(layoutSet), 1);
                for layoutIndex = 1:numel(layoutSet)
                    matrix = layoutSet(layoutIndex).B;
                    layoutParams = params;
                    layoutParams.Num = size(matrix, 2);
                    if faultNumber > layoutParams.Num
                        error('RCPlotter:FaultNumberTooLarge', ...
                            '故障数量不能大于布局“%s”的推力器总数。', ...
                            char(string(layoutSet(layoutIndex).name)));
                    end
                    evaluation = Reconfig_eval(layoutParams, matrix, faultNumber);
                    evalSet{layoutIndex} = evaluation;
                end
                [evalSet, rawNormalized] = RCPlotter.normalizeEvalSet(evalSet, params.Num);
                for layoutIndex = 1:numel(layoutSet)
                    evaluation = evalSet{layoutIndex};
                    rowCount = size(evaluation.MetricRaw, 1);
                    evaluation.Score = nan(rowCount, 1);
                    evaluation.Weight = nan(4, 1);
                    evaluation.IsReconfig = false(rowCount, 1);
                    evaluation.Status = strings(rowCount, 1);
                    evalGrid{layoutIndex, faultIndex} = evaluation;
                end
                raw = [raw; rawNormalized];
            end
        end

        function [evalSet, raw] = normalizeEvalSet(evalSet, maximumIndex)
            % 归一化评价数据集合。
            originalSize = size(evalSet);
            evalList = evalSet(:);
            for layoutIndex = 1:numel(evalList)
                evaluation = evalList{layoutIndex};
                evaluation.MetricOriginal = RCPlotter.extractRawMetrics(evaluation);
                evaluation.MetricRaw = zeros(size(evaluation.MetricOriginal, 1), 4);
                evalList{layoutIndex} = evaluation;
            end
            if isempty(evalList)
                raw = zeros(0, 4);
                evalSet = reshape(evalList, originalSize);
                return;
            end

            allOriginal = zeros(0, 6);
            for layoutIndex = 1:numel(evalList)
                rows=evalList{layoutIndex}.MetricOriginal;
                if isfield(evalList{layoutIndex},'Invocation')
                    rows(~[evalList{layoutIndex}.Invocation.energy_valid],5)=NaN;
                end
                allOriginal = [allOriginal; rows];
            end
            forceRef = RCPlotter.bestBenefitRef(allOriginal(:, 1));
            torqueRef = RCPlotter.bestBenefitRef(allOriginal(:, 2));
            diagnosticRef = RCPlotter.bestBenefitRef(allOriginal(:, 3));
            trackingRef = RCPlotter.bestBenefitRef(allOriginal(:, 4));
            energyRef = RCPlotter.bestCostRef(allOriginal(:, 5));

            referenceFaultSets = evalList{1}.FaultSets;
            for caseIndex = 1:numel(referenceFaultSets)
                target = RCPlotter.normalizeFaultSet( ...
                    referenceFaultSets{caseIndex}, maximumIndex);
                for layoutIndex = 1:numel(evalList)
                    evaluation = evalList{layoutIndex};
                    row = RCPlotter.findFaultRow( ...
                        evaluation.FaultSets, target, maximumIndex);
                    if isempty(row)
                        continue;
                    end
                    original = evaluation.MetricOriginal(row, :);
                    evaluation.MetricRaw(row, :) = [ ...
                        min(RCPlotter.normalizeBenefit(original(1), forceRef), ...
                            RCPlotter.normalizeBenefit(original(2), torqueRef)), ...
                        RCPlotter.normalizeBenefit(original(3), diagnosticRef), ...
                        RCPlotter.normalizeBenefit(original(4), trackingRef), ...
                        RCPlotter.normalizeCost(original(5), energyRef)];
                    if isfield(evaluation,'Invocation') && ~evaluation.Invocation(row).energy_valid
                        evaluation.MetricRaw(row,4)=0;
                    end
                    evalList{layoutIndex} = evaluation;
                end
            end

            raw = zeros(0, 4);
            for layoutIndex = 1:numel(evalList)
                faultRows = ~cellfun(@isempty, evalList{layoutIndex}.FaultSets);
                raw = [raw; evalList{layoutIndex}.MetricRaw(faultRows, :)];
            end
            evalSet = reshape(evalList, originalSize);
        end

        function raw = extractRawMetrics(evaluation)
            % 提取原始评价指标。
            rowCount = numel(evaluation.FaultSets);
            raw = zeros(rowCount, 6);
            if isfield(evaluation, 'Raw') && isfield(evaluation.Raw, 'JcForce')
                raw(:, 1) = RCPlotter.vectorOrZero(evaluation.Raw.JcForce, rowCount);
            elseif isfield(evaluation, 'Jc') && size(evaluation.Jc, 2) >= 1
                raw(:, 1) = RCPlotter.vectorOrZero(evaluation.Jc(:, 1), rowCount);
            end
            if isfield(evaluation, 'Raw') && isfield(evaluation.Raw, 'JcTorque')
                raw(:, 2) = RCPlotter.vectorOrZero(evaluation.Raw.JcTorque, rowCount);
            elseif isfield(evaluation, 'Jc') && size(evaluation.Jc, 2) >= 2
                raw(:, 2) = RCPlotter.vectorOrZero(evaluation.Jc(:, 2), rowCount);
            else
                raw(:, 2) = raw(:, 1);
            end
            if isfield(evaluation, 'Raw') && isfield(evaluation.Raw, 'JoAngle')
                raw(:, 3) = RCPlotter.vectorOrZero(evaluation.Raw.JoAngle, rowCount);
            elseif isfield(evaluation, 'Jo')
                raw(:, 3) = RCPlotter.vectorOrZero(evaluation.Jo, rowCount);
            end
            if isfield(evaluation, 'Raw') && isfield(evaluation.Raw, 'JtQuality')
                raw(:, 4) = RCPlotter.vectorOrZero(evaluation.Raw.JtQuality, rowCount);
            elseif isfield(evaluation, 'Jt')
                raw(:, 4) = RCPlotter.vectorOrZero(evaluation.Jt, rowCount);
            end
            if isfield(evaluation, 'Raw') && isfield(evaluation.Raw, 'JfPulse')
                raw(:, 5) = RCPlotter.vectorOrZero(evaluation.Raw.JfPulse, rowCount);
            elseif isfield(evaluation, 'Jf')
                raw(:, 5) = RCPlotter.vectorOrZero(evaluation.Jf, rowCount);
            end
            if isfield(evaluation, 'Raw') && isfield(evaluation.Raw, 'JtError')
                raw(:, 6) = RCPlotter.vectorOrZero(evaluation.Raw.JtError, rowCount);
            end
        end

        function value = vectorOrZero(value, count)
            % 读取向量或返回零向量。
            value = value(:);
            result = zeros(count, 1);
            itemCount = min(count, numel(value));
            result(1:itemCount) = value(1:itemCount);
            result(~isfinite(result)) = 0;
            value = result;
        end

        function value = bestBenefitRef(values)
            % 选取效益型指标的归一化参考值。
            values = values(isfinite(values) & values > 0);
            if isempty(values)
                value = 0;
            else
                value = max(values);
            end
        end

        function value = bestCostRef(values)
            % 选取成本型指标的归一化参考值。
            values = values(isfinite(values) & values >= 0);
            if isempty(values)
                value = NaN;
            else
                value = min(values);
            end
        end

        function value = normalizeBenefit(value, reference)
            % 归一化效益型指标。
            if ~isfinite(value) || value <= 0 || ...
                    ~isfinite(reference) || reference <= 1e-12
                value = 0;
            else
                value = max(0, min(1, value / reference));
            end
        end

        function value = normalizeCost(value, reference)
            % 归一化成本型指标。
            if ~isfinite(value) || value < 0 || ~isfinite(reference)
                value = 0;
            elseif reference <= 1e-12
                value = double(value <= 1e-12);
            else
                value = max(0, min(1, reference / max(value, 1e-12)));
            end
        end

        function faultSet = normalizeFaultSet(faultSet, maximumIndex)
            % 规范故障推力器集合。
            faultSet = unique(round(double(faultSet(:)')));
            faultSet = faultSet(faultSet >= 1 & faultSet <= maximumIndex);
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

        function row = findFaultRow(faultSets, targetSet, maximumIndex)
            % 查找故障工况对应的数据行。
            targetSet = RCPlotter.normalizeFaultSet(targetSet, maximumIndex);
            row = [];
            for index = 1:numel(faultSets)
                candidate = RCPlotter.normalizeFaultSet(faultSets{index}, maximumIndex);
                if isequal(candidate, targetSet)
                    row = index;
                    return;
                end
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

        function weights = ahpWeight(params, count)
            % 计算层次分析法权重。
            if isfield(params, 'reconfig_ahp_weight') && ...
                    ~isempty(params.reconfig_ahp_weight)
                weights = params.reconfig_ahp_weight(:);
                if numel(weights) == count && all(isfinite(weights)) && ...
                        sum(max(weights, 0)) > 1e-12
                    weights = max(weights, 0);
                    weights = weights / sum(weights);
                    return;
                end
            end
            if isfield(params, 'reconfig_ahp_matrix') && ...
                    ~isempty(params.reconfig_ahp_matrix)
                matrix = params.reconfig_ahp_matrix;
            else
                matrix = [1, 2, 2, 3; 1/2, 1, 2, 2; ...
                    1/2, 1/2, 1, 2; 1/3, 1/2, 1/2, 1];
            end
            if ~isequal(size(matrix), [count, count]) || ...
                    any(~isfinite(matrix(:))) || any(matrix(:) <= 0)
                weights = ones(count, 1) / count;
                return;
            end
            weights = prod(matrix, 2).^(1 / count);
            weights = weights / sum(weights);
        end

        function weights = entropyWeight(data)
            % 计算熵权法权重。
            [rowCount, columnCount] = size(data);
            if columnCount == 0
                weights = zeros(0, 1);
                return;
            elseif rowCount <= 1
                weights = ones(columnCount, 1) / columnCount;
                return;
            end
            weights = zeros(columnCount, 1);
            data(~isfinite(data) | data < 0) = 0;
            for column = 1:columnCount
                total = sum(data(:, column));
                if total > 1e-12
                    probability = data(:, column) / total;
                else
                    probability = ones(rowCount, 1) / rowCount;
                end
                probability = probability(probability > 1e-12);
                weights(column) = 1 + ...
                    sum(probability .* log(probability)) / log(rowCount);
            end
            if sum(weights) > 1e-12
                weights = weights / sum(weights);
            else
                weights = ones(columnCount, 1) / columnCount;
            end
        end

        function weights = combinedWeight(data, subjective, objective)
            % 计算组合评价权重。
            columnCount = size(data, 2);
            if columnCount == 0
                weights = zeros(0, 1);
                return;
            end
            subjective = subjective(:);
            objective = objective(:);
            if numel(subjective) ~= columnCount || numel(objective) ~= columnCount
                weights = ones(columnCount, 1) / columnCount;
                return;
            end
            squareSums = sum(data.^2, 1)';
            if sum(squareSums) < 1e-12
                weights = 0.5 * (subjective + objective);
            else
                matrix = diag(max(squareSums, 1e-12));
                rightSide = 0.5 * (subjective + objective) .* squareSums;
                unit = ones(columnCount, 1);
                solution = [matrix, unit; unit', 0] \ [rightSide; 1];
                weights = solution(1:columnCount);
            end
            weights(~isfinite(weights) | weights < 0) = 0;
            if sum(weights) < 1e-12
                weights = ones(columnCount, 1) / columnCount;
            else
                weights = weights / sum(weights);
            end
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

        function plotBodyProjection(ax, projectionAxes, halfSize)
            % 绘制飞行器平面投影。
            xHalf = halfSize(projectionAxes(1));
            yHalf = halfSize(projectionAxes(2));
            bodyX = [-xHalf, xHalf, xHalf, -xHalf];
            bodyY = [-yHalf, -yHalf, yHalf, yHalf];
            patch(ax, bodyX, bodyY, [0.8, 0.8, 0.8], ...
                'FaceAlpha', 0.18, 'EdgeColor', [0.6, 0.6, 0.6], ...
                'LineWidth', 1.0);
        end

        function plotThrusterGroup2D(ax, r, directions, indices, ...
                projectionAxes, markerColor, arrowColor, lineStyle)
            % 绘制推力器组的二维投影。
            if isempty(indices)
                return;
            end
            plot(ax, r(projectionAxes(1), indices), ...
                r(projectionAxes(2), indices), 'o', 'MarkerSize', 5, ...
                'MarkerFaceColor', markerColor, 'MarkerEdgeColor', 'k');
            quiver(ax, r(projectionAxes(1), indices), ...
                r(projectionAxes(2), indices), ...
                directions(projectionAxes(1), indices), ...
                directions(projectionAxes(2), indices), 0.35, ...
                'Color', arrowColor, 'LineWidth', 1.2, ...
                'LineStyle', lineStyle, 'MaxHeadSize', 0.8);
        end

        function plotProjectionLabels(ax, r, projectionAxes, xLimits, yLimits)
            % 绘制投影图的推力器编号。
            points = r(projectionAxes, :);
            sideFlag = ones(1, size(points, 2));
            sideFlag(points(1, :) < 0) = -1;
            sideFlag(abs(points(1, :)) < 1e-9 & points(2, :) < 0) = -1;
            sideGap = max(0.32, 0.18 * diff(xLimits));
            labelX = [xLimits(1) + sideGap, xLimits(2) - sideGap];

            for sideValue = [-1, 1]
                indices = find(sideFlag == sideValue);
                if isempty(indices)
                    continue;
                end
                labelY = RCPlotter.spreadLabelY(points(2, indices), yLimits, 0.18);
                xPosition = labelX(1 + (sideValue > 0));
                for localIndex = 1:numel(indices)
                    text(ax, xPosition, labelY(localIndex), ...
                        sprintf('%d', indices(localIndex)), ...
                        'HorizontalAlignment', 'center', ...
                        'VerticalAlignment', 'middle', 'FontSize', 9, ...
                        'FontWeight', 'bold', 'Color', 'k');
                end
            end
        end

        function labelY = spreadLabelY(desiredY, limits, minimumGap)
            % 调整标签纵向位置以减少重叠。
            [sortedY, order] = sort(desiredY(:));
            if isempty(sortedY)
                labelY = sortedY;
                return;
            end
            lowerLimit = limits(1) + 0.12;
            upperLimit = limits(2) - 0.12;
            sortedY = max(lowerLimit, min(upperLimit, sortedY));
            for index = 2:numel(sortedY)
                sortedY(index) = max(sortedY(index), ...
                    sortedY(index - 1) + minimumGap);
            end
            overflow = sortedY(end) - upperLimit;
            if overflow > 0
                sortedY = sortedY - overflow;
            end
            for index = numel(sortedY)-1:-1:1
                sortedY(index) = min(sortedY(index), ...
                    sortedY(index + 1) - minimumGap);
            end
            underflow = lowerLimit - sortedY(1);
            if underflow > 0
                sortedY = sortedY + underflow;
            end
            labelY = zeros(size(sortedY));
            labelY(order) = sortedY;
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

        function value = getStructField(data, name, defaultValue)
            % 读取结构体字段。
            if isstruct(data) && isfield(data, name) && ~isempty(data.(name))
                value = data.(name);
            else
                value = defaultValue;
            end
        end
    end
end
