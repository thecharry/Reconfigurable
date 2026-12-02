function Run_RCDesigner
    rootDir=fileparts(mfilename('fullpath'));
    required={'Get_params.m','Optim_Algorithm.m','Reconfig_eval.m', ...
        'Thruster_invocation.m','Closedloop_sim.m','RCPlotter.m'};
    for index=1:numel(required)
        if ~isfile(fullfile(rootDir,required{index}))
            error('RCDesigner:MissingFile','软件文件缺失：%s。请完整解压试用包。',required{index});
        end
    end
    if ~isfile(fullfile(rootDir,'RCDesignerPrototype.m'))
        error('RCDesigner:MissingInterface','缺少同目录下的界面代码RCDesignerPrototype.m。');
    end
    functions={'linprog','intlinprog','fmincon'};
    for index=1:numel(functions)
        if exist(functions{index},'file')~=2
            error('RCDesigner:MissingToolbox', ...
                '缺少函数%s；请安装Optimization Toolbox。',functions{index});
        end
    end
    addpath(rootDir,'-begin');
    clear RCDesignerPrototype
    rehash;
    RCDesignerPrototype;
end
