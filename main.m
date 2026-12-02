% 启动同步后的可重构性设计软件。
Run_RCDesigner;

%{
%% 原布局闭环仿真入口（不依赖历史优化数据）
clear; clc; close all;
params=Get_params();
params.true_faults=[];
params.alloc_mode='synchronous_time_division';
sim_cfg_override=struct('faulty_time',1000);
log_orig=Closedloop_sim(params,params.B_all,sim_cfg_override);
log_orig.B_all=params.B_all;
layout_set=struct('name','原布局','B',params.B_all,'r',params.r_all);
Plot_results(log_orig,[],[],params,[],[],layout_set);
% 新的遗传算法布局可在软件中导入、判断及仿真比较，不再固定加载旧结果。

%}
