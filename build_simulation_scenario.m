function [scenario, constraints, x0] = build_simulation_scenario(dt, N)
% BUILD_SIMULATION_SCENARIO 构建三车道动静态障碍物场景
%
% 输出:
%   scenario: 包含车道中心线、参考速度等环境信息
%   constraints: 包含障碍物结构体、物理约束
%   x0: 自车初始状态

    % --- 1. 道路几何 (三车道, 宽4m) ---
    % Lane 1 (Right): y = -4
    % Lane 2 (Center): y = 0
    % Lane 3 (Left): y = 4
    scenario.lane_centers = [-4.0, 0.0, 4.0];
    scenario.lane_width = 4.0;
    
    % --- 2. 自车初始状态 ---
    % 位于中车道，速度 10/s
    % x0 = [x; y; theta; v]
    x0 = [0.0; 0.0; 0.0; 10.0];
    
    % --- 3. 障碍物生成 (混合动静态) ---
    % 定义障碍物结构: x, y, length, width, theta, vx, vy
    % 这里的定义参考了论文中对 NGSIM/IDM 数据集的描述 [cite: 639-646]
    
    % Obs 1: 中车道前方慢车 (迫使减速或变道)
    % 位置: x=40, y=0, v=5 m/s (比自车慢)
    obs1 = struct('x', 40.0, 'y', 0.0, 'length', 4.5, 'width', 2.0, 'theta', 0.0, 'vx', 5.0, 'vy', 0.0);
    
    % Obs 2: 左车道并行或后方快速来车 (封锁左侧变道，测试博弈/让行)
    % 位置: x=0, y=4, v=10 m/s (并排)
    obs2 = struct('x', 0.0, 'y', 4.0, 'length', 4.5, 'width', 2.0, 'theta', 0.0, 'vx', 10.0, 'vy', 0.0);
    
    % Obs 3: 右车道前方很远的静态障碍 (或者是慢车)
    % 位置: x=80, y=-4, v=0 m/s
    obs3 = struct('x', 80.0, 'y', -4.0, 'length', 4.5, 'width', 2.0, 'theta', 0.0, 'vx', 0.0, 'vy', 0.0);
    
    raw_obs_list = [obs1, obs2, obs3];
    
    % 自车尺寸 (用于膨胀障碍物)
    ego_size.length = 4.5;
    ego_size.width = 2.0;
    
    % 生成预测轨迹和安全椭圆 (利用之前的 generate_obstacles 函数)
    constraints.obstacles = generate_obstacles(raw_obs_list, ego_size, dt, N);
    
    % --- 4. 物理约束 ---
    constraints.u_min = [-3.0; -0.5]; % [acc_min; steer_min]
    constraints.u_max = [ 2.0;  0.5]; % [acc_max; steer_max]
    
    % 场景元数据
    scenario.v_desired = 10.0; % 期望巡航速度

    scenario.ego_size = ego_size;
end