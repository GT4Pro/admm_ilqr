function candidates = generate_candidates(x0, scenario, constraints, N, dt)
% GENERATE_CANDIDATES
% 实现 BPHTO 论文 Algorithm 1: Sampling Points Generation
% 
% 输入:
%   x0: 自车当前状态 [x; y; theta; v]
%   scenario: 包含车道信息、期望速度
%   constraints: 包含障碍物预测 (constraints.obstacles)
%   N, dt: 规划步数和步长
%
% 输出:
%   candidates: 结构体数组，包含 x_ref, v_target_end, semantic_info

    % --- 参数提取 ---
    v_curr = x0(4);
    p_x_curr = x0(1);
    p_y_curr = x0(2);
    v_desired = scenario.v_desired;
    
    % 运动学限制
    a_max = constraints.u_max(1);
    a_min = constraints.u_min(1); 
    
    % --- Step 1: 横向目标生成 (Algorithm 1, Line 6) ---
    % 论文公式 (29): P_y,g = p*_y,g + delta_y 
    % 这里的 delta_y 对应 [-lane, 0, +lane]
    % 为了简化，我们直接取三条车道的中心作为候选 y_g
    
    % 找到离当前位置最近的车道索引
    [~, current_lane_idx] = min(abs(scenario.lane_centers - p_y_curr));
    
    % 定义战术意图: [保持, 左变道, 右变道]
    % 注意：根据道路边界剪裁 [cite: 336]
    candidate_lanes = [];
    candidate_types = {};
    
    % 1. 保持当前车道 (Keep Lane)
    candidate_lanes(end+1) = scenario.lane_centers(current_lane_idx);
    candidate_types{end+1} = 'Keep';
    
    % 2. 左变道 (如果存在)
    if current_lane_idx < length(scenario.lane_centers)
        candidate_lanes(end+1) = scenario.lane_centers(current_lane_idx + 1);
        candidate_types{end+1} = 'LaneChangeLeft';
    end
    
    % 3. 右变道 (如果存在)
    if current_lane_idx > 1
        candidate_lanes(end+1) = scenario.lane_centers(current_lane_idx - 1);
        candidate_types{end+1} = 'LaneChangeRight';
    end
    
    candidates = [];
    
    % --- Step 2 & 3: 纵向目标生成与安全检查 (Algorithm 1, Line 7-10) ---
    
    % 计算最大理论可达距离 (基于 Double S 或 梯形速度规划)
    % 这里使用简化的运动学公式：假设以最大舒适加速度加速/减速到 v_desired
    T_horizon = N * dt;
    
    % 理想情况下的纵向位移 delta_x_ideal
    % 如果当前速度 < 期望速度，尝试加速；否则维持或减速
    if v_curr < v_desired
        % 假设匀加速
        t_acc = (v_desired - v_curr) / a_max;
        t_acc = min(t_acc, T_horizon);
        dist_ideal = v_curr * t_acc + 0.5 * a_max * t_acc^2 + v_desired * (T_horizon - t_acc);
    elseif v_curr > v_desired
        % 假设匀减速
        t_dec = (v_curr - v_desired) / abs(a_min);
        t_dec = min(t_dec, T_horizon);
        dist_ideal = v_curr * t_dec + 0.5 * a_min * t_dec^2 + v_desired * (T_horizon - t_dec);
    else
        % 假设匀速 (或减速，视情况而定)
        dist_ideal = v_curr * T_horizon; 
    end
    
    delta_dx_step = 5.0; % 安全回退的步长 (m)
    min_dist = v_curr * T_horizon * 0.2; % 最低距离阈值，防止退到负数
    
    for i = 1:length(candidate_lanes)
        y_g = candidate_lanes(i);
        type = candidate_types{i};
        
        % 初始纵向目标 [cite: 362]
        x_g = p_x_curr + dist_ideal;
        
        % === Algorithm 1, Line 9: While Unsafe do ===
        % 检查目标点 (x_g, y_g) 在 T_horizon 时刻是否安全
        is_safe = false;
        safety_iter = 0;
        
        while ~is_safe && x_g > (p_x_curr + min_dist)
            is_safe = true; % 假设安全
            
            % 遍历所有障碍物
            for obs_idx = 1:length(constraints.obstacles)
                obs = constraints.obstacles(obs_idx);
                
                % 获取障碍物在 N 步时的预测位置 [cite: 349]
                % obs.prediction 结构: [x; y; theta] x N
                if isfield(obs, 'prediction') && ~isempty(obs.prediction)
                    obs_x_N = obs.prediction(1, end);
                    obs_y_N = obs.prediction(2, end);
                else
                    % 静态障碍物
                    obs_x_N = obs.x;
                    obs_y_N = obs.y;
                end
                
                % 计算安全检测函数 h_D [cite: 367-368]
                % h = (px - ox)^2/a^2 + (py - oy)^2/b^2 - 1
                % 注意：这里使用的是基于椭圆的安全检查
                dx = x_g - obs_x_N;
                dy = y_g - obs_y_N;
                
                % 简单的椭圆检测 (a, b 在 generate_obstacles 中定义)
                val = (dx / obs.a)^2 + (dy / obs.b)^2;
                
                if val < 1.05 % 留一点余量，< 1 表示碰撞
                    is_safe = false;
                    break; % 只要撞到一个就不安全
                end
            end
            
            % === Algorithm 1, Line 9: Decrease ... with constant interval ===
            if ~is_safe
                x_g = x_g - delta_dx_step;
                safety_iter = safety_iter + 1;
            end
        end
        
        % 如果减速到最低限度仍不安全（例如目标车道被完全堵死），则标记该候选无效
        % 但 BPHTO 通常会生成所有同伦类，交给优化器去处理。
        % 这里我们保留它，但可以通过 v_target 区分
        
        % --- 生成参考轨迹 ---
        % 根据最终确定的 (x_g, y_g) 生成平滑参考线
        % 最终期望速度 v_target (用于 Initial Guess)
        % 简单的估算: v_end = dist / T_horizon * coeff
        % 或者更精确地：如果发生了回退，说明需要减速
        
        if safety_iter > 0
            % 触发了安全回退，说明是 "Yield" 模式
            % 目标速度设为低速，或者设为障碍物的速度（如果有感知）
            % 简单起见，根据距离反推平均速度
            v_target_end = (x_g - p_x_curr) / T_horizon;
            tag = [type, '_Yield'];
        else
            % 没触发回退，保持期望速度
            v_target_end = v_desired;
            tag = [type, '_Cruise'];
        end
        
        % 生成参考轨迹 (使用五次多项式或简单的插值)
        % 为了给 iLQR 好的指引，我们生成一个连接 (x0) 到 (xg, yg, vg) 的轨迹
        ref_traj = generate_quintic_reference(x0, [x_g; y_g; 0; v_target_end], N, dt);
        
        % 存入结构体
        cand.id = i;
        cand.name = tag;
        cand.x_ref = ref_traj;
        cand.v_target = v_target_end; % 这个参数将传给 generate_initial_trajectory
        cand.y_target = y_g;
        
        candidates = [candidates, cand];
    end
end

function ref_traj = generate_quintic_reference(start_state, end_state, N, dt)
    % 简单的五次多项式规划，用于生成参考线 x_ref
    % start_state: [x; y; theta; v]
    % end_state: [x; y; theta; v]
    
    T = N * dt;
    t = 0:dt:T;
    
    % 纵向规划 (x)
    xs = start_state(1); vxs = start_state(4)*cos(start_state(3)); axs = 0;
    xe = end_state(1); vxe = end_state(4)*cos(end_state(3)); axe = 0;
    coeffs_x = get_quintic_coeffs(xs, vxs, axs, xe, vxe, axe, T);
    
    % 横向规划 (y)
    ys = start_state(2); vys = start_state(4)*sin(start_state(3)); ays = 0;
    ye = end_state(2); vye = end_state(4)*sin(end_state(3)); aye = 0;
    coeffs_y = get_quintic_coeffs(ys, vys, ays, ye, vye, aye, T);
    
    % 生成轨迹
    ref_x = polyval(coeffs_x, t);
    ref_y = polyval(coeffs_y, t);
    
    % 计算 theta 和 v
    ref_vx = polyval(polyder(coeffs_x), t);
    ref_vy = polyval(polyder(coeffs_y), t);
    ref_theta = atan2(ref_vy, ref_vx);
    ref_v = sqrt(ref_vx.^2 + ref_vy.^2);
    
    ref_traj = [ref_x; ref_y; ref_theta; ref_v];
end

function coeffs = get_quintic_coeffs(xs, vxs, axs, xe, vxe, axe, T)
    % 解五次多项式系数 p(t) = c0 + c1*t + ... + c5*t^5
    A = [0, 0, 0, 0, 0, 1;
         T^5, T^4, T^3, T^2, T, 1;
         0, 0, 0, 0, 1, 0;
         5*T^4, 4*T^3, 3*T^2, 2*T, 1, 0;
         0, 0, 0, 2, 0, 0;
         20*T^3, 12*T^2, 6*T, 2, 0, 0];
         
    b = [xs; xe; vxs; vxe; axs; axe];
    coeffs = A \ b;
    coeffs = flipud(coeffs); % Matlab polyval 需要高次在前
end