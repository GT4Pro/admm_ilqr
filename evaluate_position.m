function [p, v, a] = evaluate_position(S, v0, a0, p0, t)
    % 处理 target_position_solver 的复合轨迹
    % S 包含: Pa, Pb, tpb, tc
    
    % 1. 加速阶段 (Pa)
    if t <= S.tpb
        [p, v, a] = get_state_at_t(v0, a0, p0, S.Pa, t);
        return;
    end
    
    % 计算第一阶段结束状态 (作为后续阶段的基础)
    % 注意：这里需要重新计算一次 endpoint，或者在 S 中存储这些中间状态以加速
    [p_end_a, v_end_a, ~] = get_state_at_t(v0, a0, p0, S.Pa, S.tpb);
    
    % 2. 巡航阶段 (Cruise)
    if t <= (S.tpb + S.tc)
        dt_cruise = t - S.tpb;
        a = 0; 
        v = v_end_a; % 匀速
        p = p_end_a + v * dt_cruise;
        return;
    end
    
    % 计算巡航结束状态
    p_end_cruise = p_end_a + v_end_a * S.tc;
    
    % 3. 减速阶段 (Pb)
    % Pb 是以 (vc, 0) 为起点计算的相对轨迹
    dt_dec = t - (S.tpb + S.tc);
    
    % Pb 的初始状态: 速度 v_end_a (即 vc), 加速度 0, 位置 p_end_cruise
    [p, v, a] = get_state_at_t(v_end_a, 0, p_end_cruise, S.Pb, dt_dec);
end