function [ctrl_state, ui_next] = hil_alos3d_controller_step(t_curr, prm, ctrl_state, nav_out, gyro_meas, custom_cfg)
%% HIL_ALOS3D_CONTROLLER_STEP.M
% Module 4: Bộ dẫn đường dòng ngắm thích nghi 3 chiều (ALOS3D) và Bộ điều khiển trượt
% tích phân (ISMC Heading + PID Pitch) khép vòng trực tiếp từ nghiệm ước lượng của C2000.

p_hat     = nav_out.p_hat;
theta_hat = nav_out.theta_hat;
psi_hat   = nav_out.psi_hat;
ctrl_prm  = prm.ctrl_prm;
wpt       = prm.wpt;
h         = prm.h;

if all(p_hat == 0) && t_curr < 3.0
    delta_r = 0;
    delta_s = 0;
    ctrl_state.n_p = 1300;
else
    Delta_h_act = ctrl_prm.Delta_h;
    Delta_v_act = ctrl_prm.Delta_v;
    R_sw_act    = ctrl_prm.R_switch;
    if isfield(prm, 'mission_info')
        if t_curr <= prm.mission_info.t_phase1_end
            Delta_h_act = 18.0; Delta_v_act = 10.0; R_sw_act = 14.0;
        elseif t_curr > prm.mission_info.t_phase1_end && t_curr <= prm.mission_info.t_phase2_end
            Delta_h_act = 16.0; Delta_v_act = 8.0; R_sw_act = 12.0;
        else
            Delta_h_act = 25.0; Delta_v_act = 20.0; R_sw_act = 15.0;
        end
    end

    [psi_ref, theta_ref] = ALOS3D( ...
        p_hat(1), p_hat(2), p_hat(3), ...
        Delta_h_act, Delta_v_act, ctrl_prm.gamma_h, ctrl_prm.gamma_v, ...
        ctrl_prm.M_theta, h, R_sw_act, wpt);

    [ctrl_state.theta_d, ctrl_state.q_d] = LOSobserver(ctrl_state.theta_d, ctrl_state.q_d, theta_ref, h, ctrl_prm.K_f);
    [ctrl_state.psi_d,   ctrl_state.r_d] = LOSobserver(ctrl_state.psi_d,   ctrl_state.r_d,   psi_ref,   h, ctrl_prm.K_f);
    ctrl_state.r_d = sat_local(ctrl_state.r_d, ctrl_prm.r_max);

    delta_r = integralSMCheading(psi_hat, gyro_meas(3), ctrl_state.psi_d, ctrl_state.r_d, ctrl_prm.a_d, ...
        ctrl_prm.K_d, ctrl_prm.K_sigma, 1, ctrl_prm.phi_b, ctrl_prm.K_yaw, ctrl_prm.T_yaw, h);
    delta_r = sat_local(delta_r, ctrl_prm.delta_max);

    ctrl_state.theta_int = ctrl_state.theta_int + h * ssa_local(theta_hat - ctrl_state.theta_d);
    delta_s = -ctrl_prm.Kp_theta * ssa_local(theta_hat - ctrl_state.theta_d) ...
              - ctrl_prm.Kd_theta * gyro_meas(2) ...
              - ctrl_prm.Ki_theta * ctrl_state.theta_int;
    delta_s = sat_local(delta_s, ctrl_prm.delta_max);

    curr_wp_idx = ctrl_state.curr_wp_idx;
    if isstruct(custom_cfg) && isfield(custom_cfg, 'speed_profile_fn') && ~isempty(custom_cfg.speed_profile_fn)
        n_d = custom_cfg.speed_profile_fn(t_curr, curr_wp_idx);
    elseif isfield(wpt, 'speed') && numel(wpt.speed) >= curr_wp_idx
        n_d = sat_local(round(wpt.speed(curr_wp_idx) * 870), ctrl_prm.n_max);
    else
        n_d = 1300;
    end
    if ctrl_state.n_p < n_d
        ctrl_state.n_p = ctrl_state.n_p + ctrl_prm.n_rate;
    elseif ctrl_state.n_p > n_d
        ctrl_state.n_p = ctrl_state.n_p - ctrl_prm.n_rate;
    end
    ctrl_state.n_p = sat_local(ctrl_state.n_p, ctrl_prm.n_max);

    if curr_wp_idx < length(wpt.pos.x)
        dist_curr = norm([p_hat(1) - wpt.pos.x(curr_wp_idx); ...
                          p_hat(2) - wpt.pos.y(curr_wp_idx); ...
                          p_hat(3) - wpt.pos.z(curr_wp_idx)]);
        if curr_wp_idx > 1
            v_leg = [wpt.pos.x(curr_wp_idx) - wpt.pos.x(curr_wp_idx-1); ...
                     wpt.pos.y(curr_wp_idx) - wpt.pos.y(curr_wp_idx-1); ...
                     wpt.pos.z(curr_wp_idx) - wpt.pos.z(curr_wp_idx-1)];
        else
            v_leg = [wpt.pos.x(2) - wpt.pos.x(1); ...
                     wpt.pos.y(2) - wpt.pos.y(1); ...
                     wpt.pos.z(2) - wpt.pos.z(1)];
        end
        v_to_curr = [p_hat(1) - wpt.pos.x(curr_wp_idx); ...
                     p_hat(2) - wpt.pos.y(curr_wp_idx); ...
                     p_hat(3) - wpt.pos.z(curr_wp_idx)];
        passed_plane = (dot(v_to_curr, v_leg) >= 0 && dist_curr < ctrl_prm.R_switch * 3);
        if (dist_curr < ctrl_prm.R_switch) || passed_plane
            ctrl_state.curr_wp_idx = curr_wp_idx + 1;
        end
    end
end

ui_next = [delta_r; -delta_s; ctrl_state.n_p];
end

function z = sat_local(x, x_max)
z = min(max(x, -x_max), x_max);
end

function angle = ssa_local(angle)
angle = mod(angle + pi, 2*pi) - pi;
end
