#pragma once

// AxisGroup batch 4 frame/pose/kinematics implementation.
// Included by group.h after AxisGroup is complete.

namespace plcopen::core::axis
{

inline rt::ErrorCode AxisGroup::set_workpiece_frame(double x, double y, double z, double rot_z)
{
    return set_workpiece_frame_rpy(x, y, z, 0.0, 0.0, rot_z);
}

inline rt::ErrorCode AxisGroup::set_workpiece_frame_rpy(double x,
                                      double y,
                                      double z,
                                      double roll,
                                      double pitch,
                                      double yaw)
{
    if(status_ != GroupStatus::standby || !queue_.empty() || !std::isfinite(x) ||
       !std::isfinite(y) || !std::isfinite(z) || !std::isfinite(roll) ||
       !std::isfinite(pitch) || !std::isfinite(yaw)) {
        return rt::ErrorCode::invalid_argument;
    }
    cancel_tracking();
    pose_frames_.workpiece_frame_ = geom::make_rpy_transform(x, y, z, roll, pitch, yaw);
    const double echo[6] = {x, y, z, roll, pitch, yaw};
    for(int i = 0; i < 6; ++i) {
        pose_frames_.workpiece_frame_rpy_[i] = echo[i];
    }
    return rt::ErrorCode::ok;
}

inline rt::ErrorCode AxisGroup::set_tool_transform_rpy(double x,
                                     double y,
                                     double z,
                                     double roll,
                                     double pitch,
                                     double yaw)
{
    if(numbered_tool_mode_) return rt::ErrorCode::precondition_failed;
    if(status_ != GroupStatus::standby || !queue_.empty() || !std::isfinite(x) ||
       !std::isfinite(y) || !std::isfinite(z) || !std::isfinite(roll) ||
       !std::isfinite(pitch) || !std::isfinite(yaw)) {
        return rt::ErrorCode::invalid_argument;
    }
    pose_frames_.pose_tool_ = geom::make_rpy_transform(x, y, z, roll, pitch, yaw);
    pose_frames_.pose_tool_inverse_ = geom::invert(pose_frames_.pose_tool_);
    const double echo[6] = {x, y, z, roll, pitch, yaw};
    for(int i = 0; i < 6; ++i) {
        pose_frames_.tool_transform_rpy_[i] = echo[i];
    }
    return rt::ErrorCode::ok;
}

inline rt::ErrorCode AxisGroup::set_pose_kinematics(const kin::PoseKinematics *plugin,
                                  double min_singularity_margin,
                                  double max_joint_step)
{
    if(status_ != GroupStatus::standby || !queue_.empty() ||
       !std::isfinite(min_singularity_margin) || min_singularity_margin < 0.0 ||
       !std::isfinite(max_joint_step) || max_joint_step <= 0.0) {
        return rt::ErrorCode::invalid_argument;
    }
    if(plugin != nullptr && (pose_frames_.kinematics_ != nullptr ||
                             axes_.size() < 6 || axes_.size() > MaxAxes ||
                             plugin->joint_count() != axes_.size())) {
        return rt::ErrorCode::invalid_argument;
    }
    pose_frames_.pose_kinematics_ = plugin;
    pose_frames_.pose_min_margin_ = min_singularity_margin;
    pose_frames_.pose_max_joint_step_ = max_joint_step;
    pose_frames_.translation_path_differential_ = nullptr;
    return rt::ErrorCode::ok;
}

inline void AxisGroup::workpiece_frame_rpy(double out[6]) const
{
    for(int i = 0; i < 6; ++i) {
        out[i] = pose_frames_.workpiece_frame_rpy_[i];
    }
}

inline void AxisGroup::tool_transform_rpy(double out[6]) const
{
    for(int i = 0; i < 6; ++i) {
        out[i] = pose_frames_.tool_transform_rpy_[i];
    }
}

inline geom::Vec3 AxisGroup::tool_offset() const
{
    return pose_frames_.tool_offset_;
}

inline rt::ErrorCode AxisGroup::read_cartesian(CoordSystem cs,
                             PositionSource source,
                             GroupPosition &out,
                             bool *gimbal_lock) const
{
    if(gimbal_lock != nullptr) {
        *gimbal_lock = false;
    }
    switch(cs) {
    case CoordSystem::acs:
    case CoordSystem::mcs:
    case CoordSystem::pcs:
        break;
    default:
        return rt::ErrorCode::unsupported;
    }
    if(axes_.size() == 0 || status_ == GroupStatus::disabled) {
        return rt::ErrorCode::invalid_argument;
    }
    out.size = axes_.size();
    double joints[MaxAxes] = {};
    for(std::size_t i = 0; i < axes_.size(); ++i) {
        const AxisSnapshot &snapshot = axes_[i]->snapshot();
        joints[i] = source == PositionSource::actual ? snapshot.actual_position
                                                     : snapshot.command_position;
        out.value[i] = joints[i];
    }
    if(cs == CoordSystem::acs) {
        return rt::ErrorCode::ok;
    }

    if(pose_frames_.pose_kinematics_ != nullptr) {
        kin::Pose6 flange{};
        pose_frames_.pose_kinematics_->forward(joints, flange);
        geom::RigidTransform pose{};
        pose.translation = geom::Vec3{flange.position[0], flange.position[1],
                                      flange.position[2]};
        for(int i = 0; i < 3; ++i) {
            for(int j = 0; j < 3; ++j) {
                pose.rotation[i][j] = flange.rotation[i][j];
            }
        }
        const geom::RigidTransform &tool = active_tool_transform_applies()
                                               ? pose_frames_.active_pose_tool_
                                               : pose_frames_.pose_tool_;
        pose = geom::compose(pose, tool);
        if(cs == CoordSystem::pcs) {
            pose = geom::compose(geom::invert(pose_frames_.workpiece_frame_), pose);
        }
        out.value[0] = pose.translation.x;
        out.value[1] = pose.translation.y;
        out.value[2] = pose.translation.z;
        double roll = 0.0;
        double pitch = 0.0;
        double yaw = 0.0;
        const bool gimbal = geom::extract_rpy(pose.rotation, roll, pitch, yaw);
        out.value[3] = roll;
        out.value[4] = pitch;
        out.value[5] = yaw;
        if(gimbal_lock != nullptr) {
            *gimbal_lock = gimbal;
        }
        return rt::ErrorCode::ok;
    }

    geom::Vec3 point{};
    if(pose_frames_.kinematics_ != nullptr) {
        const rt::ErrorCode forwarded =
            pose_frames_.kinematics_->forward(joints, axes_.size(), point);
        if(forwarded != rt::ErrorCode::ok) {
            return forwarded;
        }
    } else {
        point = cartesian_part(out);
    }
    point = point + (active_tool_transform_applies() ? pose_frames_.active_tool_offset_
                                                     : pose_frames_.tool_offset_);
    if(cs == CoordSystem::pcs) {
        point = geom::transform_point(geom::invert(pose_frames_.workpiece_frame_), point);
    }
    store_cartesian_part(out, point);
    return rt::ErrorCode::ok;
}

inline rt::ErrorCode AxisGroup::read_cartesian_twist_from_joints(
    CoordSystem cs,
    const GroupPosition &joints,
    const GroupPosition &joint_velocities,
    CartesianTwist &out) const
{
    switch(cs) {
    case CoordSystem::acs:
    case CoordSystem::mcs:
    case CoordSystem::pcs:
        break;
    default:
        return rt::ErrorCode::unsupported;
    }
    if(axes_.empty() || status_ == GroupStatus::disabled ||
       joints.size != axes_.size() || joint_velocities.size != axes_.size() ||
       !finite(joints) || !finite(joint_velocities)) {
        return rt::ErrorCode::invalid_argument;
    }
    if(cs == CoordSystem::acs) {
        CartesianTwist acs{};
        acs.linear.x = joint_velocities.value[0];
        acs.linear.y = axes_.size() > 1 ? joint_velocities.value[1] : 0.0;
        acs.linear.z = axes_.size() > 2 ? joint_velocities.value[2] : 0.0;
        acs.angular.x = axes_.size() > 3 ? joint_velocities.value[3] : 0.0;
        acs.angular.y = axes_.size() > 4 ? joint_velocities.value[4] : 0.0;
        acs.angular.z = axes_.size() > 5 ? joint_velocities.value[5] : 0.0;
        out = acs;
        return rt::ErrorCode::ok;
    }

    // Scale-stable Euclidean norm of joint velocity vector.
    double max_dq = 0.0;
    for(std::size_t i = 0; i < axes_.size(); ++i) {
        const double a = std::fabs(joint_velocities.value[i]);
        if(a > max_dq) max_dq = a;
    }
    if(max_dq == 0.0) {
        out = CartesianTwist{};
        return rt::ErrorCode::ok;
    }

    geom::Vec3 v_mcs{};
    geom::Vec3 w_mcs{};
    bool resolved_analytic = false;
    if(pose_frames_.pose_kinematics_ == nullptr && pose_frames_.kinematics_ == nullptr) {
        v_mcs = {joint_velocities.value[0],
                 axes_.size() > 1 ? joint_velocities.value[1] : 0.0,
                 axes_.size() > 2 ? joint_velocities.value[2] : 0.0};
        resolved_analytic = true;
    } else if(pose_frames_.pose_kinematics_ == nullptr &&
              pose_frames_.translation_path_differential_ != nullptr) {
        const rt::ErrorCode fv_rc =
            pose_frames_.translation_path_differential_->forward_velocity(
                joints.value.data(), joint_velocities.value.data(), axes_.size(), v_mcs);
        if(fv_rc == rt::ErrorCode::ok) {
            resolved_analytic = true;
        } else if(fv_rc != rt::ErrorCode::unsupported) {
            return fv_rc;
        }
    }
    if(!resolved_analytic) {
        double scaled_sq = 0.0;
        for(std::size_t i = 0; i < axes_.size(); ++i) {
            const double r = joint_velocities.value[i] / max_dq;
            scaled_sq += r * r;
        }
        const double root = std::sqrt(scaled_sq);
        const double dq_norm = max_dq * root;
        if(!std::isfinite(dq_norm)) {
            return rt::ErrorCode::invalid_argument;
        }
        if(dq_norm <= 1e-15) {
            out = CartesianTwist{};
            return rt::ErrorCode::ok;
        }
        constexpr double Step = 1e-7;
        const double scale = dq_norm / (2.0 * Step);
        if(!std::isfinite(scale)) {
            return rt::ErrorCode::invalid_argument;
        }
        double q_plus[MaxAxes] = {};
        double q_minus[MaxAxes] = {};
        for(std::size_t i = 0; i < axes_.size(); ++i) {
            const double dir = (joint_velocities.value[i] / max_dq) / root;
            q_plus[i] = joints.value[i] + Step * dir;
            q_minus[i] = joints.value[i] - Step * dir;
        }
        if(pose_frames_.pose_kinematics_ != nullptr) {
            const geom::RigidTransform &tool = active_tool_transform_applies()
                                                   ? pose_frames_.active_pose_tool_
                                                   : pose_frames_.pose_tool_;
            auto eval_tcp = [&](const double *q, geom::RigidTransform &tcp) {
                kin::Pose6 flange{};
                pose_frames_.pose_kinematics_->forward(q, flange);
                geom::RigidTransform fl{};
                fl.translation = {flange.position[0], flange.position[1], flange.position[2]};
                for(int r = 0; r < 3; ++r) {
                    for(int c = 0; c < 3; ++c) {
                        fl.rotation[r][c] = flange.rotation[r][c];
                    }
                }
                tcp = geom::compose(fl, tool);
            };
            // Exactly 2 forward() calls (spec §2 #11): spatial relative rotation
            // R_plus * R_minus^T = exp(2*h*[w_mcs]_x) + O(h^3).
            geom::RigidTransform t_plus{};
            geom::RigidTransform t_minus{};
            eval_tcp(q_plus, t_plus);
            eval_tcp(q_minus, t_minus);

            v_mcs = (t_plus.translation - t_minus.translation) * scale;
            double r_sp[3][3] = {};
            for(int r = 0; r < 3; ++r) {
                for(int c = 0; c < 3; ++c) {
                    r_sp[r][c] = t_plus.rotation[r][0] * t_minus.rotation[c][0] +
                                 t_plus.rotation[r][1] * t_minus.rotation[c][1] +
                                 t_plus.rotation[r][2] * t_minus.rotation[c][2];
                }
            }
            w_mcs = {
                0.5 * (r_sp[2][1] - r_sp[1][2]) * scale,
                0.5 * (r_sp[0][2] - r_sp[2][0]) * scale,
                0.5 * (r_sp[1][0] - r_sp[0][1]) * scale,
            };
        } else {
            geom::Vec3 p_plus{};
            geom::Vec3 p_minus{};
            const rt::ErrorCode r1 =
                pose_frames_.kinematics_->forward(q_plus, axes_.size(), p_plus);
            if(r1 != rt::ErrorCode::ok) {
                return r1;
            }
            const rt::ErrorCode r2 =
                pose_frames_.kinematics_->forward(q_minus, axes_.size(), p_minus);
            if(r2 != rt::ErrorCode::ok) {
                return r2;
            }
            v_mcs = (p_plus - p_minus) * scale;
        }
    }

    CartesianTwist result{v_mcs, w_mcs};
    if(cs == CoordSystem::pcs) {
        const geom::RigidTransform inv_wp = geom::invert(pose_frames_.workpiece_frame_);
        result.linear = geom::transform_rotate(inv_wp, v_mcs);
        result.angular = geom::transform_rotate(inv_wp, w_mcs);
    }
    if(!std::isfinite(result.linear.x) || !std::isfinite(result.linear.y) ||
       !std::isfinite(result.linear.z) || !std::isfinite(result.angular.x) ||
       !std::isfinite(result.angular.y) || !std::isfinite(result.angular.z)) {
        return rt::ErrorCode::invalid_argument;
    }
    out = result;
    return rt::ErrorCode::ok;
}

inline rt::ErrorCode AxisGroup::command_member_velocities(GroupPosition &velocities) const
{
    velocities = GroupPosition{};
    velocities.size = axes_.size();
    if(status_ == GroupStatus::disabled || status_ == GroupStatus::errorstop ||
       status_ == GroupStatus::standby || status_ == GroupStatus::interrupted) {
        return rt::ErrorCode::ok;
    }
    if(direct_path_.direct_active_ || jog_active_ || group_sync_active_) {
        for(std::size_t i = 0; i < axes_.size(); ++i) {
            velocities.value[i] = axes_[i]->snapshot().command_velocity;
        }
        return rt::ErrorCode::ok;
    }
    if(joint_window_.active_ && !joint_window_.segments_.empty()) {
        // Analytical chain-rule derivative dq/ds = B'(u) * du/ds matching the
        // executor's exact piecewise-linear cumulative-table inversion u(s) in
        // sample_window_node (u = (low + (s - S_low)/(S_{low+1} - S_low)) / M,
        // hence du/ds = 1 / (M * (S_{low+1} - S_low))).
        auto eval_blend_ds_derivative = [&](const WindowNode &node, double s_val,
                                            std::array<double, MaxAxes> &dq_ds) {
            dq_ds.fill(0.0);
            const double clamped =
                s_val < 0.0 ? 0.0
                            : (s_val > node.curve_length ? node.curve_length : s_val);
            std::size_t low = 0;
            for(std::size_t k = 1; k < BlendTableSize; ++k) {
                if(node.cumulative[k] >= clamped) {
                    low = k - 1;
                    break;
                }
                low = k - 1;
            }
            const double seg_l = node.cumulative[low + 1] - node.cumulative[low];
            if(!(seg_l > 0.0)) {
                return;
            }
            const double frac = (clamped - node.cumulative[low]) / seg_l;
            const double inv_m = 1.0 / static_cast<double>(BlendTableSize - 1);
            const double u = (static_cast<double>(low) + frac) * inv_m;
            const double du_ds = inv_m / seg_l;
            const double v = 1.0 - u;
            const double v2 = v * v;
            const double u2 = u * u;
            const double d1w0 = 5.0 * v2 * v2;
            const double d1w1 = 20.0 * v2 * v * u;
            const double d1w2 = 30.0 * v2 * u2;
            const double d1w3 = 20.0 * v * u2 * u;
            const double d1w4 = 5.0 * u2 * u2;
            for(std::size_t i = 0; i < axes_.size(); ++i) {
                const double e0 = node.ctrl[1][i] - node.ctrl[0][i];
                const double e1 = node.ctrl[2][i] - node.ctrl[1][i];
                const double e2 = node.ctrl[3][i] - node.ctrl[2][i];
                const double e3 = node.ctrl[4][i] - node.ctrl[3][i];
                const double e4 = node.ctrl[5][i] - node.ctrl[4][i];
                const double bp =
                    e0 * d1w0 + e1 * d1w1 + e2 * d1w2 + e3 * d1w3 + e4 * d1w4;
                dq_ds[i] = bp * du_ds;
            }
        };

        if(joint_window_.stopping_) {
            const otg::State1D halt = otg::sample(
                joint_window_.stop_profile_,
                rt::CycleTick::from_cycles(joint_window_.tick_));
            double remaining = joint_window_.stop_origin_ + halt.position;
            bool in_curve = joint_window_.in_curve_;
            std::size_t idx = joint_window_.index_;
            while(idx < joint_window_.segments_.size()) {
                const WindowSegment &seg = joint_window_.segments_[idx];
                if(!in_curve) {
                    const double len = seg.line_length();
                    if(remaining <= len || idx + 1 >= joint_window_.segments_.size()) {
                        if(seg.kind == WindowKind::arc && seg.full_length > 0.0) {
                            const double s = remaining < 0.0 ? 0.0
                                                             : (remaining > seg.full_length
                                                                    ? seg.full_length
                                                                    : remaining);
                            const geom::Vec3 d = geom::path_derivative(seg.arc_geom, s);
                            velocities.value[0] = d.x * halt.velocity;
                            velocities.value[1] = d.y * halt.velocity;
                            for(std::size_t i = 2; i < axes_.size(); ++i) {
                                velocities.value[i] =
                                    ((seg.target[i] - seg.entry[i]) / seg.full_length) *
                                    halt.velocity;
                            }
                        } else {
                            for(std::size_t i = 0; i < axes_.size(); ++i) {
                                velocities.value[i] = seg.dir[i] * halt.velocity;
                            }
                        }
                        return rt::ErrorCode::ok;
                    }
                    remaining -= len;
                    if(seg.node.has_curve) {
                        in_curve = true;
                    } else {
                        ++idx;
                    }
                } else {
                    if(remaining <= seg.node.curve_length && seg.node.curve_length > 0.0) {
                        std::array<double, MaxAxes> dq_ds{};
                        eval_blend_ds_derivative(seg.node, remaining, dq_ds);
                        for(std::size_t i = 0; i < axes_.size(); ++i) {
                            velocities.value[i] = dq_ds[i] * halt.velocity;
                        }
                        return rt::ErrorCode::ok;
                    }
                    remaining -= seg.node.curve_length;
                    in_curve = false;
                    ++idx;
                }
            }
            return rt::ErrorCode::ok;
        }
        const WindowSegment &seg = joint_window_.segments_[joint_window_.index_];
        double s_live = 0.0;
        double v_live = 0.0;
        double a_live = 0.0;
        window_live_state(s_live, v_live, a_live);
        if(joint_window_.in_curve_ && seg.node.curve_length > 0.0) {
            std::array<double, MaxAxes> dq_ds{};
            eval_blend_ds_derivative(seg.node, s_live, dq_ds);
            for(std::size_t i = 0; i < axes_.size(); ++i) {
                velocities.value[i] = dq_ds[i] * v_live;
            }
            return rt::ErrorCode::ok;
        }
        if(seg.kind == WindowKind::arc && seg.full_length > 0.0) {
            const double s =
                s_live < 0.0 ? 0.0 : (s_live > seg.full_length ? seg.full_length : s_live);
            const geom::Vec3 d = geom::path_derivative(seg.arc_geom, s);
            velocities.value[0] = d.x * v_live;
            velocities.value[1] = d.y * v_live;
            for(std::size_t i = 2; i < axes_.size(); ++i) {
                velocities.value[i] =
                    ((seg.target[i] - seg.entry[i]) / seg.full_length) * v_live;
            }
            return rt::ErrorCode::ok;
        }
        for(std::size_t i = 0; i < axes_.size(); ++i) {
            velocities.value[i] = seg.dir[i] * v_live;
        }
        return rt::ErrorCode::ok;
    }
    // Solve instantaneous joint velocity dq from analytical Cartesian twist
    // xi = (v_tcp, w_tcp) via the scale-adaptive geometric Jacobian J(q)*dq = xi
    // (minimum-norm J^T (J J^T)^{-1} xi for redundant N > 6). Avoids fixed-ds
    // 2-IK differencing cancellation at large offsets and numerical-IK jitter.
    auto solve_cartesian_joint_velocities =
        [&](bool is_pose, geom::Vec3 v_tcp, geom::Vec3 w_tcp,
            GroupPosition &dq_out) -> rt::ErrorCode {
        if(v_tcp.x == 0.0 && v_tcp.y == 0.0 && v_tcp.z == 0.0 &&
           w_tcp.x == 0.0 && w_tcp.y == 0.0 && w_tcp.z == 0.0) {
            return rt::ErrorCode::ok;
        }
        if(!std::isfinite(v_tcp.x) || !std::isfinite(v_tcp.y) || !std::isfinite(v_tcp.z) ||
           !std::isfinite(w_tcp.x) || !std::isfinite(w_tcp.y) || !std::isfinite(w_tcp.z)) {
            return rt::ErrorCode::invalid_argument;
        }
        const std::size_t n = axes_.size();
        if(!is_pose && pose_frames_.kinematics_ == nullptr) {
            dq_out.value[0] = v_tcp.x;
            if(n > 1) dq_out.value[1] = v_tcp.y;
            if(n > 2) dq_out.value[2] = v_tcp.z;
            return rt::ErrorCode::ok;
        }
        auto solve_linear_system = [](int dim, double a[6][6], double b[6],
                                      double x[6]) -> bool {
            double max_diag = 0.0;
            for(int r = 0; r < dim; ++r) {
                if(!std::isfinite(a[r][r]) || !std::isfinite(b[r])) {
                    return false;
                }
                const double d = std::fabs(a[r][r]);
                if(d > max_diag) max_diag = d;
            }
            if(!(max_diag > 1e-24)) {
                return false;
            }
            const double piv_tol = 1e-12 * max_diag;
            for(int col = 0; col < dim; ++col) {
                int piv_row = col;
                double best = std::fabs(a[col][col]);
                for(int r = col + 1; r < dim; ++r) {
                    const double v = std::fabs(a[r][col]);
                    if(v > best) {
                        best = v;
                        piv_row = r;
                    }
                }
                if(!std::isfinite(best) || best <= piv_tol) {
                    return false;
                }
                if(piv_row != col) {
                    for(int c = col; c < dim; ++c) {
                        const double tmp = a[col][c];
                        a[col][c] = a[piv_row][c];
                        a[piv_row][c] = tmp;
                    }
                    const double tb = b[col];
                    b[col] = b[piv_row];
                    b[piv_row] = tb;
                }
                const double diag = a[col][col];
                for(int r = col + 1; r < dim; ++r) {
                    const double factor = a[r][col] / diag;
                    a[r][col] = 0.0;
                    for(int c = col + 1; c < dim; ++c) {
                        a[r][c] -= factor * a[col][c];
                    }
                    b[r] -= factor * b[col];
                }
            }
            for(int r = dim - 1; r >= 0; --r) {
                double sum = b[r];
                for(int c = r + 1; c < dim; ++c) {
                    sum -= a[r][c] * x[c];
                }
                x[r] = sum / a[r][r];
                if(!std::isfinite(x[r])) {
                    return false;
                }
            }
            return true;
        };

        double q_cur[MaxAxes] = {};
        double q_plus[MaxAxes] = {};
        double q_minus[MaxAxes] = {};
        for(std::size_t i = 0; i < n; ++i) {
            q_cur[i] = axes_[i]->snapshot().command_position;
            if(!std::isfinite(q_cur[i])) {
                return rt::ErrorCode::invalid_argument;
            }
            q_plus[i] = q_cur[i];
            q_minus[i] = q_cur[i];
        }

        constexpr double kMachineEps = 2.220446049250313e-16;
        constexpr double kMaxStep = 1.0e-2;
        if(is_pose && pose_frames_.pose_kinematics_ != nullptr) {
            double jac[6][MaxAxes] = {};
            const geom::RigidTransform &tool = pose_frames_.active_pose_tool_;
            auto eval_pose_col = [&](std::size_t col_j, double h_step,
                                     double col_out[6],
                                     double &noise_out) -> rt::ErrorCode {
                q_plus[col_j] = q_cur[col_j] + h_step;
                q_minus[col_j] = q_cur[col_j] - h_step;
                const double span = q_plus[col_j] - q_minus[col_j];
                if(!std::isfinite(span) || !(span > 0.0)) {
                    q_plus[col_j] = q_cur[col_j];
                    q_minus[col_j] = q_cur[col_j];
                    return rt::ErrorCode::invalid_argument;
                }
                kin::Pose6 fp{}, fm{};
                pose_frames_.pose_kinematics_->forward(q_plus, fp);
                pose_frames_.pose_kinematics_->forward(q_minus, fm);
                q_plus[col_j] = q_cur[col_j];
                q_minus[col_j] = q_cur[col_j];

                geom::RigidTransform tp{}, tm{};
                tp.translation = {fp.position[0], fp.position[1], fp.position[2]};
                tm.translation = {fm.position[0], fm.position[1], fm.position[2]};
                for(int r = 0; r < 3; ++r) {
                    for(int c = 0; c < 3; ++c) {
                        tp.rotation[r][c] = fp.rotation[r][c];
                        tm.rotation[r][c] = fm.rotation[r][c];
                    }
                }
                tp = geom::compose(tp, tool);
                tm = geom::compose(tm, tool);
                const double inv_span = 1.0 / span;
                col_out[0] = (tp.translation.x - tm.translation.x) * inv_span;
                col_out[1] = (tp.translation.y - tm.translation.y) * inv_span;
                col_out[2] = (tp.translation.z - tm.translation.z) * inv_span;
                const double mx = std::fabs(tp.translation.x) > std::fabs(tm.translation.x)
                                      ? std::fabs(tp.translation.x)
                                      : std::fabs(tm.translation.x);
                const double my = std::fabs(tp.translation.y) > std::fabs(tm.translation.y)
                                      ? std::fabs(tp.translation.y)
                                      : std::fabs(tm.translation.y);
                const double mz = std::fabs(tp.translation.z) > std::fabs(tm.translation.z)
                                      ? std::fabs(tp.translation.z)
                                      : std::fabs(tm.translation.z);
                double m_max = mx > my ? mx : my;
                if(mz > m_max) m_max = mz;
                if(1.0 > m_max) m_max = 1.0;
                const double rx = mx / m_max;
                const double ry = my / m_max;
                const double rz = mz / m_max;
                const double rr = 1.0 / m_max;
                noise_out = kMachineEps * m_max *
                            std::sqrt(rx * rx + ry * ry + rz * rz + 3.0 * rr * rr) * inv_span;
                double r_rel[3][3] = {};
                for(int r = 0; r < 3; ++r) {
                    for(int c = 0; c < 3; ++c) {
                        r_rel[r][c] = tp.rotation[r][0] * tm.rotation[c][0] +
                                      tp.rotation[r][1] * tm.rotation[c][1] +
                                      tp.rotation[r][2] * tm.rotation[c][2];
                    }
                }
                col_out[3] = 0.5 * (r_rel[2][1] - r_rel[1][2]) * inv_span;
                col_out[4] = 0.5 * (r_rel[0][2] - r_rel[2][0]) * inv_span;
                col_out[5] = 0.5 * (r_rel[1][0] - r_rel[0][1]) * inv_span;
                for(int r = 0; r < 6; ++r) {
                    if(!std::isfinite(col_out[r])) {
                        return rt::ErrorCode::invalid_argument;
                    }
                }
                return rt::ErrorCode::ok;
            };
            for(std::size_t j = 0; j < n; ++j) {
                const double q_scale = std::fabs(q_cur[j]) > 1.0 ? std::fabs(q_cur[j]) : 1.0;
                double h = 512.0 * kMachineEps * q_scale;
                if(h < 1.0e-7) h = 1.0e-7;
                if(!std::isfinite(h) || h > kMaxStep) {
                    return rt::ErrorCode::precondition_failed;
                }
                bool converged = false;
                for(int attempt = 0; attempt < 6; ++attempt) {
                    if(attempt > 0) {
                        if(h >= kMaxStep) {
                            break;
                        }
                        h *= 16.0;
                        if(h > kMaxStep) {
                            h = kMaxStep;
                        }
                    }
                    // Keep both steps strictly <= kMaxStep with non-power-of-2 ratio (1.5x).
                    const double h2 = (1.5 * h <= kMaxStep) ? (1.5 * h) : (h / 1.5);
                    double c1[6] = {};
                    double c2[6] = {};
                    double noise1 = 0.0;
                    double noise2 = 0.0;
                    const rt::ErrorCode e1 = eval_pose_col(j, h, c1, noise1);
                    if(e1 != rt::ErrorCode::ok) return e1;
                    const rt::ErrorCode e2 = eval_pose_col(j, h2, c2, noise2);
                    if(e2 != rt::ErrorCode::ok) return e2;
                    double max_c = 0.0;
                    for(int r = 0; r < 6; ++r) {
                        const double a1 = std::fabs(c1[r]);
                        const double a2 = std::fabs(c2[r]);
                        if(a1 > max_c) max_c = a1;
                        if(a2 > max_c) max_c = a2;
                    }
                    const bool at_cap = (attempt == 5 || h >= kMaxStep);
                    if(max_c > 0.0) {
                        double diff_sq = 0.0, n1_sq = 0.0, n2_sq = 0.0;
                        for(int r = 0; r < 6; ++r) {
                            const double s1 = c1[r] / max_c;
                            const double s2 = c2[r] / max_c;
                            const double d = s1 - s2;
                            diff_sq += d * d;
                            n1_sq += s1 * s1;
                            n2_sq += s2 * s2;
                        }
                        const double scale_n = max_c * std::sqrt(n1_sq > n2_sq ? n1_sq : n2_sq);
                        const double diff_n = max_c * std::sqrt(diff_sq);
                        if(std::isfinite(noise1) && std::isfinite(noise2) &&
                           noise1 <= 2.5e-4 * scale_n &&
                           noise2 <= 2.5e-4 * scale_n &&
                           diff_n <= 1.0e-3 * scale_n) {
                            for(int r = 0; r < 6; ++r) jac[r][j] = c1[r];
                            converged = true;
                            break;
                        }
                    } else if(at_cap) {
                        for(int r = 0; r < 6; ++r) jac[r][j] = 0.0;
                        converged = true;
                        break;
                    }
                }
                if(!converged) {
                    return rt::ErrorCode::precondition_failed;
                }
            }
            double jjt[6][6] = {};
            for(int r = 0; r < 6; ++r) {
                for(int c = 0; c < 6; ++c) {
                    double s = 0.0;
                    for(std::size_t j = 0; j < n; ++j) {
                        s += jac[r][j] * jac[c][j];
                    }
                    jjt[r][c] = s;
                }
            }
            double rhs[6] = {v_tcp.x, v_tcp.y, v_tcp.z, w_tcp.x, w_tcp.y, w_tcp.z};
            double y[6] = {};
            if(!solve_linear_system(6, jjt, rhs, y)) {
                return rt::ErrorCode::precondition_failed;
            }
            for(std::size_t j = 0; j < n; ++j) {
                double s = 0.0;
                for(int r = 0; r < 6; ++r) {
                    s += jac[r][j] * y[r];
                }
                if(!std::isfinite(s)) {
                    return rt::ErrorCode::invalid_argument;
                }
                dq_out.value[j] = s;
            }
            return rt::ErrorCode::ok;
        }

        std::size_t m = pose_frames_.kinematics_->cartesian_count();
        if(m == 0) {
            return rt::ErrorCode::invalid_argument;
        }
        if(m > 3) m = 3;
        if(m > n) m = n;
        double jac[3][MaxAxes] = {};
        auto eval_trans_col = [&](std::size_t col_j, double h_step,
                                  double col_out[3],
                                  double &noise_out) -> rt::ErrorCode {
            q_plus[col_j] = q_cur[col_j] + h_step;
            q_minus[col_j] = q_cur[col_j] - h_step;
            const double span = q_plus[col_j] - q_minus[col_j];
            if(!std::isfinite(span) || !(span > 0.0)) {
                q_plus[col_j] = q_cur[col_j];
                q_minus[col_j] = q_cur[col_j];
                return rt::ErrorCode::invalid_argument;
            }
            geom::Vec3 pp{}, pm{};
            const rt::ErrorCode r1 = pose_frames_.kinematics_->forward(q_plus, n, pp);
            if(r1 != rt::ErrorCode::ok) {
                q_plus[col_j] = q_cur[col_j];
                q_minus[col_j] = q_cur[col_j];
                return r1;
            }
            const rt::ErrorCode r2 = pose_frames_.kinematics_->forward(q_minus, n, pm);
            q_plus[col_j] = q_cur[col_j];
            q_minus[col_j] = q_cur[col_j];
            if(r2 != rt::ErrorCode::ok) return r2;
            const double inv_span = 1.0 / span;
            col_out[0] = (pp.x - pm.x) * inv_span;
            col_out[1] = m > 1 ? (pp.y - pm.y) * inv_span : 0.0;
            col_out[2] = m > 2 ? (pp.z - pm.z) * inv_span : 0.0;
            const double mx = std::fabs(pp.x) > std::fabs(pm.x) ? std::fabs(pp.x) : std::fabs(pm.x);
            const double my = m > 1 ? (std::fabs(pp.y) > std::fabs(pm.y) ? std::fabs(pp.y) : std::fabs(pm.y)) : 0.0;
            const double mz = m > 2 ? (std::fabs(pp.z) > std::fabs(pm.z) ? std::fabs(pp.z) : std::fabs(pm.z)) : 0.0;
            double m_max = mx > my ? mx : my;
            if(mz > m_max) m_max = mz;
            if(m_max > 0.0) {
                const double rx = mx / m_max;
                const double ry = my / m_max;
                const double rz = mz / m_max;
                noise_out = kMachineEps * m_max * std::sqrt(rx * rx + ry * ry + rz * rz) * inv_span;
            } else {
                noise_out = 0.0;
            }
            for(std::size_t r = 0; r < m; ++r) {
                if(!std::isfinite(col_out[r])) {
                    return rt::ErrorCode::invalid_argument;
                }
            }
            return rt::ErrorCode::ok;
        };
        for(std::size_t j = 0; j < n; ++j) {
            const double q_scale = std::fabs(q_cur[j]) > 1.0 ? std::fabs(q_cur[j]) : 1.0;
            double h = 512.0 * kMachineEps * q_scale;
            if(h < 1.0e-7) h = 1.0e-7;
            if(!std::isfinite(h) || h > kMaxStep) {
                return rt::ErrorCode::precondition_failed;
            }
            bool converged = false;
            for(int attempt = 0; attempt < 6; ++attempt) {
                if(attempt > 0) {
                    if(h >= kMaxStep) {
                        break;
                    }
                    h *= 16.0;
                    if(h > kMaxStep) {
                        h = kMaxStep;
                    }
                }
                // Keep both steps strictly <= kMaxStep with non-power-of-2 ratio (1.5x).
                const double h2 = (1.5 * h <= kMaxStep) ? (1.5 * h) : (h / 1.5);
                double c1[3] = {};
                double c2[3] = {};
                double noise1 = 0.0;
                double noise2 = 0.0;
                const rt::ErrorCode e1 = eval_trans_col(j, h, c1, noise1);
                if(e1 != rt::ErrorCode::ok) return e1;
                const rt::ErrorCode e2 = eval_trans_col(j, h2, c2, noise2);
                if(e2 != rt::ErrorCode::ok) return e2;
                double max_c = 0.0;
                for(std::size_t r = 0; r < m; ++r) {
                    const double a1 = std::fabs(c1[r]);
                    const double a2 = std::fabs(c2[r]);
                    if(a1 > max_c) max_c = a1;
                    if(a2 > max_c) max_c = a2;
                }
                const bool at_cap = (attempt == 5 || h >= kMaxStep);
                if(max_c > 0.0) {
                    double diff_sq = 0.0, n1_sq = 0.0, n2_sq = 0.0;
                    for(std::size_t r = 0; r < m; ++r) {
                        const double s1 = c1[r] / max_c;
                        const double s2 = c2[r] / max_c;
                        const double d = s1 - s2;
                        diff_sq += d * d;
                        n1_sq += s1 * s1;
                        n2_sq += s2 * s2;
                    }
                    const double scale_n = max_c * std::sqrt(n1_sq > n2_sq ? n1_sq : n2_sq);
                    const double diff_n = max_c * std::sqrt(diff_sq);
                    if(std::isfinite(noise1) && std::isfinite(noise2) &&
                       noise1 <= 2.5e-4 * scale_n &&
                       noise2 <= 2.5e-4 * scale_n &&
                       diff_n <= 1.0e-3 * scale_n) {
                        for(std::size_t r = 0; r < m; ++r) jac[r][j] = c1[r];
                        converged = true;
                        break;
                    }
                } else if(at_cap) {
                    for(std::size_t r = 0; r < m; ++r) jac[r][j] = 0.0;
                    converged = true;
                    break;
                }
            }
            if(!converged) {
                return rt::ErrorCode::precondition_failed;
            }
        }
        double jjt[6][6] = {};
        for(std::size_t r = 0; r < m; ++r) {
            for(std::size_t c = 0; c < m; ++c) {
                double s = 0.0;
                for(std::size_t j = 0; j < n; ++j) {
                    s += jac[r][j] * jac[c][j];
                }
                jjt[r][c] = s;
            }
        }
        double rhs[6] = {v_tcp.x, v_tcp.y, v_tcp.z, 0.0, 0.0, 0.0};
        double y[6] = {};
        if(!solve_linear_system(static_cast<int>(m), jjt, rhs, y)) {
            return rt::ErrorCode::precondition_failed;
        }
        for(std::size_t j = 0; j < n; ++j) {
            double s = 0.0;
            for(std::size_t r = 0; r < m; ++r) {
                s += jac[r][j] * y[r];
            }
            if(!std::isfinite(s)) {
                return rt::ErrorCode::invalid_argument;
            }
            dq_out.value[j] = s;
        }
        return rt::ErrorCode::ok;
    };

    if(cartesian_.window_active_ && !cartesian_.window_.empty()) {
        std::size_t active_idx = cartesian_.piece_index_;
        double s_local = 0.0;
        double sdot = 0.0;
        if(cartesian_.window_stopping_) {
            const otg::State1D halt = otg::sample(
                cartesian_.halt_profile_,
                rt::CycleTick::from_cycles(cartesian_.halt_tick_));
            sdot = halt.velocity;
            double remaining = cartesian_.halt_origin_ + halt.position;
            for(std::size_t i = cartesian_.piece_index_; i < cartesian_.window_.size(); ++i) {
                const CartPiece &p = cartesian_.window_[i];
                const double offset =
                    i == cartesian_.piece_index_ ? cartesian_.halt_piece_offset_ : 0.0;
                const double avail = p.length - offset;
                if(remaining <= avail || i + 1 == cartesian_.window_.size()) {
                    active_idx = i;
                    s_local = offset + remaining;
                    if(s_local > p.length) s_local = p.length;
                    break;
                }
                remaining -= avail;
            }
        } else {
            const CartPiece &piece = cartesian_.window_[active_idx];
            if(piece.corner) {
                s_local = piece.v_in * static_cast<double>(cartesian_.piece_tick_);
                if(s_local > piece.length) s_local = piece.length;
                sdot = cartesian_.piece_tick_ < piece.duration ? piece.v_in : 0.0;
            } else {
                const otg::State1D st = otg::sample(
                    piece.profile, rt::CycleTick::from_cycles(cartesian_.piece_tick_));
                s_local = st.position;
                sdot = st.velocity;
            }
        }
        const CartPiece &piece = cartesian_.window_[active_idx];
        const geom::Vec3 tangent_v =
            piece.corner ? geom::path_derivative(piece.blend, s_local) : piece.dir;
        const geom::Vec3 v_tcp = tangent_v * sdot;
        geom::Vec3 w_tcp{};
        if(piece.pose && piece.length > 1e-15 && piece.angle > 0.0) {
            const double rate = (piece.angle / piece.length) * sdot;
            const geom::Vec3 w_body{piece.axis[0] * rate, piece.axis[1] * rate,
                                    piece.axis[2] * rate};
            geom::RigidTransform r_start{};
            for(int r = 0; r < 3; ++r) {
                for(int c = 0; c < 3; ++c) {
                    r_start.rotation[r][c] = piece.rotation_start[r][c];
                }
            }
            w_tcp = geom::transform_rotate(r_start, w_body);
        }
        return solve_cartesian_joint_velocities(piece.pose, v_tcp, w_tcp, velocities);
    }
    if(active_ && active_kind_ == GroupPathKind::cartesian_linear &&
       active_path_length_ > 0.0) {
        const otg::State1D st =
            otg::sample(active_profile_, rt::CycleTick::from_cycles(active_tick_));
        const double s =
            st.position < 0.0 ? 0.0
                              : (st.position > active_path_length_ ? active_path_length_
                                                                   : st.position);
        const CartesianSegment &seg = cartesian_.active_segment_;
        if(cartesian_.takeover_active_) {
            // Math-Max Step 5 (KB-109): active Cartesian takeover outputs
            // q_out = q_base(s) + r(t), so composite commanded joint velocity
            // is q_s(q_base) * s_dot + r_dot.
            if(pose_frames_.translation_path_differential_ == nullptr ||
               axes_.size() < 2 || axes_.size() > 3) {
                return rt::ErrorCode::precondition_failed;
            }
            double q_s[3] = {};
            if(st.velocity != 0.0) {
                const double ratio = s / active_path_length_;
                const geom::Vec3 x_base = cartesian_point_at(seg, ratio);
                const geom::Vec3 unit_dir = seg.delta * (1.0 / active_path_length_);
                double q_ss[3] = {};
                const rt::ErrorCode drc =
                    pose_frames_.translation_path_differential_->line_derivatives(
                        x_base, unit_dir, cartesian_.joints_, axes_.size(), q_s, q_ss);
                if(drc != rt::ErrorCode::ok) {
                    return drc;
                }
            }
            for(std::size_t i = 0; i < axes_.size(); ++i) {
                const double r_dot =
                    (i < 3 && cartesian_.takeover_residuals_[i].segment_count() > 0)
                        ? otg::sample(cartesian_.takeover_residuals_[i],
                                      rt::CycleTick::from_cycles(active_tick_))
                              .velocity
                        : 0.0;
                const double dq_i = q_s[i] * st.velocity + r_dot;
                if(!std::isfinite(dq_i)) {
                    return rt::ErrorCode::invalid_argument;
                }
                velocities.value[i] = dq_i;
            }
            return rt::ErrorCode::ok;
        }
        geom::Vec3 v_tcp{};
        geom::Vec3 w_tcp{};
        if(seg.angle_driven) {
            const geom::Vec3 w_body{seg.axis[0] * st.velocity, seg.axis[1] * st.velocity,
                                    seg.axis[2] * st.velocity};
            geom::RigidTransform r_start{};
            for(int r = 0; r < 3; ++r) {
                for(int c = 0; c < 3; ++c) {
                    r_start.rotation[r][c] = seg.rotation_start[r][c];
                }
            }
            w_tcp = geom::transform_rotate(r_start, w_body);
        } else {
            geom::Vec3 tangent_v{};
            if(seg.chain) {
                if(s <= seg.line1) {
                    tangent_v = seg.dir1;
                } else if(s <= seg.line1 + seg.corner.length) {
                    tangent_v = geom::path_derivative(seg.corner, s - seg.line1);
                } else {
                    tangent_v = seg.dir2;
                }
            } else if(seg.arc_path) {
                tangent_v = geom::path_derivative(seg.arc, s);
                if(!seg.arc.spatial) {
                    tangent_v.z = seg.delta.z / seg.length;
                }
            } else {
                tangent_v = seg.delta * (1.0 / seg.length);
            }
            v_tcp = tangent_v * st.velocity;
            if(seg.pose && seg.angle > 0.0) {
                const double rate = (seg.angle / seg.length) * st.velocity;
                const geom::Vec3 w_body{seg.axis[0] * rate, seg.axis[1] * rate,
                                        seg.axis[2] * rate};
                geom::RigidTransform r_start{};
                for(int r = 0; r < 3; ++r) {
                    for(int c = 0; c < 3; ++c) {
                        r_start.rotation[r][c] = seg.rotation_start[r][c];
                    }
                }
                w_tcp = geom::transform_rotate(r_start, w_body);
            }
        }
        if(active_command_.dynamic_pcs) {
            const geom::RigidTransform delta = geom::compose(
                pose_frames_.workpiece_frame_,
                geom::invert(pose_frames_.active_dynamic_reference_frame_));
            v_tcp = geom::transform_rotate(delta, v_tcp);
            w_tcp = geom::transform_rotate(delta, w_tcp);
        }
        return solve_cartesian_joint_velocities(seg.pose, v_tcp, w_tcp, velocities);
    }
    if(active_ && active_path_length_ > 0.0) {
        const otg::State1D state =
            otg::sample(active_profile_, rt::CycleTick::from_cycles(active_tick_));
        std::array<double, MaxAxes> lat_v{};
        connector_.sample_lateral_velocities(active_tick_, lat_v, axes_.size());
        if(active_kind_ == GroupPathKind::circular) {
            const double s = state.position < 0.0
                                 ? 0.0
                                 : (state.position > active_path_length_
                                        ? active_path_length_
                                        : state.position);
            const geom::Vec3 d = geom::path_derivative(active_arc_, s);
            velocities.value[0] = d.x * state.velocity + lat_v[0];
            velocities.value[1] = d.y * state.velocity + lat_v[1];
            for(std::size_t i = 2; i < axes_.size(); ++i) {
                velocities.value[i] =
                    ((active_finish_[i] - active_start_[i]) / active_path_length_) *
                        state.velocity +
                    lat_v[i];
            }
        } else {
            for(std::size_t i = 0; i < axes_.size(); ++i) {
                velocities.value[i] =
                    ((active_finish_[i] - active_start_[i]) / active_path_length_) *
                        state.velocity +
                    lat_v[i];
            }
        }
    }
    return rt::ErrorCode::ok;
}

inline rt::ErrorCode AxisGroup::read_cartesian_twist(CoordSystem cs,
                                                     PositionSource source,
                                                     CartesianTwist &out) const
{
    switch(cs) {
    case CoordSystem::acs:
    case CoordSystem::mcs:
    case CoordSystem::pcs:
        break;
    default:
        return rt::ErrorCode::unsupported;
    }
    if(axes_.empty() || status_ == GroupStatus::disabled) {
        return rt::ErrorCode::invalid_argument;
    }

    if(source == PositionSource::actual) {
        GroupPosition q{};
        GroupPosition dq{};
        q.size = axes_.size();
        dq.size = axes_.size();
        for(std::size_t i = 0; i < axes_.size(); ++i) {
            const AxisSnapshot &snap = axes_[i]->snapshot();
            q.value[i] = snap.actual_position;
            dq.value[i] = snap.actual_velocity;
        }
        return read_cartesian_twist_from_joints(cs, q, dq, out);
    }

    if(status_ == GroupStatus::standby || status_ == GroupStatus::interrupted ||
       status_ == GroupStatus::errorstop) {
        out = CartesianTwist{};
        return rt::ErrorCode::ok;
    }

    // Analytical commanded TCP twist during active Cartesian window or segment.
    if(cs != CoordSystem::acs && cartesian_.window_active_ && !cartesian_.window_.empty()) {
        std::size_t active_idx = cartesian_.piece_index_;
        double s_local = 0.0;
        double sdot = 0.0;
        if(cartesian_.window_stopping_) {
            const otg::State1D halt = otg::sample(
                cartesian_.halt_profile_,
                rt::CycleTick::from_cycles(cartesian_.halt_tick_));
            sdot = halt.velocity;
            double remaining = cartesian_.halt_origin_ + halt.position;
            for(std::size_t i = cartesian_.piece_index_; i < cartesian_.window_.size(); ++i) {
                const CartPiece &p = cartesian_.window_[i];
                const double offset =
                    i == cartesian_.piece_index_ ? cartesian_.halt_piece_offset_ : 0.0;
                const double avail = p.length - offset;
                if(remaining <= avail || i + 1 == cartesian_.window_.size()) {
                    active_idx = i;
                    s_local = offset + remaining;
                    if(s_local > p.length) s_local = p.length;
                    break;
                }
                remaining -= avail;
            }
        } else {
            const CartPiece &piece = cartesian_.window_[active_idx];
            if(piece.corner) {
                s_local = piece.v_in * static_cast<double>(cartesian_.piece_tick_);
                if(s_local > piece.length) s_local = piece.length;
                sdot = cartesian_.piece_tick_ < piece.duration ? piece.v_in : 0.0;
            } else {
                const otg::State1D st = otg::sample(
                    piece.profile, rt::CycleTick::from_cycles(cartesian_.piece_tick_));
                s_local = st.position;
                sdot = st.velocity;
            }
        }
        const CartPiece &piece = cartesian_.window_[active_idx];
        const geom::Vec3 tangent_v =
            piece.corner ? geom::path_derivative(piece.blend, s_local) : piece.dir;
        const geom::Vec3 v_mcs = tangent_v * sdot;
        geom::Vec3 w_mcs{};
        if(piece.pose && piece.length > 1e-15 && piece.angle > 0.0) {
            const double rate = (piece.angle / piece.length) * sdot;
            const geom::Vec3 w_body{piece.axis[0] * rate, piece.axis[1] * rate,
                                    piece.axis[2] * rate};
            geom::RigidTransform r_start{};
            for(int r = 0; r < 3; ++r) {
                for(int c = 0; c < 3; ++c) {
                    r_start.rotation[r][c] = piece.rotation_start[r][c];
                }
            }
            w_mcs = geom::transform_rotate(r_start, w_body);
        }
        CartesianTwist result{v_mcs, w_mcs};
        if(cs == CoordSystem::pcs) {
            const geom::RigidTransform inv_wp = geom::invert(pose_frames_.workpiece_frame_);
            result.linear = geom::transform_rotate(inv_wp, v_mcs);
            result.angular = geom::transform_rotate(inv_wp, w_mcs);
        }
        if(!std::isfinite(result.linear.x) || !std::isfinite(result.linear.y) ||
           !std::isfinite(result.linear.z) || !std::isfinite(result.angular.x) ||
           !std::isfinite(result.angular.y) || !std::isfinite(result.angular.z)) {
            return rt::ErrorCode::invalid_argument;
        }
        out = result;
        return rt::ErrorCode::ok;
    }

    if(cs != CoordSystem::acs && active_ && !cartesian_.takeover_active_ &&
       active_kind_ == GroupPathKind::cartesian_linear && active_path_length_ > 0.0) {
        const otg::State1D st =
            otg::sample(active_profile_, rt::CycleTick::from_cycles(active_tick_));
        const double s =
            st.position < 0.0 ? 0.0
                              : (st.position > active_path_length_ ? active_path_length_
                                                                   : st.position);
        const CartesianSegment &seg = cartesian_.active_segment_;
        geom::Vec3 v_mcs{};
        geom::Vec3 w_mcs{};
        if(seg.angle_driven) {
            v_mcs = {};
            const geom::Vec3 w_body{seg.axis[0] * st.velocity, seg.axis[1] * st.velocity,
                                    seg.axis[2] * st.velocity};
            geom::RigidTransform r_start{};
            for(int r = 0; r < 3; ++r) {
                for(int c = 0; c < 3; ++c) {
                    r_start.rotation[r][c] = seg.rotation_start[r][c];
                }
            }
            w_mcs = geom::transform_rotate(r_start, w_body);
        } else {
            geom::Vec3 tangent_v{};
            if(seg.chain) {
                if(s <= seg.line1) {
                    tangent_v = seg.dir1;
                } else if(s <= seg.line1 + seg.corner.length) {
                    tangent_v = geom::path_derivative(seg.corner, s - seg.line1);
                } else {
                    tangent_v = seg.dir2;
                }
            } else if(seg.arc_path) {
                tangent_v = geom::path_derivative(seg.arc, s);
                if(!seg.arc.spatial) {
                    tangent_v.z = seg.delta.z / seg.length;
                }
            } else {
                tangent_v = seg.delta * (1.0 / seg.length);
            }
            v_mcs = tangent_v * st.velocity;
            if(seg.pose && seg.angle > 0.0) {
                const double rate = (seg.angle / seg.length) * st.velocity;
                const geom::Vec3 w_body{seg.axis[0] * rate, seg.axis[1] * rate,
                                        seg.axis[2] * rate};
                geom::RigidTransform r_start{};
                for(int r = 0; r < 3; ++r) {
                    for(int c = 0; c < 3; ++c) {
                        r_start.rotation[r][c] = seg.rotation_start[r][c];
                    }
                }
                w_mcs = geom::transform_rotate(r_start, w_body);
            }
        }
        if(active_command_.dynamic_pcs) {
            const geom::RigidTransform delta = geom::compose(
                pose_frames_.workpiece_frame_,
                geom::invert(pose_frames_.active_dynamic_reference_frame_));
            v_mcs = geom::transform_rotate(delta, v_mcs);
            w_mcs = geom::transform_rotate(delta, w_mcs);
        }
        CartesianTwist result{v_mcs, w_mcs};
        if(cs == CoordSystem::pcs) {
            const geom::RigidTransform inv_wp = geom::invert(pose_frames_.workpiece_frame_);
            result.linear = geom::transform_rotate(inv_wp, v_mcs);
            result.angular = geom::transform_rotate(inv_wp, w_mcs);
        }
        if(!std::isfinite(result.linear.x) || !std::isfinite(result.linear.y) ||
           !std::isfinite(result.linear.z) || !std::isfinite(result.angular.x) ||
           !std::isfinite(result.angular.y) || !std::isfinite(result.angular.z)) {
            return rt::ErrorCode::invalid_argument;
        }
        out = result;
        return rt::ErrorCode::ok;
    }

    GroupPosition q{};
    GroupPosition dq{};
    q.size = axes_.size();
    for(std::size_t i = 0; i < axes_.size(); ++i) {
        q.value[i] = axes_[i]->snapshot().command_position;
    }
    const rt::ErrorCode vel_ok = command_member_velocities(dq);
    if(vel_ok != rt::ErrorCode::ok) {
        return vel_ok;
    }
    return read_cartesian_twist_from_joints(cs, q, dq, out);
}

inline rt::ErrorCode AxisGroup::set_tool_offset(double x, double y, double z)
{
    if(numbered_tool_mode_) return rt::ErrorCode::precondition_failed;
    if(status_ != GroupStatus::standby || !queue_.empty()) {
        return rt::ErrorCode::invalid_argument;
    }
    if(!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
        return rt::ErrorCode::invalid_argument;
    }
    pose_frames_.tool_offset_ = geom::Vec3{x, y, z};
    return rt::ErrorCode::ok;
}

inline rt::ErrorCode AxisGroup::set_cartesian_velocity_limit(double limit)
{
    if(status_ != GroupStatus::standby || !queue_.empty() || !std::isfinite(limit) ||
       limit < 0.0) {
        return rt::ErrorCode::invalid_argument;
    }
    pose_frames_.cartesian_velocity_limit_ = limit;
    return rt::ErrorCode::ok;
}

inline rt::ErrorCode AxisGroup::set_kinematics(const kin::Kinematics *plugin,
                              double min_singularity_margin)
{
    if(status_ != GroupStatus::standby || !queue_.empty() ||
       !std::isfinite(min_singularity_margin) || min_singularity_margin < 0.0) {
        return rt::ErrorCode::invalid_argument;
    }
    if(plugin != nullptr &&
       (pose_frames_.pose_kinematics_ != nullptr || plugin->joint_count() != axes_.size() ||
        plugin->cartesian_count() != plugin->joint_count() ||
        plugin->cartesian_count() < 2 || plugin->cartesian_count() > 3)) {
        return rt::ErrorCode::invalid_argument;
    }
    pose_frames_.kinematics_ = plugin;
    pose_frames_.kinematics_min_margin_ = min_singularity_margin;
    pose_frames_.translation_path_differential_ = nullptr;
    return rt::ErrorCode::ok;
}

inline rt::ErrorCode AxisGroup::set_translation_path_differential(
    const kin::TranslationPathDifferential *differential)
{
    if(status_ != GroupStatus::standby || !queue_.empty()) {
        return rt::ErrorCode::invalid_argument;
    }
    if(differential == nullptr) {
        pose_frames_.translation_path_differential_ = nullptr;
        return rt::ErrorCode::ok;
    }
    if(pose_frames_.kinematics_ == nullptr ||
       pose_frames_.pose_kinematics_ != nullptr ||
       differential->joint_count() != axes_.size()) {
        return rt::ErrorCode::invalid_argument;
    }
    pose_frames_.translation_path_differential_ = differential;
    return rt::ErrorCode::ok;
}

inline const kin::TranslationPathDifferential *AxisGroup::translation_path_differential() const
{
    return pose_frames_.translation_path_differential_;
}

inline rt::ErrorCode AxisGroup::set_cartesian_takeover_tcp_tube_limit(double max_tcp_tube)
{
    if(status_ != GroupStatus::standby || !queue_.empty() ||
       !std::isfinite(max_tcp_tube) || max_tcp_tube <= 0.0) {
        return rt::ErrorCode::invalid_argument;
    }
    pose_frames_.cartesian_takeover_tcp_tube_limit_ = max_tcp_tube;
    return rt::ErrorCode::ok;
}

inline double AxisGroup::cartesian_takeover_tcp_tube_limit() const
{
    return pose_frames_.cartesian_takeover_tcp_tube_limit_;
}

inline const kin::Kinematics *AxisGroup::kinematics_plugin() const
{ return pose_frames_.kinematics_; }

inline const kin::PoseKinematics *AxisGroup::pose_kinematics_plugin() const
{ return pose_frames_.pose_kinematics_; }

inline KinTransformRef AxisGroup::kin_transform() const
{
    if(pose_frames_.pose_kinematics_ != nullptr) {
        return {KinTransformKind::pose, nullptr, pose_frames_.pose_kinematics_};
    }
    if(pose_frames_.kinematics_ != nullptr) {
        return {KinTransformKind::kinematics, pose_frames_.kinematics_, nullptr};
    }
    return {};
}

inline rt::ErrorCode AxisGroup::set_coordinate_transform(CoordSystem coordinate_system,
                                       const ToolData &transform,
                                       ExecutionMode execution_mode)
{
    if(execution_mode != ExecutionMode::immediately) return rt::ErrorCode::unsupported;
    if(coordinate_system == CoordSystem::pcs) {
        return set_workpiece_frame_rpy(transform.value[0], transform.value[1],
                                       transform.value[2], transform.value[3],
                                       transform.value[4], transform.value[5]);
    }
    if(coordinate_system == CoordSystem::tcs) {
        return set_tool_transform_rpy(transform.value[0], transform.value[1],
                                      transform.value[2], transform.value[3],
                                      transform.value[4], transform.value[5]);
    }
    return rt::ErrorCode::unsupported;
}

inline rt::ErrorCode AxisGroup::coordinate_transform(CoordSystem coordinate_system,
                                   ToolData &transform) const
{
    if(coordinate_system == CoordSystem::pcs) {
        workpiece_frame_rpy(transform.value.data());
        return rt::ErrorCode::ok;
    }
    if(coordinate_system == CoordSystem::tcs) {
        tool_transform_rpy(transform.value.data());
        return rt::ErrorCode::ok;
    }
    return rt::ErrorCode::unsupported;
}

inline rt::ErrorCode AxisGroup::transform_position(const GroupPosition &position,
                                 CoordSystem source,
                                 CoordSystem target,
                                 GroupPosition &output,
                                 bool &singular_position) const
{
    singular_position = false;
    if(position.size != axes_.size() || axes_.empty()) {
        return rt::ErrorCode::invalid_argument;
    }
    for(std::size_t i = 0; i < position.size; ++i) {
        if(!std::isfinite(position.value[i])) return rt::ErrorCode::invalid_argument;
    }
    const auto supported = [](CoordSystem system) {
        return system == CoordSystem::acs || system == CoordSystem::mcs ||
               system == CoordSystem::pcs;
    };
    if(!supported(source) || !supported(target)) return rt::ErrorCode::unsupported;
    if(source == target) {
        output = position;
        return rt::ErrorCode::ok;
    }

    GroupPosition mcs = position;
    if(source == CoordSystem::acs) {
        if(pose_frames_.pose_kinematics_ != nullptr) {
            kin::Pose6 flange{};
            pose_frames_.pose_kinematics_->forward(position.value.data(), flange);
            geom::RigidTransform transform{};
            transform.translation = {flange.position[0], flange.position[1],
                                     flange.position[2]};
            for(int row = 0; row < 3; ++row) {
                for(int column = 0; column < 3; ++column) {
                    transform.rotation[row][column] = flange.rotation[row][column];
                }
            }
            const geom::RigidTransform &tool = active_tool_transform_applies()
                                                   ? pose_frames_.active_pose_tool_
                                                   : pose_frames_.pose_tool_;
            transform = geom::compose(transform, tool);
            mcs.value[0] = transform.translation.x;
            mcs.value[1] = transform.translation.y;
            mcs.value[2] = transform.translation.z;
            geom::extract_rpy(transform.rotation, mcs.value[3], mcs.value[4],
                              mcs.value[5]);
        } else {
            geom::Vec3 point{};
            if(pose_frames_.kinematics_ != nullptr) {
                const rt::ErrorCode result = pose_frames_.kinematics_->forward(
                    position.value.data(), position.size, point);
                if(result != rt::ErrorCode::ok) return result;
            } else {
                point = {position.value[0], position.value[1], position.value[2]};
            }
            point = point + (active_tool_transform_applies() ? pose_frames_.active_tool_offset_
                                                             : pose_frames_.tool_offset_);
            mcs.value[0] = point.x;
            mcs.value[1] = point.y;
            mcs.value[2] = point.z;
        }
    } else if(source == CoordSystem::pcs) {
        if(pose_frames_.pose_kinematics_ != nullptr) {
            geom::RigidTransform transform = geom::make_rpy_transform(
                position.value[0], position.value[1], position.value[2],
                position.value[3], position.value[4], position.value[5]);
            transform = geom::compose(pose_frames_.workpiece_frame_, transform);
            mcs.value[0] = transform.translation.x;
            mcs.value[1] = transform.translation.y;
            mcs.value[2] = transform.translation.z;
            geom::extract_rpy(transform.rotation, mcs.value[3], mcs.value[4],
                              mcs.value[5]);
        } else {
            const geom::Vec3 point = geom::transform_point(
                pose_frames_.workpiece_frame_, {position.value[0], position.value[1],
                                   position.value[2]});
            mcs.value[0] = point.x;
            mcs.value[1] = point.y;
            mcs.value[2] = point.z;
        }
    }

    if(target == CoordSystem::mcs) {
        output = mcs;
        return rt::ErrorCode::ok;
    }
    if(target == CoordSystem::pcs) {
        output = mcs;
        if(pose_frames_.pose_kinematics_ != nullptr) {
            geom::RigidTransform transform = geom::make_rpy_transform(
                mcs.value[0], mcs.value[1], mcs.value[2], mcs.value[3],
                mcs.value[4], mcs.value[5]);
            transform = geom::compose(geom::invert(pose_frames_.workpiece_frame_), transform);
            output.value[0] = transform.translation.x;
            output.value[1] = transform.translation.y;
            output.value[2] = transform.translation.z;
            geom::extract_rpy(transform.rotation, output.value[3], output.value[4],
                              output.value[5]);
        } else {
            const geom::Vec3 point = geom::transform_point(
                geom::invert(pose_frames_.workpiece_frame_),
                {mcs.value[0], mcs.value[1], mcs.value[2]});
            output.value[0] = point.x;
            output.value[1] = point.y;
            output.value[2] = point.z;
        }
        return rt::ErrorCode::ok;
    }

    output = mcs;
    if(pose_frames_.pose_kinematics_ != nullptr) {
        geom::RigidTransform tcp = geom::make_rpy_transform(
            mcs.value[0], mcs.value[1], mcs.value[2], mcs.value[3], mcs.value[4],
            mcs.value[5]);
        const geom::RigidTransform &tool_inverse = active_tool_transform_applies()
                                                       ? pose_frames_.active_pose_tool_inverse_
                                                       : pose_frames_.pose_tool_inverse_;
        const geom::RigidTransform flange = geom::compose(tcp, tool_inverse);
        kin::Pose6 pose{};
        pose.position[0] = flange.translation.x;
        pose.position[1] = flange.translation.y;
        pose.position[2] = flange.translation.z;
        for(int row = 0; row < 3; ++row) {
            for(int column = 0; column < 3; ++column) {
                pose.rotation[row][column] = flange.rotation[row][column];
            }
        }
        double seed[MaxAxes] = {};
        for(std::size_t i = 0; i < axes_.size(); ++i) {
            seed[i] = axes_[i]->snapshot().command_position;
        }
        const rt::ErrorCode result = pose_frames_.pose_kinematics_->inverse(
            pose, seed, pose_frames_.pose_max_joint_step_, output.value.data());
        if(result != rt::ErrorCode::ok) return result;
        singular_position =
            pose_frames_.pose_kinematics_->singularity_margin(output.value.data()) < pose_frames_.pose_min_margin_;
    } else {
        const geom::Vec3 tool = active_tool_transform_applies() ? pose_frames_.active_tool_offset_
                                                                : pose_frames_.tool_offset_;
        const geom::Vec3 point{mcs.value[0] - tool.x, mcs.value[1] - tool.y,
                               mcs.value[2] - tool.z};
        if(pose_frames_.kinematics_ != nullptr) {
            double seed[MaxAxes] = {};
            for(std::size_t i = 0; i < axes_.size(); ++i) {
                seed[i] = axes_[i]->snapshot().command_position;
            }
            const rt::ErrorCode result = pose_frames_.kinematics_->inverse(
                point, seed, axes_.size(), output.value.data());
            if(result != rt::ErrorCode::ok) return result;
            singular_position = pose_frames_.kinematics_->singularity_margin(
                                    output.value.data(), axes_.size()) <
                                pose_frames_.kinematics_min_margin_;
        } else {
            output.value[0] = point.x;
            output.value[1] = point.y;
            output.value[2] = point.z;
        }
    }
    return rt::ErrorCode::ok;
}

inline rt::ErrorCode AxisGroup::validate_kinematics(const KinTransformRef &transform,
                                  double min_singularity_margin,
                                  double max_joint_step) const
{
    if(!std::isfinite(min_singularity_margin) || min_singularity_margin < 0.0) {
        return rt::ErrorCode::invalid_argument;
    }
    switch(transform.kind) {
    case KinTransformKind::none:
        return transform.kinematics == nullptr && transform.pose == nullptr
                   ? rt::ErrorCode::ok
                   : rt::ErrorCode::invalid_argument;
    case KinTransformKind::pose:
        if(transform.pose == nullptr || transform.kinematics != nullptr) {
            return rt::ErrorCode::invalid_argument;
        }
        if(!std::isfinite(max_joint_step) || max_joint_step <= 0.0 ||
           axes_.size() < 6 || axes_.size() > MaxAxes ||
           transform.pose->joint_count() != axes_.size()) {
            return rt::ErrorCode::invalid_argument;
        }
        return rt::ErrorCode::ok;
    case KinTransformKind::kinematics:
        if(transform.kinematics == nullptr || transform.pose != nullptr ||
           transform.kinematics->joint_count() != axes_.size() ||
           transform.kinematics->cartesian_count() !=
               transform.kinematics->joint_count() ||
           transform.kinematics->cartesian_count() < 2 ||
           transform.kinematics->cartesian_count() > 3) {
            return rt::ErrorCode::invalid_argument;
        }
        return rt::ErrorCode::ok;
    default:
        return rt::ErrorCode::invalid_argument;
    }
}

inline rt::ErrorCode AxisGroup::apply_kinematics(const KinTransformRef &transform,
                               double min_singularity_margin,
                               double max_joint_step)
{
    const rt::ErrorCode valid = validate_kinematics(
        transform, min_singularity_margin, max_joint_step);
    if(valid != rt::ErrorCode::ok) return valid;
    if(transform.kind == KinTransformKind::none) {
        pose_frames_.kinematics_ = nullptr;
        pose_frames_.pose_kinematics_ = nullptr;
        pose_frames_.kinematics_min_margin_ = 0.0;
        pose_frames_.pose_min_margin_ = 0.0;
        pose_frames_.pose_max_joint_step_ = 0.01;
    } else if(transform.kind == KinTransformKind::kinematics) {
        pose_frames_.kinematics_ = transform.kinematics;
        pose_frames_.kinematics_min_margin_ = min_singularity_margin;
        pose_frames_.pose_kinematics_ = nullptr;
        pose_frames_.pose_min_margin_ = 0.0;
        pose_frames_.pose_max_joint_step_ = 0.01;
    } else {
        pose_frames_.pose_kinematics_ = transform.pose;
        pose_frames_.pose_min_margin_ = min_singularity_margin;
        pose_frames_.pose_max_joint_step_ = max_joint_step;
        pose_frames_.kinematics_ = nullptr;
        pose_frames_.kinematics_min_margin_ = 0.0;
    }
    pose_frames_.translation_path_differential_ = nullptr;
    return rt::ErrorCode::ok;
}

inline rt::ErrorCode AxisGroup::validate_coordinate_transform(CoordSystem coordinate_system,
                                            const ToolData &transform) const
{
    if(coordinate_system != CoordSystem::pcs && coordinate_system != CoordSystem::tcs) {
        return rt::ErrorCode::unsupported;
    }
    if(coordinate_system == CoordSystem::tcs && numbered_tool_mode_) {
        return rt::ErrorCode::precondition_failed;
    }
    for(double value : transform.value) {
        if(!std::isfinite(value)) return rt::ErrorCode::invalid_argument;
    }
    return rt::ErrorCode::ok;
}

inline rt::ErrorCode AxisGroup::apply_coordinate_transform(CoordSystem coordinate_system,
                                         const ToolData &transform)
{
    const rt::ErrorCode valid = validate_coordinate_transform(
        coordinate_system, transform);
    if(valid != rt::ErrorCode::ok) return valid;
    if(coordinate_system == CoordSystem::pcs) {
        cancel_tracking();
        pose_frames_.workpiece_frame_ = geom::make_rpy_transform(
            transform.value[0], transform.value[1], transform.value[2],
            transform.value[3], transform.value[4], transform.value[5]);
        for(int i = 0; i < 6; ++i) {
            pose_frames_.workpiece_frame_rpy_[i] = transform.value[i];
        }
        return rt::ErrorCode::ok;
    }
    pose_frames_.pose_tool_ = geom::make_rpy_transform(
        transform.value[0], transform.value[1], transform.value[2],
        transform.value[3], transform.value[4], transform.value[5]);
    pose_frames_.pose_tool_inverse_ = geom::invert(pose_frames_.pose_tool_);
    for(int i = 0; i < 6; ++i) {
        pose_frames_.tool_transform_rpy_[i] = transform.value[i];
    }
    return rt::ErrorCode::ok;
}

inline void AxisGroup::snapshot_active_tool_transform()
{
    pose_frames_.active_pose_tool_ = pose_frames_.pose_tool_;
    pose_frames_.active_pose_tool_inverse_ = pose_frames_.pose_tool_inverse_;
    pose_frames_.active_tool_offset_ = pose_frames_.tool_offset_;
}

inline bool AxisGroup::active_tool_transform_applies() const
{
    return status_ == GroupStatus::moving || status_ == GroupStatus::stopping ||
           status_ == GroupStatus::interrupted;
}

inline geom::Vec3 AxisGroup::cartesian_part(const GroupPosition &position)
{
    return geom::Vec3{position.value[0],
                      position.size > 1 ? position.value[1] : 0.0,
                      position.size > 2 ? position.value[2] : 0.0};
}

inline rt::ErrorCode AxisGroup::select_orientation_interpolation(GroupCommand &command) const
{
    switch(command.orientation_mode) {
    case OrientationMode::joint_space:
        return rt::ErrorCode::ok;
    case OrientationMode::shortest_path:
    case OrientationMode::constant:
        if(pose_frames_.pose_kinematics_ == nullptr) {
            return rt::ErrorCode::unsupported;
        }
        if(command.coord_system != CoordSystem::mcs &&
           command.coord_system != CoordSystem::pcs) {
            return rt::ErrorCode::unsupported;
        }
        command.interpolation_space = InterpolationSpace::cartesian;
        return rt::ErrorCode::ok;
    default:
        return rt::ErrorCode::invalid_argument;
    }
}

inline void AxisGroup::store_cartesian_part(GroupPosition &position, geom::Vec3 point)
{
    position.value[0] = point.x;
    if(position.size > 1) {
        position.value[1] = point.y;
    }
    if(position.size > 2) {
        position.value[2] = point.z;
    }
}

inline rt::ErrorCode AxisGroup::apply_coordinate_frame(GroupCommand &command) const
{
    switch(command.coord_system) {
    case CoordSystem::acs:
        return rt::ErrorCode::ok;
    case CoordSystem::mcs:
    case CoordSystem::pcs:
        break;
    default:
        return rt::ErrorCode::unsupported;
    }

    const bool pcs = command.coord_system == CoordSystem::pcs;
    const bool circular = command.path_kind == GroupPathKind::circular;

    // Orientation batch (approved matrix, decision #6): the pose
    // pipeline consumes [x,y,z,roll,pitch,yaw] targets on 6-joint
    // groups. v1 is submit_linear + absolute only; relative, circular,
    // and blending transitions report explicit unsupported. The frame
    // and tool compose on the pose, the analytic inverse (seeded by the
    // segment start joints, KB-041 gates) lands the 6 ACS joint targets,
    // and the in-segment interpolation stays a joint-space line
    // (declared boundary, orientation edition).
    if(pose_frames_.pose_kinematics_ != nullptr) {
        if(circular || command.relative ||
           command.buffer_mode == BufferMode::blending_low ||
           command.buffer_mode == BufferMode::blending_high) {
            return rt::ErrorCode::unsupported;
        }
        geom::RigidTransform target = geom::make_rpy_transform(
            command.target.value[0], command.target.value[1],
            command.target.value[2], command.target.value[3],
            command.target.value[4], command.target.value[5]);
        if(pcs) {
            target = geom::compose(pose_frames_.workpiece_frame_, target);
        }
        const geom::RigidTransform flange = geom::compose(target, pose_frames_.pose_tool_inverse_);

        kin::Pose6 pose{};
        pose.position[0] = flange.translation.x;
        pose.position[1] = flange.translation.y;
        pose.position[2] = flange.translation.z;
        for(int i = 0; i < 3; ++i) {
            for(int j = 0; j < 3; ++j) {
                pose.rotation[i][j] = flange.rotation[i][j];
            }
        }

        double seed[MaxAxes] = {};
        for(std::size_t i = 0; i < axes_.size(); ++i) {
            seed[i] = queued_finish(i);
        }
        double joints[MaxAxes] = {};
        const rt::ErrorCode inverted =
            pose_frames_.pose_kinematics_->inverse(pose, seed, pose_frames_.pose_max_joint_step_, joints);
        if(inverted != rt::ErrorCode::ok) {
            return inverted;
        }
        if(pose_frames_.pose_kinematics_->singularity_margin(joints) < pose_frames_.pose_min_margin_) {
            return rt::ErrorCode::precondition_failed;
        }
        for(std::size_t i = 0; i < axes_.size(); ++i) {
            command.target.value[i] = joints[i];
        }
        command.target.size = axes_.size();
        command.coord_system = CoordSystem::acs;
        return rt::ErrorCode::ok;
    }

    // Kinematics-configured pipeline (approved kinematics matrix): the
    // Cartesian point goes through the workpiece frame and tool offset,
    // then the inverse solution — seeded with the segment start joints —
    // becomes the ACS joint target. v1 solves endpoints and aux points
    // only; the in-segment interpolation stays joint-space (declared
    // boundary: an MCS line is a joint-space line, not a Cartesian line,
    // on nonlinear mechanisms).
    if(pose_frames_.kinematics_ != nullptr) {
        double seed[MaxAxes] = {};
        for(std::size_t i = 0; i < axes_.size(); ++i) {
            seed[i] = queued_finish(i);
        }
        rt::ErrorCode solved =
            solve_cartesian_target(command.target, command.relative, pcs, seed);
        if(solved != rt::ErrorCode::ok) {
            return solved;
        }
        if(circular && command.circ_mode != CircMode::radius) {
            solved = solve_cartesian_target(command.aux, command.relative, pcs, seed);
            if(solved != rt::ErrorCode::ok) {
                return solved;
            }
        }
        command.relative = false;
        command.coord_system = CoordSystem::acs;

        // Dual-space limiting (BS3.6): sample the joint-space chord
        // through the forward solution; the worst Cartesian displacement
        // per path-parameter step scales the command velocity down. The
        // path parameter uses the same resolved linear_metric as start().
        if(pose_frames_.cartesian_velocity_limit_ > 0.0 && !circular) {
            double longest = 0.0;
            for(std::size_t i = 0; i < axes_.size(); ++i) {
                const double travel = std::fabs(command.target.value[i] - seed[i]);
                if(travel > longest) {
                    longest = travel;
                }
            }
            if(command.linear_metric == LinearPathMetric::euclidean && longest > 0.0) {
                double scaled_sq = 0.0;
                for(std::size_t i = 0; i < axes_.size(); ++i) {
                    const double r = (command.target.value[i] - seed[i]) / longest;
                    scaled_sq += r * r;
                }
                longest = longest * std::sqrt(scaled_sq);
            }
            if(longest > 0.0) {
                constexpr int Samples = 16;
                double joints[MaxAxes] = {};
                geom::Vec3 previous{};
                double worst_ratio = 0.0;
                for(int step = 0; step <= Samples; ++step) {
                    const double fraction =
                        static_cast<double>(step) / static_cast<double>(Samples);
                    for(std::size_t i = 0; i < axes_.size(); ++i) {
                        joints[i] =
                            seed[i] + fraction * (command.target.value[i] - seed[i]);
                    }
                    geom::Vec3 cartesian{};
                    const rt::ErrorCode forwarded =
                        pose_frames_.kinematics_->forward(joints, axes_.size(), cartesian);
                    if(forwarded != rt::ErrorCode::ok) {
                        return forwarded;
                    }
                    if(step > 0) {
                        const double chord = geom::norm(cartesian - previous);
                        const double parameter_step =
                            longest / static_cast<double>(Samples);
                        const double ratio = chord / parameter_step;
                        if(ratio > worst_ratio) {
                            worst_ratio = ratio;
                        }
                    }
                    previous = cartesian;
                }
                if(worst_ratio > 0.0) {
                    const double allowed = pose_frames_.cartesian_velocity_limit_ / worst_ratio;
                    if(allowed < command.velocity) {
                        command.velocity = allowed;
                    }
                }
            }
        }
        return rt::ErrorCode::ok;
    }

    if(command.relative) {
        geom::Vec3 direction = cartesian_part(command.target);
        if(pcs) {
            direction = geom::transform_rotate(pose_frames_.workpiece_frame_, direction);
        }
        store_cartesian_part(command.target, direction);
        if(circular && command.circ_mode != CircMode::radius) {
            geom::Vec3 aux = cartesian_part(command.aux);
            if(pcs) {
                aux = geom::transform_rotate(pose_frames_.workpiece_frame_, aux);
            }
            store_cartesian_part(command.aux, aux);
        }
    } else {
        geom::Vec3 point = cartesian_part(command.target);
        if(pcs) {
            point = geom::transform_point(pose_frames_.workpiece_frame_, point);
        }
        store_cartesian_part(command.target,
                             point - pose_frames_.tool_offset_);
        if(circular && command.circ_mode != CircMode::radius) {
            geom::Vec3 aux = cartesian_part(command.aux);
            if(pcs) {
                aux = geom::transform_point(pose_frames_.workpiece_frame_, aux);
            }
            store_cartesian_part(command.aux, aux - pose_frames_.tool_offset_);
        }
    }
    command.coord_system = CoordSystem::acs;
    return rt::ErrorCode::ok;
}

inline rt::ErrorCode AxisGroup::solve_cartesian_target(GroupPosition &position,
                                     bool relative,
                                     bool pcs,
                                     const double *seed) const
{
    geom::Vec3 point = cartesian_part(position);
    if(relative) {
        if(pcs) {
            point = geom::transform_rotate(pose_frames_.workpiece_frame_, point);
        }
        geom::Vec3 start{};
        const rt::ErrorCode forwarded =
            pose_frames_.kinematics_->forward(seed, axes_.size(), start);
        if(forwarded != rt::ErrorCode::ok) {
            return forwarded;
        }
        point = start + point;
    } else {
        if(pcs) {
            point = geom::transform_point(pose_frames_.workpiece_frame_, point);
        }
        point = point - pose_frames_.tool_offset_;
    }

    double joints[MaxAxes] = {};
    const rt::ErrorCode inverted =
        pose_frames_.kinematics_->inverse(point, seed, axes_.size(), joints);
    if(inverted != rt::ErrorCode::ok) {
        return inverted;
    }
    if(pose_frames_.kinematics_->singularity_margin(joints, axes_.size()) < pose_frames_.kinematics_min_margin_) {
        return rt::ErrorCode::precondition_failed;
    }
    for(std::size_t i = 0; i < axes_.size(); ++i) {
        position.value[i] = joints[i];
    }
    return rt::ErrorCode::ok;
}

} // namespace plcopen::core::axis
