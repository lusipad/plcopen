#pragma once

// AxisGroup batch 3 Cartesian path/window implementation.
// Included by group.h after AxisGroup is complete.

namespace plcopen::core::axis
{

inline rt::Result<std::uint32_t> AxisGroup::submit_cartesian_window(GroupCommand command)
{
    if(command.command_id == 0) {
        command.command_id = next_command_id_++;
    }
    if(command.coord_system != CoordSystem::mcs &&
       command.coord_system != CoordSystem::pcs) {
        return rt::Result<std::uint32_t>::failure(rt::ErrorCode::unsupported);
    }
    if(command.relative || !queue_.empty() || joint_window_.active_) {
        return rt::Result<std::uint32_t>::failure(rt::ErrorCode::unsupported);
    }
    const bool is_pose = pose_frames_.pose_kinematics_ != nullptr;
    if(!is_pose && pose_frames_.kinematics_ == nullptr) {
        return rt::Result<std::uint32_t>::failure(rt::ErrorCode::unsupported);
    }
    if(is_pose && !pose_window_enabled_) {
        return rt::Result<std::uint32_t>::failure(rt::ErrorCode::unsupported);
    }
    if(command.tool_number != active_tool_ ||
       command.payload_number != active_payload_) {
        command.buffer_mode = BufferMode::buffered;
        command.transition_mode = TransitionMode::none;
        command.transition_velocity = 0.0;
        command.transition_parameter = 0.0;
        const rt::ErrorCode prepared = prepare_cartesian_linear(command);
        if(prepared != rt::ErrorCode::ok) {
            return rt::Result<std::uint32_t>::failure(prepared);
        }
        const rt::ErrorCode queued = queue_.push_back(command);
        if(queued != rt::ErrorCode::ok) {
            return rt::Result<std::uint32_t>::failure(queued);
        }
        last_blend_degraded_id_ = command.command_id;
        return rt::Result<std::uint32_t>::success(command.command_id);
    }
    const bool extend = cartesian_.window_active_;
    if(!extend) {
        // Conversion seed: an active, non-chain, non-arc, non-angle-driven
        // Cartesian line matching the active plugin kind.
        if(!active_ || status_ != GroupStatus::moving ||
           active_kind_ != GroupPathKind::cartesian_linear ||
           active_command_.dynamic_pcs ||
           cartesian_.takeover_active_ ||
           cartesian_.active_segment_.arc_path || cartesian_.active_segment_.chain ||
           cartesian_.active_segment_.angle_driven ||
           cartesian_.active_segment_.pose != is_pose || active_path_length_ <= 0.0) {
            return rt::Result<std::uint32_t>::failure(rt::ErrorCode::unsupported);
        }
    } else if(cartesian_.window_stopping_ || cartesian_.window_pose_ != is_pose) {
        return rt::Result<std::uint32_t>::failure(rt::ErrorCode::unsupported);
    }

    auto copy_rot = [](const double src[3][3], double dst[3][3]) {
        for(int r = 0; r < 3; ++r) {
            for(int c = 0; c < 3; ++c) {
                dst[r][c] = src[r][c];
            }
        }
    };
    auto advance_rot = [](const double start_r[3][3], const double axis[3],
                          double angle, double out_r[3][3]) {
        double delta_r[3][3] = {};
        geom::rodrigues(axis, angle, delta_r);
        geom::rotation_multiply(start_r, delta_r, out_r);
    };

    // Successor target in the plugin Cartesian / TCP domain.
    geom::Vec3 target_point = cartesian_part(command.target);
    geom::RigidTransform target_pose{};
    if(is_pose) {
        target_pose = geom::make_rpy_transform(
            command.target.value[0], command.target.value[1],
            command.target.value[2], command.target.value[3],
            command.target.value[4], command.target.value[5]);
        if(command.coord_system == CoordSystem::pcs) {
            target_pose = geom::compose(pose_frames_.workpiece_frame_, target_pose);
        }
        target_point = target_pose.translation;
    } else {
        if(command.coord_system == CoordSystem::pcs) {
            target_point = geom::transform_point(pose_frames_.workpiece_frame_, target_point);
        }
        target_point = target_point - pose_frames_.tool_offset_;
    }

    // Tail geometry: the line the corner attaches to.
    geom::Vec3 tail_end{};
    geom::Vec3 tail_dir{};
    double tail_room = 0.0; // trimmable room on the tail line
    std::size_t tail_index = 0;
    double tail_end_rot[3][3] = {{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}};
    double live_entry_v = 0.0;
    double live_entry_a = 0.0;
    double live_s = 0.0;

    if(!extend) {
        const otg::State1D live = otg::sample(
            active_profile_, rt::CycleTick::from_cycles(active_tick_));
        live_s = live.position < 0.0 ? 0.0 : live.position;
        live_s = live_s > active_path_length_ ? active_path_length_ : live_s;
        live_entry_v = live.velocity < 0.0 ? 0.0 : live.velocity;
        live_entry_a = live.acceleration;
        tail_end = geom::Vec3{cartesian_.active_segment_.start.x + cartesian_.active_segment_.delta.x,
                              cartesian_.active_segment_.start.y + cartesian_.active_segment_.delta.y,
                              cartesian_.active_segment_.start.z + cartesian_.active_segment_.delta.z};
        const double len = geom::norm(cartesian_.active_segment_.delta);
        if(len <= 1e-12) {
            return rt::Result<std::uint32_t>::failure(rt::ErrorCode::unsupported);
        }
        tail_dir = geom::Vec3{cartesian_.active_segment_.delta.x / len,
                              cartesian_.active_segment_.delta.y / len,
                              cartesian_.active_segment_.delta.z / len};
        tail_room = active_path_length_ - live_s;
        if(is_pose) {
            advance_rot(cartesian_.active_segment_.rotation_start,
                        cartesian_.active_segment_.axis,
                        cartesian_.active_segment_.angle, tail_end_rot);
        }
    } else {
        tail_index = cartesian_.window_.size() - 1;
        const CartPiece &tail = cartesian_.window_[tail_index];
        tail_end = geom::Vec3{tail.start.x + tail.dir.x * tail.length,
                              tail.start.y + tail.dir.y * tail.length,
                              tail.start.z + tail.dir.z * tail.length};
        tail_dir = tail.dir;
        if(is_pose) {
            advance_rot(tail.rotation_start, tail.axis, tail.angle, tail_end_rot);
        }
        if(tail_index == cartesian_.piece_index_) {
            const otg::State1D live = otg::sample(
                cartesian_.window_[tail_index].profile,
                rt::CycleTick::from_cycles(cartesian_.piece_tick_));
            live_s = live.position < 0.0 ? 0.0 : live.position;
            live_s = live_s > tail.length ? tail.length : live_s;
            live_entry_v = live.velocity < 0.0 ? 0.0 : live.velocity;
            live_entry_a = live.acceleration;
            tail_room = tail.length - live_s;
        } else if(tail_index > cartesian_.piece_index_) {
            tail_room = tail.length;
        } else {
            return rt::Result<std::uint32_t>::failure(rt::ErrorCode::unsupported);
        }
    }

    if(is_pose && command.orientation_mode == OrientationMode::constant) {
        copy_rot(tail_end_rot, target_pose.rotation);
    }
    double leg_axis[3] = {0.0, 0.0, 1.0};
    double leg_angle = 0.0;
    if(is_pose) {
        geom::relative_axis_angle(tail_end_rot, target_pose.rotation,
                                  leg_axis, leg_angle);
        if(leg_angle >= 3.14159265358979323846 - 1e-6) {
            return rt::Result<std::uint32_t>::failure(rt::ErrorCode::invalid_argument);
        }
    }

    const geom::Vec3 out_vec = target_point - tail_end;
    const double len_b = geom::norm(out_vec);
    bool degrade = false;
    double trim = 0.0;
    double corner_cap = 0.0;
    geom::QuinticBlendSegment corner{};
    bool passthrough = false;
    if(len_b <= 1e-12) {
        degrade = true;
    } else {
        const geom::Vec3 t1{out_vec.x / len_b, out_vec.y / len_b,
                            out_vec.z / len_b};
        const double dot =
            tail_dir.x * t1.x + tail_dir.y * t1.y + tail_dir.z * t1.z;
        if(dot <= -0.999) {
            degrade = true;
        } else if(dot >= 1.0 - 1e-9) {
            passthrough = true;
        } else {
            const geom::Vec3 diff{t1.x - tail_dir.x, t1.y - tail_dir.y,
                                  t1.z - tail_dir.z};
            const double turn = geom::norm(diff);
            trim = command.transition_parameter * 96.0 / (23.0 * turn);
            const double room = tail_room < len_b ? tail_room : len_b;
            if(trim > 0.5 * room) {
                trim = 0.5 * room;
            }
            if(trim <= 1e-9 || tail_room <= trim) {
                degrade = true;
            } else {
                const geom::Vec3 entry{tail_end.x - tail_dir.x * trim,
                                       tail_end.y - tail_dir.y * trim,
                                       tail_end.z - tail_dir.z * trim};
                const geom::Vec3 exit{tail_end.x + t1.x * trim,
                                      tail_end.y + t1.y * trim,
                                      tail_end.z + t1.z * trim};
                const rt::Result<geom::QuinticBlendSegment> blend =
                    geom::make_quintic_blend(entry, tail_end, exit,
                                             command.transition_parameter);
                if(!blend) {
                    degrade = true;
                } else {
                    corner = blend.value();
                    const double axis_accel =
                        command.acceleration < command.deceleration
                            ? command.acceleration
                            : command.deceleration;
                    corner_cap = corner.max_curvature > 1e-12
                                     ? std::sqrt(axis_accel /
                                                 corner.max_curvature)
                                     : command.velocity;
                }
            }
        }
    }

    const std::size_t base_pieces = extend ? cartesian_.window_.size() : 1;
    if(!degrade &&
       base_pieces + (passthrough ? 1 : 2) > CartWindowPieces) {
        return rt::Result<std::uint32_t>::failure(
            rt::ErrorCode::capacity_exceeded);
    }
    if(!degrade && !passthrough && command.transition_velocity > 0.0 &&
       command.transition_velocity < corner_cap) {
        corner_cap = command.transition_velocity;
    }

    // Extending while riding a corner piece is a declared too-late degrade.
    if(!degrade && extend && cartesian_.window_[cartesian_.piece_index_].corner) {
        degrade = true;
    }

    if(!degrade) {
        // Stage the candidate window into cartesian_.staging_window_ so any
        // validation or rebuild failure leaves live state untouched (atomic).
        CartStorage &staging = cartesian_.staging_window_;
        staging.clear();
        std::size_t stage_start_index = 0;
        double stage_entry_v = 0.0;
        double stage_entry_a = 0.0;
        double stage_acc = 0.0;
        double stage_dec = 0.0;
        double stage_jerk = 0.0;
        std::size_t stage_tail_index = 0;
        double entry_rot[3][3] = {{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}};

        if(!extend) {
            CartPiece first{};
            first.pose = is_pose;
            first.start = geom::Vec3{
                cartesian_.active_segment_.start.x + tail_dir.x * live_s,
                cartesian_.active_segment_.start.y + tail_dir.y * live_s,
                cartesian_.active_segment_.start.z + tail_dir.z * live_s};
            first.dir = tail_dir;
            first.length = (active_path_length_ - live_s) - (passthrough ? 0.0 : trim);
            first.cap = active_command_.velocity;
            if(is_pose) {
                const double f_live = live_s / active_path_length_;
                const double f_end =
                    (active_path_length_ - (passthrough ? 0.0 : trim)) /
                    active_path_length_;
                advance_rot(cartesian_.active_segment_.rotation_start,
                            cartesian_.active_segment_.axis,
                            cartesian_.active_segment_.angle * f_live,
                            first.rotation_start);
                for(int d = 0; d < 3; ++d) {
                    first.axis[d] = cartesian_.active_segment_.axis[d];
                }
                first.angle = cartesian_.active_segment_.angle * (f_end - f_live);
                advance_rot(first.rotation_start, first.axis, first.angle, entry_rot);
            }
            staging.push_back(first);
            stage_start_index = 0;
            stage_tail_index = 0;
            stage_entry_v = live_entry_v;
            stage_entry_a = live_entry_a;
            stage_acc = active_command_.acceleration;
            stage_dec = active_command_.deceleration;
            stage_jerk = active_command_.jerk;
        } else {
            staging.copy_from(cartesian_.window_);
            stage_start_index = cartesian_.piece_index_;
            stage_tail_index = tail_index;
            CartPiece &current = staging[stage_start_index];
            const otg::State1D live = otg::sample(
                current.profile, rt::CycleTick::from_cycles(cartesian_.piece_tick_));
            double s_cur = live.position < 0.0 ? 0.0 : live.position;
            s_cur = s_cur > current.length ? current.length : s_cur;
            const double orig_cur_len = current.length;
            current.start = geom::Vec3{current.start.x + current.dir.x * s_cur,
                                       current.start.y + current.dir.y * s_cur,
                                       current.start.z + current.dir.z * s_cur};
            current.length -= s_cur;
            if(is_pose && orig_cur_len > 1e-12) {
                const double f_cur = s_cur / orig_cur_len;
                double next_r[3][3] = {};
                advance_rot(current.rotation_start, current.axis,
                            current.angle * f_cur, next_r);
                copy_rot(next_r, current.rotation_start);
                current.angle *= (1.0 - f_cur);
            }
            stage_entry_v = live.velocity < 0.0 ? 0.0 : live.velocity;
            stage_entry_a = live.acceleration;
            stage_acc = cartesian_.window_acceleration_;
            stage_dec = cartesian_.window_deceleration_;
            stage_jerk = cartesian_.window_jerk_;

            CartPiece &tail_piece = staging[stage_tail_index];
            const double pre_trim_len = tail_piece.length;
            if(!passthrough) {
                tail_piece.length -= trim;
                if(is_pose && pre_trim_len > 1e-12) {
                    const double f_keep = tail_piece.length / pre_trim_len;
                    tail_piece.angle *= f_keep;
                }
            }
            if(is_pose) {
                advance_rot(tail_piece.rotation_start, tail_piece.axis,
                            tail_piece.angle, entry_rot);
            }
        }

        // Build corner piece (if !passthrough) and new line piece.
        CartPiece corner_piece{};
        CartPiece line_piece{};
        const geom::Vec3 t1{out_vec.x / len_b, out_vec.y / len_b,
                            out_vec.z / len_b};
        if(!passthrough) {
            corner_piece.corner = true;
            corner_piece.pose = is_pose;
            corner_piece.blend = corner;
            corner_piece.length = corner.length;
            corner_piece.cap = corner_cap;
            if(is_pose) {
                const double f_exit = trim / len_b;
                double exit_rot[3][3] = {};
                advance_rot(tail_end_rot, leg_axis, leg_angle * f_exit, exit_rot);
                copy_rot(entry_rot, corner_piece.rotation_start);
                geom::relative_axis_angle(entry_rot, exit_rot,
                                          corner_piece.axis, corner_piece.angle);
                if(corner_piece.angle >= 3.14159265358979323846 - 1e-6) {
                    return rt::Result<std::uint32_t>::failure(
                        rt::ErrorCode::invalid_argument);
                }
                line_piece.pose = true;
                copy_rot(exit_rot, line_piece.rotation_start);
                for(int d = 0; d < 3; ++d) {
                    line_piece.axis[d] = leg_axis[d];
                }
                line_piece.angle = leg_angle * (1.0 - f_exit);
            }
        } else if(is_pose) {
            line_piece.pose = true;
            copy_rot(tail_end_rot, line_piece.rotation_start);
            for(int d = 0; d < 3; ++d) {
                line_piece.axis[d] = leg_axis[d];
            }
            line_piece.angle = leg_angle;
        }
        line_piece.start = passthrough
                               ? tail_end
                               : geom::Vec3{tail_end.x + t1.x * trim,
                                            tail_end.y + t1.y * trim,
                                            tail_end.z + t1.z * trim};
        line_piece.dir = t1;
        line_piece.length = passthrough ? len_b : len_b - trim;
        line_piece.cap = command.velocity;
        if(passthrough && command.transition_velocity > 0.0 &&
           command.transition_velocity < line_piece.cap) {
            line_piece.cap = command.transition_velocity;
        }

        // Pre-validate the REAL trimmed corner piece (if present) and the REAL
        // new line piece through IK, singularity margin, and member soft limits.
        double chain[MaxAxes] = {};
        if(!extend) {
            for(std::size_t i = 0; i < axes_.size(); ++i) {
                chain[i] = active_finish_[i];
            }
        } else {
            for(std::size_t i = 0; i < axes_.size(); ++i) {
                chain[i] = cart_tail_joints_[i];
            }
        }

        auto solve_sample_ik = [&](const geom::RigidTransform &tcp,
                                   const double *seed_in,
                                   double *q_out) -> rt::ErrorCode {
            if(is_pose) {
                const geom::RigidTransform flange =
                    geom::compose(tcp, pose_frames_.pose_tool_inverse_);
                kin::Pose6 pose{};
                pose.position[0] = flange.translation.x;
                pose.position[1] = flange.translation.y;
                pose.position[2] = flange.translation.z;
                copy_rot(flange.rotation, pose.rotation);
                const rt::ErrorCode s = pose_frames_.pose_kinematics_->inverse(
                    pose, seed_in, pose_frames_.pose_max_joint_step_, q_out);
                if(s != rt::ErrorCode::ok) {
                    return s;
                }
                if(pose_frames_.pose_kinematics_->singularity_margin(q_out) <
                   pose_frames_.pose_min_margin_) {
                    return rt::ErrorCode::precondition_failed;
                }
            } else {
                const rt::ErrorCode s = pose_frames_.kinematics_->inverse(
                    tcp.translation, seed_in, axes_.size(), q_out);
                if(s != rt::ErrorCode::ok) {
                    return s;
                }
                if(pose_frames_.kinematics_->singularity_margin(q_out, axes_.size()) <
                   pose_frames_.kinematics_min_margin_) {
                    return rt::ErrorCode::precondition_failed;
                }
            }
            GroupPosition gp{};
            gp.size = axes_.size();
            for(std::size_t i = 0; i < axes_.size(); ++i) {
                gp.value[i] = q_out[i];
            }
            return preflight_member_targets(gp);
        };

        // Walk seed safely back from tail_end to corner entry when !passthrough
        // so large trims never trip pose_max_joint_step on corner sample 0.
        if(!passthrough) {
            constexpr int BackSteps = 8;
            double q_back[MaxAxes] = {};
            double entry_axis[3] = {0.0, 0.0, 1.0};
            double entry_ang = 0.0;
            if(is_pose) {
                geom::relative_axis_angle(tail_end_rot, entry_rot,
                                          entry_axis, entry_ang);
            }
            for(int k = 1; k <= BackSteps; ++k) {
                const double frac =
                    static_cast<double>(k) / static_cast<double>(BackSteps);
                geom::RigidTransform tcp{};
                tcp.translation = geom::Vec3{tail_end.x - tail_dir.x * (trim * frac),
                                             tail_end.y - tail_dir.y * (trim * frac),
                                             tail_end.z - tail_dir.z * (trim * frac)};
                if(is_pose) {
                    advance_rot(tail_end_rot, entry_axis, entry_ang * frac,
                                tcp.rotation);
                }
                const rt::ErrorCode solved = solve_sample_ik(tcp, chain, q_back);
                if(solved != rt::ErrorCode::ok) {
                    return rt::Result<std::uint32_t>::failure(solved);
                }
                for(std::size_t i = 0; i < axes_.size(); ++i) {
                    chain[i] = q_back[i];
                }
            }
        }

        auto prevalidate_piece = [&](CartPiece &piece) -> rt::ErrorCode {
            constexpr int Samples = 32;
            double q[MaxAxes] = {};
            double worst_step = 0.0;
            for(int k = 0; k <= Samples; ++k) {
                const double s =
                    piece.length * static_cast<double>(k) / static_cast<double>(Samples);
                geom::RigidTransform tcp{};
                if(is_pose) {
                    cart_piece_pose(piece, s, tcp);
                } else {
                    tcp.translation = cart_piece_point(piece, s);
                }
                const rt::ErrorCode solved = solve_sample_ik(tcp, chain, q);
                if(solved != rt::ErrorCode::ok) {
                    return solved;
                }
                if(k > 0) {
                    for(std::size_t i = 0; i < axes_.size(); ++i) {
                        const double step = std::fabs(q[i] - chain[i]);
                        if(step > worst_step) {
                            worst_step = step;
                        }
                    }
                }
                for(std::size_t i = 0; i < axes_.size(); ++i) {
                    chain[i] = q[i];
                }
            }
            if(is_pose && worst_step > 0.0 && piece.length > 0.0) {
                const double per_unit =
                    worst_step / (piece.length / static_cast<double>(Samples));
                const double allowed =
                    0.5 * pose_frames_.pose_max_joint_step_ / per_unit;
                if(allowed < piece.cap) {
                    piece.cap = allowed;
                }
            }
            return rt::ErrorCode::ok;
        };

        if(!passthrough) {
            const rt::ErrorCode corner_ok = prevalidate_piece(corner_piece);
            if(corner_ok != rt::ErrorCode::ok) {
                return rt::Result<std::uint32_t>::failure(corner_ok);
            }
            staging.push_back(corner_piece);
        }
        const rt::ErrorCode line_ok = prevalidate_piece(line_piece);
        if(line_ok != rt::ErrorCode::ok) {
            return rt::Result<std::uint32_t>::failure(line_ok);
        }
        staging.push_back(line_piece);

        stage_acc = stage_acc < command.acceleration ? stage_acc : command.acceleration;
        stage_dec = stage_dec < command.deceleration ? stage_dec : command.deceleration;
        stage_jerk = stage_jerk < command.jerk ? stage_jerk : command.jerk;

        if(!cart_window_rebuild_storage(staging, stage_start_index, stage_entry_v,
                                        stage_entry_a, stage_acc, stage_dec,
                                        stage_jerk)) {
            // Atomic degradation: live window/active motion untouched; queue as BUFFERED.
            degrade = true;
        } else {
            // Atomic commit: swap staged window into live window.
            cartesian_.window_.swap(staging);
            staging.clear();
            if(!extend) {
                for(std::size_t i = 0; i < axes_.size(); ++i) {
                    cartesian_.window_joints_[i] = cartesian_.joints_[i];
                }
                active_ = false;
                cartesian_.window_active_ = true;
                cartesian_.window_pose_ = is_pose;
                cartesian_.piece_index_ = 0;
            }
            cartesian_.piece_tick_ = 0;
            cartesian_.window_entry_velocity_ = stage_entry_v;
            cartesian_.window_entry_acceleration_ = stage_entry_a;
            cartesian_.window_acceleration_ = stage_acc;
            cartesian_.window_deceleration_ = stage_dec;
            cartesian_.window_jerk_ = stage_jerk;
            for(std::size_t i = 0; i < axes_.size(); ++i) {
                cart_tail_joints_[i] = chain[i];
            }
            cartesian_.window_last_id_ = command.command_id;
            status_ = GroupStatus::moving;
            return rt::Result<std::uint32_t>::success(command.command_id);
        }
    }

    // Reported degradation: plain buffered Cartesian segment behind the
    // window (or behind the active segment). Record degradation only after
    // both preparation and queue commit succeed.
    command.buffer_mode = BufferMode::buffered;
    command.transition_mode = TransitionMode::none;
    command.transition_velocity = 0.0;
    command.transition_parameter = 0.0;
    const rt::ErrorCode prepared = prepare_cartesian_linear(command);
    if(prepared != rt::ErrorCode::ok) {
        return rt::Result<std::uint32_t>::failure(prepared);
    }
    const rt::ErrorCode queued = queue_.push_back(command);
    if(queued != rt::ErrorCode::ok) {
        return rt::Result<std::uint32_t>::failure(queued);
    }
    last_blend_degraded_id_ = command.command_id;
    return rt::Result<std::uint32_t>::success(command.command_id);
}

inline bool AxisGroup::verify_profile_monotonic(const otg::Profile1D &p, double length)
{
    if(!std::isfinite(length) || length < 0.0) {
        return false;
    }
    auto state_ok = [&](double pos, double vel) -> bool {
        return std::isfinite(pos) && std::isfinite(vel) &&
               vel >= -1e-9 && pos >= -1e-7 && pos <= length + 1e-7;
    };
    auto insert_sorted_unique = [](double *arr, int &cnt, int cap, double val) {
        for(int i = 0; i < cnt; ++i) {
            if(std::fabs(arr[i] - val) <= 1e-14) {
                return;
            }
        }
        if(cnt >= cap) {
            return;
        }
        int pos = cnt;
        while(pos > 0 && arr[pos - 1] > val) {
            arr[pos] = arr[pos - 1];
            --pos;
        }
        arr[pos] = val;
        ++cnt;
    };
    for(std::size_t idx = 0; idx < p.segment_count(); ++idx) {
        const otg::Segment1D &seg = p.segment(idx);
        if(seg.duration_cycles < 0 || !otg::is_finite(seg.start) ||
           !otg::is_finite(seg.finish) || !std::isfinite(seg.c0) ||
           !std::isfinite(seg.c1) || !std::isfinite(seg.c2) ||
           !std::isfinite(seg.c3) || !std::isfinite(seg.c4) ||
           !std::isfinite(seg.c5)) {
            return false;
        }
        if(!state_ok(seg.start.position, seg.start.velocity) ||
           !state_ok(seg.finish.position, seg.finish.velocity)) {
            return false;
        }
        if(seg.duration_cycles == 0) {
            continue;
        }
        const double dur_d = static_cast<double>(seg.duration_cycles);
        // Normalized u = x / dur_d in [0, 1]:
        //   p(u) = d0 + d1*u + d2*u^2 + d3*u^3 + d4*u^4 + d5*u^5
        //   v(u) = v0 + v1*u + v2*u^2 + v3*u^3 + v4*u^4
        //   a_u(u) = v'(u) = v1 + 2*v2*u + 3*v3*u^2 + 4*v4*u^3
        //   j_u(u) = v''(u) = 2*v2 + 6*v3*u + 12*v4*u^2
        const double d0 = seg.c0;
        const double d1 = seg.c1 * dur_d;
        const double d2 = (seg.c2 * dur_d) * dur_d;
        const double d3 = ((seg.c3 * dur_d) * dur_d) * dur_d;
        const double d4 = (((seg.c4 * dur_d) * dur_d) * dur_d) * dur_d;
        const double d5 = ((((seg.c5 * dur_d) * dur_d) * dur_d) * dur_d) * dur_d;
        const double v0 = seg.c1;
        const double v1 = 2.0 * (seg.c2 * dur_d);
        const double v2 = 3.0 * ((seg.c3 * dur_d) * dur_d);
        const double v3 = 4.0 * (((seg.c4 * dur_d) * dur_d) * dur_d);
        const double v4 = 5.0 * ((((seg.c5 * dur_d) * dur_d) * dur_d) * dur_d);
        if(!std::isfinite(d1) || !std::isfinite(d2) || !std::isfinite(d3) ||
           !std::isfinite(d4) || !std::isfinite(d5) || !std::isfinite(v1) ||
           !std::isfinite(v2) || !std::isfinite(v3) || !std::isfinite(v4)) {
            return false;
        }
        auto eval_p_u = [&](double u) -> double {
            return d0 + u * (d1 + u * (d2 + u * (d3 + u * (d4 + u * d5))));
        };
        auto eval_v_u = [&](double u) -> double {
            return v0 + u * (v1 + u * (v2 + u * (v3 + u * v4)));
        };
        auto eval_a_u = [&](double u) -> double {
            return v1 + u * (2.0 * v2 + u * (3.0 * v3 + u * (4.0 * v4)));
        };
        auto check_u = [&](double u) -> bool {
            if(!std::isfinite(u) || u <= 0.0 || u >= 1.0) {
                return true;
            }
            if(!state_ok(eval_p_u(u), eval_v_u(u))) {
                return false;
            }
            const double x = u * dur_d;
            const double xf = std::floor(x);
            if(xf > 0.0 && xf < dur_d) {
                const double uf = xf / dur_d;
                if(!state_ok(eval_p_u(uf), eval_v_u(uf))) return false;
            }
            const double xc = std::ceil(x);
            if(xc > 0.0 && xc < dur_d) {
                const double uc = xc / dur_d;
                if(!state_ok(eval_p_u(uc), eval_v_u(uc))) return false;
            }
            return true;
        };

        // Step 1: partition [0, 1] at all roots (and double-root vertex) of j_u(u) = 0
        // so a_u(u) is monotonic on every subinterval.
        double a_breaks[4] = {0.0, 1.0, 0.0, 0.0};
        int a_cnt = 2;
        const double qa = 12.0 * v4;
        const double qb = 6.0 * v3;
        const double qc = 2.0 * v2;
        double j_scale = std::fabs(qa);
        if(std::fabs(qb) > j_scale) j_scale = std::fabs(qb);
        if(std::fabs(qc) > j_scale) j_scale = std::fabs(qc);
        if(j_scale > 0.0) {
            if(std::fabs(qa) > 1.0e-15 * j_scale) {
                const double disc = qb * qb - 4.0 * qa * qc;
                if(std::isfinite(disc) && disc >= 0.0) {
                    const double sdisc = std::sqrt(disc);
                    const double q_tmp = -0.5 * (qb + (qb >= 0.0 ? sdisc : -sdisc));
                    const double r1 = q_tmp / qa;
                    const double r2 = q_tmp != 0.0 ? (qc / q_tmp) : 0.0;
                    if(std::isfinite(r1) && r1 > 0.0 && r1 < 1.0) {
                        insert_sorted_unique(a_breaks, a_cnt, 4, r1);
                    }
                    if(std::isfinite(r2) && r2 > 0.0 && r2 < 1.0) {
                        insert_sorted_unique(a_breaks, a_cnt, 4, r2);
                    }
                } else {
                    // Guard against slightly negative discriminant from rounding at a double root.
                    const double rv = -qb / (2.0 * qa);
                    if(std::isfinite(rv) && rv > 0.0 && rv < 1.0) {
                        insert_sorted_unique(a_breaks, a_cnt, 4, rv);
                    }
                }
            } else if(std::fabs(qb) > 1.0e-15 * j_scale) {
                const double r1 = -qc / qb;
                if(std::isfinite(r1) && r1 > 0.0 && r1 < 1.0) {
                    insert_sorted_unique(a_breaks, a_cnt, 4, r1);
                }
            }
        }

        // Step 2: collect EVERY interior a_break (capturing multiple/tangential
        // roots of a_u(u) = 0 that coincide with j_u(u) = 0!) PLUS all strict
        // sign-change roots of a_u(u) = 0 so v(u) is monotonic on every subinterval.
        double v_breaks[8] = {0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        int v_cnt = 2;
        for(int k = 1; k + 1 < a_cnt; ++k) {
            insert_sorted_unique(v_breaks, v_cnt, 8, a_breaks[k]);
        }
        for(int k = 0; k + 1 < a_cnt; ++k) {
            double lo = a_breaks[k];
            double hi = a_breaks[k + 1];
            const double alo = eval_a_u(lo);
            const double ahi = eval_a_u(hi);
            if(!std::isfinite(alo) || !std::isfinite(ahi)) {
                return false;
            }
            if((alo < 0.0 && ahi > 0.0) || (alo > 0.0 && ahi < 0.0)) {
                double fl = alo;
                for(int it = 0; it < 56; ++it) {
                    const double mid = 0.5 * (lo + hi);
                    const double fm = eval_a_u(mid);
                    if(!std::isfinite(fm)) return false;
                    if((fl < 0.0 && fm <= 0.0) || (fl > 0.0 && fm >= 0.0)) {
                        lo = mid;
                        fl = fm;
                    } else {
                        hi = mid;
                    }
                }
                insert_sorted_unique(v_breaks, v_cnt, 8, 0.5 * (lo + hi));
            }
        }

        // Step 3: verify every velocity-partition point AND every sign-change
        // root of v(u) = 0 (all interior extrema of p(u) in [0, 1]).
        for(int k = 1; k + 1 < v_cnt; ++k) {
            if(!check_u(v_breaks[k])) return false;
        }
        for(int k = 0; k + 1 < v_cnt; ++k) {
            double lo = v_breaks[k];
            double hi = v_breaks[k + 1];
            const double vlo = eval_v_u(lo);
            const double vhi = eval_v_u(hi);
            if(!std::isfinite(vlo) || !std::isfinite(vhi)) {
                return false;
            }
            if((vlo < 0.0 && vhi > 0.0) || (vlo > 0.0 && vhi < 0.0)) {
                double fl = vlo;
                for(int it = 0; it < 56; ++it) {
                    const double mid = 0.5 * (lo + hi);
                    const double fm = eval_v_u(mid);
                    if(!std::isfinite(fm)) return false;
                    if((fl < 0.0 && fm <= 0.0) || (fl > 0.0 && fm >= 0.0)) {
                        lo = mid;
                        fl = fm;
                    } else {
                        hi = mid;
                    }
                }
                if(!check_u(0.5 * (lo + hi))) return false;
            }
        }
    }
    return true;
}

// Bidirectional node scan and per-line profile planning over every
// piece from start_index onward inside an isolated staging buffer.
inline bool AxisGroup::cart_window_rebuild_storage(CartStorage &storage,
                                                   std::size_t start_index,
                                                   double entry_velocity,
                                                   double entry_acceleration,
                                                   double acc,
                                                   double dec,
                                                   double jerk) const
{
    const std::size_t count = storage.size();
    if(start_index >= count) {
        return false;
    }

    // Forward pass: reachable node velocities.
    double v = entry_velocity;
    for(std::size_t i = start_index; i < count; ++i) {
        CartPiece &piece = storage[i];
        if(piece.corner) {
            v = v < piece.cap ? v : piece.cap;
            piece.v_in = v;
            piece.v_out = v;
            continue;
        }
        piece.v_in = v;
        double reach = plan::jerk_reachable_speed(v, piece.length, acc, jerk);
        reach = reach < piece.cap ? reach : piece.cap;
        if(pose_frames_.cartesian_velocity_limit_ > 0.0 &&
           reach > pose_frames_.cartesian_velocity_limit_) {
            reach = pose_frames_.cartesian_velocity_limit_;
        }
        piece.v_out = reach;
        v = reach;
    }
    // Backward pass: terminal rest.
    v = 0.0;
    for(std::size_t r = count; r > start_index; --r) {
        CartPiece &piece = storage[r - 1];
        if(piece.corner) {
            v = v < piece.cap ? v : piece.cap;
            piece.v_out = piece.v_out < v ? piece.v_out : v;
            piece.v_in = piece.v_out;
            v = piece.v_in;
            continue;
        }
        piece.v_out = piece.v_out < v ? piece.v_out : v;
        double reach =
            plan::jerk_reachable_speed(piece.v_out, piece.length, dec, jerk);
        piece.v_in = piece.v_in < reach ? piece.v_in : reach;
        v = piece.v_in;
    }
    constexpr double MaxWindowCycles = 1.0e15;

    for(std::size_t i = start_index; i < count; ++i) {
        CartPiece &piece = storage[i];
        if(piece.corner) {
            if(piece.length <= 0.0) {
                piece.duration = 0;
                continue;
            }
            if(!std::isfinite(piece.v_in) || piece.v_in <= 0.0) {
                return false;
            }
            const double raw_cycles = piece.length / piece.v_in;
            if(!std::isfinite(raw_cycles) || raw_cycles < 0.0 ||
               raw_cycles > MaxWindowCycles) {
                return false;
            }
            const std::int64_t ceiled =
                static_cast<std::int64_t>(std::ceil(raw_cycles));
            piece.duration = ceiled < 1 ? 1 : ceiled;
            continue;
        }
        const bool live_entry = i == start_index;
        const double entry_v = live_entry ? entry_velocity : piece.v_in;
        const double entry_a = live_entry ? entry_acceleration : 0.0;
        double cap = piece.cap;
        if(pose_frames_.cartesian_velocity_limit_ > 0.0 &&
           cap > pose_frames_.cartesian_velocity_limit_) {
            cap = pose_frames_.cartesian_velocity_limit_;
        }
        // Spec §2 #9 live-entry overspeed guard: when live entry speed
        // (including mandatory coast from positive entry acceleration:
        // v_entry + a_entry^2 / (2*jerk)) exceeds piece cap or exit target,
        // require the final adopted profile (after any fixed-time refinement)
        // to pass verify_profile_monotonic without reversing or overshooting
        // piece.length. Non-overspeed pieces keep legacy KB-049/KB-073/KB-086
        // admission behavior.
        const double v_coast =
            entry_a > 0.0 ? entry_v + (entry_a * entry_a) / (2.0 * jerk) : entry_v;
        const bool entry_overspeed = live_entry &&
                                     (v_coast > cap + 1e-12 ||
                                      v_coast > piece.v_out + 1e-12);
        if(live_entry && entry_v > cap) {
            cap = entry_v;
        }
        const otg::Limits1D lim{cap, acc, dec, jerk};
        const rt::Result<otg::Profile1D> profile = otg::plan_time_optimal(
            {0.0, entry_v, entry_a}, {piece.length, piece.v_out, 0.0},
            lim);
        if(!profile) {
            return false;
        }
        piece.profile = profile.value();
        piece.duration = piece.profile.duration_cycles();
        const bool initial_ok =
            !entry_overspeed || verify_profile_monotonic(piece.profile, piece.length);
        const double avg_v = entry_v > piece.v_out
            ? entry_v : (piece.v_out > 1e-12 ? piece.v_out : entry_v);
        if(avg_v > 1e-12) {
            const double raw_ideal = std::ceil(piece.length / avg_v);
            if(std::isfinite(raw_ideal) && raw_ideal >= 1.0 &&
               raw_ideal <= MaxWindowCycles) {
                const std::int64_t ideal = static_cast<std::int64_t>(raw_ideal);
                if(piece.duration > ideal + 4 || !initial_ok) {
                    for(std::int64_t t = ideal; t <= ideal + 4; ++t) {
                        const rt::Result<otg::Profile1D> ft =
                            otg::solve_fixed_time(
                                {0.0, entry_v, entry_a},
                                {piece.length, piece.v_out, 0.0}, lim, t);
                        if(ft && (!entry_overspeed ||
                                  verify_profile_monotonic(ft.value(), piece.length))) {
                            piece.profile = ft.value();
                            piece.duration = ft.value().duration_cycles();
                            break;
                        }
                    }
                }
            }
        }
        if(entry_overspeed && !verify_profile_monotonic(piece.profile, piece.length)) {
            return false;
        }
    }
    return true;
}

inline geom::Vec3 AxisGroup::cart_piece_point(const CartPiece &piece, double s) const
{
    if(piece.corner) {
        const double u = geom::quintic_parameter_at_length(piece.blend, s);
        return geom::quintic_point(piece.blend, u);
    }
    const double clamped = s < 0.0 ? 0.0 : (s > piece.length ? piece.length : s);
    return geom::Vec3{piece.start.x + piece.dir.x * clamped,
                      piece.start.y + piece.dir.y * clamped,
                      piece.start.z + piece.dir.z * clamped};
}

inline void AxisGroup::cart_piece_pose(const CartPiece &piece, double s,
                                       geom::RigidTransform &tcp) const
{
    tcp.translation = cart_piece_point(piece, s);
    const double clamped = s < 0.0 ? 0.0 : (s > piece.length ? piece.length : s);
    const double frac = piece.length > 1e-15 ? clamped / piece.length : 1.0;
    double rel[3][3] = {};
    geom::rodrigues(piece.axis, piece.angle * frac, rel);
    geom::rotation_multiply(piece.rotation_start, rel, tcp.rotation);
}

inline bool AxisGroup::cart_window_emit(geom::Vec3 point)
{
    double q[MaxAxes] = {};
    rt::ErrorCode solved =
        pose_frames_.kinematics_->inverse(point, cartesian_.window_joints_, axes_.size(), q);
    if(solved == rt::ErrorCode::ok &&
       pose_frames_.kinematics_->singularity_margin(q, axes_.size()) <
           pose_frames_.kinematics_min_margin_) {
        solved = rt::ErrorCode::precondition_failed;
    }
    if(solved != rt::ErrorCode::ok) {
        cartesian_.last_error_ = solved;
        abort_motion();
        set_group_error(solved);
        return false;
    }
    for(std::size_t i = 0; i < axes_.size(); ++i) {
        axes_[i]->set_synchronized_position(q[i]);
        cartesian_.window_joints_[i] = q[i];
    }
    return true;
}

inline bool AxisGroup::cart_window_emit_pose(const geom::RigidTransform &tcp)
{
    double q[MaxAxes] = {};
    const geom::RigidTransform flange =
        geom::compose(tcp, pose_frames_.active_pose_tool_inverse_);
    kin::Pose6 pose{};
    pose.position[0] = flange.translation.x;
    pose.position[1] = flange.translation.y;
    pose.position[2] = flange.translation.z;
    for(int r = 0; r < 3; ++r) {
        for(int c = 0; c < 3; ++c) {
            pose.rotation[r][c] = flange.rotation[r][c];
        }
    }
    rt::ErrorCode solved = pose_frames_.pose_kinematics_->inverse(
        pose, cartesian_.window_joints_, pose_frames_.pose_max_joint_step_, q);
    if(solved == rt::ErrorCode::ok &&
       pose_frames_.pose_kinematics_->singularity_margin(q) <
           pose_frames_.pose_min_margin_) {
        solved = rt::ErrorCode::precondition_failed;
    }
    if(solved != rt::ErrorCode::ok) {
        cartesian_.last_error_ = solved;
        abort_motion();
        set_group_error(solved);
        return false;
    }
    for(std::size_t i = 0; i < axes_.size(); ++i) {
        axes_[i]->set_synchronized_position(q[i]);
        cartesian_.window_joints_[i] = q[i];
    }
    return true;
}

inline void AxisGroup::cart_window_cycle()
{
    if(cartesian_.window_stopping_) {
        ++cartesian_.halt_tick_;
        const otg::State1D state = otg::sample(
            cartesian_.halt_profile_, rt::CycleTick::from_cycles(cartesian_.halt_tick_));
        if(cartesian_.window_pose_) {
            geom::RigidTransform tcp{};
            cart_window_pose_at(cartesian_.halt_origin_ + state.position, tcp);
            if(!cart_window_emit_pose(tcp)) {
                return;
            }
        } else {
            const geom::Vec3 point =
                cart_window_point_at(cartesian_.halt_origin_ + state.position);
            if(!cart_window_emit(point)) {
                return;
            }
        }
        if(cartesian_.halt_tick_ >= cartesian_.halt_duration_) {
            cart_window_reset();
            clear_axes_synchronized();
            status_ = GroupStatus::standby;
            start_next_queued();
        }
        return;
    }

    ++cartesian_.piece_tick_;
    CartPiece &piece = cartesian_.window_[cartesian_.piece_index_];
    double s = 0.0;
    if(piece.corner) {
        s = piece.v_in * static_cast<double>(cartesian_.piece_tick_);
        s = s > piece.length ? piece.length : s;
    } else {
        const otg::State1D state = otg::sample(
            piece.profile, rt::CycleTick::from_cycles(cartesian_.piece_tick_));
        s = state.position;
    }
    if(cartesian_.window_pose_) {
        geom::RigidTransform tcp{};
        cart_piece_pose(piece, s, tcp);
        if(!cart_window_emit_pose(tcp)) {
            return;
        }
    } else {
        if(!cart_window_emit(cart_piece_point(piece, s))) {
            return;
        }
    }
    if(cartesian_.piece_tick_ >= piece.duration) {
        if(cartesian_.piece_index_ + 1 < cartesian_.window_.size()) {
            ++cartesian_.piece_index_;
            cartesian_.piece_tick_ = 0;
            // Entry state for the freshly entered piece.
            const CartPiece &next = cartesian_.window_[cartesian_.piece_index_];
            cartesian_.window_entry_velocity_ = next.v_in;
            cartesian_.window_entry_acceleration_ = 0.0;
        } else {
            cart_window_reset();
            clear_axes_synchronized();
            status_ = GroupStatus::standby;
            start_next_queued();
        }
    }
}

// Composite arc-length lookup from the live point onward (halt walker).
inline geom::Vec3 AxisGroup::cart_window_point_at(double composite) const
{
    double remaining = composite;
    for(std::size_t i = cartesian_.piece_index_; i < cartesian_.window_.size(); ++i) {
        const CartPiece &piece = cartesian_.window_[i];
        double offset = 0.0;
        if(i == cartesian_.piece_index_) {
            offset = cartesian_.halt_piece_offset_;
        }
        const double available = piece.length - offset;
        if(remaining <= available) {
            return cart_piece_point(piece, offset + remaining);
        }
        remaining -= available;
    }
    const CartPiece &last = cartesian_.window_[cartesian_.window_.size() - 1];
    return cart_piece_point(last, last.length);
}

inline void AxisGroup::cart_window_pose_at(double composite,
                                           geom::RigidTransform &tcp) const
{
    double remaining = composite;
    for(std::size_t i = cartesian_.piece_index_; i < cartesian_.window_.size(); ++i) {
        const CartPiece &piece = cartesian_.window_[i];
        double offset = 0.0;
        if(i == cartesian_.piece_index_) {
            offset = cartesian_.halt_piece_offset_;
        }
        const double available = piece.length - offset;
        if(remaining <= available) {
            cart_piece_pose(piece, offset + remaining, tcp);
            return;
        }
        remaining -= available;
    }
    const CartPiece &last = cartesian_.window_[cartesian_.window_.size() - 1];
    cart_piece_pose(last, last.length, tcp);
}

inline rt::ErrorCode AxisGroup::cart_window_stop(double deceleration, double jerk)
{
    if(!std::isfinite(deceleration) || deceleration <= 0.0 ||
       !std::isfinite(jerk) || jerk <= 0.0) {
        return rt::ErrorCode::invalid_argument;
    }
    CartPiece &piece = cartesian_.window_[cartesian_.piece_index_];
    otg::State1D state{};
    if(piece.corner) {
        double s = piece.v_in * static_cast<double>(cartesian_.piece_tick_);
        s = s > piece.length ? piece.length : s;
        state = {s, piece.v_in, 0.0};
    } else {
        state = otg::sample(piece.profile,
                            rt::CycleTick::from_cycles(cartesian_.piece_tick_));
    }
    double remaining = piece.length - state.position;
    for(std::size_t i = cartesian_.piece_index_ + 1; i < cartesian_.window_.size(); ++i) {
        remaining += cartesian_.window_[i].length;
    }
    const otg::Limits1D halt_limits{state.velocity > 1e-12 ? state.velocity
                                                           : 1e-12,
                                    deceleration, deceleration, jerk};
    double target = state.velocity * state.velocity / (2.0 * deceleration) +
                    state.velocity * (deceleration / jerk);
    if(target > remaining) {
        target = remaining;
    }
    rt::Result<otg::Profile1D> halt =
        rt::Result<otg::Profile1D>::failure(rt::ErrorCode::infeasible);
    for(int attempt = 0; attempt < 8; ++attempt) {
        halt = otg::plan_time_optimal({0.0, state.velocity, state.acceleration},
                                      {target, 0.0, 0.0}, halt_limits);
        if(halt || target >= remaining) {
            break;
        }
        target = target * 1.5 < remaining ? target * 1.5 : remaining;
    }
    if(!halt) {
        if(std::fabs(state.velocity) <= 1e-12 &&
           std::fabs(state.acceleration) <= 1e-12) {
            cart_window_reset();
            clear_axes_synchronized();
            queue_.clear();
            status_ = GroupStatus::standby;
            return rt::ErrorCode::ok;
        }
        // Cannot form a feasible braking trajectory within the remaining path
        // under the requested deceleration/jerk: leave active motion untouched.
        return rt::ErrorCode::infeasible;
    }
    cartesian_.halt_profile_ = halt.value();
    cartesian_.halt_duration_ = cartesian_.halt_profile_.duration_cycles();
    cartesian_.halt_tick_ = 0;
    cartesian_.halt_origin_ = 0.0;
    cartesian_.halt_piece_offset_ = state.position;
    cartesian_.window_stopping_ = true;
    queue_.clear();
    status_ = GroupStatus::stopping;
    return rt::ErrorCode::ok;
}

inline void AxisGroup::cart_window_reset()
{
    cartesian_.window_.clear();
    cartesian_.staging_window_.clear();
    cartesian_.window_active_ = false;
    cartesian_.window_stopping_ = false;
    cartesian_.window_pose_ = false;
    cartesian_.piece_index_ = 0;
    cartesian_.piece_tick_ = 0;
    cartesian_.halt_tick_ = 0;
    cartesian_.halt_duration_ = 0;
    cartesian_.halt_origin_ = 0.0;
    cartesian_.halt_piece_offset_ = 0.0;
}

// Cartesian v2-C (approved addendum): fuse the active Cartesian line,
// a Cartesian-space quintic corner inside the tolerance band, and the
// successor line into one chain driven by one profile planned from the
// live path state. The chain velocity carries the corner curvature cap;
// orientation rides a single geodesic over the whole chain (declared).
// Reflex corners, too-late submissions, and chains that do not beat the
// full-stop baseline degrade to BUFFERED and are reported.
inline rt::Result<std::uint32_t> AxisGroup::submit_cartesian_blend(GroupCommand command)
{
    if(command.command_id == 0) {
        command.command_id = next_command_id_++;
    }
    if(command.coord_system != CoordSystem::mcs &&
       command.coord_system != CoordSystem::pcs) {
        return rt::Result<std::uint32_t>::failure(rt::ErrorCode::unsupported);
    }
    if(command.relative ||
       (pose_frames_.kinematics_ == nullptr && pose_frames_.pose_kinematics_ == nullptr)) {
        return rt::Result<std::uint32_t>::failure(rt::ErrorCode::unsupported);
    }
    // Mixed-mode blending, arc/rotation-driven actives, committed
    // chains, windows, and non-empty queues are all outside the v1
    // fusion shape.
    if(!active_ || status_ != GroupStatus::moving ||
       active_kind_ != GroupPathKind::cartesian_linear ||
       active_command_.dynamic_pcs ||
       cartesian_.takeover_active_ ||
       cartesian_.active_segment_.arc_path || cartesian_.active_segment_.angle_driven ||
       cartesian_.active_segment_.chain || joint_window_.active_ || !queue_.empty() ||
       active_path_length_ <= 0.0) {
        return rt::Result<std::uint32_t>::failure(rt::ErrorCode::unsupported);
    }

    // Successor target in the Cartesian (TCP) domain.
    geom::Vec3 target_point = cartesian_part(command.target);
    geom::RigidTransform target_pose{};
    if(pose_frames_.pose_kinematics_ != nullptr) {
        target_pose = geom::make_rpy_transform(
            command.target.value[0], command.target.value[1],
            command.target.value[2], command.target.value[3],
            command.target.value[4], command.target.value[5]);
        if(command.coord_system == CoordSystem::pcs) {
            target_pose = geom::compose(pose_frames_.workpiece_frame_, target_pose);
        }
        target_point = target_pose.translation;
    } else {
        if(command.coord_system == CoordSystem::pcs) {
            target_point = geom::transform_point(pose_frames_.workpiece_frame_, target_point);
        }
        target_point = target_point - pose_frames_.tool_offset_;
    }

    // Live path state and geometry.
    const otg::State1D live =
        otg::sample(active_profile_, rt::CycleTick::from_cycles(active_tick_));
    const double s_live = live.position < 0.0
                              ? 0.0
                              : (live.position > active_path_length_
                                     ? active_path_length_
                                     : live.position);
    const double remaining = active_path_length_ - s_live;
    const geom::Vec3 live_point =
        cartesian_point_at(cartesian_.active_segment_, s_live / active_path_length_);
    const geom::Vec3 corner_point = geom::Vec3{
        cartesian_.active_segment_.start.x + cartesian_.active_segment_.delta.x,
        cartesian_.active_segment_.start.y + cartesian_.active_segment_.delta.y,
        cartesian_.active_segment_.start.z + cartesian_.active_segment_.delta.z};
    const double active_len = geom::norm(cartesian_.active_segment_.delta);
    if(active_len <= 1e-12) {
        return rt::Result<std::uint32_t>::failure(rt::ErrorCode::unsupported);
    }
    const geom::Vec3 t0{cartesian_.active_segment_.delta.x / active_len,
                        cartesian_.active_segment_.delta.y / active_len,
                        cartesian_.active_segment_.delta.z / active_len};
    const geom::Vec3 out_vec = target_point - corner_point;
    const double len_b = geom::norm(out_vec);
    const double dot = len_b > 1e-12
                           ? (t0.x * out_vec.x + t0.y * out_vec.y +
                              t0.z * out_vec.z) /
                                 len_b
                           : -1.0;

    bool degrade = false;
    double trim = 0.0;
    bool passthrough = false;
    if(len_b <= 1e-12 || dot <= -0.999) {
        degrade = true;
    } else if(dot >= 1.0 - 1e-9) {
        passthrough = true;
    } else {
        const geom::Vec3 t1{out_vec.x / len_b, out_vec.y / len_b,
                            out_vec.z / len_b};
        const double turn = geom::norm(t1 - t0);
        trim = command.transition_parameter * 96.0 / (23.0 * turn);
        const double room = remaining < len_b ? remaining : len_b;
        if(trim > 0.5 * room) {
            trim = 0.5 * room;
        }
        if(trim <= 1e-9 || remaining <= trim) {
            degrade = true;
        }
    }

    CartesianSegment segment{};
    rt::Result<otg::Profile1D> chain_profile =
        rt::Result<otg::Profile1D>::failure(rt::ErrorCode::invalid_argument);
    if(!degrade) {
        const geom::Vec3 t1{out_vec.x / len_b, out_vec.y / len_b,
                            out_vec.z / len_b};
        segment.pose = cartesian_.active_segment_.pose;
        segment.chain = true;
        segment.start = live_point;
        segment.dir1 = t0;
        if(passthrough) {
            segment.line1 = remaining;
            segment.exit_point = corner_point;
        } else {
            const geom::Vec3 entry{corner_point.x - t0.x * trim,
                                   corner_point.y - t0.y * trim,
                                   corner_point.z - t0.z * trim};
            const geom::Vec3 exit{corner_point.x + t1.x * trim,
                                  corner_point.y + t1.y * trim,
                                  corner_point.z + t1.z * trim};
            const rt::Result<geom::QuinticBlendSegment> blend =
                geom::make_quintic_blend(entry, corner_point, exit,
                                         command.transition_parameter);
            if(!blend) {
                degrade = true;
            } else {
                segment.corner = blend.value();
                segment.line1 = remaining - trim;
                segment.exit_point = exit;
            }
        }
        segment.dir2 = t1;
        segment.line2 = len_b - trim;
        segment.delta = target_point - live_point;
        segment.length = segment.line1 + segment.corner.length + segment.line2;

        if(!degrade && segment.pose) {
            const geom::RigidTransform live_tcp = pose_start_tcp(cartesian_.joints_);
            if(command.orientation_mode == OrientationMode::constant) {
                for(int i = 0; i < 3; ++i) {
                    for(int j = 0; j < 3; ++j) {
                        target_pose.rotation[i][j] = live_tcp.rotation[i][j];
                    }
                }
            }
            for(int i = 0; i < 3; ++i) {
                for(int j = 0; j < 3; ++j) {
                    segment.rotation_start[i][j] = live_tcp.rotation[i][j];
                }
            }
            geom::relative_axis_angle(live_tcp.rotation, target_pose.rotation,
                                      segment.axis, segment.angle);
            if(segment.angle >= 3.14159265358979323846 - 1e-6) {
                return rt::Result<std::uint32_t>::failure(
                    rt::ErrorCode::invalid_argument);
            }
        }
    }

    if(!degrade) {
        // Chain envelope: both commands and the corner curvature cap.
        GroupCommand fused = command;
        fused.velocity = fused.velocity < active_command_.velocity
                             ? fused.velocity
                             : active_command_.velocity;
        fused.acceleration = fused.acceleration < active_command_.acceleration
                                 ? fused.acceleration
                                 : active_command_.acceleration;
        fused.deceleration = fused.deceleration < active_command_.deceleration
                                 ? fused.deceleration
                                 : active_command_.deceleration;
        fused.jerk =
            fused.jerk < active_command_.jerk ? fused.jerk : active_command_.jerk;
        if(command.transition_velocity > 0.0 &&
           command.transition_velocity < fused.velocity) {
            // This planner has one profile for the fused chain, so the
            // explicit junction cap conservatively bounds that profile.
            fused.velocity = command.transition_velocity;
        }
        if(segment.corner.max_curvature > 1e-12) {
            const double axis_accel =
                fused.acceleration < fused.deceleration ? fused.acceleration
                                                        : fused.deceleration;
            const double cap = std::sqrt(axis_accel / segment.corner.max_curvature);
            if(cap < fused.velocity) {
                fused.velocity = cap;
            }
        }
        double chain_seed[MaxAxes] = {};
        for(std::size_t i = 0; i < axes_.size(); ++i) {
            chain_seed[i] = cartesian_.joints_[i];
        }
        const rt::ErrorCode validated =
            prevalidate_cartesian(fused, segment, chain_seed);
        if(validated != rt::ErrorCode::ok) {
            return rt::Result<std::uint32_t>::failure(validated);
        }
        chain_profile = otg::plan_time_optimal(
            {0.0, live.velocity, live.acceleration},
            {fused.cart.length, 0.0, 0.0},
            {fused.velocity, fused.acceleration, fused.deceleration, fused.jerk});
        if(!chain_profile) {
            degrade = true;
        } else {
            // Constructive gate: the fused chain must beat the full-stop
            // baseline (finish the active segment, then run the successor
            // from rest).
            const rt::Result<otg::Profile1D> tail = otg::plan_time_optimal(
                {0.0, 0.0, 0.0}, {len_b, 0.0, 0.0},
                {command.velocity, command.acceleration, command.deceleration,
                 command.jerk});
            if(tail) {
                const std::int64_t baseline = (active_duration_ - active_tick_) +
                                              tail.value().duration_cycles();
                if(chain_profile.value().duration_cycles() >= baseline) {
                    degrade = true;
                }
            } else {
                degrade = true;
            }
        }
        if(!degrade) {
            active_command_ = fused;
            cartesian_.active_segment_ = fused.cart;
            active_kind_ = GroupPathKind::cartesian_linear;
            active_arc_ = geom::ArcSegment{};
            active_path_length_ = fused.cart.length;
            active_profile_ = chain_profile.value();
            active_tick_ = 0;
            active_duration_ = active_profile_.duration_cycles();
            for(std::size_t i = 0; i < axes_.size(); ++i) {
                active_start_[i] = axes_[i]->snapshot().command_position;
                active_finish_[i] = fused.target.value[i];
            }
            return rt::Result<std::uint32_t>::success(command.command_id);
        }
    }

    // Reported degradation to a plain buffered Cartesian segment. Record
    // degradation only after both preparation and queue commit succeed.
    command.buffer_mode = BufferMode::buffered;
    command.transition_mode = TransitionMode::none;
    command.transition_velocity = 0.0;
    command.transition_parameter = 0.0;
    const rt::ErrorCode prepared = prepare_cartesian_linear(command);
    if(prepared != rt::ErrorCode::ok) {
        return rt::Result<std::uint32_t>::failure(prepared);
    }
    const rt::ErrorCode queued = queue_.push_back(command);
    if(queued != rt::ErrorCode::ok) {
        return rt::Result<std::uint32_t>::failure(queued);
    }
    last_blend_degraded_id_ = command.command_id;
    return rt::Result<std::uint32_t>::success(command.command_id);
}

inline rt::ErrorCode AxisGroup::prepare_cartesian_linear(GroupCommand &command)
{
    const rt::ErrorCode guarded = cartesian_guards(command);
    if(guarded != rt::ErrorCode::ok) {
        return guarded;
    }
    double chain[MaxAxes] = {};
    segment_start_joints(command, chain);

    CartesianSegment segment{};
    if(pose_frames_.pose_kinematics_ != nullptr) {
        segment.pose = true;
        const geom::RigidTransform requested = geom::make_rpy_transform(
            command.target.value[0], command.target.value[1],
            command.target.value[2], command.target.value[3],
            command.target.value[4], command.target.value[5]);
        const geom::RigidTransform start = pose_start_tcp(chain);
        geom::RigidTransform target = requested;
        if(command.relative) {
            geom::Vec3 displacement = requested.translation;
            if(command.coord_system == CoordSystem::pcs) {
                displacement = geom::transform_rotate(pose_frames_.workpiece_frame_, displacement);
            }
            target.translation = start.translation + displacement;
            if(command.orientation_mode == OrientationMode::constant) {
                for(int i = 0; i < 3; ++i) {
                    for(int j = 0; j < 3; ++j) {
                        target.rotation[i][j] = start.rotation[i][j];
                    }
                }
            } else {
                geom::rotation_multiply(start.rotation, requested.rotation,
                                        target.rotation);
            }
        } else {
            if(command.coord_system == CoordSystem::pcs) {
                target = geom::compose(pose_frames_.workpiece_frame_, target);
            }
            if(command.orientation_mode == OrientationMode::constant) {
                for(int i = 0; i < 3; ++i) {
                    for(int j = 0; j < 3; ++j) {
                        target.rotation[i][j] = start.rotation[i][j];
                    }
                }
            }
        }
        segment.start = start.translation;
        segment.delta = target.translation - start.translation;
        for(int i = 0; i < 3; ++i) {
            for(int j = 0; j < 3; ++j) {
                segment.rotation_start[i][j] = start.rotation[i][j];
            }
        }
        geom::relative_axis_angle(start.rotation, target.rotation, segment.axis,
                                  segment.angle);
        if(segment.angle >= 3.14159265358979323846 - 1e-6) {
            return rt::ErrorCode::invalid_argument;
        }
        segment.length = geom::norm(segment.delta);
        if(segment.length < 1e-12 && segment.angle > 0.0) {
            segment.angle_driven = true;
            segment.length = segment.angle;
        }
    } else {
        geom::Vec3 point = cartesian_part(command.target);
        geom::Vec3 start{};
        const rt::ErrorCode forwarded =
            pose_frames_.kinematics_->forward(chain, axes_.size(), start);
        if(forwarded != rt::ErrorCode::ok) {
            return forwarded;
        }
        if(command.relative) {
            if(command.coord_system == CoordSystem::pcs) {
                point = geom::transform_rotate(pose_frames_.workpiece_frame_, point);
            }
            point = start + point;
        } else {
            if(command.coord_system == CoordSystem::pcs) {
                point = geom::transform_point(pose_frames_.workpiece_frame_, point);
            }
            point = point - pose_frames_.tool_offset_;
        }
        segment.start = start;
        segment.delta = point - start;
        segment.length = geom::norm(segment.delta);
    }
    command.relative = false;
    return prevalidate_cartesian(command, segment, chain);
}

// Cartesian v2-B / Y5: BORDER / CENTER / RADIUS arcs in either xy_helical
// (KB-047 default: XY circle + linear Z) or spatial_3d (true arbitrary 3D
// plane oriented by circ_plane_normal). Pose groups ride the start-to-target
// geodesic along the arc fraction; aux orientation slots are ignored.
inline rt::ErrorCode AxisGroup::prepare_cartesian_circular(GroupCommand &command)
{
    const rt::ErrorCode guarded = cartesian_guards(command);
    if(guarded != rt::ErrorCode::ok) {
        return guarded;
    }
    const bool spatial = command.circ_plane_mode == CircPlaneMode::spatial_3d;
    if(spatial && pose_frames_.pose_kinematics_ == nullptr &&
       (pose_frames_.kinematics_ == nullptr ||
        pose_frames_.kinematics_->cartesian_count() != 3)) {
        return rt::ErrorCode::unsupported;
    }
    const bool pcs = command.coord_system == CoordSystem::pcs;
    double chain[MaxAxes] = {};
    segment_start_joints(command, chain);

    CartesianSegment segment{};
    geom::Vec3 start_point{};
    geom::Vec3 aux_point =
        command.circ_mode == CircMode::radius ? geom::Vec3{} : cartesian_part(command.aux);
    geom::Vec3 target_point = cartesian_part(command.target);
    if(pose_frames_.pose_kinematics_ != nullptr) {
        segment.pose = true;
        const geom::RigidTransform requested = geom::make_rpy_transform(
            command.target.value[0], command.target.value[1],
            command.target.value[2], command.target.value[3],
            command.target.value[4], command.target.value[5]);
        const geom::RigidTransform start = pose_start_tcp(chain);
        start_point = start.translation;
        geom::RigidTransform target = requested;
        if(command.relative) {
            geom::Vec3 target_delta = requested.translation;
            if(pcs) {
                target_delta = geom::transform_rotate(pose_frames_.workpiece_frame_, target_delta);
                if(command.circ_mode != CircMode::radius) {
                    aux_point = geom::transform_rotate(pose_frames_.workpiece_frame_, aux_point);
                }
            }
            target.translation = start.translation + target_delta;
            if(command.circ_mode != CircMode::radius) {
                aux_point = start.translation + aux_point;
            }
            if(command.orientation_mode == OrientationMode::constant) {
                for(int i = 0; i < 3; ++i) {
                    for(int j = 0; j < 3; ++j) {
                        target.rotation[i][j] = start.rotation[i][j];
                    }
                }
            } else {
                geom::rotation_multiply(start.rotation, requested.rotation,
                                        target.rotation);
            }
        } else {
            if(pcs) {
                target = geom::compose(pose_frames_.workpiece_frame_, target);
                if(command.circ_mode != CircMode::radius) {
                    aux_point = geom::transform_point(pose_frames_.workpiece_frame_, aux_point);
                }
            }
            if(command.orientation_mode == OrientationMode::constant) {
                for(int i = 0; i < 3; ++i) {
                    for(int j = 0; j < 3; ++j) {
                        target.rotation[i][j] = start.rotation[i][j];
                    }
                }
            }
        }
        target_point = target.translation;
        for(int i = 0; i < 3; ++i) {
            for(int j = 0; j < 3; ++j) {
                segment.rotation_start[i][j] = start.rotation[i][j];
            }
        }
        geom::relative_axis_angle(start.rotation, target.rotation, segment.axis,
                                  segment.angle);
        if(segment.angle >= 3.14159265358979323846 - 1e-6) {
            return rt::ErrorCode::invalid_argument;
        }
    } else {
        geom::Vec3 start{};
        const rt::ErrorCode forwarded =
            pose_frames_.kinematics_->forward(chain, axes_.size(), start);
        if(forwarded != rt::ErrorCode::ok) {
            return forwarded;
        }
        start_point = start;
        if(command.relative) {
            if(pcs) {
                if(command.circ_mode != CircMode::radius) {
                    aux_point = geom::transform_rotate(pose_frames_.workpiece_frame_, aux_point);
                }
                target_point = geom::transform_rotate(pose_frames_.workpiece_frame_, target_point);
            }
            if(command.circ_mode != CircMode::radius) {
                aux_point = start + aux_point;
            }
            target_point = start + target_point;
        } else {
            if(pcs) {
                if(command.circ_mode != CircMode::radius) {
                    aux_point = geom::transform_point(pose_frames_.workpiece_frame_, aux_point);
                }
                target_point = geom::transform_point(pose_frames_.workpiece_frame_, target_point);
            }
            if(command.circ_mode != CircMode::radius) {
                aux_point = aux_point - pose_frames_.tool_offset_;
            }
            target_point = target_point - pose_frames_.tool_offset_;
        }
    }

    const bool ccw = command.path_choice == CircPathChoice::counter_clockwise;
    rt::Result<geom::ArcSegment> arc =
        rt::Result<geom::ArcSegment>::failure(rt::ErrorCode::invalid_argument);
    if(spatial) {
        // Free-vector transform: rotate plane normal by PCS only, never translate.
        const geom::Vec3 normal_mcs =
            pcs ? geom::transform_rotate(pose_frames_.workpiece_frame_,
                                         command.circ_plane_normal)
                : command.circ_plane_normal;
        if(command.circ_mode == CircMode::border) {
            arc = geom::make_spatial_arc_border(start_point, aux_point,
                                                target_point, normal_mcs, ccw);
        } else if(command.circ_mode == CircMode::center) {
            arc = geom::make_spatial_arc_center(start_point, aux_point,
                                                target_point, normal_mcs, ccw);
        } else {
            arc = geom::make_spatial_arc_radius(start_point, target_point,
                                                command.circ_radius, normal_mcs, ccw);
        }
        if(!arc) {
            return arc.error();
        }
    } else {
        const geom::Vec3 plane_start{start_point.x, start_point.y, 0.0};
        const geom::Vec3 plane_finish{target_point.x, target_point.y, 0.0};
        if(command.circ_mode == CircMode::border) {
            const geom::Vec3 plane_aux{aux_point.x, aux_point.y, 0.0};
            constexpr double PointTolerance = 1e-12;
            if(geom::norm(plane_aux - plane_start) <= PointTolerance ||
               geom::norm(plane_finish - plane_aux) <= PointTolerance ||
               geom::norm(plane_finish - plane_start) <= PointTolerance) {
                return rt::ErrorCode::invalid_argument;
            }
            arc = geom::make_arc(plane_start, plane_aux, plane_finish);
            if(!arc) {
                return rt::ErrorCode::invalid_argument;
            }
            if(arc.value().radius > geom::norm(plane_finish - plane_start) * 1e6) {
                return rt::ErrorCode::invalid_argument;
            }
            const CircPathChoice derived = arc.value().sweep >= 0.0
                                               ? CircPathChoice::counter_clockwise
                                               : CircPathChoice::clockwise;
            if(derived != command.path_choice) {
                return rt::ErrorCode::invalid_argument;
            }
            if(command.tolerance > 0.0) {
                const double via_sweep = geom::normalize_sweep(
                    geom::angle_of(plane_aux, arc.value().center) -
                        arc.value().start_angle,
                    arc.value().sweep);
                const double fraction = via_sweep / arc.value().sweep;
                const double expected_z = start_point.z +
                                          (target_point.z - start_point.z) * fraction;
                if(std::fabs(aux_point.z - expected_z) > command.tolerance) {
                    return rt::ErrorCode::invalid_argument;
                }
            }
        } else if(command.circ_mode == CircMode::center) {
            const geom::Vec3 plane_center{aux_point.x, aux_point.y, 0.0};
            arc = geom::make_arc_center_xy(plane_start, plane_center, plane_finish, ccw);
            if(!arc) {
                return arc.error();
            }
        } else {
            arc = geom::make_arc_radius_xy(plane_start, plane_finish,
                                           command.circ_radius, ccw);
            if(!arc) {
                return arc.error();
            }
        }
    }

    segment.arc_path = true;
    segment.arc = arc.value();
    segment.start = start_point;
    segment.delta = target_point - start_point;
    segment.length = arc.value().length;
    command.relative = false;
    return prevalidate_cartesian(command, segment, chain);
}

inline rt::ErrorCode AxisGroup::cartesian_guards(const GroupCommand &command) const
{
    if(command.coord_system != CoordSystem::mcs &&
       command.coord_system != CoordSystem::pcs) {
        return rt::ErrorCode::unsupported;
    }
    if((command.relative &&
        command.orientation_mode == OrientationMode::joint_space) ||
       command.buffer_mode == BufferMode::blending_low ||
       command.buffer_mode == BufferMode::blending_high ||
       command.transition_mode != TransitionMode::none ||
       command.transition_parameter != 0.0) {
        return rt::ErrorCode::unsupported;
    }
    if(pose_frames_.kinematics_ == nullptr && pose_frames_.pose_kinematics_ == nullptr) {
        return rt::ErrorCode::unsupported;
    }
    return rt::ErrorCode::ok;
}

inline void AxisGroup::segment_start_joints(const GroupCommand &command, double *chain) const
{
    const bool aborting = command.buffer_mode == BufferMode::aborting;
    for(std::size_t i = 0; i < axes_.size(); ++i) {
        chain[i] = aborting ? axes_[i]->snapshot().command_position
                            : queued_finish(i);
    }
}

inline geom::RigidTransform AxisGroup::pose_start_tcp(const double *chain) const
{
    kin::Pose6 flange{};
    pose_frames_.pose_kinematics_->forward(chain, flange);
    geom::RigidTransform start{};
    start.translation = geom::Vec3{flange.position[0], flange.position[1],
                                   flange.position[2]};
    for(int i = 0; i < 3; ++i) {
        for(int j = 0; j < 3; ++j) {
            start.rotation[i][j] = flange.rotation[i][j];
        }
    }
    return geom::compose(start, pose_frames_.pose_tool_);
}

// Shared 33-sample pre-validation and command commit for every
// Cartesian segment shape.
inline rt::ErrorCode AxisGroup::prevalidate_cartesian(GroupCommand &command,
                                    CartesianSegment &segment,
                                    double *chain)
{
    constexpr int Samples = 32;
    double q[MaxAxes] = {};
    double worst_step = 0.0;
    segment.interior_soft_limits_ok = true;
    cartesian_.pending_takeover_grid_valid_ = false;
    const bool enforce_companion_soft_limits =
        pose_frames_.translation_path_differential_ != nullptr &&
        !segment.pose && !segment.arc_path && !segment.chain;
    const bool record_takeover_grid =
        command.buffer_mode == BufferMode::aborting &&
        !segment.pose && !segment.arc_path && !segment.chain &&
        axes_.size() >= 2 && axes_.size() <= 3;

    for(int k = 0; k <= Samples; ++k) {
        const double fraction =
            static_cast<double>(k) / static_cast<double>(Samples);
        rt::ErrorCode solved = rt::ErrorCode::ok;
        if(segment.pose) {
            geom::RigidTransform tcp{};
            cartesian_pose_at(segment, fraction, tcp);
            const geom::RigidTransform flange_target =
                geom::compose(tcp, pose_frames_.pose_tool_inverse_);
            kin::Pose6 pose{};
            pose.position[0] = flange_target.translation.x;
            pose.position[1] = flange_target.translation.y;
            pose.position[2] = flange_target.translation.z;
            for(int i = 0; i < 3; ++i) {
                for(int j = 0; j < 3; ++j) {
                    pose.rotation[i][j] = flange_target.rotation[i][j];
                }
            }
            solved = pose_frames_.pose_kinematics_->inverse(pose, chain,
                                               pose_frames_.pose_max_joint_step_, q);
            if(solved == rt::ErrorCode::ok &&
               pose_frames_.pose_kinematics_->singularity_margin(q) < pose_frames_.pose_min_margin_) {
                return rt::ErrorCode::precondition_failed;
            }
        } else {
            const geom::Vec3 sample = cartesian_point_at(segment, fraction);
            solved = pose_frames_.kinematics_->inverse(sample, chain, axes_.size(), q);
            if(solved == rt::ErrorCode::ok &&
               pose_frames_.kinematics_->singularity_margin(q, axes_.size()) <
                   pose_frames_.kinematics_min_margin_) {
                return rt::ErrorCode::precondition_failed;
            }
        }
        if(solved != rt::ErrorCode::ok) {
            return solved;
        }
        if(k > 0) {
            for(std::size_t i = 0; i < axes_.size(); ++i) {
                const double step = std::fabs(q[i] - chain[i]);
                if(step > worst_step) {
                    worst_step = step;
                }
            }
        }
        for(std::size_t i = 0; i < axes_.size(); ++i) {
            if(!CartesianTakeoverPlanner::inside_soft_limits(
                   axes_[i]->motion_limits(), q[i])) {
                segment.interior_soft_limits_ok = false;
                if(enforce_companion_soft_limits) {
                    return rt::ErrorCode::out_of_range;
                }
            }
            chain[i] = q[i];
            if(record_takeover_grid) {
                cartesian_.pending_takeover_grid_[static_cast<std::size_t>(k)][i] = q[i];
            }
        }
    }
    // Velocity budget (decision #6): the step gate doubles as the joint
    // velocity budget with a safety factor of two (pose pipeline).
    if(segment.pose && worst_step > 0.0 && segment.length > 0.0) {
        const double per_unit =
            worst_step / (segment.length / static_cast<double>(Samples));
        const double allowed = 0.5 * pose_frames_.pose_max_joint_step_ / per_unit;
        if(allowed < command.velocity) {
            command.velocity = allowed;
        }
    }
    for(std::size_t i = 0; i < axes_.size(); ++i) {
        command.target.value[i] = q[i];
    }
    command.target.size = axes_.size();
    if(pose_frames_.cartesian_velocity_limit_ > 0.0 &&
       pose_frames_.cartesian_velocity_limit_ < command.velocity) {
        command.velocity = pose_frames_.cartesian_velocity_limit_;
    }
    command.coord_system = CoordSystem::acs;
    command.path_kind = GroupPathKind::cartesian_linear;
    command.cart = segment;
    const rt::ErrorCode pf = preflight_member_targets(command.target);
    if(pf == rt::ErrorCode::ok && record_takeover_grid) {
        cartesian_.pending_takeover_grid_valid_ = true;
    }
    return pf;
}

inline geom::Vec3 AxisGroup::cartesian_point_at(const CartesianSegment &segment,
                              double fraction) const
{
    if(segment.chain) {
        const double s = fraction * segment.length;
        if(s <= segment.line1) {
            return geom::Vec3{segment.start.x + segment.dir1.x * s,
                              segment.start.y + segment.dir1.y * s,
                              segment.start.z + segment.dir1.z * s};
        }
        const double in_corner = s - segment.line1;
        if(in_corner <= segment.corner.length) {
            const double u =
                geom::quintic_parameter_at_length(segment.corner, in_corner);
            return geom::quintic_point(segment.corner, u);
        }
        const double tail = s - segment.line1 - segment.corner.length;
        return geom::Vec3{segment.exit_point.x + segment.dir2.x * tail,
                          segment.exit_point.y + segment.dir2.y * tail,
                          segment.exit_point.z + segment.dir2.z * tail};
    }
    if(segment.arc_path) {
        geom::Vec3 point =
            geom::sample(segment.arc, fraction * segment.arc.length);
        if(!segment.arc.spatial) {
            point.z = segment.start.z + segment.delta.z * fraction;
        }
        return point;
    }
    return geom::Vec3{segment.start.x + segment.delta.x * fraction,
                      segment.start.y + segment.delta.y * fraction,
                      segment.start.z + segment.delta.z * fraction};
}

inline void AxisGroup::cartesian_pose_at(const CartesianSegment &segment,
                       double fraction,
                       geom::RigidTransform &tcp) const
{
    tcp.translation = cartesian_point_at(segment, fraction);
    double relative[3][3];
    geom::rodrigues(segment.axis, segment.angle * fraction, relative);
    geom::rotation_multiply(segment.rotation_start, relative, tcp.rotation);
}

// Cycle-path Cartesian sampling (approved matrix decisions #3/#4/#7):
// one analytic inverse per cycle, seeded by the previous cycle's
// joints. A failure between the pre-validation samples is the declared
// group errorstop — members keep the last good setpoint, nothing
// extrapolates, nothing flips branches.
inline bool AxisGroup::cartesian_cycle(double ratio)
{
    double q[MaxAxes] = {};
    rt::ErrorCode solved = rt::ErrorCode::ok;
    if(cartesian_.active_segment_.pose) {
        geom::RigidTransform tcp{};
        cartesian_pose_at(cartesian_.active_segment_, ratio, tcp);
        const geom::RigidTransform flange_target =
            geom::compose(tcp, pose_frames_.active_pose_tool_inverse_);
        kin::Pose6 pose{};
        pose.position[0] = flange_target.translation.x;
        pose.position[1] = flange_target.translation.y;
        pose.position[2] = flange_target.translation.z;
        for(int i = 0; i < 3; ++i) {
            for(int j = 0; j < 3; ++j) {
                pose.rotation[i][j] = flange_target.rotation[i][j];
            }
        }
        solved = pose_frames_.pose_kinematics_->inverse(pose, cartesian_.joints_,
                                           pose_frames_.pose_max_joint_step_, q);
        if(solved == rt::ErrorCode::ok &&
           pose_frames_.pose_kinematics_->singularity_margin(q) < pose_frames_.pose_min_margin_) {
            solved = rt::ErrorCode::precondition_failed;
        }
    } else {
        const geom::Vec3 point = cartesian_point_at(cartesian_.active_segment_, ratio);
        solved = pose_frames_.kinematics_->inverse(point, cartesian_.joints_, axes_.size(), q);
        if(solved == rt::ErrorCode::ok &&
           pose_frames_.kinematics_->singularity_margin(q, axes_.size()) <
               pose_frames_.kinematics_min_margin_) {
            solved = rt::ErrorCode::precondition_failed;
        }
    }
    if(solved != rt::ErrorCode::ok) {
        cartesian_.last_error_ = solved;
        abort_motion();
        set_group_error(solved);
        return false;
    }
    if(cartesian_.takeover_active_) {
        // Math-Max Step 5 (D10): keep strictly 1 inverse() per cycle and keep
        // cartesian_.joints_ strictly equal to pure q_base (never polluted by
        // residual offsets). Residual offsets add O(N) on member setpoints.
        for(std::size_t i = 0; i < axes_.size(); ++i) {
            const double offset =
                (i < 3 && cartesian_.takeover_residuals_[i].segment_count() > 0)
                    ? otg::sample(cartesian_.takeover_residuals_[i],
                                  rt::CycleTick::from_cycles(active_tick_))
                          .position
                    : 0.0;
            axes_[i]->set_synchronized_position(q[i] + offset);
            cartesian_.joints_[i] = q[i];
        }
        if(!cartesian_.takeover_stopping_ &&
           active_tick_ >= cartesian_.takeover_residual_duration_) {
            cartesian_.takeover_active_ = false;
            cartesian_.takeover_tcp_tube_ = 0.0;
        }
        return true;
    }
    for(std::size_t i = 0; i < axes_.size(); ++i) {
        axes_[i]->set_synchronized_position(q[i]);
        cartesian_.joints_[i] = q[i];
    }
    return true;
}

// Math-Max Step 5 (KB-109, R2-F1/F2/F3): Stage and verify the Cartesian LINE
// aborting takeover plan (or certified/replay-verified safe rest-start fallback)
// BEFORE abort_motion() so unprovable or out-of-bounds commands fail closed
// atomically without disturbing the active motion.
inline rt::ErrorCode AxisGroup::stage_cartesian_takeover(const GroupCommand &command)
{
    cartesian_.clear_staged_takeover();
    const double longest = command.cart.length;
    if(!command.cart.interior_soft_limits_ok) {
        return rt::ErrorCode::out_of_range;
    }
    if(pose_frames_.kinematics_ == nullptr ||
       pose_frames_.pose_kinematics_ != nullptr ||
       pose_frames_.translation_path_differential_ == nullptr ||
       axes_.size() < 2 || axes_.size() > 3 ||
       !(longest > CartesianTakeoverPlanner::StateZeroTolerance)) {
        return rt::ErrorCode::infeasible;
    }

    CartesianTakeoverInput input{};
    input.kinematics = pose_frames_.kinematics_;
    input.differential = pose_frames_.translation_path_differential_;
    input.min_singularity_margin = pose_frames_.kinematics_min_margin_;
    input.joint_count = axes_.size();
    input.start_point = command.cart.start;
    input.unit_direction = {
        command.cart.delta.x / longest,
        command.cart.delta.y / longest,
        command.cart.delta.z / longest,
    };
    input.path_length = longest;
    input.has_path_delta = true;
    input.path_delta = command.cart.delta;
    if(cartesian_.pending_takeover_grid_valid_) {
        input.has_prevalidated_grid = true;
        input.prevalidated_grid = cartesian_.pending_takeover_grid_;
    }
    input.has_continuous_seed = !connector_.captured_from_output_history();
    for(std::size_t i = 0; i < axes_.size(); ++i) {
        input.start_joints[i] = axes_[i]->snapshot().command_position;
        input.captured_velocity[i] = connector_.captured_output_velocity()[i];
        input.captured_acceleration[i] = connector_.captured_output_acceleration()[i];
        input.continuous_velocity[i] = connector_.captured_analytic_velocity()[i];
        input.continuous_acceleration[i] = connector_.captured_analytic_acceleration()[i];
        input.member_limits[i] = axes_[i]->motion_limits();
    }
    input.base_command_limits = {
        command.velocity, command.acceleration, command.deceleration, command.jerk};
    input.max_tcp_tube = pose_frames_.cartesian_takeover_tcp_tube_limit_;

    CartesianTakeoverPlan plan{};
    CartesianTakeoverCallCounts calls{};
    otg::Limits1D safe_limits{};
    bool safe_limits_proven = false;
    const rt::ErrorCode plan_rc = CartesianTakeoverPlanner::plan(
        input, plan, calls, &safe_limits, &safe_limits_proven);
    if(plan_rc == rt::ErrorCode::ok) {
        cartesian_.staged_takeover_valid_ = true;
        cartesian_.staged_takeover_is_connector_ = true;
        cartesian_.staged_takeover_has_safe_envelope_ = safe_limits_proven;
        cartesian_.staged_base_profile_ = plan.base_profile;
        cartesian_.staged_base_duration_ = plan.base_duration;
        cartesian_.staged_residuals_ = plan.residual_profiles;
        cartesian_.staged_residual_duration_ = plan.residual_duration;
        cartesian_.staged_tcp_tube_ = plan.tcp_tube;
        if(safe_limits_proven) {
            cartesian_.staged_safe_limits_ = safe_limits;
        }
        return rt::ErrorCode::ok;
    }

    if(safe_limits_proven) {
        const rt::Result<otg::Profile1D> rest =
            CartesianTakeoverPlanner::plan_rest_base_profile(longest, safe_limits);
        if(!rest) {
            return rt::ErrorCode::infeasible;
        }
        cartesian_.staged_takeover_valid_ = true;
        cartesian_.staged_takeover_is_connector_ = false;
        cartesian_.staged_takeover_has_safe_envelope_ = true;
        cartesian_.staged_base_profile_ = rest.value();
        cartesian_.staged_base_duration_ = rest.value().duration_cycles();
        cartesian_.staged_safe_limits_ = safe_limits;
        return rt::ErrorCode::ok;
    }

    // Uncertified plugin or failed differential: allow rest-start fallback ONLY
    // when the entire rest profile fits within MaxReplayCycles and passes full
    // tick-by-tick IK/soft-limit/margin/member-v-a-j replay within D07 budget.
    const rt::Result<otg::Profile1D> short_rest =
        CartesianTakeoverPlanner::plan_rest_base_profile(longest, input.base_command_limits);
    constexpr std::size_t kMaxInvBudget =
        CartesianTakeoverPlanner::MaxCandidates *
        static_cast<std::size_t>(CartesianTakeoverPlanner::MaxReplayCycles);
    if(short_rest &&
       CartesianTakeoverPlanner::verify_rest_start_replay(
           input, short_rest.value(), calls, kMaxInvBudget)) {
        cartesian_.staged_takeover_valid_ = true;
        cartesian_.staged_takeover_is_connector_ = false;
        cartesian_.staged_takeover_has_safe_envelope_ = false;
        cartesian_.staged_base_profile_ = short_rest.value();
        cartesian_.staged_base_duration_ = short_rest.value().duration_cycles();
        return rt::ErrorCode::ok;
    }

    return plan_rc != rt::ErrorCode::ok ? plan_rc : rt::ErrorCode::infeasible;
}

// Math-Max Step 5 (D11): dedicated replay-verified controlled stop while a
// Cartesian takeover connector is active.
inline rt::ErrorCode AxisGroup::plan_cartesian_connector_stop(double deceleration,
                                                              double jerk)
{
    if(!cartesian_.takeover_active_ || !active_ ||
       active_kind_ != GroupPathKind::cartesian_linear ||
       cartesian_.active_segment_.pose ||
       cartesian_.active_segment_.arc_path ||
       cartesian_.active_segment_.chain ||
       pose_frames_.kinematics_ == nullptr ||
       active_path_length_ <= CartesianTakeoverPlanner::StateZeroTolerance ||
       axes_.size() < 2 || axes_.size() > 3) {
        return rt::ErrorCode::infeasible;
    }

    const otg::State1D live_base =
        otg::sample(active_profile_, rt::CycleTick::from_cycles(active_tick_));
    std::array<double, MaxAxes> out_v{};
    std::array<double, MaxAxes> out_a{};
    current_member_output_state(out_v, out_a);

    CartesianTakeoverStopInput stop_in{};
    stop_in.kinematics = pose_frames_.kinematics_;
    stop_in.min_singularity_margin = pose_frames_.kinematics_min_margin_;
    stop_in.joint_count = axes_.size();
    stop_in.start_point = cartesian_.active_segment_.start;
    stop_in.unit_direction = {
        cartesian_.active_segment_.delta.x / active_path_length_,
        cartesian_.active_segment_.delta.y / active_path_length_,
        cartesian_.active_segment_.delta.z / active_path_length_,
    };
    stop_in.path_length = active_path_length_;
    stop_in.has_path_delta = true;
    stop_in.path_delta = cartesian_.active_segment_.delta;
    stop_in.live_base_state = live_base;
    for(std::size_t i = 0; i < axes_.size(); ++i) {
        stop_in.live_base_joints[i] = cartesian_.joints_[i];
        stop_in.live_output_joints[i] = axes_[i]->snapshot().command_position;
        stop_in.captured_velocity[i] = out_v[i];
        stop_in.captured_acceleration[i] = out_a[i];
        if(cartesian_.takeover_residuals_[i].segment_count() > 0) {
            stop_in.live_residuals[i] = otg::sample(
                cartesian_.takeover_residuals_[i],
                rt::CycleTick::from_cycles(active_tick_));
        } else {
            stop_in.live_residuals[i] = otg::State1D{};
        }
        stop_in.member_limits[i] = axes_[i]->motion_limits();
    }
    stop_in.base_stop_limits = {
        std::max(active_command_.velocity, std::fabs(live_base.velocity)),
        active_command_.acceleration,
        deceleration,
        jerk,
    };
    stop_in.max_tcp_tube = pose_frames_.cartesian_takeover_tcp_tube_limit_;

    CartesianTakeoverStopPlan stop_plan{};
    const rt::ErrorCode rc = CartesianTakeoverPlanner::plan_stop(stop_in, stop_plan);
    if(rc != rt::ErrorCode::ok) {
        return rc;
    }

    active_profile_ = stop_plan.base_profile;
    active_tick_ = 0;
    active_duration_ = stop_plan.duration;
    override_paused_ = false;
    cartesian_.takeover_residuals_ = stop_plan.residual_profiles;
    cartesian_.takeover_residual_duration_ = stop_plan.duration;
    cartesian_.takeover_tcp_tube_ = stop_plan.tcp_tube;
    cartesian_.takeover_active_ = true;
    cartesian_.takeover_stopping_ = true;
    status_ = GroupStatus::stopping;
    return rt::ErrorCode::ok;
}

} // namespace plcopen::core::axis
