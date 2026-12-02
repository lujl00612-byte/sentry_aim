#include "armor_tracker/motion/enemy_model.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace rps::auto_aim {

namespace {
double clampDouble(double value, double low, double high)
{
    if (low > high) {
        std::swap(low, high);
    }
    return std::max(low, std::min(value, high));
}

double computeAbsViewAngleDeg(const ArmorPose& meas, const Eigen::VectorXd& state)
{
    return std::abs(R2D(normalize_angle(meas.orient_yaw - std::atan2(state[2], state[0]))));
}
}  // namespace

EnemyModel::EnemyModel()
{
    pri_estimation = Eigen::VectorXd::Zero(X_N_ENEMY);
    post_estimation = Eigen::VectorXd::Zero(X_N_ENEMY);
    ekf.init(Eigen::VectorXd::Zero(X_N_ENEMY));
}

void EnemyModel::reset()
{
    tracker_state = LOST;
    matched = false;
    detect_count = 0;
    lost_count = 0.0;
    mismatch_count = 0;
    pri_estimation = Eigen::VectorXd::Zero(X_N_ENEMY);
    post_estimation = Eigen::VectorXd::Zero(X_N_ENEMY);
    ekf.init(Eigen::VectorXd::Zero(X_N_ENEMY));
}

void EnemyModel::init(std::vector<TrackedArmor>& tracked_armors, const MatchState& match_state)
{
    if (tracked_armors.empty()) {
        return;
    }

    // Pick the armor most directly facing the robot as slot 0
    size_t primary_idx = 0;
    double min_view_angle = DBL_MAX;
    for (size_t i = 0; i < tracked_armors.size(); ++i) {
        const auto& m = tracked_armors[i].meas;
        const double view_angle = std::abs(normalize_angle(m.orient_yaw - std::atan2(m.y, m.x)));
        if (view_angle < min_view_angle) {
            min_view_angle = view_angle;
            primary_idx = i;
        }
    }

    const auto& primary = tracked_armors[primary_idx].meas;
    const double r_init = clampDouble(default_radius, min_radius, max_radius);
    double xc0 = primary.x + r_init * std::cos(primary.orient_yaw);
    double yc0 = primary.y + r_init * std::sin(primary.orient_yaw);
    const double za0 = primary.z;
    const double yaw0 = normalize_angle(primary.orient_yaw);
    double dz0 = 0.0;

    tracked_armors[primary_idx].index_of_enemy = 0;

    if (match_state == MATCH_DOUBLE && tracked_armors.size() >= 2) {
        const size_t other_idx = (primary_idx == 0) ? 1 : 0;
        const auto& other = tracked_armors[other_idx].meas;
        const double dyaw = normalize_angle(other.orient_yaw - yaw0);
        const int other_slot = (dyaw >= 0.0) ? 1 : 3;
        tracked_armors[other_idx].index_of_enemy = other_slot;

        const double xc_other = other.x + r_init * std::cos(other.orient_yaw);
        const double yc_other = other.y + r_init * std::sin(other.orient_yaw);
        xc0 = 0.5 * (xc0 + xc_other);
        yc0 = 0.5 * (yc0 + yc_other);
        dz0 = clampDouble(other.z - za0, -max_dz, max_dz);
    }

    Eigen::VectorXd x(X_N_ENEMY);
    // [ xc, v_xc, yc, v_yc, za, v_za, yaw, v_yaw, r1, r2, dz ]
    x << xc0, 0.0,
         yc0, 0.0,
         za0, 0.0,
         yaw0, 0.0,
         r_init, r_init, dz0;

    Eigen::MatrixXd P0 = Eigen::MatrixXd::Zero(X_N_ENEMY, X_N_ENEMY);
    P0.diagonal() << 0.05, 1.0,
                     0.05, 1.0,
                     0.05, 0.5,
                     0.10, 5.0,
                     0.02, 0.02, 0.02;

    this->ekf.init(x, P0);
    this->pri_estimation = x;
    this->post_estimation = x;
    this->tracker_state = DETECTING;
    this->matched = true;
    this->detect_count = 0;
    this->lost_count = 0.0;
    this->mismatch_count = 0;

    for (auto& armor : tracked_armors) {
        getArmorPoseFromState(x, armor.index_of_enemy, armor.pri_e_E);
        armor.post_e_E = armor.pri_e_E;
    }

    RCLCPP_INFO(rclcpp::get_logger("armor_tracker"), "初始化整车跟踪器 (EnemyModel)!");
}

void EnemyModel::update(
    std::vector<TrackedArmor>& tracked_armors,
    const MatchState& match_state,
    const double& dt)
{
    const double safe_dt = std::isfinite(dt) ? clampDouble(dt, 1e-4, 0.5) : 0.01;

    this->ekf.predict_forward(EnemyPredict(safe_dt), this->update_Q(safe_dt));
    Eigen::VectorXd state = this->ekf.getState();
    state[6] = normalize_angle(state[6]);
    this->ekf.setState(state);
    this->pri_estimation = state;
    this->matched = false;

    if (tracked_armors.empty() || match_state == MATCH_NONE) {
        this->post_estimation = state;
        return;
    }

    auto evaluateSlot = [&](const ArmorPose& meas, int slot, double& pos_diff, double& yaw_diff) {
        ArmorPose pred;
        getArmorPoseFromState(state, slot, pred);
        const Eigen::Vector3d obs_xyz(meas.x, meas.y, meas.z);
        const Eigen::Vector3d pred_xyz(pred.x, pred.y, pred.z);
        pos_diff = (obs_xyz - pred_xyz).norm();
        yaw_diff = std::abs(normalize_angle(meas.orient_yaw - pred.orient_yaw));
        return pos_diff + 0.35 * yaw_diff;
    };

    auto applySingleUpdate = [&](TrackedArmor& armor, int slot) {
        armor.index_of_enemy = slot;
        getArmorPoseFromState(this->ekf.getState(), slot, armor.pri_e_E);

        const auto meas_pri = this->ekf.measure(EnemyMeasure(slot));
        Eigen::VectorXd z_ypd(Z_N_ENEMY);
        z_ypd << get_closest_angle(armor.meas.yaw, meas_pri.z_pri[0]),
                 get_closest_angle(armor.meas.pitch, meas_pri.z_pri[1]),
                 armor.meas.distance,
                 get_closest_angle(armor.meas.orient_yaw, meas_pri.z_pri[3]);

        const double abs_angle_deg = computeAbsViewAngleDeg(armor.meas, this->ekf.getState());
        this->ekf.update_forward(
            EnemyMeasure(slot),
            z_ypd,
            this->update_R(z_ypd, abs_angle_deg));
    };

    if (tracked_armors.size() == 1) {
        int best_slot = 0;
        double best_cost = DBL_MAX;
        double best_pos_diff = DBL_MAX;
        double best_yaw_diff = DBL_MAX;

        for (int slot = 0; slot < 4; ++slot) {
            double pos_diff = 0.0;
            double yaw_diff = 0.0;
            const double cost = evaluateSlot(tracked_armors[0].meas, slot, pos_diff, yaw_diff);
            if (cost < best_cost) {
                best_cost = cost;
                best_slot = slot;
                best_pos_diff = pos_diff;
                best_yaw_diff = yaw_diff;
            }
        }

        tracked_armors[0].index_of_enemy = best_slot;
        getArmorPoseFromState(state, best_slot, tracked_armors[0].pri_e_E);

        if (best_pos_diff < position_diff_thres && best_yaw_diff < yaw_diff_thres) {
            applySingleUpdate(tracked_armors[0], best_slot);
            this->matched = true;
            this->mismatch_count = 0;
        } else {
            this->mismatch_count++;
            if (this->mismatch_count > 5) {
                RCLCPP_WARN(
                    rclcpp::get_logger("armor_tracker"),
                    "整车模型连续失配 (pos=%.2f, yaw=%.2f)，重新初始化!",
                    best_pos_diff, best_yaw_diff);
                this->init(tracked_armors, MATCH_SINGLE);
                return;
            }
        }
    } else {
        // Double-armor matching: enforce adjacent slots (i, (i+1)%4) or ((i+1)%4, i)
        bool found_valid_pair = false;
        int best_pair_slot0 = 0;
        int best_pair_slot1 = 1;
        double best_valid_pair_cost = DBL_MAX;

        int fallback_pair_slot0 = 0;
        int fallback_pair_slot1 = 1;
        double best_any_pair_cost = DBL_MAX;

        for (int i = 0; i < 4; ++i) {
            const int next = (i + 1) % 4;
            const int pairs[2][2] = {{i, next}, {next, i}};
            for (const auto& pair : pairs) {
                double p0 = 0.0, y0 = 0.0, p1 = 0.0, y1 = 0.0;
                const double c0 = evaluateSlot(tracked_armors[0].meas, pair[0], p0, y0);
                const double c1 = evaluateSlot(tracked_armors[1].meas, pair[1], p1, y1);
                const double total_cost = c0 + c1;
                if (total_cost < best_any_pair_cost) {
                    best_any_pair_cost = total_cost;
                    fallback_pair_slot0 = pair[0];
                    fallback_pair_slot1 = pair[1];
                }
                const bool ok0 = (p0 < position_diff_thres && y0 < yaw_diff_thres);
                const bool ok1 = (p1 < position_diff_thres && y1 < yaw_diff_thres);
                if (ok0 && ok1 && total_cost < best_valid_pair_cost) {
                    found_valid_pair = true;
                    best_valid_pair_cost = total_cost;
                    best_pair_slot0 = pair[0];
                    best_pair_slot1 = pair[1];
                }
            }
        }

        if (found_valid_pair) {
            applySingleUpdate(tracked_armors[0], best_pair_slot0);
            applySingleUpdate(tracked_armors[1], best_pair_slot1);
            this->matched = true;
            this->mismatch_count = 0;
        } else {
            // Fall back to matching the best single armor if the second observation is an outlier
            int best_armor_idx = -1;
            int best_slot = 0;
            double best_single_cost = DBL_MAX;
            for (size_t a = 0; a < 2; ++a) {
                for (int slot = 0; slot < 4; ++slot) {
                    double pos_diff = 0.0;
                    double yaw_diff = 0.0;
                    const double cost = evaluateSlot(tracked_armors[a].meas, slot, pos_diff, yaw_diff);
                    if (pos_diff < position_diff_thres &&
                        yaw_diff < yaw_diff_thres &&
                        cost < best_single_cost) {
                        best_single_cost = cost;
                        best_armor_idx = static_cast<int>(a);
                        best_slot = slot;
                    }
                }
            }

            if (best_armor_idx >= 0) {
                const size_t matched_idx = static_cast<size_t>(best_armor_idx);
                const size_t other_idx = (matched_idx == 0) ? 1 : 0;
                applySingleUpdate(tracked_armors[matched_idx], best_slot);
                const int other_slot = (best_slot + 1) % 4;
                tracked_armors[other_idx].index_of_enemy = other_slot;
                getArmorPoseFromState(state, other_slot, tracked_armors[other_idx].pri_e_E);
                this->matched = true;
                this->mismatch_count = 0;
            } else {
                tracked_armors[0].index_of_enemy = fallback_pair_slot0;
                tracked_armors[1].index_of_enemy = fallback_pair_slot1;
                getArmorPoseFromState(state, fallback_pair_slot0, tracked_armors[0].pri_e_E);
                getArmorPoseFromState(state, fallback_pair_slot1, tracked_armors[1].pri_e_E);
                this->mismatch_count++;
                if (this->mismatch_count > 5) {
                    RCLCPP_WARN(
                        rclcpp::get_logger("armor_tracker"),
                        "整车双板模型连续失配，重新初始化!");
                    this->init(tracked_armors, MATCH_DOUBLE);
                    return;
                }
            }
        }
    }

    // Enforce physical bounds on radius, height difference, and angular/vertical rates
    Eigen::VectorXd post_state = this->ekf.getState();
    if (!post_state.allFinite()) {
        RCLCPP_WARN(
            rclcpp::get_logger("armor_tracker"),
            "整车模型状态出现非有限值，重新初始化!");
        this->init(tracked_armors, match_state);
        return;
    }
    post_state[5] = clampDouble(post_state[5], -3.0, 3.0);
    post_state[6] = normalize_angle(post_state[6]);
    post_state[7] = clampDouble(post_state[7], -20.0, 20.0);
    post_state[8] = clampDouble(post_state[8], min_radius, max_radius);
    post_state[9] = clampDouble(post_state[9], min_radius, max_radius);
    post_state[10] = clampDouble(post_state[10], -max_dz, max_dz);
    this->ekf.setState(post_state);
    this->post_estimation = post_state;

    for (auto& armor : tracked_armors) {
        getArmorPoseFromState(post_state, armor.index_of_enemy, armor.post_e_E);
    }
}

void EnemyModel::getArmorPoseFromState(
    const Eigen::VectorXd& x,
    const int idx,
    ArmorPose& armor_pose) const
{
    const bool is_even = (idx % 2 == 0);
    const double r = is_even ? x[8] : x[9];
    const double za = is_even ? x[4] : (x[4] + x[10]);
    const double armor_yaw = normalize_angle(x[6] + static_cast<double>(idx) * M_PI_2);
    const double xa = x[0] - r * std::cos(armor_yaw);
    const double ya = x[2] - r * std::sin(armor_yaw);

    Eigen::Vector3d xyz(xa, ya, za);
    Eigen::Vector3d ypd;
    xyz_to_ypd(xyz, ypd);

    armor_pose.x = xa;
    armor_pose.y = ya;
    armor_pose.z = za;
    armor_pose.orient_yaw = armor_yaw;
    armor_pose.yaw = ypd[0];
    armor_pose.pitch = ypd[1];
    armor_pose.distance = ypd[2];
}

Eigen::MatrixXd EnemyModel::update_Q(const double& dt) const
{
    Eigen::Matrix<double, X_N_ENEMY, X_N_ENEMY> q =
        Eigen::Matrix<double, X_N_ENEMY, X_N_ENEMY>::Zero();

    const Eigen::VectorXd cur = this->ekf.getState();
    const double speed_xy = (cur.size() >= 4) ? std::hypot(cur[1], cur[3]) : 0.0;
    const double alpha = clampDouble(speed_xy / 2.5, 0.0, 1.0);
    const double q_xy = q_xy_min + alpha * (q_xy_max - q_xy_min);

    const double t = dt;
    const double t2 = t * t;
    const double t3 = t2 * t;
    const double t4 = t2 * t2;

    const double q_x_x = t4 / 4.0 * q_xy;
    const double q_x_vx = t3 / 2.0 * q_xy;
    const double q_vx_vx = t2 * q_xy;

    const double q_z_z = t4 / 4.0 * q_z;
    const double q_z_vz = t3 / 2.0 * q_z;
    const double q_vz_vz = t2 * q_z;

    const double q_y_y = t4 / 4.0 * q_orient_yaw;
    const double q_y_vy = t3 / 2.0 * q_orient_yaw;
    const double q_vy_vy = t2 * q_orient_yaw;

    const double q_r_r = t2 * q_radius;
    const double q_dz_dz = t2 * q_dz;

    // xc, v_xc
    q(0, 0) = q_x_x;  q(0, 1) = q_x_vx;
    q(1, 0) = q_x_vx; q(1, 1) = q_vx_vx;
    // yc, v_yc
    q(2, 2) = q_x_x;  q(2, 3) = q_x_vx;
    q(3, 2) = q_x_vx; q(3, 3) = q_vx_vx;
    // za, v_za
    q(4, 4) = q_z_z;  q(4, 5) = q_z_vz;
    q(5, 4) = q_z_vz; q(5, 5) = q_vz_vz;
    // yaw, v_yaw
    q(6, 6) = q_y_y;  q(6, 7) = q_y_vy;
    q(7, 6) = q_y_vy; q(7, 7) = q_vy_vy;
    // r1, r2, dz
    q(8, 8) = q_r_r;
    q(9, 9) = q_r_r;
    q(10, 10) = q_dz_dz;

    return q;
}

Eigen::MatrixXd EnemyModel::update_R(const Eigen::VectorXd& z, double abs_angle_deg) const
{
    const double angle_rad = std::abs(D2R(abs_angle_deg));
    const double angle_factor = angle_rad * angle_rad + 1.0;
    const double dist = std::max(z[2], 0.5);

    Eigen::VectorXd r(Z_N_ENEMY);
    r << std::max(r_yaw, 1e-9),
         std::max(r_picth, 1e-9),
         std::max(r_distance, 1e-9) * dist * dist * angle_factor,
         std::max(r_orient_yaw, 1e-9) * angle_factor;
    return r.asDiagonal();
}

}  // namespace rps::auto_aim
