#include <algorithm>
#include <cmath>
#include <limits>
#include "rm_angle_solver/angle_solver.hpp"
namespace rps::angle_solver
{ 

void AngleSolver::resetState() {
    this->center_tracked = false;
    this->last_target_armor_index_ = -1;
    this->is_gimbal_rotate = false;
    this->gimbal_rotate_end_timestamp = 0.0;
    this->is_shoot_locked = false;
    this->lock_id_ = -1;
    this->enable_shoot = false;
}

void AngleSolver::enemyModelSolver(const auto_aim_interfaces::msg::TrackerTarget &msg) {
    if (this->armors_num <= 0) {
        this->enable_shoot = false;
        return;
    }

    const auto_aim_interfaces::msg::EnemyInfo &enemy_msg = msg.enemy;
    const double abs_v_yaw = std::abs(enemy_msg.v_yaw);

    // Anti-spin center-lock mode with hysteresis
    const double center_threshold = (this->program_mode_ == MODE::HERO_MODE)
        ? this->hero_switch_track_center_threshold
        : this->switch_track_center_palstance_threshold;

    if (!this->track_center) {
        this->center_tracked = false;
    } else if (!this->center_tracked) {
        if (abs_v_yaw > center_threshold) {
            this->center_tracked = true;
        }
    } else {
        if (abs_v_yaw < center_threshold * 0.7) {
            this->center_tracked = false;
        }
    }

    // Compute accurate ballistic flight times for both direct armor follow and center-lock
    this->calculateHitTime(enemy_msg, 3);

    const bool accel_ok = (!this->use_accelerator) || (this->accelerator < this->accelerator_threds);

    if (!this->center_tracked) {
        // Case 1: Direct Armor Follow
        this->is_shoot_locked = false;
        this->lock_id_ = -1;

        const double switch_thres_deg = std::max(0.0, this->switch_threshold);
        const double switch_lookahead = (abs_v_yaw > 0.5)
            ? std::min(0.15, D2R(switch_thres_deg) / abs_v_yaw)
            : 0.0;
        const TargetArmors lookahead_armors =
            this->predictArmors(enemy_msg, this->hit_time + switch_lookahead);
        const double hysteresis_rad = D2R(switch_thres_deg);

        int chosen_idx = 0;
        double best_cost = std::numeric_limits<double>::max();
        for (int i = 0; i < this->armors_num; ++i) {
            double cost = lookahead_armors[i].abs_yaw_on_shoot_coord;
            if (this->last_target_armor_index_ >= 0 &&
                this->last_target_armor_index_ < this->armors_num &&
                i == this->last_target_armor_index_) {
                cost -= hysteresis_rad;
            }
            if (cost < best_cost) {
                best_cost = cost;
                chosen_idx = i;
            }
        }

        const TargetArmors hit_armors = this->predictArmors(enemy_msg, this->hit_time);
        this->hit_armor = hit_armors[chosen_idx];
        this->target_armor_index = chosen_idx;
        this->aim_point = Eigen::Vector3d(this->hit_armor.x, this->hit_armor.y, this->hit_armor.z);

        this->target_gimbal_pose = solve_angles_by_correct(
            this->aim_point,
            this->shoot_speed,
            this->bullet_type,
            this->yaw_offset,
            this->pitch_offset);

        this->abs_angle = R2D(this->hit_armor.abs_yaw_on_shoot_coord);

        // Gimbal step rotation holdoff when switching plates
        if (this->this_image_timestamp + 1.0 < this->gimbal_rotate_end_timestamp) {
            this->gimbal_rotate_end_timestamp = 0.0;
        }
        const bool switched_plate =
            (this->last_target_armor_index_ >= 0 &&
             this->last_target_armor_index_ < this->armors_num &&
             chosen_idx != this->last_target_armor_index_);
        const bool use_rotate_holdoff =
            (this->shoot_frequency > this->shoot_frequency_thres) ||
            (this->program_mode_ == MODE::HERO_MODE);
        if (switched_plate && use_rotate_holdoff && this->this_image_timestamp > 0.0) {
            const TargetArmor &prev_armor = hit_armors[this->last_target_armor_index_];
            const double prev_yaw = solve_yaw_angle(
                Eigen::Vector3d(prev_armor.x, prev_armor.y, prev_armor.z));
            const double curr_yaw = solve_yaw_angle(this->aim_point);
            const double yaw_step_deg =
                std::fabs(R2D(normalize_angle(D2R(curr_yaw - prev_yaw))));
            const double settle_time = std::clamp(this->A * yaw_step_deg + this->B, 0.0, 0.5);
            this->gimbal_rotate_end_timestamp = std::max(
                this->gimbal_rotate_end_timestamp,
                this->this_image_timestamp + settle_time);
        }
        this->is_gimbal_rotate = use_rotate_holdoff &&
                                 (this->this_image_timestamp < this->gimbal_rotate_end_timestamp);

        const double effective_angle_tol = (abs_v_yaw < this->force_aim_palstance_threshold)
            ? std::max(this->aim_angle_tolerance, 35.0)
            : this->aim_angle_tolerance;
        const bool armor_angle_ok = (this->abs_angle < effective_angle_tol);
        const bool robot_angle_ok = this->isGimbalAngleOk(
            this->hit_armor,
            this->target_gimbal_pose,
            this->cur_gimbal_pose,
            this->max_tracking_error);

        this->enable_shoot = armor_angle_ok && robot_angle_ok && !this->is_gimbal_rotate && accel_ok;
    } else {
        // Case 2: Center-Lock Anti-Spin Mode
        Eigen::Vector2d predict_center = this->predictCenter(enemy_msg, this->center_hit_time);
        double dist_c = this->getHoriDistance(predict_center);
        TargetArmors center_armors = this->predictArmors(enemy_msg, this->center_hit_time);

        int closest_idx = 0;
        for (int i = 1; i < this->armors_num; ++i) {
            if (center_armors[i].abs_yaw_on_shoot_coord <
                center_armors[closest_idx].abs_yaw_on_shoot_coord) {
                closest_idx = i;
            }
        }

        bool pair_locked = false;
        int locked_pair = -1;
        double aim_r = std::max(0.0, enemy_msg.radius_1);
        double aim_z = enemy_msg.position.z;

        if (this->armors_num == NORMAL_4) {
            const double r_even = std::max(0.0, enemy_msg.radius_1);
            const double r_odd = std::max(0.0, enemy_msg.radius_2);
            const double z_even = enemy_msg.position.z;
            const double z_odd = enemy_msg.position.z + enemy_msg.dz;

            const bool need_pair_lock =
                (abs_v_yaw > this->shoot_locked_armor_threshold) ||
                (dist_c > this->shoot_locked_armor_distance_threshold);

            if (need_pair_lock && std::abs(enemy_msg.dz) >= 0.03) {
                // Significant vertical offset between pairs: lock to the lower pair so pitch stays stable
                pair_locked = true;
                locked_pair = (z_even <= z_odd) ? 0 : 1;
                aim_r = (locked_pair == 0) ? r_even : r_odd;
                aim_z = (locked_pair == 0) ? z_even : z_odd;

                // Refine center flight time using the locked pair's exact radius and height
                double xc = enemy_msg.position.x + enemy_msg.velocity.x * this->center_hit_time;
                double yc = enemy_msg.position.y + enemy_msg.velocity.y * this->center_hit_time;
                for (int iter = 0; iter < 2; ++iter) {
                    const double d_c = std::hypot(xc, yc);
                    const double t_dist = std::max(d_c - aim_r, 0.2);
                    this->fire_to_center_hit = solve_flying_time(
                        Eigen::Vector3d(t_dist, 0.0, aim_z), this->shoot_speed, this->bullet_type);
                    this->center_hit_time = this->get_img_to_hit_latency(true);
                    xc = enemy_msg.position.x + enemy_msg.velocity.x * this->center_hit_time;
                    yc = enemy_msg.position.y + enemy_msg.velocity.y * this->center_hit_time;
                }
                predict_center = this->predictCenter(enemy_msg, this->center_hit_time);
                dist_c = this->getHoriDistance(predict_center);
                center_armors = this->predictArmors(enemy_msg, this->center_hit_time);
                closest_idx = 0;
                for (int i = 1; i < this->armors_num; ++i) {
                    if (center_armors[i].abs_yaw_on_shoot_coord <
                        center_armors[closest_idx].abs_yaw_on_shoot_coord) {
                        closest_idx = i;
                    }
                }
            } else {
                const bool is_even = (closest_idx % 2 == 0);
                aim_r = is_even ? r_even : r_odd;
                aim_z = is_even ? z_even : z_odd;
            }
        } else {
            aim_z = center_armors[closest_idx].z;
        }

        this->is_shoot_locked = pair_locked;
        this->lock_id_ = locked_pair;

        const TargetArmor &closest_armor = center_armors[closest_idx];

        Eigen::Vector2d aim_xy(0.2, 0.0);
        if (dist_c > 1e-4) {
            const Eigen::Vector2d u = predict_center / dist_c;
            aim_xy = u * std::max(dist_c - aim_r, 0.2);
        }
        this->aim_point = Eigen::Vector3d(aim_xy[0], aim_xy[1], aim_z);
        this->hit_armor = closest_armor;
        this->target_armor_index = closest_idx;

        this->target_gimbal_pose = solve_angles_by_correct(
            this->aim_point,
            this->shoot_speed,
            this->bullet_type,
            this->yaw_offset,
            this->pitch_offset);

        this->abs_angle = R2D(closest_armor.abs_yaw_on_shoot_coord);

        TargetArmor aim_armor_for_err = closest_armor;
        aim_armor_for_err.x = this->aim_point.x();
        aim_armor_for_err.y = this->aim_point.y();
        aim_armor_for_err.z = this->aim_point.z();

        const bool pair_ok = (!pair_locked) || ((closest_armor.index % 2) == locked_pair);
        const bool armor_angle_ok = (this->abs_angle < this->aim_center_angle_tolerance) && pair_ok;
        const bool robot_angle_ok = this->isGimbalAngleOk(
            aim_armor_for_err,
            this->target_gimbal_pose,
            this->cur_gimbal_pose,
            this->max_tracking_error);

        this->gimbal_rotate_end_timestamp = 0.0;
        this->is_gimbal_rotate = false;
        this->enable_shoot = armor_angle_ok && robot_angle_ok && accel_ok;
    }

    this->gimbal_yaw_error = R2D(normalize_angle(
        D2R(this->target_gimbal_pose.yaw - this->cur_gimbal_pose.yaw)));
    this->gimbal_pitch_error = this->target_gimbal_pose.pitch - this->cur_gimbal_pose.pitch;
    this->debug_enemy_model_gimbal_yaw = this->target_gimbal_pose.yaw;
    this->debug_enemy_model_gimbal_pitch = this->target_gimbal_pose.pitch;
    this->last_target_armor_index_ = this->target_armor_index;
}

void AngleSolver::outpostModelSolver(const auto_aim_interfaces::msg::TrackerTarget &msg){
    const auto_aim_interfaces::msg::EnemyInfo enemy_msg = msg.enemy;
    // TargetArmor chosen_armor;
    this->calculateHitTime(enemy_msg, 2);
    this->hit_armor = this->getClosestArmor(enemy_msg, this->hit_time, this->switch_threshold);
    int aim_armor_index = this->hit_armor.index;
    if(this->program_mode_ != MODE::HERO_MODE){
        target_armor_index = this->hit_armor.index;
        this->target_gimbal_pose = 
            solve_angles_by_correct(Eigen::Vector3d{this->hit_armor.x, 
                                                    this->hit_armor.y, 
                                                    this->hit_armor.z},
                                    this->shoot_speed,
                                    this->bullet_type,
                                    this->yaw_offset,
                                    this->pitch_offset);

    }else{
        this->target_armor_index = this->hit_armor.index;
        double aim_z = this->hit_armor.z;
        if(abs(enemy_msg.v_yaw) > 2  && 
            program_mode_ == MODE::HERO_MODE &&
            this->output_attack_only_){
            double z_offsets[3] = {0, enemy_msg.dz, enemy_msg.dz2};
            int lowest_idx = 0;
            for (int i = 1; i < 3; i++) {
                if (z_offsets[i] < z_offsets[lowest_idx]) {
                    lowest_idx = i;
                }
            }
            aim_z = this->hit_armor.z + z_offsets[lowest_idx] - z_offsets[this->target_armor_index % 3];
            aim_armor_index = lowest_idx;
        }
        this->target_gimbal_pose = 
            solve_angles_by_correct(Eigen::Vector3d{this->hit_armor.x, 
                                                    this->hit_armor.y, 
                                                    aim_z},
                                    this->shoot_speed,
                                    this->bullet_type,
                                    this->yaw_offset,
                                    this->pitch_offset);
    }
    Eigen::Vector2d predict_center = this->predictCenter(enemy_msg,this->hit_time);
    Eigen::Vector2d vector_c = predict_center;
    Eigen::Vector2d vector_a(vector_c[0] - this->hit_armor.x, vector_c[1] - this->hit_armor.y);
    this->abs_angle = (acos((vector_c[0] * vector_a[0] + vector_c[1] * vector_a[1]) / 
                        (this->getHoriDistance(vector_c) * this->getHoriDistance(vector_a)))
                        )/M_PI*180;
    bool armor_angle_ok = this->abs_angle < this->outpost_aim_angle_tolerance ? true : false;
    bool robot_angle_ok = this->isGimbalAngleOk
            (this->hit_armor,this->target_gimbal_pose,this->cur_gimbal_pose,this->max_tracking_error);
    // std::cout<<"robot_angle_ok:"<<robot_angle_ok<<std::endl;
    this->is_gimbal_rotate = false;
    // std::cout<<"is_gimbal_rotate: "<<is_gimbal_rotate<<std::endl;
    // std::cout<<"-----------------------------------"<<std::endl;
    bool attack_lower_ok = ((this->target_armor_index ) % 3   == aim_armor_index);
    if(armor_angle_ok && 
        robot_angle_ok && 
        !this->is_gimbal_rotate && 
        (program_mode_ == MODE::HERO_MODE ? attack_lower_ok : true)){
        this->enable_shoot = true;
    }else{
        this->enable_shoot = false;
    }
}

void AngleSolver::calculateHitTime(const auto_aim_interfaces::msg::EnemyInfo &enemy_msg, const int &max_iter) {
    const int iters = std::max(1, max_iter);

    // 1. Direct armor tracking ballistic flight time
    auto_aim_interfaces::msg::EnemyInfo enemy_msg_pre = enemy_msg;
    for (int i = 0; i < iters; ++i) {
        TargetArmor closest_armor = this->getClosestArmor(enemy_msg_pre, 0.0, 0.0);
        this->fire_to_hit = solve_flying_time(
            Eigen::Vector3d(closest_armor.x, closest_armor.y, closest_armor.z),
            this->shoot_speed,
            this->bullet_type);
        this->hit_time = this->get_img_to_hit_latency(false);
        enemy_msg_pre.position.x = enemy_msg.position.x + enemy_msg.velocity.x * this->hit_time;
        enemy_msg_pre.position.y = enemy_msg.position.y + enemy_msg.velocity.y * this->hit_time;
        enemy_msg_pre.orient_yaw = enemy_msg.orient_yaw + enemy_msg.v_yaw * this->hit_time;
    }

    // 2. Center-locking anti-spin ballistic flight time
    const double avg_r = (this->armors_num == NORMAL_4)
        ? std::max(0.0, 0.5 * (enemy_msg.radius_1 + enemy_msg.radius_2))
        : std::max(0.0, enemy_msg.radius_1);
    const double avg_z = (this->armors_num == NORMAL_4)
        ? (enemy_msg.position.z + 0.5 * enemy_msg.dz)
        : enemy_msg.position.z;

    double xc = enemy_msg.position.x;
    double yc = enemy_msg.position.y;
    for (int i = 0; i < iters; ++i) {
        const double dist_c = std::hypot(xc, yc);
        const double target_dist = std::max(dist_c - avg_r, 0.2);
        this->fire_to_center_hit = solve_flying_time(
            Eigen::Vector3d(target_dist, 0.0, avg_z),
            this->shoot_speed,
            this->bullet_type);
        this->center_hit_time = this->get_img_to_hit_latency(true);
        xc = enemy_msg.position.x + enemy_msg.velocity.x * this->center_hit_time;
        yc = enemy_msg.position.y + enemy_msg.velocity.y * this->center_hit_time;
    }
}

double AngleSolver::get_img_to_hit_latency(bool hit_center){
    return hit_center ? 
            img_to_send + send_to_fire + fire_to_center_hit :
            img_to_send + send_to_fire + fire_to_hit;
}

TargetArmors AngleSolver::predictArmors(const auto_aim_interfaces::msg::EnemyInfo &msg,
                                        const double& predict_time) const {
    TargetArmors target_armors(this->armors_num);
    Eigen::Vector2d predict_center = predictCenter(msg,predict_time);
    bool is_current_pair = true;
    double r = 0;
    for (size_t i = 0; i < static_cast<size_t>(this->armors_num); i++) {
      double tmp_yaw = msg.orient_yaw + msg.v_yaw * predict_time + i * (2 * M_PI / this->armors_num);
      // Only 4 armors has 2 radius and height
        if (this->armors_num == 4) {
            r = is_current_pair ? msg.radius_1 : msg.radius_2;
            target_armors[i].z = msg.position.z + (is_current_pair ? 0 : msg.dz);
            is_current_pair = !is_current_pair;
        }else{
            r = msg.radius_1;
            target_armors[i].z = msg.position.z;
            if (i == 1) 
            {
                target_armors[i].z += msg.dz;
            }
            else if (i == 2) 
            {
                target_armors[i].z += msg.dz2;
            }
        }
        target_armors[i].index = static_cast<int>(i);
        target_armors[i].x = predict_center[0] - r * cos(tmp_yaw);
        target_armors[i].y = predict_center[1] - r * sin(tmp_yaw);
        target_armors[i].yaw = tmp_yaw;
        target_armors[i].orientation_yaw =normalize_angle(tmp_yaw);
        target_armors[i].abs_yaw_on_shoot_coord = std::abs(normalize_angle( target_armors[i].orientation_yaw - atan2(predict_center[1], predict_center[0])));
    }

    return target_armors;
}


// 小陀螺跟随击打
TargetArmor AngleSolver::getClosestArmor(const auto_aim_interfaces::msg::EnemyInfo &msg, 
                                        const double& predict_time, 
                                        const double& switch_threshold) const {
    const double palstance = msg.v_yaw;
    const double switch_advanced_time = (std::abs(palstance) > 1e-3 && switch_threshold > 0.0)
        ? std::min(0.2, D2R(switch_threshold) / std::abs(palstance))
        : 0.0;
    Eigen::Vector2d predict_center = predictCenter(msg, predict_time + switch_advanced_time);

    TargetArmors target_armors = predictArmors(msg, predict_time + switch_advanced_time);
    int index = 0;
    for (int i = 0; i < this->armors_num; i++)
    {
        if (std::abs(normalize_angle( target_armors[i].orientation_yaw - atan2(predict_center.y(), predict_center.x()))) + D2R(switch_threshold) <
            std::abs(normalize_angle( target_armors[index].orientation_yaw - atan2(predict_center.y(), predict_center.x()))))
        {
            index = i;
        }
    }
    return predictArmors(msg, predict_time)[index];
}   

Eigen::Vector2d AngleSolver::predictCenter(const auto_aim_interfaces::msg::EnemyInfo &msg,const double& predict_time) const {
    Eigen::Vector2d predict_center;
    predict_center[0] = msg.position.x + msg.velocity.x * predict_time;
    predict_center[1] = msg.position.y + msg.velocity.y * predict_time;
    return predict_center;
}

double AngleSolver::getDistance(const Eigen::Vector3d& pose) const {
    return sqrt(pow(pose.x(), 2) + pow(pose.y(), 2) + pow(pose.z(), 2));
}
double AngleSolver::getHoriDistance(const Eigen::Vector2d& pose) const {
    return sqrt(pow(pose.x(), 2) + pow(pose.y(), 2));
}


bool AngleSolver::isGimbalAngleOk(const TargetArmor& pose_data,
                                    const GimbalPose &first_gimbal_pose,
                                    const GimbalPose &second_gimbal_pose,
                                    const double &error_rate) const {
    // 求解目标装甲板的ypd
    Eigen::Vector3d xyz = {pose_data.x, pose_data.y, pose_data.z};
    Eigen::Vector3d ypd;
    xyz_to_ypd(xyz, ypd);
    const double abs_orientation_yaw = pose_data.abs_yaw_on_shoot_coord;

    const double yaw_diff = std::fabs(R2D(normalize_angle(D2R(first_gimbal_pose.yaw - second_gimbal_pose.yaw))));
    const double pitch_diff = std::fabs(first_gimbal_pose.pitch - second_gimbal_pose.pitch);
    if (yaw_diff >= 89.0 || pitch_diff >= 89.0) {
        return false;
    }

    const double horiz_diff = std::fabs(ypd[2] * std::tan(D2R(yaw_diff)));
    const double vert_diff = std::fabs(ypd[2] * std::tan(D2R(pitch_diff)));

    Eigen::Vector2d armor_size = this->armor_type == "LARGE" ? 
                                Eigen::Vector2d(LARGE_ENTIRE_ARMOR_WIDTH, LARGE_ENTIRE_ARMOR_HEIGHT) :
                                Eigen::Vector2d(SMALL_ENTIRE_ARMOR_WIDTH, SMALL_ENTIRE_ARMOR_HEIGHT);
    
    if(horiz_diff > armor_size[0] / 2. * cos(abs_orientation_yaw) * error_rate){
        return false;
    }

    if(vert_diff > armor_size[1] / 2. * sin(D2R(75.0 - this->cur_gimbal_pose.pitch)) * error_rate){
        return false;
    }

    return true;
}

}  // namespace rps::angle_solver
