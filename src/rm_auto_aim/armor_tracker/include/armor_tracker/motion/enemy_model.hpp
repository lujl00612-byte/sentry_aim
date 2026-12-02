#ifndef ARMOR_PROCESSOR__ENEMY_MODEL_HPP_
#define ARMOR_PROCESSOR__ENEMY_MODEL_HPP_

#include <ceres/ceres.h>
#include <cfloat>
#include <cmath>
#include <vector>

// ROS
#include <rclcpp/rclcpp.hpp>

#include "rm_utils/common.hpp"
#include "rm_utils/math.hpp"
#include "rm_utils/filter/extended_kalman_filter.hpp"

namespace rps::auto_aim {

// State vector (11D):
// [ xc, v_xc, yc, v_yc, za, v_za, yaw, v_yaw, r1, r2, dz ]
// [  0,    1,  2,    3,  4,    5,   6,     7,  8,  9, 10 ]
//
// Even armors (idx = 0, 2): radius = r1, z = za
// Odd  armors (idx = 1, 3): radius = r2, z = za + dz
//
// Measurement vector (4D):
// [ yaw, pitch, distance, orient_yaw ]
// [   0,     1,        2,          3 ]

constexpr int X_N_ENEMY = 11;
constexpr int Z_N_ENEMY = 4;

struct EnemyPredict
{
public:
    explicit EnemyPredict(const double& dt_) : dt(dt_) {}

    template<class T>
    void operator()(const T& x_pre, T& x_cur) const
    {
        x_cur[0] = x_pre[0] + dt * x_pre[1];  // xc
        x_cur[1] = x_pre[1];                  // v_xc
        x_cur[2] = x_pre[2] + dt * x_pre[3];  // yc
        x_cur[3] = x_pre[3];                  // v_yc
        x_cur[4] = x_pre[4] + dt * x_pre[5];  // za
        x_cur[5] = x_pre[5];                  // v_za
        x_cur[6] = x_pre[6] + dt * x_pre[7];  // yaw
        x_cur[7] = x_pre[7];                  // v_yaw
        x_cur[8] = x_pre[8];                  // r1
        x_cur[9] = x_pre[9];                  // r2
        x_cur[10] = x_pre[10];                // dz
    }

    const int size = X_N_ENEMY;

private:
    double dt;
};

struct EnemyMeasure
{
public:
    explicit EnemyMeasure(const int& i) : I(i) {}

    template<typename T>
    void operator()(const T& x, T& z) const
    {
        const bool is_even = (I % 2 == 0);
        const auto armor_yaw = x[6] + static_cast<double>(I) * M_PI_2;
        const auto r = is_even ? x[8] : x[9];
        const auto za = is_even ? x[4] : (x[4] + x[10]);

        T xyz_armor = {
            x[0] - ceres::cos(armor_yaw) * r,
            x[2] - ceres::sin(armor_yaw) * r,
            za
        };

        ceres_xyz_to_ypd(xyz_armor, z);
        z[3] = armor_yaw;
    }

    int input_size = X_N_ENEMY;
    int output_size = Z_N_ENEMY;
    int I;
};

class EnemyModel
{
public:
    EnemyModel();
    ~EnemyModel() = default;

    void init(std::vector<TrackedArmor>& tracked_armors, const MatchState& match_state);
    void update(std::vector<TrackedArmor>& tracked_armors, const MatchState& match_state, const double& dt);
    void reset();

    Eigen::MatrixXd update_Q(const double& dt) const;
    Eigen::MatrixXd update_R(const Eigen::VectorXd& z, double abs_angle_deg) const;

    void getArmorPoseFromState(
        const Eigen::VectorXd& x,
        const int idx,
        ArmorPose& armor_pose) const;

    ExtendedKalmanFilter ekf;

    TrackerState tracker_state{LOST};

    Eigen::VectorXd pri_estimation;
    Eigen::VectorXd post_estimation;

    bool matched{false};
    int detect_count{0};
    double lost_count{0.0};
    int tracking_thres{3};
    double lost_thres{0.5};
    int mismatch_count{0};

    // Matching & physical limits
    double yaw_diff_thres{1.0};
    double position_diff_thres{0.8};
    double default_radius{0.26};
    double min_radius{0.15};
    double max_radius{0.45};
    double max_dz{0.25};

    // Process noise parameters
    double q_xy_max{10.0};
    double q_xy_min{1.0};
    double q_z{0.05};
    double q_orient_yaw{20.0};
    double q_radius{0.01};
    double q_dz{0.01};

    // Measurement noise parameters
    double r_yaw{0.005};
    double r_picth{0.005};
    double r_distance{0.01};
    double r_orient_yaw{0.05};
};

}  // namespace rps::auto_aim

#endif  // ARMOR_PROCESSOR__ENEMY_MODEL_HPP_
