#ifndef ANGLE_SOLVER_HPP
#define ANGLE_SOLVER_HPP 

//OpenCV
#include <opencv2/core.hpp>
#include <opencv2/core/types.hpp>
//Eigen
#include <Eigen/Eigen>
//ROS
#include <rclcpp/rclcpp.hpp>
#include <angles/angles.h>

#include "rm_utils/common.hpp"
#include "rm_utils/math.hpp"
#include "rm_utils/trajectory_compensator.hpp"
#include "auto_aim_interfaces/msg/enemy_info.hpp"
#include "auto_aim_interfaces/msg/tracker_target.hpp"

namespace rps::angle_solver
{

typedef std::vector<TargetArmor> TargetArmors;

class AngleSolver{
public:
    AngleSolver() = default;
    ~AngleSolver() = default;


    void enemyModelSolver(const auto_aim_interfaces::msg::TrackerTarget &msg);
    void outpostModelSolver(const auto_aim_interfaces::msg::TrackerTarget &msg);
    void resetState();

    // int choose_lock_armor(const auto_aim_interfaces::msg::TrackerTarget &msg) const;
    //迭代法计算飞行时间
    void calculateHitTime(const auto_aim_interfaces::msg::EnemyInfo &enemy_msg,
                    const int &max_iter = 1);
    double get_img_to_hit_latency(bool hit_center);

    Eigen::Vector2d predictCenter(const auto_aim_interfaces::msg::EnemyInfo &msg,
                                const double& predict_time) const;
    TargetArmors predictArmors(const auto_aim_interfaces::msg::EnemyInfo &msg,
                                const double& predict_time) const;
    TargetArmor getClosestArmor(const auto_aim_interfaces::msg::EnemyInfo &msg, 
                                const double& predict_time, 
                                const double& switch_threshold) const;
    double getDistance(const Eigen::Vector3d& pose) const;
    double getHoriDistance(const Eigen::Vector2d& pose) const;

    // GimbalPose solve_angles_by_correct(const Eigen::Vector3d& pose);//获取修正后的云台位姿
    // GimbalPose solve_angles(const Eigen::Vector3d& pose);//解算角度
    // double solve_yaw_angle(const Eigen::Vector3d& pose) const;
    // double solve_pitch_angle(const Eigen::Vector3d& pose);

    bool isGimbalAngleOk(const TargetArmor& pose_data,
                        const GimbalPose &first_gimbal_pose,
                        const GimbalPose &second_gimbal_pose,
                        const double &error_rate) const;//判断云台是否跟随紧密

    int program_mode_{MODE::INFANTRY_MODE};

    double x_offset{0.0};
    double y_offset{0.0};
    double z_offset{0.0};
    std::string bullet_type{"small"};
    int big_bullet_type{0};
    double yaw_offset{0.0};//云台yaw偏置
    double pitch_offset{0.0};//云台pitch偏置
    bool go_island_{false};    //哨兵在岛上
    //龙格库塔法迭代参数
    int max_iter{10};
    int R_K_iter{60};
    double resistance{0.01}; //飞行阻尼
    std::vector<std::pair<double, double>> trajectory_points;


    double max_tracking_error{0.7}; //枪管跟随最大误差
    double lost_time_thres{0.2};//允许丢失目标阈值


    int armors_num{NORMAL_4};//装甲板数量
    std::string armor_type{"SMALL"};//装甲板类型

    int target_armor_index{0};//目标装甲板索引
    int last_target_armor_index_{-1};//上一帧目标装甲板索引
    int armor_index_to_judge_gimbal_rotate{-1};//判断枪管转动的装甲板索引
    double this_image_timestamp{0.0};//当前图像时间戳
    double gimbal_rotate_end_timestamp{0.0};//云台回转结束时间戳
    //各种延时
    double img_to_send{0.0};
    double send_to_fire{0.0};
    double fire_to_hit{0.0};
    double fire_to_center_hit{0.0};
    double hit_time{0.0};//跟随击打总延时(用于计算击打目标)
    double center_hit_time{0.0};//中心击打总延时(用于计算击打目标)
    bool converged{true};

    // 机器人状态(云台姿态为角度制)
    double shoot_speed{23.0};//射速
    GimbalPose cur_gimbal_pose;//当前云台位姿
    GimbalPose predict_gimbal_pose;//预测云台位姿
    GimbalPose target_gimbal_pose;//目标云台位姿
    GimbalPose this_image_gimbal_pose;//当前图像对应云台位姿
    bool enable_shoot{false};
    bool output_attack_only_{true};//英雄只打前哨最下板

    bool track_center{true};//是否开启锁中心模式
    bool is_shoot_locked{false};//是否只击锁定的装甲板
    double switch_track_center_palstance_threshold{15.0};//切换锁中心模式角速度阈值
    double hero_switch_track_center_threshold{3.0};//切换锁中心模式角速度阈值
    double switch_threshold{10.0};//提前切换到下一个装甲板阈值
    double force_aim_palstance_threshold{0.8}; //强制允许发射的目标旋转速度最大值，弧度制
    double aim_angle_tolerance{35.0}; //自动击发时目标装甲板绝对偏角最大值，角度制
    double outpost_aim_angle_tolerance{40.0}; //前哨模式自动击发时目标装甲板绝对偏角最大值，角度制
    double aim_center_angle_tolerance{6.0};//锁中心允许击发装甲板最大朝向角
    double shoot_locked_armor_threshold{10.0};//锁中心只打锁定装甲板角速度阈值(rad/s)
    double shoot_locked_armor_distance_threshold{5.0};//锁中心只打锁定装甲板距离阈值(m)
    int lock_id_{-1};//锁定装甲板ID,-1表示未锁定，0/1锁
    double lock_vyaw_threshold{1.0};//锁定装甲板时允许的最大角速度
    double lock_threshold{0.785};//锁定装甲板时允许的最大误差

    bool center_tracked{false};//是否是锁中心模式
    TargetArmor abs_target_armor;
    Eigen::Vector2d target_pose{Eigen::Vector2d::Zero()};
    Eigen::Vector2d current_armor_pose{Eigen::Vector2d::Zero()};
    Eigen::Vector3d aim_point{Eigen::Vector3d::Zero()};

    TargetArmor prediction_armor, hit_armor;

    double shoot_frequency{0.0}; //电控发的弹频
    double shoot_frequency_thres{15.0};//弹频阈值
    bool use_rotate_holdoff{true};//是否强制启用切板回转禁火保护（适配不上报弹频的协议）

    bool use_accelerator{false};//是否使用拟合的加速度
    double accelerator{0.0};
    double accelerator_threds{1.55};


    //debug信息
    double abs_angle{0.0};
    double gimbal_yaw_error{0.0};
    double gimbal_pitch_error{0.0};
    double debug_armor_model_gimbal_yaw{0.0};
    double debug_armor_model_gimbal_pitch{0.0};
    double debug_enemy_model_gimbal_yaw{0.0};
    double debug_enemy_model_gimbal_pitch{0.0};
    bool is_gimbal_rotate{false};//云台是否在回转
    // 用一条直线 ax + b 描述 yaw 电机转动时间和阶跃转动角的关系
    double A{0.0};//斜率影响宽度
    double B{0.0};//截距影响前后偏移量

private:

};


} // namespace rps::angle_solver

#endif // ANGLE_SOLVER_HPP
