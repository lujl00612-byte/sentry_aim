#ifndef ARMOR_PROCESSOR__ACCELERATOR_MODEL_HPP_
#define ARMOR_PROCESSOR__ACCELERATOR_MODEL_HPP_

#include <Eigen/Dense>

#include "rm_utils/filter/kalman_filter.hpp"

namespace rps::auto_aim {

// State: [ vx, ax, vy, ay ]
// Meas:  [ vx, vy ]
constexpr int X_N_ACCELERATOR = 4;
constexpr int Z_N_ACCELERATOR = 2;

struct AcceleratorFuncA
{
    explicit AcceleratorFuncA(const double& dt_) : dt(dt_) {}

    template<class T>
    void operator()(T& A) const
    {
        A = T::Identity();
        A(0, 1) = dt;
        A(2, 3) = dt;
    }

    double dt;
};

struct AcceleratorFuncH
{
    template<class T>
    void operator()(T& H) const
    {
        H = T::Zero();
        H(0, 0) = 1.0;
        H(1, 2) = 1.0;
    }
};

using AcceleratorKF = KalmanFilter<X_N_ACCELERATOR, Z_N_ACCELERATOR>;

class AcceleratorModel
{
public:
    AcceleratorModel() = default;
    ~AcceleratorModel() = default;

    void init(const Eigen::VectorXd& velocity_c);
    void update(const Eigen::VectorXd& velocity_c, const double& dt);
    void reset();
    bool isInitialized() const { return initialized_; }

    double getAx() const;
    double getAy() const;

    AcceleratorKF kf;

    double q_v{0.01};
    double q_a{0.1};
    double q_v_a{0.01};
    double r_v{0.05};

private:
    bool initialized_{false};
};

}  // namespace rps::auto_aim

#endif  // ARMOR_PROCESSOR__ACCELERATOR_MODEL_HPP_
