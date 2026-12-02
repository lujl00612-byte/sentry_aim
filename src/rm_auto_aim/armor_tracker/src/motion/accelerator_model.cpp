#include "armor_tracker/motion/accelerator_model.hpp"

#include <algorithm>
#include <cmath>

namespace rps::auto_aim {

void AcceleratorModel::init(const Eigen::VectorXd& velocity_c)
{
    if (velocity_c.size() < Z_N_ACCELERATOR) {
        return;
    }
    AcceleratorKF::MatrixX1 x0 = AcceleratorKF::MatrixX1::Zero();
    x0 << velocity_c(0), 0.0, velocity_c(1), 0.0;
    kf.init(x0);
    initialized_ = true;
}

void AcceleratorModel::update(const Eigen::VectorXd& velocity_c, const double& dt)
{
    if (velocity_c.size() < Z_N_ACCELERATOR) {
        return;
    }
    if (!initialized_) {
        init(velocity_c);
        return;
    }
    const double safe_dt = std::isfinite(dt) ? std::max(1e-4, std::min(dt, 0.5)) : 0.01;

    AcceleratorKF::MatrixXX Q = AcceleratorKF::MatrixXX::Zero();
    Q(0, 0) = q_v;
    Q(0, 1) = q_v_a;
    Q(1, 0) = q_v_a;
    Q(1, 1) = q_a;
    Q(2, 2) = q_v;
    Q(2, 3) = q_v_a;
    Q(3, 2) = q_v_a;
    Q(3, 3) = q_a;

    const double safe_r_v = std::max(r_v, 1e-6);
    AcceleratorKF::MatrixZZ R = AcceleratorKF::MatrixZZ::Zero();
    R(0, 0) = safe_r_v;
    R(1, 1) = safe_r_v;

    AcceleratorKF::MatrixZ1 z;
    z << velocity_c(0), velocity_c(1);

    kf.predict(AcceleratorFuncA(safe_dt), Q);
    kf.update(AcceleratorFuncH(), z, R);
    if (!kf.getState().allFinite()) {
        init(velocity_c);
    }
}

void AcceleratorModel::reset()
{
    AcceleratorKF::MatrixX1 zero = AcceleratorKF::MatrixX1::Zero();
    kf.init(zero);
    initialized_ = false;
}

double AcceleratorModel::getAx() const
{
    return kf.getState()(1);
}

double AcceleratorModel::getAy() const
{
    return kf.getState()(3);
}

}  // namespace rps::auto_aim
