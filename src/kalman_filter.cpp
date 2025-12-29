/**
 * Implementation for a generic Kalman Filter 
 */
#include <kalman_filter.hpp>
#include <vector>
#include <iostream>

KalmanFilter::KalmanFilter(
    const Eigen::MatrixXd& _A,  // System dynamics
    const Eigen::MatrixXd& _B,  // Control to state
    const Eigen::MatrixXd& _P0, // Initial estimate error covariance.
    const Eigen::MatrixXd& _Q,  // Process noise covariance.
    double _dt
) :
A(_A),
B(_B),
P(_P0),
P0(_P0),
Q(_Q),
I(A.rows(), A.rows()),
step(0),
x_hat(A.rows()),
dt(_dt)
{
  I.setIdentity();
}

KalmanFilter::~KalmanFilter() {
}

void KalmanFilter::init() {
    P = P0;
    x_hat.setZero();
}

void KalmanFilter::init(const Eigen::VectorXd& x) {
    init();
    x_hat = x;
}


KalmanError KalmanFilter::predict(const Eigen::VectorXd& control_vec) {
    if (control_vec.size() != B.cols()) {
        return KALMAN_DIM_MISMATCH;
    }

    x_hat = A * x_hat + B * control_vec;
    P = A * P * A.transpose() + Q;

    // Increment time step
    step++;

    return KALMAN_OK;
}


KalmanError KalmanFilter::update(const Eigen::VectorXd& meas_vec, int meas_id) {
    if (meas_id < 0 || static_cast<size_t>(meas_id) >= meas_list.size()) {
        return KALMAN_INVALID_MEAS;
    }

    const auto& meas = meas_list[meas_id];

    if (meas_vec.size() != meas.C.rows()) {
        return KALMAN_DIM_MISMATCH;
    }

    K = P * meas.C.transpose() * (meas.C * P * meas.C.transpose() + meas.R).inverse();
    x_hat += K * (meas_vec - meas.C * x_hat);
    P = (I - K * meas.C) * P;

    return KALMAN_OK;
}


int KalmanFilter::add_measurement_model(KalmanMeasurement meas_model) {
    meas_list.push_back(meas_model);
    return static_cast<int>(meas_list.size()) - 1;
}


void KalmanFilter::print_state() {
    const Eigen::IOFormat fmt(3, 0, ", ", "\n", "[", "]");


    std::cout << "============================\n";
    std::cout << "Kalman Filter State (step " << step << ")\n";
    std::cout << "----------------------------\n";
    std::cout << "State vector (x_hat):\n" << x_hat << "\n";
    std::cout << "----------------------------\n";
    std::cout << "Covariance matrix (P):\n" << P.format(fmt) << "\n";
    std::cout << "\n";
}

//======  KalmanMeasurement Implementation ======


KalmanMeasurement::KalmanMeasurement(const Eigen::MatrixXd& C_,
                                     const Eigen::MatrixXd& R_,
                                     const std::string name_)
  : name(name_), C(C_), R(R_) {}

KalmanMeasurement::~KalmanMeasurement() {}

