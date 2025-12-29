/**
 * main.cpp
 * Demo application for Kalman Filter code
 */

#include "kalman_filter.hpp"
#include <iostream>


/**
 * @brief Main function demonstrating Kalman Filter usage
 * @details This function sets up a simple Kalman Filter for a 2D constant velocity model,
 * performs a prediction step, and updates the filter with a measurement.
 * The state vector is [pos_x, pos_y, vel_x, vel_y].
 * The control input is velocity in x and y directions
 * delta_t is assumed to be 1 for simplicity.
 */


void print_state(KalmanFilter& kf, int timestep = 0) {
    Eigen::VectorXd x = kf.get_state();
    std::cout << "Timestep " << timestep << ": State:\n" << x << std::endl;
}

KalmanMeasurement get_pos_measurement_model() {
    // Measurement model for position measurements
    Eigen::MatrixXd C(2, 4);
    C << 1, 0, 0, 0,    // Measure pos_x
         0, 1, 0, 0;    // Measure pos_y
    // Measurement noise covariance
    Eigen::MatrixXd R = Eigen::MatrixXd::Identity(2, 2) * 5;
    return KalmanMeasurement(C, R, "Position Measurement");
}

KalmanMeasurement get_vel_measurement_model() {
    // Measurement model for velocity measurements
    Eigen::MatrixXd C(2, 4);
    C << 0, 0, 1, 0,    // Measure vel_x
         0, 0, 0, 1;    // Measure vel_y
    // Measurement noise covariance
    Eigen::MatrixXd R = Eigen::MatrixXd::Identity(2, 2) * 10; // higher expected noise for velocity
    return KalmanMeasurement(C, R, "Velocity Measurement");
}

int main(int argc, char** argv) {

    // Define system dynamics for a simple 2D constant velocity model
    Eigen::MatrixXd A(4, 4);
    double dt = 1.0; // time step

    // State vector: [pos_x, pos_y, vel_x, vel_y]
    // [pos_x_new] = 1 * pos_x + 1 * vel_x
    // etc...
    A << 1, 0, dt, 0,
         0, 1, 0, dt,
         0, 0, 1, 0,
         0, 0, 0, 1;

    // Control input matrix (velocity)
    Eigen::MatrixXd B(4, 2);
    B << dt, 0,     // pos_x = dt * vel_x
         0,  dt,    // pos_y = dt * vel_y
         1,  0,     // vel_x = vel_x 
         0,  1;     // vel_y = vel_y


    // Initial covariance and process noise
    Eigen::MatrixXd P0 = Eigen::MatrixXd::Identity(4, 4) * 5; // Initial covariance (low uncertainty)
    Eigen::MatrixXd Q = Eigen::MatrixXd::Identity(4, 4); // Process noise covariance (assumed small)

    // Create Kalman Filter instance
    KalmanFilter kf(A, B, P0, Q, dt);

    // Add measurement model for noisy direct position measurement (from GPS for example)
    auto pos_meas_model = get_pos_measurement_model();
    auto vel_meas_model = get_vel_measurement_model();
    int pos_meas_id = kf.add_measurement_model(pos_meas_model);
    int vel_meas_id = kf.add_measurement_model(vel_meas_model);

    // Initialize filter state
    Eigen::VectorXd x0(4);
    x0 << 0, 0, 1, 1; // Initial position and velocity
    kf.init(x0);


    // ==== Simulation Starts Here ====

    // timestep 1 - predict only (no measurement or control input, just propogation)
    kf.predict(Eigen::VectorXd::Zero(2)); // no control input
    kf.print_state();

    // timestep 2 - predict only with small control input
    Eigen::VectorXd u(2);
    u << 0.1, 0.1; // small velocity change in x and y
    kf.predict(u);
    kf.print_state();

    // timestep 3 - predict and update with measurement
    kf.predict(Eigen::VectorXd::Zero(2)); // no control input
    kf.print_state();

    // Generate a position measurement (noisy) and update
    Eigen::VectorXd z(2);
    z << 3.7, 3.0; // measure position
    kf.update(z, pos_meas_id);

    // Generate a velocity measurement (noisy) and update
    Eigen::VectorXd z_vel(2);
    z_vel << 1.1, 0.9; // measure velocity
    kf.update(z_vel, vel_meas_id);

    // Get estimated state
    Eigen::VectorXd x_est = kf.get_state();
    kf.print_state();

    return 0;
}