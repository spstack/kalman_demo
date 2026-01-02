/**
 * main.cpp
 * Demo application for Kalman Filter code
 */

#include "kalman_filter.hpp"
#include "kalman_sim.hpp"
#include <iostream>

#define USE_GENERATED_DATA 1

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


/**
 * @brief Main function demonstrating Kalman Filter usage
 * @details This function sets up a simple Kalman Filter for a 2D constant velocity model,
 * performs a prediction step, and updates the filter with a measurement.
 * The state vector is [pos_x, pos_y, vel_x, vel_y].
 * The control input is velocity in x and y directions
 * delta_t is assumed to be 1 for simplicity.
 */
int main(int argc, char** argv) {

    // Define system dynamics for a simple 2D constant velocity model
    Eigen::MatrixXd A(4, 4);
    double dt = 1.0; // time step in seconds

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

    // Create simulation data
    KalmanSim sim(4, 2, {pos_meas_model, vel_meas_model});
    sim.set_initial_state(x0);
    sim.set_process_noise(Q);

    // Generate synthetic data
    if (USE_GENERATED_DATA) {
        sim.generate_synthetic_data(10);
    } else {
        sim.load_data_from_csv("test-sim.csv");
    }

    // Run simulation
    for (int step = 0; step < sim.get_total_steps(); ++step) {

        // Get control input (velocity)
        Eigen::VectorXd u = sim.get_next_control();

        // Predict step
        kf.predict(u);

        // Get measurements
        Eigen::VectorXd z_pos = sim.get_next_meas(pos_meas_id);
        Eigen::VectorXd z_vel = sim.get_next_meas(vel_meas_id);

        // Update with position measurement
        kf.update(z_pos, pos_meas_id);

        // Update with velocity measurement
        kf.update(z_vel, vel_meas_id);

        // Print current state
        std::cout << "====================================\n";
        sim.print_step();
        kf.print_state();
        std::cout << "\n\n";

        // Advance simulation
        sim.step();
    }

    return 0;
}