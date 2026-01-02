/**
 * @file kalman_sim.hpp
 * @brief Declaration of KalmanSim class for Kalman Filter simulation
 */
#pragma once

#include <vector>
#include <string>
#include <Eigen/Dense>
#include "kalman_filter.hpp"

class KalmanSim {
public:
    KalmanSim(int num_states, int num_control_inputs,
        const std::vector<KalmanMeasurement>& meas_models);
    ~KalmanSim();

    void load_data_from_csv(const std::string& filename);
    void generate_synthetic_data(int num_steps);
    void reset();
    void step();
    void set_initial_state(const Eigen::VectorXd& x0);
    void set_process_noise(const Eigen::MatrixXd& Q) { this->Q = Q; }
    void print_step();

    int get_current_step() const { return current_step; }
    int get_total_steps() const { return static_cast<int>(true_states.size()); }
    Eigen::VectorXd get_next_meas(int meas_id);
    Eigen::VectorXd get_next_control();
    Eigen::VectorXd get_true_state();

private:
    int num_states;
    int num_control_inputs;
    int current_step;

    Eigen::MatrixXd Q; // Process noise covariance

    std::vector<KalmanMeasurement> meas_models;
    std::vector<Eigen::VectorXd> true_states;
    std::vector<Eigen::VectorXd> control_inputs;
    std::vector<std::vector<Eigen::VectorXd>> measurements; // measurements[meas_id][step]

};
