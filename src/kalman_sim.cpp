/**
 * @file kalman_sim.cpp
 * @brief Simple Kalman Filter simulation class for generating/reading simulation data
 */

#include "kalman_sim.hpp"
#include "parser.hpp" // csv-parser header
#include <iostream>


// Class should keep track of:
// - a vector of true x state for each step (optional)
// - control inputs for each step (u vector)
// - measurements for each input step (z vectors)


// Constructor accepts - num states, num control inputs, vector of measurement models


KalmanSim::KalmanSim(int num_states_, int num_control_inputs_, const std::vector<KalmanMeasurement>& meas_models_)
    : num_states(num_states_), num_control_inputs(num_control_inputs_), meas_models(meas_models_), current_step(0) {
    // Reserve space for data vectors
    true_states.clear();
    control_inputs.clear();
    measurements.clear();
    measurements.resize(meas_models.size());
}

KalmanSim::~KalmanSim() {}

void KalmanSim::load_data_from_csv(const std::string& filename) {
    // Use CsvParser from parser.hpp (in external/csv-parser)
    using namespace aria::csv;

    std::ifstream f(filename);
    CsvParser parser(f);
    true_states.clear();
    control_inputs.clear();
    for (auto& m : measurements) m.clear();

    // Calculate total number of measurement values per row
    int total_meas_dim = 0;
    std::vector<int> meas_dims;
    for (const auto& model : meas_models) {
        int dim = model.C.rows();
        meas_dims.push_back(dim);
        total_meas_dim += dim;
    }

    for (const auto& row : parser) {
        int idx = 0;

        // Validate the row size
        if (static_cast<int>(row.size()) != num_states + num_control_inputs + total_meas_dim) {
            std::cerr << "Error: CSV row size does not match expected dimensions.\n";
            continue;
        }

        try {

            // True state
            Eigen::VectorXd x(num_states);
            for (int i = 0; i < num_states; ++i, ++idx) {
                x(i) = std::stod(row[idx]);
            }
            true_states.push_back(x);

            // Measurements
            for (size_t m = 0; m < meas_models.size(); ++m) {
                Eigen::VectorXd z(meas_dims[m]);
                for (int j = 0; j < meas_dims[m]; ++j, ++idx) {
                    z(j) = std::stod(row[idx]);
                }
                measurements[m].push_back(z);
            }

            // Control input
            Eigen::VectorXd u(num_control_inputs);
            for (int i = 0; i < num_control_inputs; ++i, ++idx) {
                u(i) = std::stod(row[idx]);
            }
            control_inputs.push_back(u);

        } catch (const std::exception& e) {
            std::cerr << "Error parsing CSV row: " << e.what() << "\n";
            continue;
        }

    }
    current_step = 0;
}

void KalmanSim::generate_synthetic_data(int num_steps) {
    true_states.clear();
    control_inputs.clear();

    // Clear previous measurements
    for (auto& m : measurements) {
        m.clear();
    }

    Eigen::VectorXd x = Eigen::VectorXd::Zero(num_states);
    for (int i = 0; i < num_steps; ++i) {
        // Random walk for state
        x += Eigen::VectorXd::Random(num_states) * 0.1;
        true_states.push_back(x);

        // control - no control for now
        Eigen::VectorXd u = Eigen::VectorXd::Zero(num_control_inputs); // Eigen::VectorXd::Random(num_control_inputs);
        control_inputs.push_back(u);

        // Generate measurements for each model
        for (size_t j = 0; j < meas_models.size(); ++j) {
            const auto& model = meas_models[j];
            Eigen::VectorXd z = model.C * x + Eigen::VectorXd::Random(model.C.rows()) * 0.05;
            measurements[j].push_back(z);
        }
    }

    current_step = 0;
}

void KalmanSim::reset() {
    current_step = 0;
}

void KalmanSim::set_initial_state(const Eigen::VectorXd& x0) {
    if (!true_states.empty()) {
        true_states[0] = x0;
    }
}

void KalmanSim::step() {
    if (current_step < static_cast<int>(true_states.size()) - 1) {
        ++current_step;
    }
}

Eigen::VectorXd KalmanSim::get_next_meas(int meas_id) {
    if (meas_id < 0 || meas_id >= static_cast<int>(measurements.size()) || current_step >= static_cast<int>(measurements[meas_id].size())) {
        return Eigen::VectorXd();
    }
    return measurements[meas_id][current_step];
}

Eigen::VectorXd KalmanSim::get_next_control() {
    if (current_step >= static_cast<int>(control_inputs.size())) {
        return Eigen::VectorXd();
    }
    return control_inputs[current_step];
}

Eigen::VectorXd KalmanSim::get_true_state() {
    if (current_step >= static_cast<int>(true_states.size())) {
        return Eigen::VectorXd();
    }
    return true_states[current_step];
}


void KalmanSim::print_step() {
    std::cout << "KalmanSim Step " << current_step << ":\n";
    std::cout << "True State: " << get_true_state().transpose() << "\n";
    std::cout << "Control Input: " << get_next_control().transpose() << "\n";
    for (size_t i = 0; i < meas_models.size(); ++i) {
        std::cout << "Measurement " << i << ": " << get_next_meas(static_cast<int>(i)).transpose() << "\n";
    }
    // std::cout << "----------------------------\n";
}