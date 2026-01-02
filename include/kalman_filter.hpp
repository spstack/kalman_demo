/**
 * @file kalman_filter.hpp
 * @brief Declaration of Kalman Filter class
 * @details This file contains the declaration of a Kalman Filter class for state estimation.
 */
#pragma once

#include <vector>
#include <Eigen/Dense>

/// @brief Error codes for kalman filter
enum KalmanError {
  KALMAN_OK = 0,
  KALMAN_DIM_MISMATCH,
  KALMAN_NOT_INITIAL,
  KALMAN_INVALID_MEAS
};


/**
 * @brief Measurement type for the filter
*/
class KalmanMeasurement {
public:
  KalmanMeasurement(
    const Eigen::MatrixXd& C,     // Meas to state Matrix
    const Eigen::MatrixXd& R,     // Measurement noise covariance.
    const std::string meas_name   // Name of the measurement
    );
  ~KalmanMeasurement();

  std::string name;  // name of the measurement
  Eigen::MatrixXd C; // Meas to state Matrix.
  Eigen::MatrixXd R; // Measurement noise covariance.

  /**
   * @brief Update the measurement uncertainty matrix
   */
  void update_noise_covariance(Eigen::MatrixXd R_new) {
      R = R_new;
  }

  /**
   * @brief Get the measurement noise covariance matrix
   */
  Eigen::MatrixXd get_noise_covariance() const {
      return R;
  }

};



/**
 * @brief Kalman Filter class for state estimation.
 */
class KalmanFilter {

public:
  KalmanFilter(
    const Eigen::MatrixXd& A,   // System dynamics.
    const Eigen::MatrixXd& B,   // Control to state
    const Eigen::MatrixXd& P0,  // Initial estimate error covariance.
    const Eigen::MatrixXd& Q,   // Process noise covariance.
    double dt                   // time step duration.
    );
  ~KalmanFilter();

  void init();
  void init(const Eigen::VectorXd& state_vec);

  /**
   * @brief Predict the next state
   * @details This should be called on every time step even if there are no measurements
   * to process.
   * @param control_vec control input vector.
   * @return KalmanError status.
   */
  KalmanError predict(const Eigen::VectorXd& control_vec);

  /**
   * @brief Update the state with a new measurement.
   * @param meas_vec Measurement vector.
   * @param meas_id ID number of the measurement model that this measurement corresponds to. This is the value returned when adding the measurement model to the filter.
   * @return KalmanError status.
   */
  KalmanError update(const Eigen::VectorXd& meas_vec, int meas_id);

  /**
   * @brief Return current state
   */
  Eigen::VectorXd get_state() { return x_hat; }

  /**
   * @brief Return the current time step in the filter
   */
  int get_step() { return step; }

  /**
   * @brief Return the elapsed time in seconds
   */
  double get_elapsed_time() { return step * dt; }

  /**
   * @brief Return reference to the current covariance matrix
   */
  const Eigen::MatrixXd& get_covariance() const { return P; }

  /**
   * @brief Get reference to measurement model at specified ID
   */
  KalmanMeasurement& get_meas_model(int meas_id);

  /**
   * @brief Set the time step duration
   */
  void set_dt(double _dt) { dt = _dt; }

  /**
   * @brief Add measurement model type to the filter
   * @details This is the method to add different measurement models to the filter.
   * Multiple measurement models can be added to the filter so that each measurement
   * can be processed independently when it arrives. The idea is that every time step, the
   * predict() method is called first to propagate the state, and then whenever a measurement
   * arrives, the update() method is called with the corresponding measurement ID returned from
   * this method.
   * @param meas_model Measurement model to add.
   * @return Measurement ID to be used in the update() method.
   */
  int add_measurement_model(KalmanMeasurement meas_model);

  /**
   * @brief Print the current state to console
   */
  void print_state();

private:
  Eigen::MatrixXd A;    // System model (state to next state)
  Eigen::MatrixXd B;    // Control model (control to state translation)
  Eigen::MatrixXd P;    // Uncertainty (covariance)
  Eigen::MatrixXd P0;   // initial P.
  Eigen::MatrixXd Q;    // Process noise covariance
  Eigen::MatrixXd K;    // kalman gain.
  Eigen::MatrixXd I;    // unit matrix.

  int step;             // time step counter.
  double dt;            // time step duration.

  std::vector<KalmanMeasurement> meas_list; // List of measurements used in the filter

  Eigen::VectorXd x_hat; // estimated state.
};