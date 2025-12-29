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
};



/**
 * @brief Kalman Filter class for state estimation.
 */
class KalmanFilter {

public:
  KalmanFilter(
    const Eigen::MatrixXd& A, // System dynamics.
    const Eigen::MatrixXd& B, // Control to state
    const Eigen::MatrixXd& P0, // Initial estimate error covariance.
    const Eigen::MatrixXd& Q  // Process noise covariance.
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
   * @param meas_id Type of measurement for multiple sensor fusion (optional).
   * @return KalmanError status.
   */
  KalmanError update(const Eigen::VectorXd& meas_vec, int meas_id);

  /**
   * @brief Return current state
   */
  Eigen::VectorXd get_state();

  /**
   * @brief Add measurement model type to the filter
   * @details At least one measurement model should be added to the filter.
   */
  int add_measurement_model(KalmanMeasurement meas_model);


private:
  Eigen::MatrixXd A;    // System model (state to next state)
  Eigen::MatrixXd B;    // Control model (control to state translation)
  Eigen::MatrixXd C;    // Measurement model (state to measurement)
  Eigen::MatrixXd P;    // Uncertainty (covariance)
  Eigen::MatrixXd P0;   // initial P.
  Eigen::MatrixXd Q;    // Process noise covariance
  Eigen::MatrixXd K;    // kalman gain.
  Eigen::MatrixXd I;    // unit matrix.

  std::vector<KalmanMeasurement> meas_list; // List of measurements used in the filter

  Eigen::VectorXd x_hat; // estimated state.
};