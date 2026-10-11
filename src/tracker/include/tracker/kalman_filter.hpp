#pragma once

#include <array>
#include <cmath>
#include <iostream>

namespace tracker
{

/**
 * @brief Lightweight 6-state constant-velocity Kalman filter for 3-D world-space tracking.
 *
 * State vector X = [x, y, z, vx, vy, vz]^T (positions in metres, velocities in m/s).
 * Process model: constant velocity  x' = x + vx*dt, y' = y + vy*dt, z' = z + vz*dt.
 * Measurement:   [x, y, z]   (3-D ground projection from depth / TF ray intersection).
 *
 * All matrices are stored row-major in flat std::array<double,N>.
 * Indices into a 6x6 matrix:  element (r, c) → r*6 + c.
 * Indices into a 3x3 matrix:  element (r, c) → r*3 + c.
 *
 * Tuning parameters:
 *   sigma_q  – process noise std (acceleration uncertainty), typical 0.3–1.0 m/s²
 *   sigma_r  – measurement noise std, typical 0.2–0.5 m
 */
class KalmanFilter6
{
public:
    // --- State & covariance (public so Track can copy them without friends) ---
    std::array<double, 6>  X{};   ///< [x, y, z, vx, vy, vz]
    std::array<double, 36> P{};   ///< 6×6 error covariance, row-major

    // -------------------------------------------------------------------------
    // Initialise from a known 3-D position; velocity = 0, large initial P.
    // -------------------------------------------------------------------------
    void init(double x, double y, double z,
              double sigma_q = 0.5, double sigma_r = 0.3)
    {
        sigma_q_ = sigma_q;
        sigma_r_ = sigma_r;

        X = {x, y, z, 0.0, 0.0, 0.0};

        // Initial covariance: loose on position (1m²), looser on velocity (4 m²/s²)
        P.fill(0.0);
        P[0]  = 1.0;   // x
        P[7]  = 1.0;   // y
        P[14] = 1.0;   // z
        P[21] = 4.0;   // vx
        P[28] = 4.0;   // vy
        P[35] = 4.0;   // vz

        last_pred_x_ = x;
        last_pred_y_ = y;
        last_pred_z_ = z;
        has_measurement_ = false;
        last_inn_x_ = 0.0;
        last_inn_y_ = 0.0;
        last_inn_z_ = 0.0;
        last_mahalanobis_dist_ = 0.0;

        initialized_ = true;
    }

    bool initialized() const { return initialized_; }

    // -------------------------------------------------------------------------
    // Predict step — call once per frame before association.
    // -------------------------------------------------------------------------
    void predict(double dt)
    {
        if (!initialized_ || dt <= 0.0) return;

        // X = F * X
        // F = I + [[0, I*dt], [0, 0]]
        X[0] += X[3] * dt;
        X[1] += X[4] * dt;
        X[2] += X[5] * dt;
        // velocities unchanged

        // Store predicted position prior to update
        last_pred_x_ = X[0];
        last_pred_y_ = X[1];
        last_pred_z_ = X[2];
        has_measurement_ = false;

        // P = F * P * F^T + Q
        std::array<double, 36> FP{};
        for (int r = 0; r < 6; ++r) {
            for (int c = 0; c < 6; ++c) {
                double val = P[r * 6 + c];
                if (r < 3) val += dt * P[(r + 3) * 6 + c];  // F*P: row r borrows row r+3
                FP[r * 6 + c] = val;
            }
        }
        // P = FP * F^T
        for (int r = 0; r < 6; ++r) {
            for (int c = 0; c < 6; ++c) {
                double val = FP[r * 6 + c];
                if (c < 3) val += FP[r * 6 + (c + 3)] * dt;  // F^T: column c borrows col c+3
                P[r * 6 + c] = val;
            }
        }

        // Add process noise Q
        const double dt2 = dt * dt;
        const double dt3 = dt2 * dt;
        const double dt4 = dt3 * dt;
        const double q2  = sigma_q_ * sigma_q_;

        for (int i = 0; i < 3; ++i) {
            P[i * 6 + i]         += q2 * dt4 / 4.0;
            P[i * 6 + (i + 3)]   += q2 * dt3 / 2.0;
            P[(i + 3) * 6 + i]   += q2 * dt3 / 2.0;
            P[(i + 3) * 6 + (i + 3)] += q2 * dt2;
        }
    }

    // -------------------------------------------------------------------------
    // Correct step — call when a detection is matched.
    // z = {meas_x, meas_y, meas_z}
    // detection_confidence: [0..1] used to scale R adaptively.
    // -------------------------------------------------------------------------
    void correct(double meas_x, double meas_y, double meas_z, float detection_confidence = 1.0F)
    {
        if (!initialized_) return;

        last_meas_x_ = meas_x;
        last_meas_y_ = meas_y;
        last_meas_z_ = meas_z;
        has_measurement_ = true;

        // Innovation: y = z - H*X = meas - X[0:3]
        const double inn[3] = {
            meas_x - X[0],
            meas_y - X[1],
            meas_z - X[2]
        };
        last_inn_x_ = inn[0];
        last_inn_y_ = inn[1];
        last_inn_z_ = inn[2];

        // Adaptive measurement noise covariance: scale up R when detection confidence is lower
        const double conf_clamped = std::max(0.1, static_cast<double>(detection_confidence));
        const double effective_sigma_r = sigma_r_ / std::sqrt(conf_clamped);
        const double r2 = effective_sigma_r * effective_sigma_r;

        // S = H * P * H^T + R (3x3)
        double S[9]{};
        for (int r = 0; r < 3; ++r) {
            for (int c = 0; c < 3; ++c) {
                S[r * 3 + c] = P[r * 6 + c] + (r == c ? r2 : 0.0);
            }
        }

        // Invert S (3x3)
        double Sinv[9]{};
        if (!invert3x3(S, Sinv)) {
            // singular covariance matrix, abort correction to prevent NaN propagation
            return;
        }

        // Calculate exact Mahalanobis distance squared: d_M^2 = y^T * S^{-1} * y
        double d_m_sq = 0.0;
        for (int r = 0; r < 3; ++r) {
            for (int c = 0; c < 3; ++c) {
                d_m_sq += inn[r] * Sinv[r * 3 + c] * inn[c];
            }
        }
        last_mahalanobis_dist_ = std::sqrt(std::max(0.0, d_m_sq));

        // K = P * H^T * S^{-1} (6x3)
        double K[18]{};
        for (int r = 0; r < 6; ++r) {
            for (int c = 0; c < 3; ++c) {
                double sum = 0.0;
                for (int k = 0; k < 3; ++k) {
                    sum += P[r * 6 + k] * Sinv[k * 3 + c];
                }
                K[r * 3 + c] = sum;
            }
        }

        // X = X + K * y
        for (int r = 0; r < 6; ++r) {
            for (int c = 0; c < 3; ++c) {
                X[r] += K[r * 3 + c] * inn[c];
            }
        }

        // P = (I - K*H) * P
        std::array<double, 36> KHP{};
        for (int r = 0; r < 6; ++r) {
            for (int c = 0; c < 6; ++c) {
                double sum = 0.0;
                for (int k = 0; k < 3; ++k) {
                    sum += K[r * 3 + k] * P[k * 6 + c];
                }
                KHP[r * 6 + c] = sum;
            }
        }
        for (int i = 0; i < 36; ++i) {
            P[i] -= KHP[i];
        }
    }

    // Predicted position & velocity accessors
    double px() const { return X[0]; }
    double py() const { return X[1]; }
    double pz() const { return X[2]; }
    double vx() const { return X[3]; }
    double vy() const { return X[4]; }
    double vz() const { return X[5]; }

    // Diagnostic & innovation accessors
    double last_pred_x() const { return last_pred_x_; }
    double last_pred_y() const { return last_pred_y_; }
    double last_pred_z() const { return last_pred_z_; }

    double last_meas_x() const { return last_meas_x_; }
    double last_meas_y() const { return last_meas_y_; }
    double last_meas_z() const { return last_meas_z_; }
    bool   has_measurement() const { return has_measurement_; }

    double last_inn_x() const { return last_inn_x_; }
    double last_inn_y() const { return last_inn_y_; }
    double last_inn_z() const { return last_inn_z_; }

    double last_mahalanobis_dist() const { return last_mahalanobis_dist_; }

    // 1-sigma position uncertainty
    double sigma_x() const { return std::sqrt(std::max(0.0, P[0])); }
    double sigma_y() const { return std::sqrt(std::max(0.0, P[7])); }
    double sigma_z() const { return std::sqrt(std::max(0.0, P[14])); }

    // Full Mahalanobis distance from a candidate 3-D point to current state prediction
    double mahalanobis(double mx, double my, double mz) const
    {
        const double inn[3] = { mx - X[0], my - X[1], mz - X[2] };
        const double r2 = sigma_r_ * sigma_r_;
        double S[9]{};
        for (int r = 0; r < 3; ++r) {
            for (int c = 0; c < 3; ++c) {
                S[r * 3 + c] = P[r * 6 + c] + (r == c ? r2 : 0.0);
            }
        }
        double Sinv[9]{};
        if (!invert3x3(S, Sinv)) {
            return 999.0;
        }
        double d_m_sq = 0.0;
        for (int r = 0; r < 3; ++r) {
            for (int c = 0; c < 3; ++c) {
                d_m_sq += inn[r] * Sinv[r * 3 + c] * inn[c];
            }
        }
        return std::sqrt(std::max(0.0, d_m_sq));
    }

    double sigma_q() const { return sigma_q_; }
    double sigma_r() const { return sigma_r_; }

private:
    bool   initialized_{false};
    double sigma_q_{0.5};
    double sigma_r_{0.3};

    double last_pred_x_{0.0};
    double last_pred_y_{0.0};
    double last_pred_z_{0.0};

    double last_meas_x_{0.0};
    double last_meas_y_{0.0};
    double last_meas_z_{0.0};
    bool   has_measurement_{false};

    double last_inn_x_{0.0};
    double last_inn_y_{0.0};
    double last_inn_z_{0.0};

    double last_mahalanobis_dist_{0.0};

    static bool invert3x3(const double M[9], double Minv[9])
    {
        const double a = M[0], b = M[1], c = M[2];
        const double d = M[3], e = M[4], f = M[5];
        const double g = M[6], h = M[7], k = M[8];

        const double det = a * (e * k - f * h) - b * (d * k - f * g) + c * (d * h - e * g);
        if (std::abs(det) < 1.0e-12) {
            std::cerr << "[KalmanFilter6] Warning: singular covariance matrix determinant: " << det << std::endl;
            Minv[0] = Minv[1] = Minv[2] = Minv[3] = Minv[4] = Minv[5] = Minv[6] = Minv[7] = Minv[8] = 0.0;
            return false;
        }
        const double inv_det = 1.0 / det;

        Minv[0] = (e * k - f * h) * inv_det;
        Minv[1] = (c * h - b * k) * inv_det;
        Minv[2] = (b * f - c * e) * inv_det;
        Minv[3] = (f * g - d * k) * inv_det;
        Minv[4] = (a * k - c * g) * inv_det;
        Minv[5] = (c * d - a * f) * inv_det;
        Minv[6] = (d * h - e * g) * inv_det;
        Minv[7] = (b * g - a * h) * inv_det;
        Minv[8] = (a * e - b * d) * inv_det;
        return true;
    }
};

}  // namespace tracker
