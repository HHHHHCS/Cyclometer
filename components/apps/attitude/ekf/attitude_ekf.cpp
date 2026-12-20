#include "attitude/ekf/attitude_ekf.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <utility>

namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;
constexpr double kRadToDeg = 180.0 / kPi;
constexpr double kMinHorizontalFieldFraction = 0.05;

struct Vec3
{
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

Vec3 operator+(const Vec3 &a, const Vec3 &b)
{
    return {a.x + b.x, a.y + b.y, a.z + b.z};
}

Vec3 operator-(const Vec3 &a, const Vec3 &b)
{
    return {a.x - b.x, a.y - b.y, a.z - b.z};
}

Vec3 operator*(const Vec3 &a, const double scalar)
{
    return {a.x * scalar, a.y * scalar, a.z * scalar};
}

double dot(const Vec3 &a, const Vec3 &b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

double norm(const Vec3 &v)
{
    return std::sqrt(dot(v, v));
}

bool finite(const Vec3 &v)
{
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

bool normalize(const Vec3 &v, Vec3 *unit)
{
    const double length = norm(v);
    if (!std::isfinite(length) || length <= 1e-12 || unit == nullptr)
    {
        return false;
    }

    *unit = v * (1.0 / length);
    return true;
}

struct Quat
{
    double w = 1.0;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

Quat quatMultiply(const Quat &a, const Quat &b)
{
    return {
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}

Quat quatNormalize(const Quat &q)
{
    const double length = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    if (!std::isfinite(length) || length <= 1e-15)
    {
        return {};
    }

    const double inverse = 1.0 / length;
    return {q.w * inverse, q.x * inverse, q.y * inverse, q.z * inverse};
}

/* Quaternion exponential of a rotation vector: [cos(|v|/2), axis*sin(|v|/2)]. */
Quat quatExp(const Vec3 &rotation)
{
    const double angle = norm(rotation);
    if (!std::isfinite(angle))
    {
        return {};
    }

    if (angle < 1e-10)
    {
        return quatNormalize({1.0, 0.5 * rotation.x, 0.5 * rotation.y, 0.5 * rotation.z});
    }

    const double half = 0.5 * angle;
    const double scale = std::sin(half) / angle;
    return {std::cos(half), rotation.x * scale, rotation.y * scale, rotation.z * scale};
}

Quat quatFromAxisAngle(const Vec3 &axis, const double angle)
{
    const double half = 0.5 * angle;
    const double s = std::sin(half);
    return {std::cos(half), axis.x * s, axis.y * s, axis.z * s};
}

Quat quatFromEulerRollPitch(const double roll_rad, const double pitch_rad)
{
    const Quat qx = quatFromAxisAngle({1.0, 0.0, 0.0}, roll_rad);
    const Quat qy = quatFromAxisAngle({0.0, 1.0, 0.0}, pitch_rad);
    return quatNormalize(quatMultiply(qy, qx));
}

template <int Rows, int Cols>
struct Matrix
{
    double v[Rows][Cols] = {};

    double &operator()(const int row, const int col)
    {
        return v[row][col];
    }

    double operator()(const int row, const int col) const
    {
        return v[row][col];
    }
};

template <int Rows, int Cols>
Matrix<Cols, Rows> transpose(const Matrix<Rows, Cols> &a)
{
    Matrix<Cols, Rows> result;
    for (int r = 0; r < Rows; ++r)
    {
        for (int c = 0; c < Cols; ++c)
        {
            result(c, r) = a(r, c);
        }
    }
    return result;
}

template <int Rows, int Inner, int Cols>
Matrix<Rows, Cols> multiply(const Matrix<Rows, Inner> &a,
                            const Matrix<Inner, Cols> &b)
{
    Matrix<Rows, Cols> result;
    for (int r = 0; r < Rows; ++r)
    {
        for (int c = 0; c < Cols; ++c)
        {
            double sum = 0.0;
            for (int k = 0; k < Inner; ++k)
            {
                sum += a(r, k) * b(k, c);
            }
            result(r, c) = sum;
        }
    }
    return result;
}

template <int Size>
Matrix<Size, Size> identityMatrix()
{
    Matrix<Size, Size> result;
    for (int i = 0; i < Size; ++i)
    {
        result(i, i) = 1.0;
    }
    return result;
}

Matrix<3, 3> skew(const Vec3 &v)
{
    Matrix<3, 3> result;
    result(0, 1) = -v.z;
    result(0, 2) = v.y;
    result(1, 0) = v.z;
    result(1, 2) = -v.x;
    result(2, 0) = -v.y;
    result(2, 1) = v.x;
    return result;
}

Matrix<3, 3> quatToRotation(const Quat &q)
{
    const double xx = q.x * q.x;
    const double yy = q.y * q.y;
    const double zz = q.z * q.z;
    const double xy = q.x * q.y;
    const double xz = q.x * q.z;
    const double yz = q.y * q.z;
    const double wx = q.w * q.x;
    const double wy = q.w * q.y;
    const double wz = q.w * q.z;

    Matrix<3, 3> r;
    r(0, 0) = 1.0 - 2.0 * (yy + zz);
    r(0, 1) = 2.0 * (xy - wz);
    r(0, 2) = 2.0 * (xz + wy);
    r(1, 0) = 2.0 * (xy + wz);
    r(1, 1) = 1.0 - 2.0 * (xx + zz);
    r(1, 2) = 2.0 * (yz - wx);
    r(2, 0) = 2.0 * (xz - wy);
    r(2, 1) = 2.0 * (yz + wx);
    r(2, 2) = 1.0 - 2.0 * (xx + yy);
    return r;
}

Vec3 rotateBodyToWorld(const Matrix<3, 3> &body_to_world, const Vec3 &v)
{
    return {
        body_to_world(0, 0) * v.x + body_to_world(0, 1) * v.y + body_to_world(0, 2) * v.z,
        body_to_world(1, 0) * v.x + body_to_world(1, 1) * v.y + body_to_world(1, 2) * v.z,
        body_to_world(2, 0) * v.x + body_to_world(2, 1) * v.y + body_to_world(2, 2) * v.z};
}

Vec3 rotateWorldToBody(const Matrix<3, 3> &body_to_world, const Vec3 &v)
{
    return {
        body_to_world(0, 0) * v.x + body_to_world(1, 0) * v.y + body_to_world(2, 0) * v.z,
        body_to_world(0, 1) * v.x + body_to_world(1, 1) * v.y + body_to_world(2, 1) * v.z,
        body_to_world(0, 2) * v.x + body_to_world(1, 2) * v.y + body_to_world(2, 2) * v.z};
}

bool invert3x3(const Matrix<3, 3> &input, Matrix<3, 3> *inverse)
{
    if (inverse == nullptr)
    {
        return false;
    }

    double augmented[3][6] = {};
    for (int row = 0; row < 3; ++row)
    {
        for (int col = 0; col < 3; ++col)
        {
            augmented[row][col] = input(row, col);
        }
        augmented[row][row + 3] = 1.0;
    }

    for (int pivot_col = 0; pivot_col < 3; ++pivot_col)
    {
        int pivot_row = pivot_col;
        double pivot_abs = std::fabs(augmented[pivot_row][pivot_col]);
        for (int row = pivot_col + 1; row < 3; ++row)
        {
            const double candidate = std::fabs(augmented[row][pivot_col]);
            if (candidate > pivot_abs)
            {
                pivot_abs = candidate;
                pivot_row = row;
            }
        }

        if (!std::isfinite(pivot_abs) || pivot_abs <= 1e-12)
        {
            return false;
        }

        if (pivot_row != pivot_col)
        {
            for (int col = 0; col < 6; ++col)
            {
                std::swap(augmented[pivot_row][col], augmented[pivot_col][col]);
            }
        }

        const double pivot = augmented[pivot_col][pivot_col];
        for (int col = 0; col < 6; ++col)
        {
            augmented[pivot_col][col] /= pivot;
        }

        for (int row = 0; row < 3; ++row)
        {
            if (row == pivot_col)
            {
                continue;
            }
            const double factor = augmented[row][pivot_col];
            for (int col = 0; col < 6; ++col)
            {
                augmented[row][col] -= factor * augmented[pivot_col][col];
            }
        }
    }

    for (int row = 0; row < 3; ++row)
    {
        for (int col = 0; col < 3; ++col)
        {
            (*inverse)(row, col) = augmented[row][col + 3];
        }
    }
    return true;
}

double wrap360Deg(double angle_deg)
{
    double wrapped = std::fmod(angle_deg, 360.0);
    if (wrapped < 0.0)
    {
        wrapped += 360.0;
    }
    if (wrapped >= 360.0)
    {
        wrapped = 0.0;
    }
    return wrapped;
}

Vec3 arrayToVector(const std::array<double, 3> &values)
{
    return {values[0], values[1], values[2]};
}
}  // namespace

namespace Attitude
{
namespace Ekf
{
class AttitudeEkf::Impl
{
    public:
        explicit Impl(const Config &config)
            : config_(config)
        {
            reset();
        }

        void reset()
        {
            initialized_ = false;
            heading_referenced_ = false;
            quaternion_ = {};
            gyro_bias_ = {};
            covariance_ = {};
            mag_reference_world_ = {};
            has_imu_timestamp_ = false;
            has_mag_timestamp_ = false;
            last_imu_timestamp_us_ = 0;
            last_mag_timestamp_us_ = 0;
            last_accel_accepted_ = false;
            last_mag_accepted_ = false;
            accel_updates_ = 0;
            accel_rejections_ = 0;
            mag_updates_ = 0;
            mag_rejections_ = 0;
        }

        bool updateImu(const int64_t timestamp_us,
                       const std::array<float, 3> &gyro_dps,
                       const std::array<float, 3> &accel_mps2)
        {
            const Vec3 gyro_dps_vec = {gyro_dps[0], gyro_dps[1], gyro_dps[2]};
            const Vec3 accel = {accel_mps2[0], accel_mps2[1], accel_mps2[2]};
            if (!finite(gyro_dps_vec) || !finite(accel))
            {
                return false;
            }

            if (!initialized_)
            {
                if (!initializeFromAccelerometer(accel))
                {
                    ++accel_rejections_;
                    last_accel_accepted_ = false;
                    return false;
                }
                last_imu_timestamp_us_ = timestamp_us;
                has_imu_timestamp_ = true;
                return true;
            }

            if (has_imu_timestamp_ && timestamp_us <= last_imu_timestamp_us_)
            {
                return false;
            }

            double dt = 0.0;
            if (has_imu_timestamp_)
            {
                dt = static_cast<double>(timestamp_us - last_imu_timestamp_us_) * 1e-6;
                dt = std::min(dt, std::max(config_.max_dt_s, 1e-4));
            }
            last_imu_timestamp_us_ = timestamp_us;
            has_imu_timestamp_ = true;

            const Vec3 gyro_rad_s = gyro_dps_vec * kDegToRad;
            if (dt > 0.0)
            {
                propagate(gyro_rad_s, dt);
            }

            const bool accepted = updateAccelerometer(accel);
            last_accel_accepted_ = accepted;
            if (accepted)
            {
                ++accel_updates_;
            }
            else
            {
                ++accel_rejections_;
            }
            return true;
        }

        bool updateMagnetometer(const int64_t timestamp_us,
                                const std::array<float, 3> &mag_ut)
        {
            if (!initialized_)
            {
                return rejectMag();
            }

            if (!has_mag_timestamp_ || timestamp_us > last_mag_timestamp_us_)
            {
                last_mag_timestamp_us_ = timestamp_us;
                has_mag_timestamp_ = true;
            }
            else
            {
                return rejectMag();
            }

            const Vec3 raw = {mag_ut[0], mag_ut[1], mag_ut[2]};
            if (!finite(raw))
            {
                return rejectMag();
            }

            const Vec3 hard_iron = arrayToVector(config_.mag_hard_iron_ut);
            const Vec3 sensor_corrected = raw - hard_iron;
            const Vec3 body_field = {
                config_.mag_body_from_sensor[0] * sensor_corrected.x
                    + config_.mag_body_from_sensor[1] * sensor_corrected.y
                    + config_.mag_body_from_sensor[2] * sensor_corrected.z,
                config_.mag_body_from_sensor[3] * sensor_corrected.x
                    + config_.mag_body_from_sensor[4] * sensor_corrected.y
                    + config_.mag_body_from_sensor[5] * sensor_corrected.z,
                config_.mag_body_from_sensor[6] * sensor_corrected.x
                    + config_.mag_body_from_sensor[7] * sensor_corrected.y
                    + config_.mag_body_from_sensor[8] * sensor_corrected.z};
            const double field_strength = norm(body_field);
            if (!std::isfinite(field_strength)
                || field_strength < config_.mag_min_field_ut
                || field_strength > config_.mag_max_field_ut)
            {
                return rejectMag();
            }

            Vec3 measured_unit;
            if (!normalize(body_field, &measured_unit))
            {
                return rejectMag();
            }

            if (!heading_referenced_)
            {
                return alignMagneticReference(measured_unit, field_strength);
            }

            const Matrix<3, 3> rotation = quatToRotation(quaternion_);
            const Vec3 predicted_unit = rotateWorldToBody(rotation, mag_reference_world_);
            const Vec3 residual = measured_unit - predicted_unit;
            const double noise = std::max(config_.mag_noise_ut, 1e-6) / field_strength;
            const double variance = std::max(noise * noise, 1e-12);
            Vec3 delta_theta;
            Vec3 delta_bias;
            if (!correct(residual,
                         skew(predicted_unit),
                         variance,
                         config_.mag_innovation_gate_chi2,
                         &delta_theta,
                         &delta_bias))
            {
                return rejectMag();
            }

            inject(delta_theta, delta_bias);
            ++mag_updates_;
            last_mag_accepted_ = true;
            return true;
        }

        Estimate estimate() const
        {
            Estimate result;
            result.valid = initialized_;
            result.heading_referenced = heading_referenced_;
            result.last_accel_accepted = last_accel_accepted_;
            result.last_mag_accepted = last_mag_accepted_;
            result.accel_updates = accel_updates_;
            result.accel_rejections = accel_rejections_;
            result.mag_updates = mag_updates_;
            result.mag_rejections = mag_rejections_;

            if (!initialized_)
            {
                return result;
            }

            const Quat q = quatNormalize(quaternion_);
            result.quaternion = {q.w, q.x, q.y, q.z};
            result.gyro_bias_rad_s = {gyro_bias_.x, gyro_bias_.y, gyro_bias_.z};

            const Matrix<3, 3> rotation = quatToRotation(q);
            const double roll = std::atan2(rotation(2, 1), rotation(2, 2));
            const double pitch = std::asin(std::clamp(-rotation(2, 0), -1.0, 1.0));
            const double yaw = std::atan2(rotation(1, 0), rotation(0, 0));

            result.roll_deg = static_cast<float>(roll * kRadToDeg);
            result.pitch_deg = static_cast<float>(pitch * kRadToDeg);
            result.yaw_deg = static_cast<float>(wrap360Deg(yaw * kRadToDeg));
            result.heading_deg = static_cast<float>(wrap360Deg(-yaw * kRadToDeg));

            for (int i = 0; i < 3; ++i)
            {
                result.attitude_std_deg[static_cast<size_t>(i)] = static_cast<float>(
                    std::sqrt(std::max(covariance_(i, i), 0.0)) * kRadToDeg);
            }
            for (int i = 0; i < 6; ++i)
            {
                result.covariance_diagonal[static_cast<size_t>(i)] = covariance_(i, i);
            }
            return result;
        }

    private:
        bool initializeFromAccelerometer(const Vec3 &accel)
        {
            const double accel_norm = norm(accel);
            if (!std::isfinite(accel_norm)
                || std::fabs(accel_norm - config_.gravity_mps2)
                    > config_.accel_norm_gate_mps2)
            {
                return false;
            }

            const double roll = std::atan2(accel.y, accel.z);
            const double pitch = std::atan2(-accel.x, std::hypot(accel.y, accel.z));
            quaternion_ = quatFromEulerRollPitch(roll, pitch);

            covariance_ = {};
            const double tilt_std = std::max(config_.initial_tilt_std_deg, 0.01) * kDegToRad;
            const double yaw_std = std::max(config_.initial_yaw_std_deg, 0.01) * kDegToRad;
            const double bias_std = std::max(config_.initial_gyro_bias_std_dps, 0.0) * kDegToRad;
            covariance_(0, 0) = tilt_std * tilt_std;
            covariance_(1, 1) = tilt_std * tilt_std;
            covariance_(2, 2) = yaw_std * yaw_std;
            covariance_(3, 3) = bias_std * bias_std;
            covariance_(4, 4) = bias_std * bias_std;
            covariance_(5, 5) = bias_std * bias_std;

            gyro_bias_ = {};
            mag_reference_world_ = {};
            initialized_ = true;
            heading_referenced_ = false;
            ++accel_updates_;
            last_accel_accepted_ = true;
            last_mag_accepted_ = false;
            return true;
        }

        void propagate(const Vec3 &gyro_rad_s, const double dt)
        {
            const Vec3 unbiased_rate = gyro_rad_s - gyro_bias_;
            const Quat delta = quatExp(unbiased_rate * dt);
            quaternion_ = quatNormalize(quatMultiply(quaternion_, delta));

            Matrix<6, 6> transition = identityMatrix<6>();
            const Matrix<3, 3> rate_skew = skew(unbiased_rate);
            for (int row = 0; row < 3; ++row)
            {
                for (int col = 0; col < 3; ++col)
                {
                    transition(row, col) -= rate_skew(row, col) * dt;
                }
                transition(row, row + 3) = -dt;
            }

            covariance_ = multiply(
                multiply(transition, covariance_), transpose(transition));

            const double gyro_noise = std::max(config_.gyro_noise_rad_s_rt_hz, 0.0);
            const double bias_noise = std::max(
                config_.gyro_bias_random_walk_rad_s2_rt_hz, 0.0);
            const double angle_variance = gyro_noise * gyro_noise * dt;
            const double bias_variance = bias_noise * bias_noise * dt;
            for (int i = 0; i < 3; ++i)
            {
                covariance_(i, i) += angle_variance;
                covariance_(i + 3, i + 3) += bias_variance;
            }
        }

        bool updateAccelerometer(const Vec3 &accel)
        {
            const double accel_norm = norm(accel);
            if (!std::isfinite(accel_norm)
                || std::fabs(accel_norm - config_.gravity_mps2)
                    > config_.accel_norm_gate_mps2)
            {
                return false;
            }

            Vec3 measured_up;
            if (!normalize(accel, &measured_up))
            {
                return false;
            }

            const Matrix<3, 3> rotation = quatToRotation(quaternion_);
            const Vec3 predicted_up = rotateWorldToBody(rotation, {0.0, 0.0, 1.0});
            const Vec3 residual = measured_up - predicted_up;
            const double noise = std::max(config_.accel_noise_mps2, 1e-6) / accel_norm;
            const double variance = std::max(noise * noise, 1e-12);

            Vec3 delta_theta;
            Vec3 delta_bias;
            if (!correct(residual,
                         skew(predicted_up),
                         variance,
                         config_.accel_innovation_gate_chi2,
                         &delta_theta,
                         &delta_bias))
            {
                return false;
            }

            inject(delta_theta, delta_bias);
            return true;
        }

        bool alignMagneticReference(const Vec3 &measured_unit,
                                    const double field_strength)
        {
            const Matrix<3, 3> before = quatToRotation(quaternion_);
            Vec3 field_world = rotateBodyToWorld(before, measured_unit);
            const double horizontal = std::hypot(field_world.x, field_world.y);
            if (!std::isfinite(horizontal) || horizontal < kMinHorizontalFieldFraction)
            {
                return rejectMag();
            }

            /* Rotate the world frame about +z so the measured horizontal field
             * points along magnetic north (+x). Left multiplication applies
             * the rotation in world coordinates and preserves the local error
             * covariance representation. */
            const double heading_from_current_yaw = std::atan2(field_world.y, field_world.x);
            const Quat world_alignment =
                quatFromAxisAngle({0.0, 0.0, 1.0}, -heading_from_current_yaw);
            quaternion_ = quatNormalize(quatMultiply(world_alignment, quaternion_));

            const Matrix<3, 3> after = quatToRotation(quaternion_);
            field_world = rotateBodyToWorld(after, measured_unit);
            const double aligned_horizontal = std::hypot(field_world.x, field_world.y);
            Vec3 reference;
            if (aligned_horizontal < kMinHorizontalFieldFraction
                || !normalize({aligned_horizontal, 0.0, field_world.z}, &reference))
            {
                return rejectMag();
            }
            mag_reference_world_ = reference;
            heading_referenced_ = true;

            /* The yaw is now directly referenced to magnetic north. Collapse
             * the old arbitrary-yaw uncertainty onto the measurement. */
            for (int i = 0; i < 6; ++i)
            {
                if (i == 2)
                {
                    continue;
                }
                covariance_(2, i) = 0.0;
                covariance_(i, 2) = 0.0;
            }
            const double initial_yaw_std =
                std::max(config_.mag_initial_yaw_std_deg, 0.01) * kDegToRad;
            const double measurement_std =
                std::max(config_.mag_noise_ut, 1e-6) / field_strength;
            const double yaw_std = std::max(initial_yaw_std, measurement_std);
            covariance_(2, 2) = yaw_std * yaw_std;

            ++mag_updates_;
            last_mag_accepted_ = true;
            return true;
        }

        /* Three-dimensional Kalman correction with H = [Htheta | 0]. The
         * Joseph form keeps the covariance symmetric positive semidefinite. */
        bool correct(const Vec3 &residual,
                     const Matrix<3, 3> &h_theta,
                     const double measurement_variance,
                     const double innovation_gate,
                     Vec3 *delta_theta,
                     Vec3 *delta_bias)
        {
            Matrix<6, 3> p_h_transpose;
            for (int row = 0; row < 6; ++row)
            {
                for (int col = 0; col < 3; ++col)
                {
                    double sum = 0.0;
                    for (int k = 0; k < 3; ++k)
                    {
                        sum += covariance_(row, k) * h_theta(col, k);
                    }
                    p_h_transpose(row, col) = sum;
                }
            }

            /* H is [h_theta | 0], so only the top three rows of P*H^T
             * contribute to H*P*H^T. */
            Matrix<3, 3> innovation_covariance;
            for (int row = 0; row < 3; ++row)
            {
                for (int col = 0; col < 3; ++col)
                {
                    for (int k = 0; k < 3; ++k)
                    {
                        innovation_covariance(row, col) +=
                            h_theta(row, k) * p_h_transpose(k, col);
                    }
                }
            }
            for (int i = 0; i < 3; ++i)
            {
                innovation_covariance(i, i) += measurement_variance;
            }

            Matrix<3, 3> inverse;
            if (!invert3x3(innovation_covariance, &inverse))
            {
                return false;
            }

            const double innovation[3] = {residual.x, residual.y, residual.z};
            double mahalanobis = 0.0;
            for (int row = 0; row < 3; ++row)
            {
                for (int col = 0; col < 3; ++col)
                {
                    mahalanobis += innovation[row] * inverse(row, col) * innovation[col];
                }
            }
            if (!std::isfinite(mahalanobis) || mahalanobis > innovation_gate)
            {
                return false;
            }

            const Matrix<6, 3> gain = multiply(p_h_transpose, inverse);
            double dx[6] = {};
            for (int row = 0; row < 6; ++row)
            {
                for (int col = 0; col < 3; ++col)
                {
                    dx[row] += gain(row, col) * innovation[col];
                }
            }
            for (int i = 0; i < 6; ++i)
            {
                if (!std::isfinite(dx[i]))
                {
                    return false;
                }
            }

            Matrix<6, 6> i_kh = identityMatrix<6>();
            for (int row = 0; row < 6; ++row)
            {
                /* H is [h_theta | 0], so the last three columns of I-KH
                 * remain the identity block. */
                for (int col = 0; col < 3; ++col)
                {
                    for (int k = 0; k < 3; ++k)
                    {
                        i_kh(row, col) -= gain(row, k) * h_theta(k, col);
                    }
                }
            }

            Matrix<6, 6> updated = multiply(
                multiply(i_kh, covariance_), transpose(i_kh));
            for (int row = 0; row < 6; ++row)
            {
                for (int col = 0; col < 6; ++col)
                {
                    double krkt = 0.0;
                    for (int k = 0; k < 3; ++k)
                    {
                        krkt += gain(row, k) * gain(col, k);
                    }
                    updated(row, col) += measurement_variance * krkt;
                }
            }
            for (int row = 0; row < 6; ++row)
            {
                for (int col = row + 1; col < 6; ++col)
                {
                    const double symmetric = 0.5 * (updated(row, col) + updated(col, row));
                    updated(row, col) = symmetric;
                    updated(col, row) = symmetric;
                }
            }
            covariance_ = updated;

            *delta_theta = {dx[0], dx[1], dx[2]};
            *delta_bias = {dx[3], dx[4], dx[5]};
            return true;
        }

        void inject(const Vec3 &delta_theta, const Vec3 &delta_bias)
        {
            quaternion_ = quatNormalize(quatMultiply(quaternion_, quatExp(delta_theta)));
            gyro_bias_ = gyro_bias_ + delta_bias;
        }

        bool rejectMag()
        {
            ++mag_rejections_;
            last_mag_accepted_ = false;
            return false;
        }

        Config config_;
        bool initialized_ = false;
        bool heading_referenced_ = false;
        Quat quaternion_ = {};
        Vec3 gyro_bias_ = {};
        Matrix<6, 6> covariance_ = {};
        Vec3 mag_reference_world_ = {};
        bool has_imu_timestamp_ = false;
        bool has_mag_timestamp_ = false;
        int64_t last_imu_timestamp_us_ = 0;
        int64_t last_mag_timestamp_us_ = 0;
        bool last_accel_accepted_ = false;
        bool last_mag_accepted_ = false;
        uint32_t accel_updates_ = 0;
        uint32_t accel_rejections_ = 0;
        uint32_t mag_updates_ = 0;
        uint32_t mag_rejections_ = 0;
};

AttitudeEkf::AttitudeEkf()
    : impl_(std::make_unique<Impl>(Config{}))
{
}

AttitudeEkf::AttitudeEkf(const Config &config)
    : impl_(std::make_unique<Impl>(config))
{
}

AttitudeEkf::~AttitudeEkf() = default;
AttitudeEkf::AttitudeEkf(AttitudeEkf &&) noexcept = default;
AttitudeEkf &AttitudeEkf::operator=(AttitudeEkf &&) noexcept = default;

void AttitudeEkf::reset()
{
    if (impl_)
    {
        impl_->reset();
    }
}

bool AttitudeEkf::updateImu(const int64_t timestamp_us,
                            const std::array<float, 3> &gyro_dps,
                            const std::array<float, 3> &accel_mps2)
{
    return impl_ && impl_->updateImu(timestamp_us, gyro_dps, accel_mps2);
}

bool AttitudeEkf::updateMagnetometer(const int64_t timestamp_us,
                                     const std::array<float, 3> &mag_ut)
{
    return impl_ && impl_->updateMagnetometer(timestamp_us, mag_ut);
}

Estimate AttitudeEkf::estimate() const
{
    return impl_ ? impl_->estimate() : Estimate{};
}
}  // namespace Ekf
}  // namespace Attitude
