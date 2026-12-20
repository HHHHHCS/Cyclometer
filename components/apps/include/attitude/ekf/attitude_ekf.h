#pragma once

#include <array>
#include <cstdint>
#include <memory>

namespace Attitude
{
namespace Ekf
{
/*
 * Frames used by the filter
 * -------------------------
 * body  = right-handed FLU tied to the IMU axes (x forward, y left, z up).
 * world = right-handed NWU (x magnetic north, y west, z up), gravity +z.
 * q is the body->world quaternion [w, x, y, z].
 *
 * Euler angles are ZYX (yaw * pitch * roll). yaw is counter-clockwise from
 * magnetic north. heading_deg is the navigation convention (clockwise from
 * magnetic north), i.e. heading_deg = -yaw_deg wrapped to [0, 360).
 *
 * The filter only estimates attitude and gyro bias. Velocity/position
 * mechanization belongs to the navigation layer and is deliberately absent.
 */
struct Config
{
    double gravity_mps2 = 9.80665;

    /* Continuous-time gyro noise density (rad/s/sqrt(Hz)) and bias random
     * walk (rad/s^2/sqrt(Hz)). */
    double gyro_noise_rad_s_rt_hz = 0.005;
    double gyro_bias_random_walk_rad_s2_rt_hz = 0.0001;

    /* Accelerometer measurement noise on the unit gravity direction is
     * accel_noise_mps2 / |accel|. Samples whose norm is farther than
     * accel_norm_gate_mps2 from gravity are rejected. */
    double accel_noise_mps2 = 0.25;
    double accel_norm_gate_mps2 = 2.0;
    double accel_innovation_gate_chi2 = 16.27;

    /* Magnetometer noise is mag_noise_ut / |mag| after normalisation.
     * mag_body_from_sensor is a row-major 3x3 matrix applied after removing
     * mag_hard_iron_ut (in sensor axes). Defaults assume the MAG axes are
     * already aligned with the IMU axes; set the mapping after board-axis
     * verification. */
    double mag_noise_ut = 0.6;
    double mag_min_field_ut = 8.0;
    double mag_max_field_ut = 150.0;
    double mag_innovation_gate_chi2 = 16.27;
    std::array<double, 9> mag_body_from_sensor = {
        1.0, 0.0, 0.0,
        0.0, 1.0, 0.0,
        0.0, 0.0, 1.0};
    std::array<double, 3> mag_hard_iron_ut = {0.0, 0.0, 0.0};

    double initial_tilt_std_deg = 10.0;
    double initial_yaw_std_deg = 30.0;
    double initial_gyro_bias_std_dps = 1.0;
    double mag_initial_yaw_std_deg = 5.0;

    /* Propagation deltas above this are clamped so a stalled task cannot
     * inject an unbounded gyro step into the covariance. */
    double max_dt_s = 0.1;
};

struct Estimate
{
    bool valid = false;
    /* True once the first valid magnetometer sample has fixed the world
     * reference to magnetic north. Without it yaw is only gyro-relative. */
    bool heading_referenced = false;

    /* [w, x, y, z], body->world. */
    std::array<double, 4> quaternion = {1.0, 0.0, 0.0, 0.0};
    std::array<double, 3> gyro_bias_rad_s = {0.0, 0.0, 0.0};

    float roll_deg = 0.0f;
    float pitch_deg = 0.0f;
    /* Counter-clockwise from magnetic north, [0, 360). */
    float yaw_deg = 0.0f;
    /* Clockwise from magnetic north, [0, 360). */
    float heading_deg = 0.0f;

    /* sqrt of the orientation block diagonal, in degrees. The three local
     * tangent axes are approximately roll, pitch and horizontal heading. */
    std::array<float, 3> attitude_std_deg = {0.0f, 0.0f, 0.0f};

    /* Error-state diagonal: [dtheta_x,y,z (rad^2), db_x,y,z ((rad/s)^2)]. */
    std::array<double, 6> covariance_diagonal = {};

    bool last_accel_accepted = false;
    bool last_mag_accepted = false;
    uint32_t accel_updates = 0;
    uint32_t accel_rejections = 0;
    uint32_t mag_updates = 0;
    uint32_t mag_rejections = 0;
};

/*
 * Error-state (multiplicative) EKF.
 *
 * State: q (4, nominal only), gyro bias (3), and a 6-dimensional error
 * covariance for right-local attitude error and bias error.
 *
 * updateImu() propagates with gyro and then applies a gravity-direction
 * update from the accelerometer. updateMagnetometer() is an asynchronous
 * full-field update against a magnetic-north reference. The first valid
 * magnetometer sample initialises that reference and aligns yaw; later
 * samples correct yaw drift and are innovation-gated against magnetic
 * disturbances.
 *
 * The object is not internally synchronised; the owner serialises calls.
 */
class AttitudeEkf
{
    public:
        AttitudeEkf();
        explicit AttitudeEkf(const Config &config);
        ~AttitudeEkf();

        AttitudeEkf(const AttitudeEkf &) = delete;
        AttitudeEkf &operator=(const AttitudeEkf &) = delete;
        AttitudeEkf(AttitudeEkf &&) noexcept;
        AttitudeEkf &operator=(AttitudeEkf &&) noexcept;

        void reset();

        /* timestamp_us is a monotonic microsecond timestamp on any common
         * clock. gyro_dps / accel_mps2 are the raw IMU axes in dps and m/s^2.
         * Returns true when the sample was usable (even if the accelerometer
         * measurement itself was gated); false for invalid input or the first
         * sample still failing gravity initialisation. */
        bool updateImu(int64_t timestamp_us,
                       const std::array<float, 3> &gyro_dps,
                       const std::array<float, 3> &accel_mps2);

        /* mag_ut is the calibrated field in sensor axes, in microtesla.
         * Returns true only if the sample was accepted by the filter. */
        bool updateMagnetometer(int64_t timestamp_us,
                                const std::array<float, 3> &mag_ut);

        Estimate estimate() const;

    private:
        class Impl;
        std::unique_ptr<Impl> impl_;
};
}  // namespace Ekf
}  // namespace Attitude
