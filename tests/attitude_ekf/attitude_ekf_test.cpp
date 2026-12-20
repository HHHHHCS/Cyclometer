#include <array>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>
#include <string>

#include "attitude/ekf/attitude_ekf.h"

namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kGravity = 9.80665;

int g_failures = 0;

void expect(const bool condition, const std::string &message)
{
    if (!condition)
    {
        ++g_failures;
        std::cerr << "FAIL: " << message << '\n';
    }
}

void expectNear(const double actual,
                const double expected,
                const double tolerance,
                const std::string &message)
{
    if (!std::isfinite(actual) || std::fabs(actual - expected) > tolerance)
    {
        ++g_failures;
        std::cerr << "FAIL: " << message << " (actual=" << actual
                  << ", expected=" << expected << ", tolerance=" << tolerance << ")\n";
    }
}

double angleDifference(const double a, const double b)
{
    double diff = std::fmod(a - b + 540.0, 360.0) - 180.0;
    return diff;
}

using Vec3 = std::array<float, 3>;
using Mat3 = std::array<std::array<double, 3>, 3>;

Vec3 accelAtRest(const double roll_deg, const double pitch_deg)
{
    const double r = roll_deg * kPi / 180.0;
    const double p = pitch_deg * kPi / 180.0;
    return {
        static_cast<float>(-std::sin(p) * kGravity),
        static_cast<float>(std::sin(r) * std::cos(p) * kGravity),
        static_cast<float>(std::cos(r) * std::cos(p) * kGravity)};
}

Mat3 multiply(const Mat3 &a, const Mat3 &b)
{
    Mat3 result{};
    for (int row = 0; row < 3; ++row)
    {
        for (int col = 0; col < 3; ++col)
        {
            for (int k = 0; k < 3; ++k)
            {
                result[row][col] += a[row][k] * b[k][col];
            }
        }
    }
    return result;
}

Mat3 transpose(const Mat3 &a)
{
    Mat3 result{};
    for (int row = 0; row < 3; ++row)
    {
        for (int col = 0; col < 3; ++col)
        {
            result[row][col] = a[col][row];
        }
    }
    return result;
}

Mat3 rotationZ(const double angle_rad)
{
    const double c = std::cos(angle_rad);
    const double s = std::sin(angle_rad);
    return {{{c, -s, 0.0}, {s, c, 0.0}, {0.0, 0.0, 1.0}}};
}

Mat3 rotationY(const double angle_rad)
{
    const double c = std::cos(angle_rad);
    const double s = std::sin(angle_rad);
    return {{{c, 0.0, s}, {0.0, 1.0, 0.0}, {-s, 0.0, c}}};
}

Mat3 rotationX(const double angle_rad)
{
    const double c = std::cos(angle_rad);
    const double s = std::sin(angle_rad);
    return {{{1.0, 0.0, 0.0}, {0.0, c, -s}, {0.0, s, c}}};
}

Vec3 multiply(const Mat3 &m, const Vec3 &v)
{
    Vec3 result{};
    for (int row = 0; row < 3; ++row)
    {
        result[static_cast<size_t>(row)] = static_cast<float>(
            m[row][0] * v[0] + m[row][1] * v[1] + m[row][2] * v[2]);
    }
    return result;
}

/* Expected body-frame field for a device at clockwise-from-north heading. */
Vec3 magneticField(const double heading_deg,
                   const double roll_deg = 0.0,
                   const double pitch_deg = 0.0,
                   const double inclination_down_deg = 55.0,
                   const double strength_ut = 50.0)
{
    const double inclination = inclination_down_deg * kPi / 180.0;
    const Vec3 world = {
        static_cast<float>(std::cos(inclination) * strength_ut),
        0.0f,
        static_cast<float>(-std::sin(inclination) * strength_ut)};
    /* yaw_ccw = -heading, because heading is clockwise from north in NWU. */
    const Mat3 body_to_world = multiply(
        rotationZ(-heading_deg * kPi / 180.0),
        multiply(rotationY(pitch_deg * kPi / 180.0),
                 rotationX(roll_deg * kPi / 180.0)));
    return multiply(transpose(body_to_world), world);
}

struct Motion
{
    int64_t imu_timestamp_us = 1000;
    int64_t mag_timestamp_us = 1000;

    void imu(Attitude::Ekf::AttitudeEkf &filter,
             const Vec3 &gyro_dps,
             const Vec3 &accel_mps2)
    {
        imu_timestamp_us += 10000;
        expect(filter.updateImu(imu_timestamp_us, gyro_dps, accel_mps2),
               "IMU sample should be accepted for propagation");
    }

    bool mag(Attitude::Ekf::AttitudeEkf &filter, const Vec3 &field_ut)
    {
        mag_timestamp_us += 17321;
        return filter.updateMagnetometer(mag_timestamp_us, field_ut);
    }
};

void initializeLevel(Attitude::Ekf::AttitudeEkf &filter,
                     Motion &motion,
                     const int samples = 20)
{
    for (int i = 0; i < samples; ++i)
    {
        motion.imu(filter, {0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, static_cast<float>(kGravity)});
    }
}

void testStaticInitializationAndTilt()
{
    const Vec3 level = {0.0f, 0.0f, static_cast<float>(kGravity)};
    Attitude::Ekf::AttitudeEkf filter;
    expect(!filter.estimate().valid, "a fresh filter must not report a valid estimate");

    Motion motion;
    for (int i = 0; i < 200; ++i)
    {
        motion.imu(filter, {0.0f, 0.0f, 0.0f}, level);
    }
    const Attitude::Ekf::Estimate level_estimate = filter.estimate();
    expect(level_estimate.valid, "level IMU samples must initialise the filter");
    expect(!level_estimate.heading_referenced, "IMU alone has no magnetic-north reference");
    expectNear(level_estimate.roll_deg, 0.0, 0.05, "level roll");
    expectNear(level_estimate.pitch_deg, 0.0, 0.05, "level pitch");
    expectNear(level_estimate.yaw_deg, 0.0, 0.05, "initial yaw is zero before MAG alignment");
    expectNear(level_estimate.heading_deg, 0.0, 0.05, "initial heading follows yaw");
    expect(level_estimate.accel_updates >= 200, "static samples should update gravity");
    expect(level_estimate.accel_rejections == 0, "static samples must not be rejected");
    expect(level_estimate.mag_updates == 0, "no MAG sample has been supplied");
    expect(std::isfinite(level_estimate.attitude_std_deg[0]), "roll std must be finite");
    expect(level_estimate.attitude_std_deg[2] > 0.0f, "yaw std must remain positive");

    const double roll_deg = 25.0;
    const double pitch_deg = -15.0;
    Attitude::Ekf::AttitudeEkf tilted;
    Motion tilted_motion;
    for (int i = 0; i < 200; ++i)
    {
        tilted_motion.imu(tilted, {0.0f, 0.0f, 0.0f}, accelAtRest(roll_deg, pitch_deg));
    }
    const Attitude::Ekf::Estimate tilted_estimate = tilted.estimate();
    expect(tilted_estimate.valid, "tilted filter must be valid");
    expectNear(tilted_estimate.roll_deg, roll_deg, 0.25, "roll after static tilt update");
    expectNear(tilted_estimate.pitch_deg, pitch_deg, 0.25, "pitch after static tilt update");
    std::cout << "PASS: static initialisation and tilt\n";
}

void testGyroYawIntegration()
{
    Attitude::Ekf::AttitudeEkf filter;
    Motion motion;
    initializeLevel(filter, motion);
    const Vec3 level = {0.0f, 0.0f, static_cast<float>(kGravity)};
    for (int i = 0; i < 100; ++i)
    {
        motion.imu(filter, {0.0f, 0.0f, 20.0f}, level);
    }
    const Attitude::Ekf::Estimate estimate = filter.estimate();
    expectNear(estimate.yaw_deg, 20.0, 0.2, "positive gyro-z integrates counter-clockwise yaw");
    expectNear(estimate.heading_deg, 340.0, 0.2, "heading is clockwise and wraps at north");
    expectNear(estimate.roll_deg, 0.0, 0.1, "yaw-only rotation keeps roll at zero");
    expectNear(estimate.pitch_deg, 0.0, 0.1, "yaw-only rotation keeps pitch at zero");
    expect(estimate.accel_updates > 100, "accelerometer remains active during yaw rotation");
    expect(estimate.accel_rejections == 0, "pure yaw is not a gravity disturbance");
    std::cout << "PASS: gyro yaw integration\n";
}

void testAccelerometerGatingAndInvalidInput()
{
    Attitude::Ekf::AttitudeEkf filter;
    Motion motion;
    initializeLevel(filter, motion, 50);
    const Attitude::Ekf::Estimate before = filter.estimate();
    const uint32_t rejections_before = before.accel_rejections;

    motion.imu(filter, {0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 30.0f});
    const Attitude::Ekf::Estimate rejected = filter.estimate();
    expect(rejected.valid, "filter remains valid when only one accel sample is rejected");
    expect(!rejected.last_accel_accepted, "off-norm acceleration must be gated");
    expect(rejected.accel_rejections == rejections_before + 1,
           "gated acceleration increments the rejection counter");
    expectNear(rejected.roll_deg, before.roll_deg, 0.01, "rejected accel does not tilt roll");
    expectNear(rejected.pitch_deg, before.pitch_deg, 0.01, "rejected accel does not tilt pitch");

    const int64_t timestamp = motion.imu_timestamp_us;
    expect(!filter.updateImu(timestamp, {0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, static_cast<float>(kGravity)}),
           "duplicate IMU timestamp must be rejected");
    const float nan_value = std::numeric_limits<float>::quiet_NaN();
    expect(!filter.updateImu(timestamp + 5000, {nan_value, 0.0f, 0.0f}, {0.0f, 0.0f, static_cast<float>(kGravity)}),
           "NaN gyro input must be rejected");
    expect(!filter.updateImu(timestamp + 10000, {0.0f, 0.0f, 0.0f}, {0.0f, nan_value, static_cast<float>(kGravity)}),
           "NaN accel input must be rejected");
    std::cout << "PASS: accelerometer gating and invalid input\n";
}

void testMagAlignmentAndGyroTracking()
{
    Attitude::Ekf::AttitudeEkf filter;
    Motion motion;
    initializeLevel(filter, motion);
    const Vec3 level = {0.0f, 0.0f, static_cast<float>(kGravity)};
    const uint32_t mag_rejects_before = filter.estimate().mag_rejections;

    expect(motion.mag(filter, magneticField(90.0)), "first valid MAG sample must align yaw");
    const Attitude::Ekf::Estimate aligned = filter.estimate();
    expect(aligned.heading_referenced, "MAG alignment must set heading_referenced");
    expectNear(aligned.heading_deg, 90.0, 0.1, "level MAG heading 90 deg");
    expectNear(aligned.yaw_deg, 270.0, 0.1, "yaw is counter-clockwise: 90 deg heading is 270");
    expect(aligned.mag_updates == 1, "alignment counts as a MAG update");
    expect(aligned.mag_rejections == mag_rejects_before, "clean field must not be rejected");
    expect(aligned.last_mag_accepted, "last MAG sample accepted");

    for (int i = 0; i < 100; ++i)
    {
        motion.imu(filter, {0.0f, 0.0f, -10.0f}, level);
    }
    const Attitude::Ekf::Estimate turned = filter.estimate();
    expectNear(turned.heading_deg, 100.0, 0.2, "clockwise gyro rotation adds heading");
    expectNear(turned.yaw_deg, 260.0, 0.2, "clockwise gyro rotation decreases yaw");

    for (int i = 0; i < 200; ++i)
    {
        motion.imu(filter, {0.0f, 0.0f, 0.0f}, level);
        if ((i % 2) == 0 && !motion.mag(filter, magneticField(100.0)))
        {
            expect(false, "consistent MAG sample should be accepted");
        }
    }
    const Attitude::Ekf::Estimate steady = filter.estimate();
    expectNear(steady.heading_deg, 100.0, 1.0, "MAG holds magnetic heading steady");
    expect(steady.mag_updates > 50, "consistent MAG samples should update the filter");
    std::cout << "PASS: MAG alignment and gyro heading tracking\n";
}

void testMagCorrectsYawDriftAndEstimatesBias()
{
    Attitude::Ekf::AttitudeEkf filter;
    Motion motion;
    initializeLevel(filter, motion);
    const Vec3 level = {0.0f, 0.0f, static_cast<float>(kGravity)};
    expect(motion.mag(filter, magneticField(90.0)), "alignment at 90 deg heading");

    /* A stationary board with a +5 dps z bias drifts before MAG resumes. */
    for (int i = 0; i < 150; ++i)
    {
        motion.imu(filter, {0.0f, 0.0f, 5.0f}, level);
    }
    const Attitude::Ekf::Estimate drifted = filter.estimate();
    expectNear(drifted.heading_deg, 82.5, 0.5, "uncorrected bias produces expected yaw drift");
    expect(std::fabs(drifted.gyro_bias_rad_s[2]) < 0.01,
           "no MAG/accel-only period cannot identify z gyro bias quickly");

    for (int i = 0; i < 1000; ++i)
    {
        motion.imu(filter, {0.0f, 0.0f, 5.0f}, level);
        if ((i % 2) == 0 && !motion.mag(filter, magneticField(90.0)))
        {
            expect(false, "recovery MAG sample should be accepted");
        }
    }
    const Attitude::Ekf::Estimate corrected = filter.estimate();
    const double heading_error = std::fabs(angleDifference(corrected.heading_deg, 90.0));
    expect(heading_error < 1.5, "MAG must pull drifted heading back to magnetic north");
    expectNear(corrected.gyro_bias_rad_s[2] * 180.0 / kPi,
               5.0,
               0.8,
               "z gyro bias is observed through MAG heading aiding");
    std::cout << "PASS: MAG yaw correction and gyro bias estimation\n";
}

void testMagDisturbanceGating()
{
    Attitude::Ekf::AttitudeEkf filter;
    Motion motion;
    initializeLevel(filter, motion);
    const Vec3 level = {0.0f, 0.0f, static_cast<float>(kGravity)};

    for (int i = 0; i < 20; ++i)
    {
        motion.imu(filter, {0.0f, 0.0f, 0.0f}, level);
        motion.mag(filter, magneticField(90.0));
    }
    const Attitude::Ekf::Estimate before = filter.estimate();
    expect(before.heading_referenced, "filter must be referenced before disturbance test");
    expectNear(before.heading_deg, 90.0, 0.5, "clean field before disturbance");

    const uint32_t rejects_before = before.mag_rejections;
    const bool accepted_bad = motion.mag(filter, magneticField(190.0));
    const Attitude::Ekf::Estimate after_bad = filter.estimate();
    expect(!accepted_bad, "a 100 deg magnetic disturbance must be innovation-gated");
    expect(after_bad.mag_rejections == rejects_before + 1, "rejected MAG increments counter");
    expect(!after_bad.last_mag_accepted, "last MAG accepted flag reflects rejection");
    expectNear(after_bad.heading_deg, before.heading_deg, 0.05,
               "rejected disturbance must not change heading");

    const Vec3 weak = {1.0f, 0.0f, 0.0f};
    expect(!motion.mag(filter, weak), "implausibly weak field must be rejected");
    expect(!filter.updateMagnetometer(motion.mag_timestamp_us, {0.0f, 0.0f, 0.0f}),
           "zero field must be rejected");
    std::cout << "PASS: magnetometer disturbance gating\n";
}

void testMagCalibrationAndMountingTransform()
{
    Attitude::Ekf::Config config;
    /* MAG sensor axes are rotated +90 deg about z relative to the IMU. */
    const Mat3 body_from_sensor = rotationZ(90.0 * kPi / 180.0);
    for (int row = 0; row < 3; ++row)
    {
        for (int col = 0; col < 3; ++col)
        {
            config.mag_body_from_sensor[static_cast<size_t>(row * 3 + col)] =
                body_from_sensor[row][col];
        }
    }
    config.mag_hard_iron_ut = {18.0, -9.0, 4.0};

    Attitude::Ekf::AttitudeEkf filter(config);
    Motion motion;
    initializeLevel(filter, motion);
    const Vec3 true_body = magneticField(90.0);
    const Vec3 sensor_field = multiply(transpose(body_from_sensor), true_body);
    Vec3 raw = {
        static_cast<float>(sensor_field[0] + config.mag_hard_iron_ut[0]),
        static_cast<float>(sensor_field[1] + config.mag_hard_iron_ut[1]),
        static_cast<float>(sensor_field[2] + config.mag_hard_iron_ut[2])};
    expect(motion.mag(filter, raw), "calibrated/rotated MAG sample accepted");
    const Attitude::Ekf::Estimate estimate = filter.estimate();
    expectNear(estimate.heading_deg, 90.0, 0.1, "mounting rotation and hard-iron offset are removed");
    std::cout << "PASS: magnetometer calibration and mounting transform\n";
}

void testResetAndMagBeforeImu()
{
    Attitude::Ekf::AttitudeEkf filter;
    expect(!filter.updateMagnetometer(123456, magneticField(30.0)),
           "MAG cannot initialise an attitude before first IMU sample");
    Motion motion;
    initializeLevel(filter, motion);
    expect(motion.mag(filter, magneticField(30.0)), "MAG alignment after init");
    expect(filter.estimate().heading_referenced, "filter referenced after MAG");
    filter.reset();
    const Attitude::Ekf::Estimate reset = filter.estimate();
    expect(!reset.valid, "reset clears validity");
    expect(!reset.heading_referenced, "reset clears magnetic reference");
    expect(reset.mag_updates == 0, "reset clears MAG diagnostics");
    std::cout << "PASS: reset and ordering guards\n";
}
}  // namespace

int main()
{
    testStaticInitializationAndTilt();
    testGyroYawIntegration();
    testAccelerometerGatingAndInvalidInput();
    testMagAlignmentAndGyroTracking();
    testMagCorrectsYawDriftAndEstimatesBias();
    testMagDisturbanceGating();
    testMagCalibrationAndMountingTransform();
    testResetAndMagBeforeImu();

    if (g_failures != 0)
    {
        std::cerr << g_failures << " EKF test assertion(s) failed\n";
        return 1;
    }
    std::cout << "All attitude EKF tests passed\n";
    return 0;
}
