// Functions for devices that aren't simulated yet. They link, check the port like the kernel does, warn once per kind
// of device, and return a fixed value: success for commands, zero for readings.
#include "pros/apix.h"

#include "kernel/scheduler.hpp"
#include "registry.hpp"
#include "sim/simulation.hpp"

#include <cerrno>
#include <string>

using namespace pros;
using namespace pros::c;

namespace {
void warn(const char *device) {
    fire_sim::Simulation::get().warnOnce(std::string("the ") + device +
                                         " isn't simulated yet, so its functions return fixed values");
}

template <class Result> Result fixed(const char *device, Result value) {
    fire_sim::Scheduler::get().enter();
    warn(device);

    return value;
}

template <class Result>
Result onPort(std::uint8_t port, v5_device_e_t type, const char *device, Result value, Result error) {
    if (!fire_sim::claim(port, type)) {
        return error;
    }

    warn(device);

    return value;
}

// Same packing as merge_adi_ports
std::int32_t adiHandle(std::uint8_t smart_port, std::uint8_t adi_port) {
    return (adi_port << 16) | smart_port;
}
} // namespace

namespace pros::c {
extern "C" {

//============================= Three-wire port =============================//
adi_port_config_e_t adi_port_get_config(uint8_t) {
    return fixed<adi_port_config_e_t>("three-wire port", adi_port_config_e_t{});
}
int32_t adi_port_get_value(uint8_t) {
    return fixed<int32_t>("three-wire port", 0);
}
int32_t adi_port_set_config(uint8_t, adi_port_config_e_t) {
    return fixed<int32_t>("three-wire port", PROS_SUCCESS);
}
int32_t adi_port_set_value(uint8_t, int32_t) {
    return fixed<int32_t>("three-wire port", PROS_SUCCESS);
}
int32_t adi_analog_calibrate(uint8_t) {
    return fixed<int32_t>("three-wire port", PROS_SUCCESS);
}
int32_t adi_analog_read(uint8_t) {
    return fixed<int32_t>("three-wire port", 0);
}
int32_t adi_analog_read_calibrated(uint8_t) {
    return fixed<int32_t>("three-wire port", 0);
}
int32_t adi_analog_read_calibrated_HR(uint8_t) {
    return fixed<int32_t>("three-wire port", 0);
}
int32_t adi_digital_read(uint8_t) {
    return fixed<int32_t>("three-wire port", 0);
}
int32_t adi_digital_get_new_press(uint8_t) {
    return fixed<int32_t>("three-wire port", 0);
}
int32_t adi_digital_write(uint8_t, bool) {
    return fixed<int32_t>("three-wire port", PROS_SUCCESS);
}
int32_t adi_pin_mode(uint8_t, uint8_t) {
    return fixed<int32_t>("three-wire port", PROS_SUCCESS);
}
int32_t adi_motor_set(uint8_t, int8_t) {
    return fixed<int32_t>("three-wire port", PROS_SUCCESS);
}
int32_t adi_motor_get(uint8_t) {
    return fixed<int32_t>("three-wire port", 0);
}
int32_t adi_motor_stop(uint8_t) {
    return fixed<int32_t>("three-wire port", PROS_SUCCESS);
}
int32_t adi_encoder_get(adi_encoder_t) {
    return fixed<int32_t>("three-wire port", 0);
}
adi_encoder_t adi_encoder_init(uint8_t port_top, uint8_t, bool) {
    return fixed<adi_encoder_t>("three-wire port", adiHandle(INTERNAL_ADI_PORT, port_top));
}
int32_t adi_encoder_reset(adi_encoder_t) {
    return fixed<int32_t>("three-wire port", PROS_SUCCESS);
}
int32_t adi_encoder_shutdown(adi_encoder_t) {
    return fixed<int32_t>("three-wire port", PROS_SUCCESS);
}
int32_t adi_ultrasonic_get(adi_ultrasonic_t) {
    return fixed<int32_t>("three-wire port", 0);
}
adi_ultrasonic_t adi_ultrasonic_init(uint8_t port_ping, uint8_t) {
    return fixed<adi_ultrasonic_t>("three-wire port", adiHandle(INTERNAL_ADI_PORT, port_ping));
}
int32_t adi_ultrasonic_shutdown(adi_ultrasonic_t) {
    return fixed<int32_t>("three-wire port", PROS_SUCCESS);
}
double adi_gyro_get(adi_gyro_t) {
    return fixed<double>("three-wire port", 0.0);
}
adi_gyro_t adi_gyro_init(uint8_t port, double) {
    return fixed<adi_gyro_t>("three-wire port", adiHandle(INTERNAL_ADI_PORT, port));
}
int32_t adi_gyro_reset(adi_gyro_t) {
    return fixed<int32_t>("three-wire port", PROS_SUCCESS);
}
int32_t adi_gyro_shutdown(adi_gyro_t) {
    return fixed<int32_t>("three-wire port", PROS_SUCCESS);
}
adi_potentiometer_t adi_potentiometer_init(uint8_t port) {
    return fixed<adi_potentiometer_t>("three-wire port", adiHandle(INTERNAL_ADI_PORT, port));
}
adi_potentiometer_t adi_potentiometer_type_init(uint8_t port, adi_potentiometer_type_e_t) {
    return fixed<adi_potentiometer_t>("three-wire port", adiHandle(INTERNAL_ADI_PORT, port));
}
double adi_potentiometer_get_angle(adi_potentiometer_t) {
    return fixed<double>("three-wire port", 0.0);
}
adi_led_t adi_led_init(uint8_t port) {
    return fixed<adi_led_t>("three-wire port", adiHandle(INTERNAL_ADI_PORT, port));
}
int32_t adi_led_clear_all(adi_led_t, uint32_t *, uint32_t) {
    return fixed<int32_t>("three-wire port", PROS_SUCCESS);
}
int32_t adi_led_set(adi_led_t, uint32_t *, uint32_t) {
    return fixed<int32_t>("three-wire port", PROS_SUCCESS);
}
int32_t adi_led_set_all(adi_led_t, uint32_t *, uint32_t, uint32_t) {
    return fixed<int32_t>("three-wire port", PROS_SUCCESS);
}
int32_t adi_led_set_pixel(adi_led_t, uint32_t *, uint32_t, uint32_t, uint32_t) {
    return fixed<int32_t>("three-wire port", PROS_SUCCESS);
}
int32_t adi_led_clear_pixel(adi_led_t, uint32_t *, uint32_t, uint32_t) {
    return fixed<int32_t>("three-wire port", PROS_SUCCESS);
}

//============================= AI Vision sensor ============================//
int32_t aivision_reset(uint8_t port) {
    return onPort<int32_t>(port, E_DEVICE_AIVISION, "AI Vision sensor", PROS_SUCCESS, PROS_ERR);
}
int32_t aivision_get_enabled_detection_types(uint8_t port) {
    return onPort<int32_t>(port, E_DEVICE_AIVISION, "AI Vision sensor", PROS_SUCCESS, PROS_ERR);
}
int32_t aivision_set_enabled_detection_types(uint8_t port, uint8_t, uint8_t) {
    return onPort<int32_t>(port, E_DEVICE_AIVISION, "AI Vision sensor", PROS_SUCCESS, PROS_ERR);
}
int32_t aivision_enable_detection_types(uint8_t port, uint8_t) {
    return onPort<int32_t>(port, E_DEVICE_AIVISION, "AI Vision sensor", PROS_SUCCESS, PROS_ERR);
}
int32_t aivision_disable_detection_types(uint8_t port, uint8_t) {
    return onPort<int32_t>(port, E_DEVICE_AIVISION, "AI Vision sensor", PROS_SUCCESS, PROS_ERR);
}
int32_t aivision_set_tag_family_override(uint8_t port, aivision_tag_family_e_t) {
    return onPort<int32_t>(port, E_DEVICE_AIVISION, "AI Vision sensor", PROS_SUCCESS, PROS_ERR);
}
int32_t aivision_set_tag_family(uint8_t port, aivision_tag_family_e_t) {
    return onPort<int32_t>(port, E_DEVICE_AIVISION, "AI Vision sensor", PROS_SUCCESS, PROS_ERR);
}
int32_t aivision_set_color(uint8_t port, const aivision_color_s_t *) {
    return onPort<int32_t>(port, E_DEVICE_AIVISION, "AI Vision sensor", PROS_SUCCESS, PROS_ERR);
}
aivision_color_s_t aivision_get_color(uint8_t port, uint32_t) {
    return onPort<aivision_color_s_t>(port, E_DEVICE_AIVISION, "AI Vision sensor", aivision_color_s_t{},
                                      aivision_color_s_t{});
}
int32_t aivision_get_class_name(uint8_t port, int32_t, uint8_t *) {
    return onPort<int32_t>(port, E_DEVICE_AIVISION, "AI Vision sensor", 0, PROS_ERR);
}
int32_t aivision_set_usb_bounding_box_overlay(uint8_t port, bool) {
    return onPort<int32_t>(port, E_DEVICE_AIVISION, "AI Vision sensor", PROS_SUCCESS, PROS_ERR);
}
int32_t aivision_start_awb(uint8_t port) {
    return onPort<int32_t>(port, E_DEVICE_AIVISION, "AI Vision sensor", PROS_SUCCESS, PROS_ERR);
}
aivision_code_s_t aivision_get_code(uint8_t port, uint32_t) {
    return onPort<aivision_code_s_t>(port, E_DEVICE_AIVISION, "AI Vision sensor", aivision_code_s_t{},
                                     aivision_code_s_t{});
}
int32_t aivision_set_code(uint8_t port, const aivision_code_s_t *) {
    return onPort<int32_t>(port, E_DEVICE_AIVISION, "AI Vision sensor", PROS_SUCCESS, PROS_ERR);
}
int32_t aivision_get_object_count(uint8_t port) {
    return onPort<int32_t>(port, E_DEVICE_AIVISION, "AI Vision sensor", 0, PROS_ERR);
}
aivision_object_s_t aivision_get_object(uint8_t port, uint32_t) {
    return onPort<aivision_object_s_t>(port, E_DEVICE_AIVISION, "AI Vision sensor", aivision_object_s_t{},
                                       aivision_object_s_t{});
}
double aivision_get_temperature(uint8_t port) {
    return onPort<double>(port, E_DEVICE_AIVISION, "AI Vision sensor", 0.0, PROS_ERR_F);
}

//============================= Distance sensor =============================//
int32_t distance_get(uint8_t port) {
    return onPort<int32_t>(port, E_DEVICE_DISTANCE, "distance sensor", 0, PROS_ERR);
}
int32_t distance_get_confidence(uint8_t port) {
    return onPort<int32_t>(port, E_DEVICE_DISTANCE, "distance sensor", 0, PROS_ERR);
}
int32_t distance_get_object_size(uint8_t port) {
    return onPort<int32_t>(port, E_DEVICE_DISTANCE, "distance sensor", 0, PROS_ERR);
}
double distance_get_object_velocity(uint8_t port) {
    return onPort<double>(port, E_DEVICE_DISTANCE, "distance sensor", 0.0, PROS_ERR_F);
}

//============================= Three-wire port =============================//
adi_port_config_e_t ext_adi_port_get_config(uint8_t, uint8_t) {
    return fixed<adi_port_config_e_t>("three-wire port", adi_port_config_e_t{});
}
int32_t ext_adi_port_get_value(uint8_t, uint8_t) {
    return fixed<int32_t>("three-wire port", 0);
}
int32_t ext_adi_port_set_config(uint8_t, uint8_t, adi_port_config_e_t) {
    return fixed<int32_t>("three-wire port", PROS_SUCCESS);
}
int32_t ext_adi_port_set_value(uint8_t, uint8_t, int32_t) {
    return fixed<int32_t>("three-wire port", PROS_SUCCESS);
}
int32_t ext_adi_analog_calibrate(uint8_t, uint8_t) {
    return fixed<int32_t>("three-wire port", PROS_SUCCESS);
}
int32_t ext_adi_analog_read(uint8_t, uint8_t) {
    return fixed<int32_t>("three-wire port", 0);
}
int32_t ext_adi_analog_read_calibrated(uint8_t, uint8_t) {
    return fixed<int32_t>("three-wire port", 0);
}
int32_t ext_adi_analog_read_calibrated_HR(uint8_t, uint8_t) {
    return fixed<int32_t>("three-wire port", 0);
}
int32_t ext_adi_digital_read(uint8_t, uint8_t) {
    return fixed<int32_t>("three-wire port", 0);
}
int32_t ext_adi_digital_get_new_press(uint8_t, uint8_t) {
    return fixed<int32_t>("three-wire port", 0);
}
int32_t ext_adi_digital_write(uint8_t, uint8_t, bool) {
    return fixed<int32_t>("three-wire port", PROS_SUCCESS);
}
int32_t ext_adi_pin_mode(uint8_t, uint8_t, uint8_t) {
    return fixed<int32_t>("three-wire port", PROS_SUCCESS);
}
int32_t ext_adi_motor_set(uint8_t, uint8_t, int8_t) {
    return fixed<int32_t>("three-wire port", PROS_SUCCESS);
}
int32_t ext_adi_motor_get(uint8_t, uint8_t) {
    return fixed<int32_t>("three-wire port", 0);
}
int32_t ext_adi_motor_stop(uint8_t, uint8_t) {
    return fixed<int32_t>("three-wire port", PROS_SUCCESS);
}
int32_t ext_adi_encoder_get(ext_adi_encoder_t) {
    return fixed<int32_t>("three-wire port", 0);
}
ext_adi_encoder_t ext_adi_encoder_init(uint8_t smart_port, uint8_t adi_port_top, uint8_t, bool) {
    return fixed<ext_adi_encoder_t>("three-wire port", adiHandle(smart_port, adi_port_top));
}
int32_t ext_adi_encoder_reset(ext_adi_encoder_t) {
    return fixed<int32_t>("three-wire port", PROS_SUCCESS);
}
int32_t ext_adi_encoder_shutdown(ext_adi_encoder_t) {
    return fixed<int32_t>("three-wire port", PROS_SUCCESS);
}
int32_t ext_adi_ultrasonic_get(ext_adi_ultrasonic_t) {
    return fixed<int32_t>("three-wire port", 0);
}
ext_adi_ultrasonic_t ext_adi_ultrasonic_init(uint8_t smart_port, uint8_t adi_port_ping, uint8_t) {
    return fixed<ext_adi_ultrasonic_t>("three-wire port", adiHandle(smart_port, adi_port_ping));
}
int32_t ext_adi_ultrasonic_shutdown(ext_adi_ultrasonic_t) {
    return fixed<int32_t>("three-wire port", PROS_SUCCESS);
}
double ext_adi_gyro_get(ext_adi_gyro_t) {
    return fixed<double>("three-wire port", 0.0);
}
ext_adi_gyro_t ext_adi_gyro_init(uint8_t smart_port, uint8_t adi_port, double) {
    return fixed<ext_adi_gyro_t>("three-wire port", adiHandle(smart_port, adi_port));
}
int32_t ext_adi_gyro_reset(ext_adi_gyro_t) {
    return fixed<int32_t>("three-wire port", PROS_SUCCESS);
}
int32_t ext_adi_gyro_shutdown(ext_adi_gyro_t) {
    return fixed<int32_t>("three-wire port", PROS_SUCCESS);
}
ext_adi_potentiometer_t ext_adi_potentiometer_init(uint8_t smart_port, uint8_t adi_port, adi_potentiometer_type_e_t) {
    return fixed<ext_adi_potentiometer_t>("three-wire port", adiHandle(smart_port, adi_port));
}
double ext_adi_potentiometer_get_angle(ext_adi_potentiometer_t) {
    return fixed<double>("three-wire port", 0.0);
}
ext_adi_led_t ext_adi_led_init(uint8_t smart_port, uint8_t adi_port) {
    return fixed<ext_adi_led_t>("three-wire port", adiHandle(smart_port, adi_port));
}
int32_t ext_adi_led_clear_all(ext_adi_led_t, uint32_t *, uint32_t) {
    return fixed<int32_t>("three-wire port", PROS_SUCCESS);
}
int32_t ext_adi_led_set(ext_adi_led_t, uint32_t *, uint32_t) {
    return fixed<int32_t>("three-wire port", PROS_SUCCESS);
}
int32_t ext_adi_led_set_all(ext_adi_led_t, uint32_t *, uint32_t, uint32_t) {
    return fixed<int32_t>("three-wire port", PROS_SUCCESS);
}
int32_t ext_adi_led_set_pixel(ext_adi_led_t, uint32_t *, uint32_t, uint32_t, uint32_t) {
    return fixed<int32_t>("three-wire port", PROS_SUCCESS);
}
int32_t ext_adi_led_clear_pixel(ext_adi_led_t, uint32_t *, uint32_t, uint32_t) {
    return fixed<int32_t>("three-wire port", PROS_SUCCESS);
}

//================================ GPS sensor ===============================//
int32_t gps_initialize_full(uint8_t port, double, double, double, double, double) {
    return onPort<int32_t>(port, E_DEVICE_GPS, "GPS sensor", PROS_SUCCESS, PROS_ERR);
}
int32_t gps_set_offset(uint8_t port, double, double) {
    return onPort<int32_t>(port, E_DEVICE_GPS, "GPS sensor", PROS_SUCCESS, PROS_ERR);
}
gps_position_s_t gps_get_offset(uint8_t port) {
    return onPort<gps_position_s_t>(port, E_DEVICE_GPS, "GPS sensor", gps_position_s_t{}, gps_position_s_t{});
}
int32_t gps_set_position(uint8_t port, double, double, double) {
    return onPort<int32_t>(port, E_DEVICE_GPS, "GPS sensor", PROS_SUCCESS, PROS_ERR);
}
int32_t gps_set_data_rate(uint8_t port, uint32_t) {
    return onPort<int32_t>(port, E_DEVICE_GPS, "GPS sensor", PROS_SUCCESS, PROS_ERR);
}
double gps_get_error(uint8_t port) {
    return onPort<double>(port, E_DEVICE_GPS, "GPS sensor", 0.0, PROS_ERR_F);
}
gps_status_s_t gps_get_position_and_orientation(uint8_t port) {
    return onPort<gps_status_s_t>(port, E_DEVICE_GPS, "GPS sensor", gps_status_s_t{}, gps_status_s_t{});
}
gps_position_s_t gps_get_position(uint8_t port) {
    return onPort<gps_position_s_t>(port, E_DEVICE_GPS, "GPS sensor", gps_position_s_t{}, gps_position_s_t{});
}
double gps_get_position_x(uint8_t port) {
    return onPort<double>(port, E_DEVICE_GPS, "GPS sensor", 0.0, PROS_ERR_F);
}
double gps_get_position_y(uint8_t port) {
    return onPort<double>(port, E_DEVICE_GPS, "GPS sensor", 0.0, PROS_ERR_F);
}
gps_orientation_s_t gps_get_orientation(uint8_t port) {
    return onPort<gps_orientation_s_t>(port, E_DEVICE_GPS, "GPS sensor", gps_orientation_s_t{}, gps_orientation_s_t{});
}
double gps_get_pitch(uint8_t port) {
    return onPort<double>(port, E_DEVICE_GPS, "GPS sensor", 0.0, PROS_ERR_F);
}
double gps_get_roll(uint8_t port) {
    return onPort<double>(port, E_DEVICE_GPS, "GPS sensor", 0.0, PROS_ERR_F);
}
double gps_get_yaw(uint8_t port) {
    return onPort<double>(port, E_DEVICE_GPS, "GPS sensor", 0.0, PROS_ERR_F);
}
double gps_get_heading(uint8_t port) {
    return onPort<double>(port, E_DEVICE_GPS, "GPS sensor", 0.0, PROS_ERR_F);
}
double gps_get_heading_raw(uint8_t port) {
    return onPort<double>(port, E_DEVICE_GPS, "GPS sensor", 0.0, PROS_ERR_F);
}
gps_gyro_s_t gps_get_gyro_rate(uint8_t port) {
    return onPort<gps_gyro_s_t>(port, E_DEVICE_GPS, "GPS sensor", gps_gyro_s_t{}, gps_gyro_s_t{});
}
double gps_get_gyro_rate_x(uint8_t port) {
    return onPort<double>(port, E_DEVICE_GPS, "GPS sensor", 0.0, PROS_ERR_F);
}
double gps_get_gyro_rate_y(uint8_t port) {
    return onPort<double>(port, E_DEVICE_GPS, "GPS sensor", 0.0, PROS_ERR_F);
}
double gps_get_gyro_rate_z(uint8_t port) {
    return onPort<double>(port, E_DEVICE_GPS, "GPS sensor", 0.0, PROS_ERR_F);
}
gps_accel_s_t gps_get_accel(uint8_t port) {
    return onPort<gps_accel_s_t>(port, E_DEVICE_GPS, "GPS sensor", gps_accel_s_t{}, gps_accel_s_t{});
}
double gps_get_accel_x(uint8_t port) {
    return onPort<double>(port, E_DEVICE_GPS, "GPS sensor", 0.0, PROS_ERR_F);
}
double gps_get_accel_y(uint8_t port) {
    return onPort<double>(port, E_DEVICE_GPS, "GPS sensor", 0.0, PROS_ERR_F);
}
double gps_get_accel_z(uint8_t port) {
    return onPort<double>(port, E_DEVICE_GPS, "GPS sensor", 0.0, PROS_ERR_F);
}

//============================= Inertial sensor =============================//
int32_t imu_reset(uint8_t port) {
    return onPort<int32_t>(port, E_DEVICE_IMU, "inertial sensor", PROS_SUCCESS, PROS_ERR);
}
int32_t imu_reset_blocking(uint8_t port) {
    return onPort<int32_t>(port, E_DEVICE_IMU, "inertial sensor", PROS_SUCCESS, PROS_ERR);
}
int32_t imu_set_data_rate(uint8_t port, uint32_t) {
    return onPort<int32_t>(port, E_DEVICE_IMU, "inertial sensor", PROS_SUCCESS, PROS_ERR);
}
double imu_get_rotation(uint8_t port) {
    return onPort<double>(port, E_DEVICE_IMU, "inertial sensor", 0.0, PROS_ERR_F);
}
double imu_get_heading(uint8_t port) {
    return onPort<double>(port, E_DEVICE_IMU, "inertial sensor", 0.0, PROS_ERR_F);
}
quaternion_s_t imu_get_quaternion(uint8_t port) {
    return onPort<quaternion_s_t>(port, E_DEVICE_IMU, "inertial sensor", quaternion_s_t{}, quaternion_s_t{});
}
euler_s_t imu_get_euler(uint8_t port) {
    return onPort<euler_s_t>(port, E_DEVICE_IMU, "inertial sensor", euler_s_t{}, euler_s_t{});
}
imu_gyro_s_t imu_get_gyro_rate(uint8_t port) {
    return onPort<imu_gyro_s_t>(port, E_DEVICE_IMU, "inertial sensor", imu_gyro_s_t{}, imu_gyro_s_t{});
}
imu_accel_s_t imu_get_accel(uint8_t port) {
    return onPort<imu_accel_s_t>(port, E_DEVICE_IMU, "inertial sensor", imu_accel_s_t{}, imu_accel_s_t{});
}
imu_status_e_t imu_get_status(uint8_t port) {
    return onPort<imu_status_e_t>(port, E_DEVICE_IMU, "inertial sensor", imu_status_e_t{}, imu_status_e_t{});
}
int32_t imu_set_euler(uint8_t port, euler_s_t) {
    return onPort<int32_t>(port, E_DEVICE_IMU, "inertial sensor", PROS_SUCCESS, PROS_ERR);
}
double imu_get_pitch(uint8_t port) {
    return onPort<double>(port, E_DEVICE_IMU, "inertial sensor", 0.0, PROS_ERR_F);
}
double imu_get_roll(uint8_t port) {
    return onPort<double>(port, E_DEVICE_IMU, "inertial sensor", 0.0, PROS_ERR_F);
}
double imu_get_yaw(uint8_t port) {
    return onPort<double>(port, E_DEVICE_IMU, "inertial sensor", 0.0, PROS_ERR_F);
}
int32_t imu_tare_heading(uint8_t port) {
    return onPort<int32_t>(port, E_DEVICE_IMU, "inertial sensor", PROS_SUCCESS, PROS_ERR);
}
int32_t imu_tare_rotation(uint8_t port) {
    return onPort<int32_t>(port, E_DEVICE_IMU, "inertial sensor", PROS_SUCCESS, PROS_ERR);
}
int32_t imu_tare_pitch(uint8_t port) {
    return onPort<int32_t>(port, E_DEVICE_IMU, "inertial sensor", PROS_SUCCESS, PROS_ERR);
}
int32_t imu_tare_roll(uint8_t port) {
    return onPort<int32_t>(port, E_DEVICE_IMU, "inertial sensor", PROS_SUCCESS, PROS_ERR);
}
int32_t imu_tare_yaw(uint8_t port) {
    return onPort<int32_t>(port, E_DEVICE_IMU, "inertial sensor", PROS_SUCCESS, PROS_ERR);
}
int32_t imu_tare_euler(uint8_t port) {
    return onPort<int32_t>(port, E_DEVICE_IMU, "inertial sensor", PROS_SUCCESS, PROS_ERR);
}
int32_t imu_tare(uint8_t port) {
    return onPort<int32_t>(port, E_DEVICE_IMU, "inertial sensor", PROS_SUCCESS, PROS_ERR);
}
int32_t imu_set_rotation(uint8_t port, double) {
    return onPort<int32_t>(port, E_DEVICE_IMU, "inertial sensor", PROS_SUCCESS, PROS_ERR);
}
int32_t imu_set_heading(uint8_t port, double) {
    return onPort<int32_t>(port, E_DEVICE_IMU, "inertial sensor", PROS_SUCCESS, PROS_ERR);
}
int32_t imu_set_pitch(uint8_t port, double) {
    return onPort<int32_t>(port, E_DEVICE_IMU, "inertial sensor", PROS_SUCCESS, PROS_ERR);
}
int32_t imu_set_roll(uint8_t port, double) {
    return onPort<int32_t>(port, E_DEVICE_IMU, "inertial sensor", PROS_SUCCESS, PROS_ERR);
}
int32_t imu_set_yaw(uint8_t port, double) {
    return onPort<int32_t>(port, E_DEVICE_IMU, "inertial sensor", PROS_SUCCESS, PROS_ERR);
}
imu_orientation_e_t imu_get_physical_orientation(uint8_t port) {
    return onPort<imu_orientation_e_t>(port, E_DEVICE_IMU, "inertial sensor", imu_orientation_e_t{},
                                       imu_orientation_e_t{});
}

//============================== VEXlink radio ==============================//
uint32_t link_init(uint8_t port, const char *, link_type_e_t) {
    return onPort<uint32_t>(port, E_DEVICE_RADIO, "VEXlink radio", PROS_SUCCESS, static_cast<uint32_t>(PROS_ERR));
}
uint32_t link_init_override(uint8_t port, const char *, link_type_e_t) {
    return onPort<uint32_t>(port, E_DEVICE_RADIO, "VEXlink radio", PROS_SUCCESS, static_cast<uint32_t>(PROS_ERR));
}
bool link_connected(uint8_t port) {
    return onPort<bool>(port, E_DEVICE_RADIO, "VEXlink radio", false, false);
}
uint32_t link_raw_receivable_size(uint8_t port) {
    return onPort<uint32_t>(port, E_DEVICE_RADIO, "VEXlink radio", 0, static_cast<uint32_t>(PROS_ERR));
}
uint32_t link_raw_transmittable_size(uint8_t port) {
    return onPort<uint32_t>(port, E_DEVICE_RADIO, "VEXlink radio", 0, static_cast<uint32_t>(PROS_ERR));
}
uint32_t link_transmit_raw(uint8_t port, void *, uint16_t) {
    return onPort<uint32_t>(port, E_DEVICE_RADIO, "VEXlink radio", 0, static_cast<uint32_t>(PROS_ERR));
}
uint32_t link_receive_raw(uint8_t port, void *, uint16_t) {
    return onPort<uint32_t>(port, E_DEVICE_RADIO, "VEXlink radio", 0, static_cast<uint32_t>(PROS_ERR));
}
uint32_t link_transmit(uint8_t port, void *, uint16_t) {
    return onPort<uint32_t>(port, E_DEVICE_RADIO, "VEXlink radio", 0, static_cast<uint32_t>(PROS_ERR));
}
uint32_t link_receive(uint8_t port, void *, uint16_t) {
    return onPort<uint32_t>(port, E_DEVICE_RADIO, "VEXlink radio", 0, static_cast<uint32_t>(PROS_ERR));
}
uint32_t link_clear_receive_buf(uint8_t port) {
    return onPort<uint32_t>(port, E_DEVICE_RADIO, "VEXlink radio", PROS_SUCCESS, static_cast<uint32_t>(PROS_ERR));
}

//============================== Optical sensor =============================//
double optical_get_hue(uint8_t port) {
    return onPort<double>(port, E_DEVICE_OPTICAL, "optical sensor", 0.0, PROS_ERR_F);
}
double optical_get_saturation(uint8_t port) {
    return onPort<double>(port, E_DEVICE_OPTICAL, "optical sensor", 0.0, PROS_ERR_F);
}
double optical_get_brightness(uint8_t port) {
    return onPort<double>(port, E_DEVICE_OPTICAL, "optical sensor", 0.0, PROS_ERR_F);
}
int32_t optical_get_proximity(uint8_t port) {
    return onPort<int32_t>(port, E_DEVICE_OPTICAL, "optical sensor", 0, PROS_ERR);
}
int32_t optical_set_led_pwm(uint8_t port, uint8_t) {
    return onPort<int32_t>(port, E_DEVICE_OPTICAL, "optical sensor", PROS_SUCCESS, PROS_ERR);
}
int32_t optical_get_led_pwm(uint8_t port) {
    return onPort<int32_t>(port, E_DEVICE_OPTICAL, "optical sensor", 0, PROS_ERR);
}
optical_rgb_s_t optical_get_rgb(uint8_t port) {
    return onPort<optical_rgb_s_t>(port, E_DEVICE_OPTICAL, "optical sensor", optical_rgb_s_t{}, optical_rgb_s_t{});
}
optical_raw_s_t optical_get_raw(uint8_t port) {
    return onPort<optical_raw_s_t>(port, E_DEVICE_OPTICAL, "optical sensor", optical_raw_s_t{}, optical_raw_s_t{});
}
optical_direction_e_t optical_get_gesture(uint8_t port) {
    return onPort<optical_direction_e_t>(port, E_DEVICE_OPTICAL, "optical sensor", optical_direction_e_t{},
                                         optical_direction_e_t{});
}
optical_gesture_s_t optical_get_gesture_raw(uint8_t port) {
    return onPort<optical_gesture_s_t>(port, E_DEVICE_OPTICAL, "optical sensor", optical_gesture_s_t{},
                                       optical_gesture_s_t{});
}
int32_t optical_enable_gesture(uint8_t port) {
    return onPort<int32_t>(port, E_DEVICE_OPTICAL, "optical sensor", PROS_SUCCESS, PROS_ERR);
}
int32_t optical_disable_gesture(uint8_t port) {
    return onPort<int32_t>(port, E_DEVICE_OPTICAL, "optical sensor", PROS_SUCCESS, PROS_ERR);
}
double optical_get_integration_time(uint8_t port) {
    return onPort<double>(port, E_DEVICE_OPTICAL, "optical sensor", 0.0, PROS_ERR_F);
}
int32_t optical_set_integration_time(uint8_t port, double) {
    return onPort<int32_t>(port, E_DEVICE_OPTICAL, "optical sensor", PROS_SUCCESS, PROS_ERR);
}

//============================= Rotation sensor =============================//
int32_t rotation_reset(uint8_t port) {
    return onPort<int32_t>(port, E_DEVICE_ROTATION, "rotation sensor", PROS_SUCCESS, PROS_ERR);
}
int32_t rotation_set_data_rate(uint8_t port, uint32_t) {
    return onPort<int32_t>(port, E_DEVICE_ROTATION, "rotation sensor", PROS_SUCCESS, PROS_ERR);
}
int32_t rotation_set_position(uint8_t port, int32_t) {
    return onPort<int32_t>(port, E_DEVICE_ROTATION, "rotation sensor", PROS_SUCCESS, PROS_ERR);
}
int32_t rotation_reset_position(uint8_t port) {
    return onPort<int32_t>(port, E_DEVICE_ROTATION, "rotation sensor", PROS_SUCCESS, PROS_ERR);
}
int32_t rotation_get_position(uint8_t port) {
    return onPort<int32_t>(port, E_DEVICE_ROTATION, "rotation sensor", 0, PROS_ERR);
}
int32_t rotation_get_velocity(uint8_t port) {
    return onPort<int32_t>(port, E_DEVICE_ROTATION, "rotation sensor", 0, PROS_ERR);
}
int32_t rotation_get_angle(uint8_t port) {
    return onPort<int32_t>(port, E_DEVICE_ROTATION, "rotation sensor", 0, PROS_ERR);
}
int32_t rotation_set_reversed(uint8_t port, bool) {
    return onPort<int32_t>(port, E_DEVICE_ROTATION, "rotation sensor", PROS_SUCCESS, PROS_ERR);
}
int32_t rotation_reverse(uint8_t port) {
    return onPort<int32_t>(port, E_DEVICE_ROTATION, "rotation sensor", PROS_SUCCESS, PROS_ERR);
}
int32_t rotation_init_reverse(uint8_t port, bool) {
    return onPort<int32_t>(port, E_DEVICE_ROTATION, "rotation sensor", PROS_SUCCESS, PROS_ERR);
}
int32_t rotation_get_reversed(uint8_t port) {
    return onPort<int32_t>(port, E_DEVICE_ROTATION, "rotation sensor", PROS_SUCCESS, PROS_ERR);
}

//=============================== Brain screen ==============================//
uint32_t screen_set_pen(uint32_t) {
    return fixed<uint32_t>("brain screen", PROS_SUCCESS);
}
uint32_t screen_set_eraser(uint32_t) {
    return fixed<uint32_t>("brain screen", PROS_SUCCESS);
}
uint32_t screen_get_pen() {
    return fixed<uint32_t>("brain screen", 0);
}
uint32_t screen_get_eraser() {
    return fixed<uint32_t>("brain screen", PROS_SUCCESS);
}
uint32_t screen_erase() {
    return fixed<uint32_t>("brain screen", PROS_SUCCESS);
}
uint32_t screen_scroll(int16_t, int16_t) {
    return fixed<uint32_t>("brain screen", PROS_SUCCESS);
}
uint32_t screen_scroll_area(int16_t, int16_t, int16_t, int16_t, int16_t) {
    return fixed<uint32_t>("brain screen", PROS_SUCCESS);
}
uint32_t screen_copy_area(int16_t, int16_t, int16_t, int16_t, uint32_t *, int32_t) {
    return fixed<uint32_t>("brain screen", PROS_SUCCESS);
}
uint32_t screen_draw_pixel(int16_t, int16_t) {
    return fixed<uint32_t>("brain screen", PROS_SUCCESS);
}
uint32_t screen_erase_pixel(int16_t, int16_t) {
    return fixed<uint32_t>("brain screen", PROS_SUCCESS);
}
uint32_t screen_draw_line(int16_t, int16_t, int16_t, int16_t) {
    return fixed<uint32_t>("brain screen", PROS_SUCCESS);
}
uint32_t screen_erase_line(int16_t, int16_t, int16_t, int16_t) {
    return fixed<uint32_t>("brain screen", PROS_SUCCESS);
}
uint32_t screen_draw_rect(int16_t, int16_t, int16_t, int16_t) {
    return fixed<uint32_t>("brain screen", PROS_SUCCESS);
}
uint32_t screen_erase_rect(int16_t, int16_t, int16_t, int16_t) {
    return fixed<uint32_t>("brain screen", PROS_SUCCESS);
}
uint32_t screen_fill_rect(int16_t, int16_t, int16_t, int16_t) {
    return fixed<uint32_t>("brain screen", PROS_SUCCESS);
}
uint32_t screen_draw_circle(int16_t, int16_t, int16_t) {
    return fixed<uint32_t>("brain screen", PROS_SUCCESS);
}
uint32_t screen_erase_circle(int16_t, int16_t, int16_t) {
    return fixed<uint32_t>("brain screen", PROS_SUCCESS);
}
uint32_t screen_fill_circle(int16_t, int16_t, int16_t) {
    return fixed<uint32_t>("brain screen", PROS_SUCCESS);
}
uint32_t screen_print(text_format_e_t, const int16_t, const char *, ...) {
    return fixed<uint32_t>("brain screen", PROS_SUCCESS);
}
uint32_t screen_print_at(text_format_e_t, const int16_t, const int16_t, const char *, ...) {
    return fixed<uint32_t>("brain screen", PROS_SUCCESS);
}
uint32_t screen_vprintf(text_format_e_t, const int16_t, const char *, va_list) {
    return fixed<uint32_t>("brain screen", PROS_SUCCESS);
}
uint32_t screen_vprintf_at(text_format_e_t, const int16_t, const int16_t, const char *, va_list) {
    return fixed<uint32_t>("brain screen", PROS_SUCCESS);
}
screen_touch_status_s_t screen_touch_status() {
    return fixed<screen_touch_status_s_t>("brain screen", screen_touch_status_s_t{});
}
uint32_t screen_touch_callback(touch_event_cb_fn_t, last_touch_e_t) {
    return fixed<uint32_t>("brain screen", PROS_SUCCESS);
}

//============================== Vision sensor ==============================//
int32_t vision_clear_led(uint8_t port) {
    return onPort<int32_t>(port, E_DEVICE_VISION, "vision sensor", PROS_SUCCESS, PROS_ERR);
}
vision_signature_s_t vision_signature_from_utility(const int32_t, const int32_t, const int32_t, const int32_t,
                                                   const int32_t, const int32_t, const int32_t, const float,
                                                   const int32_t) {
    return fixed<vision_signature_s_t>("vision sensor", vision_signature_s_t{});
}
vision_color_code_t vision_create_color_code(uint8_t port, const uint32_t, const uint32_t, const uint32_t,
                                             const uint32_t, const uint32_t) {
    return onPort<vision_color_code_t>(port, E_DEVICE_VISION, "vision sensor", vision_color_code_t{},
                                       vision_color_code_t{});
}
vision_object_s_t vision_get_by_size(uint8_t port, const uint32_t) {
    return onPort<vision_object_s_t>(port, E_DEVICE_VISION, "vision sensor", vision_object_s_t{}, vision_object_s_t{});
}
vision_object_s_t vision_get_by_sig(uint8_t port, const uint32_t, const uint32_t) {
    return onPort<vision_object_s_t>(port, E_DEVICE_VISION, "vision sensor", vision_object_s_t{}, vision_object_s_t{});
}
vision_object_s_t vision_get_by_code(uint8_t port, const uint32_t, const vision_color_code_t) {
    return onPort<vision_object_s_t>(port, E_DEVICE_VISION, "vision sensor", vision_object_s_t{}, vision_object_s_t{});
}
int32_t vision_get_exposure(uint8_t port) {
    return onPort<int32_t>(port, E_DEVICE_VISION, "vision sensor", 0, PROS_ERR);
}
int32_t vision_get_object_count(uint8_t port) {
    return onPort<int32_t>(port, E_DEVICE_VISION, "vision sensor", 0, PROS_ERR);
}
int32_t vision_get_white_balance(uint8_t port) {
    return onPort<int32_t>(port, E_DEVICE_VISION, "vision sensor", 0, PROS_ERR);
}
int32_t vision_print_signature(const vision_signature_s_t) {
    return fixed<int32_t>("vision sensor", PROS_SUCCESS);
}
int32_t vision_read_by_size(uint8_t port, const uint32_t, const uint32_t, vision_object_s_t *const) {
    return onPort<int32_t>(port, E_DEVICE_VISION, "vision sensor", 0, PROS_ERR);
}
int32_t vision_read_by_sig(uint8_t port, const uint32_t, const uint32_t, const uint32_t, vision_object_s_t *const) {
    return onPort<int32_t>(port, E_DEVICE_VISION, "vision sensor", 0, PROS_ERR);
}
int32_t vision_read_by_code(uint8_t port, const uint32_t, const vision_color_code_t, const uint32_t,
                            vision_object_s_t *const) {
    return onPort<int32_t>(port, E_DEVICE_VISION, "vision sensor", 0, PROS_ERR);
}
vision_signature_s_t vision_get_signature(uint8_t port, const uint8_t) {
    return onPort<vision_signature_s_t>(port, E_DEVICE_VISION, "vision sensor", vision_signature_s_t{},
                                        vision_signature_s_t{});
}
int32_t vision_set_signature(uint8_t port, const uint8_t, vision_signature_s_t *const) {
    return onPort<int32_t>(port, E_DEVICE_VISION, "vision sensor", PROS_SUCCESS, PROS_ERR);
}
int32_t vision_set_auto_white_balance(uint8_t port, const uint8_t) {
    return onPort<int32_t>(port, E_DEVICE_VISION, "vision sensor", PROS_SUCCESS, PROS_ERR);
}
int32_t vision_set_exposure(uint8_t port, const uint8_t) {
    return onPort<int32_t>(port, E_DEVICE_VISION, "vision sensor", PROS_SUCCESS, PROS_ERR);
}
int32_t vision_set_led(uint8_t port, const int32_t) {
    return onPort<int32_t>(port, E_DEVICE_VISION, "vision sensor", PROS_SUCCESS, PROS_ERR);
}
int32_t vision_set_white_balance(uint8_t port, const int32_t) {
    return onPort<int32_t>(port, E_DEVICE_VISION, "vision sensor", PROS_SUCCESS, PROS_ERR);
}
int32_t vision_set_zero_point(uint8_t port, vision_zero_e_t) {
    return onPort<int32_t>(port, E_DEVICE_VISION, "vision sensor", PROS_SUCCESS, PROS_ERR);
}
int32_t vision_set_wifi_mode(uint8_t port, const uint8_t) {
    return onPort<int32_t>(port, E_DEVICE_VISION, "vision sensor", PROS_SUCCESS, PROS_ERR);
}

//=============================== Serial port ===============================//
int32_t serial_enable(uint8_t port) {
    return onPort<int32_t>(port, E_DEVICE_SERIAL, "serial port", PROS_SUCCESS, PROS_ERR);
}
int32_t serial_set_baudrate(uint8_t port, int32_t) {
    return onPort<int32_t>(port, E_DEVICE_SERIAL, "serial port", PROS_SUCCESS, PROS_ERR);
}
int32_t serial_flush(uint8_t port) {
    return onPort<int32_t>(port, E_DEVICE_SERIAL, "serial port", PROS_SUCCESS, PROS_ERR);
}
int32_t serial_get_read_avail(uint8_t port) {
    return onPort<int32_t>(port, E_DEVICE_SERIAL, "serial port", 0, PROS_ERR);
}
int32_t serial_get_write_free(uint8_t port) {
    return onPort<int32_t>(port, E_DEVICE_SERIAL, "serial port", PROS_SUCCESS, PROS_ERR);
}
int32_t serial_peek_byte(uint8_t port) {
    return onPort<int32_t>(port, E_DEVICE_SERIAL, "serial port", 0, PROS_ERR);
}
int32_t serial_read_byte(uint8_t port) {
    return onPort<int32_t>(port, E_DEVICE_SERIAL, "serial port", 0, PROS_ERR);
}
int32_t serial_read(uint8_t port, uint8_t *, int32_t) {
    return onPort<int32_t>(port, E_DEVICE_SERIAL, "serial port", 0, PROS_ERR);
}
int32_t serial_write_byte(uint8_t port, uint8_t) {
    return onPort<int32_t>(port, E_DEVICE_SERIAL, "serial port", PROS_SUCCESS, PROS_ERR);
}
int32_t serial_write(uint8_t port, uint8_t *, int32_t) {
    return onPort<int32_t>(port, E_DEVICE_SERIAL, "serial port", PROS_SUCCESS, PROS_ERR);
}

//=================================== Other ==================================//

std::int32_t usd_list_files(const char *, char *, std::int32_t) {
    fixed("SD card file list", 0);
    errno = ENOSYS;

    return PROS_ERR;
}

// These only change how the brain talks to a terminal
void enable_banner(bool) {}

std::int32_t serctl(const std::uint32_t, void *const) {
    return PROS_SUCCESS;
}

std::int32_t fdctl(int, const std::uint32_t, void *const) {
    return PROS_SUCCESS;
}
}
} // namespace pros::c
