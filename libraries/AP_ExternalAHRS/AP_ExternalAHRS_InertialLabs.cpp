/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */
/*
  support for serial connected InertialLabs INS
 */

#include "AP_ExternalAHRS_config.h"

#if AP_EXTERNAL_AHRS_INERTIALLABS_ENABLED

#include <AP_Math/AP_Math.h>
#include <AP_Math/crc.h>
#include <AP_AHRS/AP_AHRS.h>
#include <AP_Baro/AP_Baro.h>
#include <AP_Compass/AP_Compass.h>
#include <AP_GPS/AP_GPS.h>
#include <AP_Airspeed/AP_Airspeed.h>
#include <AP_InertialSensor/AP_InertialSensor.h>
#include <GCS_MAVLink/GCS.h>
#include <AP_Common/Bitmask.h>
#include <AP_Common/ExpandingString.h>
#include <AP_Vehicle/AP_Vehicle_Type.h>

#include "AP_ExternalAHRS_InertialLabs.h"
#include "InertialLabs_logs.h"

extern const AP_HAL::HAL &hal;

namespace {

constexpr uint32_t INS_DATA_TIMEOUT_MS = 100;
constexpr uint32_t GNSS_DATA_TIMEOUT_MS = 500;

bool is_fresh(uint32_t now_ms, uint32_t timestamp_ms, uint32_t timeout_ms)
{
    return timestamp_ms != 0 && now_ms - timestamp_ms < timeout_ms;
}

const char *horizontal_nav_failure_reason(uint8_t ins_sol_status, uint16_t unit_status2)
{
    using InertialLabs::InsSolution;
    using InertialLabs::USW2;

    if (ins_sol_status == InsSolution::GNSS_ABSENCE) {
        return "no GNSS or aiding yet";
    }
    if (ins_sol_status == InsSolution::NO_HEADING_CORRECTION && (unit_status2 & USW2::GNSS_POS_INVALID) != 0) {
        return "no heading, bad GNSS";
    }
    if (ins_sol_status == InsSolution::AUTONOMOUS_TIME_EXCEEDED) {
        return "pos/vel frozen";
    }
    return nullptr;
}

} // namespace

const AP_Param::GroupInfo AP_ExternalAHRS_InertialLabs::var_info[] = {
    // @Param: IL_OPTIONS
    // @DisplayName: InertialLabs options
    // @Description: InertialLabs INS specific options bitmask
    // @Bitmask: 1:Transmit airspeed to INS, 2:Send INS status messages to GCS, 4:Use INS airspeed, 5:Disable INS GNSS fix type substitution
    // @User: Standard
    AP_GROUPINFO("IL_OPTIONS", 1, AP_ExternalAHRS_InertialLabs, options, 0),

    AP_GROUPEND
};

AP_ExternalAHRS_InertialLabs::AP_ExternalAHRS_InertialLabs(AP_ExternalAHRS *_frontend,
                                                           AP_ExternalAHRS::state_t &_state) :
    AP_ExternalAHRS_backend(_frontend, _state)
{
    AP_Param::setup_object_defaults(this, var_info);

    set_default_sensors(0);

    if (get_port() < 0) {
        return;
    }

    if (!hal.scheduler->thread_create(FUNCTOR_BIND_MEMBER(&AP_ExternalAHRS_InertialLabs::update_thread, void), "ILabs", 2048, AP_HAL::Scheduler::PRIORITY_SPI, 0)) {
        AP_HAL::panic("InertialLabs Failed to start ExternalAHRS update thread");
    }
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "InertialLabs ExternalAHRS initialized");
}

int8_t AP_ExternalAHRS_InertialLabs::get_port() const
{
    return sensor.get_port();
};

bool AP_ExternalAHRS_InertialLabs::healthy() const
{
    WITH_SEMAPHORE(state.sem);
    const uint32_t now_ms = AP_HAL::millis();
    return is_fresh(now_ms, handled_sensor_data.attitude_timestamp, INS_DATA_TIMEOUT_MS) &&
           is_fresh(now_ms, handled_sensor_data.pos_timestamp, INS_DATA_TIMEOUT_MS) &&
           is_fresh(now_ms, handled_sensor_data.vel_timestamp, INS_DATA_TIMEOUT_MS);
}

bool AP_ExternalAHRS_InertialLabs::initialised() const
{
    WITH_SEMAPHORE(state.sem);
    return handled_sensor_data.attitude_timestamp != 0 &&
           handled_sensor_data.pos_timestamp != 0 &&
           handled_sensor_data.vel_timestamp != 0;
}

bool AP_ExternalAHRS_InertialLabs::pre_arm_check(char *failure_msg, uint8_t failure_msg_len) const
{
    using InertialLabs::InsSolution;
    using InertialLabs::USW;
    using InertialLabs::USW2;

    if (get_port() < 0) {
        hal.util->snprintf(failure_msg, failure_msg_len, "InertialLabs no AHRS serial port");
        return false;
    }
    if (!AP::externalAHRS().has_sensor(AP_ExternalAHRS::AvailableSensor::GPS)) {
        for (uint8_t i = 0; i < GPS_MAX_RECEIVERS; i++) {
            if (AP::gps().get_type(i) == AP_GPS::GPS_TYPE_EXTERNAL_AHRS) {
                hal.util->snprintf(failure_msg, failure_msg_len, "GPS%u_TYPE=%u needs EAHRS_SENSORS GPS",
                                   unsigned(i + 1), unsigned(AP_GPS::GPS_TYPE_EXTERNAL_AHRS));
                return false;
            }
        }
    }

    uint64_t package_timestamp_us;
    uint16_t unit_status;
    uint16_t unit_status2;
    uint8_t ins_sol_status;
    bool checksum_errors;
    bool udd_errors;
    {
        WITH_SEMAPHORE(state.sem);
        const InertialLabs::SensorsData &sensors_data = sensor.get_sensors_data();
        const InertialLabs::SensorDiagnosticData &diagnostic_data = sensor.get_diagnostic_data();
        package_timestamp_us = sensors_data.package_timestamp_us;
        unit_status = sensors_data.ins.unit_status;
        unit_status2 = sensors_data.ins.unit_status2;
        ins_sol_status = sensors_data.ins.ins_sol_status;
        checksum_errors = diagnostic_data.checksum_fail_count != 0;
        udd_errors = diagnostic_data.udd_parse_fail_count != 0;
    }

    if (package_timestamp_us == 0 || AP_HAL::micros64() - package_timestamp_us >= INS_DATA_TIMEOUT_MS * 1000ULL) {
        if (package_timestamp_us != 0) {
            hal.util->snprintf(failure_msg, failure_msg_len, "InertialLabs data stale");
        } else if (udd_errors) {
            hal.util->snprintf(failure_msg, failure_msg_len, "InertialLabs UDD format mismatch");
        } else if (checksum_errors) {
            hal.util->snprintf(failure_msg, failure_msg_len, "InertialLabs checksum errors");
        } else {
            hal.util->snprintf(failure_msg, failure_msg_len, "InertialLabs no data");
        }
        return false;
    }

    if (unit_status == 0xFFFF) {
        hal.util->snprintf(failure_msg, failure_msg_len, "InertialLabs hardware error");
        return false;
    }
    static const struct {
        uint16_t mask;
        const char *reason;
    } unit_status_failures[] {
        { USW::INITIAL_ALIGNMENT_FAIL, "alignment failed" },
        { USW::OPERATION_FAIL, "NaN/INF in solution" },
        { USW::GYRO_FAIL, "gyroscope failure" },
        { USW::ACCEL_FAIL, "accelerometer failure" },
        { USW::MAG_FAIL, "magnetometer failure" },
        { USW::ELECTRONICS_FAIL, "electronics failure" },
        { USW::GNSS_FAIL, "GNSS receiver failure" },
    };
    for (const auto &failure : unit_status_failures) {
        if ((unit_status & failure.mask) != 0) {
            hal.util->snprintf(failure_msg, failure_msg_len, "InertialLabs %s", failure.reason);
            return false;
        }
    }
    if ((unit_status2 & USW2::ADU_BARO_FAIL) != 0) {
        hal.util->snprintf(failure_msg, failure_msg_len, "InertialLabs barometer failure");
        return false;
    }
    if ((unit_status2 & USW2::ADU_DIFF_PRESS_FAIL) != 0) {
        hal.util->snprintf(failure_msg, failure_msg_len, "InertialLabs diff pressure failure");
        return false;
    }
    if (ins_sol_status == InsSolution::INVALID) {
        hal.util->snprintf(failure_msg, failure_msg_len, "InertialLabs solution invalid");
        return false;
    }
    const bool uses_ins_navigation = AP::ahrs().configured_ekf_type() == AP_AHRS::EKFType::EXTERNAL ||
                                     AP::externalAHRS().has_sensor(AP_ExternalAHRS::AvailableSensor::GPS);
    if (uses_ins_navigation) {
        const char *reason = horizontal_nav_failure_reason(ins_sol_status, unit_status2);
        if (reason != nullptr) {
            hal.util->snprintf(failure_msg, failure_msg_len, "InertialLabs %s", reason);
            return false;
        }
    }
    if (!healthy()) {
        hal.util->snprintf(failure_msg, failure_msg_len, "InertialLabs UDD lacks nav data");
        return false;
    }
    return true;
}

void AP_ExternalAHRS_InertialLabs::get_filter_status(nav_filter_status &status) const
{
    using InertialLabs::InsSolution;
    using InertialLabs::USW;
    using InertialLabs::USW2;

    memset(&status, 0, sizeof(status));
    status.flags.initalized = initialised();

    WITH_SEMAPHORE(state.sem);

    const InertialLabs::SensorsData &sensors_data = sensor.get_sensors_data();

    const uint32_t now_ms = AP_HAL::millis();

    const bool solution_ok = (sensors_data.ins.unit_status & (USW::INITIAL_ALIGNMENT_FAIL|USW::OPERATION_FAIL)) == 0 &&
                             sensors_data.ins.ins_sol_status != InsSolution::INVALID;
    const bool horizontal_pos_ok = solution_ok &&
                               horizontal_nav_failure_reason(sensors_data.ins.ins_sol_status, sensors_data.ins.unit_status2) == nullptr;

    status.flags.attitude = solution_ok && is_fresh(now_ms, handled_sensor_data.attitude_timestamp, INS_DATA_TIMEOUT_MS);
    status.flags.vert_vel = solution_ok && is_fresh(now_ms, handled_sensor_data.vel_timestamp, INS_DATA_TIMEOUT_MS);
    status.flags.vert_pos = solution_ok && is_fresh(now_ms, handled_sensor_data.pos_timestamp, INS_DATA_TIMEOUT_MS);
    status.flags.horiz_vel = horizontal_pos_ok && status.flags.vert_vel;
    status.flags.horiz_pos_abs = horizontal_pos_ok && status.flags.vert_pos;
    status.flags.horiz_pos_rel = status.flags.horiz_pos_abs;
    status.flags.pred_horiz_pos_rel = status.flags.horiz_pos_abs;
    status.flags.pred_horiz_pos_abs = status.flags.horiz_pos_abs;
    status.flags.const_pos_mode = sensors_data.ins.ins_sol_status == InsSolution::AUTONOMOUS_TIME_EXCEEDED;

    status.flags.using_gps = true;
    status.flags.gps_quality_good = is_fresh(now_ms, handled_sensor_data.gps_timestamp, GNSS_DATA_TIMEOUT_MS) &&
                                    (sensors_data.ins.unit_status2 & USW2::GNSS_POS_INVALID) == 0;
}

bool AP_ExternalAHRS_InertialLabs::get_variances(float &velVar, float &posVar, float &hgtVar, Vector3f &magVar, float &tasVar) const
{
    WITH_SEMAPHORE(state.sem);

    const InertialLabs::SensorsData &sensors_data = sensor.get_sensors_data();

    Vector3f vel_accuracy = sensors_data.ins.kf_vel_covariance;
    Vector3f pos_accuracy = sensors_data.ins.kf_pos_covariance;
    if (sensors_data.udd_data_types_list.get(static_cast<uint16_t>(InertialLabs::DataType::INS_POS_VEL_ACCURACY))) {
        const InertialLabs::InsAccuracy &accuracy = sensors_data.ins.ins_accuracy;
        vel_accuracy = Vector3f{static_cast<float>(accuracy.north_vel),
                                static_cast<float>(accuracy.east_vel),
                                static_cast<float>(accuracy.ver_vel)};
        pos_accuracy = Vector3f{static_cast<float>(accuracy.lat),
                                static_cast<float>(accuracy.lon),
                                static_cast<float>(accuracy.alt)};
    }

    velVar = vel_accuracy.length() * 1.0e-3f * vel_gate_scale;
    posVar = pos_accuracy.xy().length() * 1.0e-3f * pos_gate_scale;
    hgtVar = pos_accuracy.z * 1.0e-3f * hgt_gate_scale;
    magVar.zero();
    tasVar = 0;
    return true;
}

void AP_ExternalAHRS_InertialLabs::handle_command(ExternalAHRS_command command, const ExternalAHRS_command_data &data)
{
    const ScheduledCommand sc{command, data};
    WITH_SEMAPHORE(scheduled_command_list_sem);
    scheduled_command_list.push(sc);
}

void AP_ExternalAHRS_InertialLabs::perform_scheduled_commands()
{
    while (true) {
        ScheduledCommand sc;
        {
            WITH_SEMAPHORE(scheduled_command_list_sem);
            if (!scheduled_command_list.pop(sc)) {
                break;
            }
        }
        sender.send_sensor_command(sensor, sc.command, sc.data);
    }
}

bool AP_ExternalAHRS_InertialLabs::get_wind_estimation(Vector3f &wind)
{
    WITH_SEMAPHORE(state.sem);
    const InertialLabs::SensorsData &sensors_data = sensor.get_sensors_data();
    wind = sensors_data.ins.wind_speed;
    return true;
}

void AP_ExternalAHRS_InertialLabs::send_eahrs_status_flag(GCS_MAVLINK &link) const
{
    InertialLabs::SensorsData sensors_data;
    {
        WITH_SEMAPHORE(state.sem);
        sensors_data = sensor.get_sensors_data();
    }
    sender.send_gcs_eahrs_status_flags(link, sensors_data);
}

void AP_ExternalAHRS_InertialLabs::format_status(class ExpandingString &str)
{
    const InertialLabs::SensorDiagnosticData & sensor_diagnostic_data = sensor.get_diagnostic_data();
    str.printf("Inertial Labs EAHRS status\n");
    str.printf("Checksum fail count:                       %llu\n", (unsigned long long)sensor_diagnostic_data.checksum_fail_count);
    str.printf("UDD-format fail count:                     %llu\n", (unsigned long long)sensor_diagnostic_data.udd_parse_fail_count);
    str.printf("Send data to sensor fail count:            %llu\n", (unsigned long long)sensor_diagnostic_data.uart_write_fail_count);
    str.printf("Good package count:                        %llu\n", (unsigned long long)driver_diagnostic_data.good_package_count);

    const uint64_t avg_duration_between_good_packages_us = driver_diagnostic_data.good_package_count > 1 ?
        static_cast<uint64_t>(driver_diagnostic_data.summary_duration_between_good_packages_us / (driver_diagnostic_data.good_package_count - 1))
        : 0;
    str.printf("Average duration between good packages (us): %llu\n", (unsigned long long)avg_duration_between_good_packages_us);
    str.printf("Last duration between good packages (us):    %llu\n", (unsigned long long)driver_diagnostic_data.last_duration_between_good_packages_us);

    const uint64_t avg_good_package_handle_duration_us = driver_diagnostic_data.good_package_count ?
        static_cast<uint64_t>(driver_diagnostic_data.summary_good_package_handle_duration_us / driver_diagnostic_data.good_package_count)
        : 0;

    str.printf("Average good package handle duration (us): %llu\n", (unsigned long long)avg_good_package_handle_duration_us);
    str.printf("Last good package handle duration (us):    %llu\n", (unsigned long long)driver_diagnostic_data.last_good_package_handle_duration_us);
}

void AP_ExternalAHRS_InertialLabs::update()
{
    // A separate thread already processes the data in a loop.
    // Don't call handle_full_circle() here. It may cause a race condition.
    if (is_option_set(Options::SEND_STATUS)) {
        InertialLabs::SensorsData sensors_data;
        {
            WITH_SEMAPHORE(state.sem);
            sensors_data = sensor.get_sensors_data();
        }
        if (sensors_data.package_timestamp_us != 0) {
            sender.send_gcs_messages(sensors_data);
        }
    }
}

InertialLabs::DataReadStatus AP_ExternalAHRS_InertialLabs::handle_full_circle()
{
    perform_scheduled_commands();

    const uint64_t start_time_us = AP_HAL::micros64();

    {
        WITH_SEMAPHORE(state.sem);
        const InertialLabs::DataReadStatus res = sensor.update_data();
        if (res != InertialLabs::DataReadStatus::SUCCESS) {
            return res;
        }
        handle_sensor_data();
    }

    send_data_to_sensor();
    write_logs(sensor.get_sensors_data());

    const uint64_t finish_time_us = AP_HAL::micros64();

    driver_diagnostic_data.good_package_count++;
    driver_diagnostic_data.last_good_package_handle_duration_us = finish_time_us - start_time_us;
    driver_diagnostic_data.summary_good_package_handle_duration_us += driver_diagnostic_data.last_good_package_handle_duration_us;

    if (driver_diagnostic_data.last_good_package_handle_timestamp_us > 0) {
        driver_diagnostic_data.last_duration_between_good_packages_us = finish_time_us - driver_diagnostic_data.last_good_package_handle_timestamp_us;
        driver_diagnostic_data.summary_duration_between_good_packages_us += driver_diagnostic_data.last_duration_between_good_packages_us;
    }
    driver_diagnostic_data.last_good_package_handle_timestamp_us = finish_time_us;
    return InertialLabs::DataReadStatus::SUCCESS;
}

void AP_ExternalAHRS_InertialLabs::update_thread()
{
    if (!sensor.init()) {
        AP_HAL::panic("InertialLabs Failed to initialize sensor");
    }

    while (true) {
        if(handle_full_circle() == InertialLabs::DataReadStatus::NEED_WAIT) {
            hal.scheduler->delay_microseconds(250);
        }
    }
}

// Check has UDD message type in the received data
#define GOT_MSG(msg) sensors_data.udd_data_types_list.get(static_cast<uint16_t>(InertialLabs::DataType::msg))

void AP_ExternalAHRS_InertialLabs::handle_sensor_data()
{
    using InertialLabs::ADU;
    using InertialLabs::InsSolution;
    using InertialLabs::NewGPSData;
    using InertialLabs::USW;
    using InertialLabs::USW2;

    const InertialLabs::SensorsData &sensors_data = sensor.get_sensors_data();

    const bool filter_ok = (sensors_data.ins.unit_status & USW::INITIAL_ALIGNMENT_FAIL) == 0 &&
                           (sensors_data.ins.ins_sol_status != InsSolution::INVALID);
    const bool horizontal_pos_ok = horizontal_nav_failure_reason(sensors_data.ins.ins_sol_status, sensors_data.ins.unit_status2) == nullptr;

    const uint32_t package_timestamp_ms = static_cast<uint32_t>(sensors_data.package_timestamp_us / 1000);
    if (filter_ok && GOT_MSG(ORIENTATION_ANGLES)) {
        // use IL INS attitude data in the ArduPilot algorithm instead of EKF3 or DCM
        state.quat.from_euler(static_cast<float>(radians(sensors_data.ins.roll)),
                              static_cast<float>(radians(sensors_data.ins.pitch)),
                              static_cast<float>(radians(sensors_data.ins.yaw)));
        state.have_quaternion = true;
        handled_sensor_data.attitude_timestamp = package_timestamp_ms;
    }

    if ((sensors_data.ins.unit_status & (USW::GYRO_FAIL|USW::ACCEL_FAIL)) == 0) {
        // use IL INS IMU outputs in the ArduPilot algorithm
        state.accel = sensors_data.accel;
        state.gyro = sensors_data.gyro;
        ins_data.accel = sensors_data.accel;
        ins_data.gyro = sensors_data.gyro;
        ins_data.temperature = sensors_data.temperature;
        AP::ins().handle_external(ins_data);
    }

    const bool hasNewGpsData = (sensors_data.gps.new_data & (NewGPSData::NEW_GNSS_POSITION|NewGPSData::NEW_GNSS_VELOCITY)) != 0; // true if received new GNSS position or velocity

    if (filter_ok && GOT_MSG(POSITION) && GOT_MSG(VELOCITIES)) {
        // use IL INS navigation solution instead of EKF3 or DCM
        state.location.lat = sensors_data.ins.latitude;
        state.location.lng = sensors_data.ins.longitude;
        state.location.alt = sensors_data.ins.altitude;
        state.velocity = sensors_data.ins.velocity;
        state.have_velocity = true;
        state.have_location = true;
        state.last_location_update_us = AP_HAL::micros();

        handled_sensor_data.vel_timestamp = package_timestamp_ms;
        handled_sensor_data.pos_timestamp = package_timestamp_ms;

        if (!state.have_origin && horizontal_pos_ok) {
            state.origin = Location{sensors_data.ins.latitude,
                                    sensors_data.ins.longitude,
                                    sensors_data.ins.altitude,
                                    Location::AltFrame::ABSOLUTE};
            state.have_origin = true;
        }

        if (GOT_MSG(INS_POS_VEL_ACCURACY)) {
            gps_data.ins_lat_accuracy = static_cast<uint32_t>(sensors_data.ins.ins_accuracy.lat);
            gps_data.ins_lng_accuracy = static_cast<uint32_t>(sensors_data.ins.ins_accuracy.lon);
            gps_data.ins_alt_accuracy = static_cast<uint32_t>(sensors_data.ins.ins_accuracy.alt);
        }

        if (hasNewGpsData &&
            GOT_MSG(UNIT_STATUS2) &&
            GOT_MSG(FULL_SAT_INFO) &&
            GOT_MSG(GNSS_POSITION) &&
            GOT_MSG(GNSS_NEW_DATA) &&
            GOT_MSG(GNSS_EXTENDED_INFO) &&
            GOT_MSG(GPS_WEEK) &&
            GOT_MSG(GNSS_VEL_TRACK) &&
            GOT_MSG(GNSS_SOL_STATUS)) {
            // use IL INS navigation solution instead of GNSS solution
            gps_data.ms_tow = sensors_data.ins.ms_tow;
            gps_data.gps_week = sensors_data.gps.gps_week;
            gps_data.latitude = sensors_data.ins.latitude;
            gps_data.longitude = sensors_data.ins.longitude;
            gps_data.msl_altitude = sensors_data.ins.altitude;
            gps_data.ned_vel_north = sensors_data.ins.velocity.x;
            gps_data.ned_vel_east = sensors_data.ins.velocity.y;
            gps_data.ned_vel_down = sensors_data.ins.velocity.z;

            const bool gps_sol_trick = is_option_set(Options::DISABLE_GPS_TRICK);
            const bool gps_solution = ((sensors_data.ins.unit_status2 & USW2::GNSS_FUSION_OFF) == 0) &&
                                      (sensors_data.gps.gnss_sol_status == InsSolution::GOOD) &&
                                      (sensors_data.gps.fix_type == 2);
            if (!horizontal_pos_ok) {
                gps_data.fix_type = AP_GPS_FixType::NONE;
                gps_data.satellites_in_view = 0;
                gps_data.hdop = GPS_UNKNOWN_DOP;
                gps_data.vdop = GPS_UNKNOWN_DOP;
            } else if (gps_sol_trick || gps_solution) { // use valid GNSS data as is
                gps_data.fix_type = AP_GPS_FixType(sensors_data.gps.fix_type + 1);
                gps_data.satellites_in_view = sensors_data.gps.full_sat_info.SolnSVs;
                // use GNSS DOP = 90.0f (0.9) by default if no UDD message
                gps_data.hdop = GOT_MSG(GNSS_DOP) ? static_cast<float>(sensors_data.gps.dop.hdop)*0.1f : 90.0f;
                gps_data.vdop = GOT_MSG(GNSS_DOP) ? static_cast<float>(sensors_data.gps.dop.vdop)*0.1f : 90.0f;
            } else { // set fixed values to continue normal flight in GNSS-denied environments
                gps_data.fix_type = AP_GPS_FixType::FIX_3D;
                gps_data.satellites_in_view = 77;
                gps_data.hdop = 90.0f; // 0.9
                gps_data.vdop = 90.0f; // 0.9
            }

            gps_data.latitude_raw = sensors_data.gps.latitude;
            gps_data.longitude_raw = sensors_data.gps.longitude;
            gps_data.altitude_raw = sensors_data.gps.altitude;
            gps_data.track_over_ground_raw = static_cast<int32_t>(sensors_data.gps.track_over_ground*100.0f);
            gps_data.gps_raw_status = sensors_data.gps.gnss_sol_status;

            uint8_t instance{0};
            if (AP::gps().get_first_external_instance(instance)) {
                AP::gps().handle_external(gps_data, instance);
            }
            if (gps_data.satellites_in_view > 3) {
                handled_sensor_data.gps_timestamp = package_timestamp_ms;
            }
        }
    }

#if AP_BARO_EXTERNALAHRS_ENABLED
    if (GOT_MSG(BARO_DATA) && GOT_MSG(AIR_DATA_STATUS) &&
        (sensors_data.ins.air_data_status & (ADU::BARO_INIT_FAIL|ADU::BARO_FAIL|ADU::BARO_RANGE_ERR)) == 0) {
        // use IL INS barometer output in the ArduPilot algorithm
        baro_data.pressure_pa = sensors_data.pressure;
        baro_data.temperature = sensors_data.temperature;
        AP::baro().handle_external(baro_data);
    }
#endif

#if AP_COMPASS_EXTERNALAHRS_ENABLED
    if (GOT_MSG(MAG_DATA) &&
        (sensors_data.ins.unit_status & USW::MAG_FAIL) == 0) {
        // use IL INS magnetometer outputs in the ArduPilot algorithm
        mag_data.field = sensors_data.mag;
        AP::compass().handle_external(mag_data);
    }
#endif

#if AP_AIRSPEED_EXTERNAL_ENABLED && (APM_BUILD_COPTER_OR_HELI || APM_BUILD_TYPE(APM_BUILD_ArduPlane))
    // only on plane and copter as others do not link AP_Airspeed
    if (GOT_MSG(DIFFERENTIAL_PRESSURE) && GOT_MSG(AIR_DATA_STATUS) &&
        (sensors_data.ins.air_data_status & (ADU::DIFF_PRESS_INIT_FAIL|ADU::DIFF_PRESS_FAIL|ADU::DIFF_PRESS_RANGE_ERR)) == 0) {
        airspeed_data.differential_pressure = sensors_data.diff_press;

        if (GOT_MSG(OUTSIDE_AIR_TEMPERATURE)) {
            airspeed_data.temperature = sensors_data.outside_air_temperature;
        }
        else if (GOT_MSG(TEMPERATURE)) {
            airspeed_data.temperature = sensors_data.temperature;
        }

        auto *arsp = AP::airspeed();
        if (arsp != nullptr) {
            if (GOT_MSG(CALIBRATED_AIRSPEED)) {
                airspeed_data.airspeed = sensors_data.ins.calibrated_airspeed;
            }
            const bool airspeed_enabled = is_option_set(Options::USE_AIRSPEED) && filter_ok &&
                GOT_MSG(CALIBRATED_AIRSPEED) &&
                (sensors_data.ins.air_data_status & ADU::AIRSPEED_FAIL) == 0;
            arsp->set_external_airspeed_enabled(airspeed_enabled);
            arsp->handle_external(airspeed_data);
        }
    }
#endif // AP_AIRSPEED_EXTERNAL_ENABLED
}

#undef GOT_MSG

void AP_ExternalAHRS_InertialLabs::send_data_to_sensor()
{
    const bool transmit_airspeed = is_option_set(Options::TRANSMIT_AIRSPEED);
    if (transmit_airspeed) {
        const uint16_t inu_data_rate = get_rate(); // Hz
        const uint16_t max_aiding_data_rate = 50; // Hz
        uint16_t ticks_for_one_send = (inu_data_rate / max_aiding_data_rate);
        if (inu_data_rate % max_aiding_data_rate)
        {
            ++ticks_for_one_send;
        }

        if (handled_sensor_data.airspeed_message_counter < ticks_for_one_send)
        {
            ++handled_sensor_data.airspeed_message_counter;
        }
        else
        {
            sender.send_sensor_airspeed_aiding_data(sensor);
            handled_sensor_data.airspeed_message_counter = 0;
        }
    }
}

#endif  // AP_EXTERNAL_AHRS_INERTIALLABS_ENABLED