/**
 * @file StandardCommands.hpp
 * @brief Standard Klipper command/response set for a tether_klipper device.
 *
 * @details
 * This header provides a helper that registers the standard set of Klipper
 * commands, responses, enumerations, and constants into a KlipperConfig.
 * Devices can use this as a starting point and add custom commands as needed.
 */

#pragma once

#include "tether/klipper/config/KlipperConfig.hpp"

namespace tether::klipper::config {

/**
 * @brief Register the standard Klipper command/response set.
 *
 * Includes: get_clock, allocate_oids, get_config, get_status, shutdown,
 * digital_out, pwm_out, stepper, endstop, trsync, spi, i2c, analog_in, and
 * queue_step / queue_digital_out / queue_pwm_out scheduling commands.
 *
 * @param config The config builder to populate.
 * @param clockFreqHz The MCU clock frequency (added as CLOCK_FREQ constant).
 * @return The config builder (for chaining).
 */
inline KlipperConfig& withStandardCommands(KlipperConfig& config, uint32_t clockFreqHz) {
    // Core commands
    config.addCommand("get_clock")
          .addCommand("get_uptime")
          .addCommand("allocate_oids count=%c")
          .addCommand("get_config")
          .addCommand("get_status")
          .addCommand("shutdown")
          .addCommand("emergency_stop")
          .addCommand("reset")
          .addCommand("config_reset")
          .addCommand("finalize_config crc=%u");

    // Responses (formats must match real klipper exactly - klippy looks
    // commands/responses up by exact format string)
    config.addResponse("clock clock=%u")
          .addResponse("identify_response offset=%u data=%.*s")
          .addResponse("config is_config=%c crc=%u is_shutdown=%c move_count=%hu")
          .addResponse("status clock=%u status=%c")
          .addResponse("uptime high=%u clock=%u")
          .addResponse("stats count=%u sum=%u sumsq=%u");

    // Digital out (formats match upstream firmware DECL_COMMAND strings -
    // the host looks commands up by exact format string)
    config.addCommand("update_digital_out oid=%c value=%c")
          .addCommand("queue_digital_out oid=%c clock=%u on_ticks=%u")
          .addCommand("config_digital_out oid=%c pin=%u value=%c default_value=%c max_duration=%u");

    // PWM out
    config.addCommand("update_pwm_out oid=%c value=%hu")
          .addCommand("queue_pwm_out oid=%c clock=%u value=%hu")
          .addCommand("config_pwm_out oid=%c pin=%u cycle_ticks=%u value=%hu default_value=%hu max_duration=%u")
          .addCommand("set_digital_out_pwm_cycle oid=%c cycle_ticks=%u");

    // Stepper
    config.addCommand("queue_step oid=%c interval=%u count=%hu add=%hi")
          .addCommand("set_next_step_dir oid=%c dir=%c")
          .addCommand("config_stepper oid=%c step_pin=%c dir_pin=%c invert_step=%c step_pulse_ticks=%u")
          .addCommand("reset_step_clock oid=%c clock=%u")
          .addCommand("stepper_get_position oid=%c")
          .addResponse("stepper_position oid=%c pos=%i");

    // Endstop
    config.addCommand("endstop_query_state oid=%c")
          .addCommand("endstop_home oid=%c clock=%u sample_ticks=%u sample_count=%c rest_ticks=%u pin_value=%c trsync_oid=%c trigger_reason=%c")
          .addResponse("endstop_state oid=%c homing=%c next_clock=%u pin_value=%c")
          .addCommand("config_endstop oid=%c pin=%c pull_up=%c");

    // Trsync
    config.addCommand("trsync_start oid=%c report_clock=%u report_ticks=%u expire_reason=%c")
          .addCommand("trsync_set_timeout oid=%c clock=%u")
          .addResponse("trsync_state oid=%c can_trigger=%c trigger_reason=%c clock=%u")
          .addCommand("trsync_trigger oid=%c reason=%c")
          .addCommand("stepper_stop_on_trigger oid=%c trsync_oid=%c")
          .addCommand("config_trsync oid=%c");

    // SPI — formats match upstream firmware DECL_COMMAND strings
    // (src/spicmds.c, src/spi_software.c @ ce7002b).
    config.addCommand("config_spi_without_cs oid=%c")
          .addCommand("config_spi oid=%c pin=%u cs_active_high=%c")
          .addCommand("spi_set_bus oid=%c spi_bus=%u mode=%u rate=%u")
          .addCommand("spi_set_sw_bus oid=%c miso_pin=%u mosi_pin=%u"
                      " sclk_pin=%u mode=%u pulse_ticks=%u")
          .addCommand("config_spi_shutdown oid=%c spi_oid=%c"
                      " shutdown_msg=%*s")
          .addCommand("spi_send oid=%c data=%*s")
          .addCommand("spi_transfer oid=%c data=%*s")
          .addResponse("spi_transfer_response oid=%c response=%*s");

    // I2C — upstream firmware only has the combined i2c_transfer command
    // (src/i2ccmds.c, src/i2c_software.c @ ce7002b); the host falls back
    // to it when the newer split i2c_read/i2c_write commands are absent.
    config.addCommand("config_i2c oid=%c")
          .addCommand("i2c_set_bus oid=%c i2c_bus=%u rate=%u address=%u")
          .addCommand("i2c_set_sw_bus oid=%c scl_pin=%u sda_pin=%u"
                      " pulse_ticks=%u address=%u")
          .addCommand("i2c_transfer oid=%c write=%*s read_len=%u")
          .addResponse("i2c_response oid=%c i2c_bus_status=%c"
                       " response=%*s");
    // src/i2ccmds.c DECL_ENUMERATIONs — values from src/i2ccmds.h.
    config.addEnumValue("i2c_bus_status", "SUCCESS", 0);
    config.addEnumValue("i2c_bus_status", "NACK", 1);
    config.addEnumValue("i2c_bus_status", "BUS_TIMEOUT", 2);
    config.addEnumValue("i2c_bus_status", "START_NACK", 3);
    config.addEnumValue("i2c_bus_status", "START_READ_NACK", 4);

    // DS18B20 1-Wire temperature sensor — upstream firmware
    // src/onewire.c (dict ids -6/-7/149).
    config.addCommand("config_ds18b20 oid=%c serial=%*s"
                      " max_error_count=%c")
          .addCommand("query_ds18b20 oid=%c clock=%u rest_ticks=%u"
                      " min_value=%i max_value=%i")
          .addResponse("ds18b20_result oid=%c next_clock=%u value=%i"
                       " fault=%u");

    // SPI thermocouple/RTD temperature sensors — upstream firmware
    // src/thermocouple.c (dict ids 70/71/144); the MCU performs the
    // SPI transactions and streams thermocouple_result frames.
    config.addCommand("config_thermocouple oid=%c spi_oid=%c"
                      " thermocouple_type=%c")
          .addCommand("query_thermocouple oid=%c clock=%u rest_ticks=%u"
                      " min_value=%u max_value=%u max_invalid_count=%c")
          .addResponse("thermocouple_result oid=%c next_clock=%u"
                       " value=%u fault=%c");
    config.addEnumValue("thermocouple_type", "MAX31855", 0);
    config.addEnumValue("thermocouple_type", "MAX31856", 1);
    config.addEnumValue("thermocouple_type", "MAX31865", 2);
    config.addEnumValue("thermocouple_type", "MAX6675", 3);

    // Analog in
    config.addCommand("config_analog_in oid=%c pin=%u")
          .addCommand("query_analog_in oid=%c clock=%u sample_ticks=%u sample_count=%c rest_ticks=%u bytes_per_report=%c min_value=%hu max_value=%hu range_check_count=%c")
          .addResponse("analog_in_state oid=%c next_clock=%u values=%*s");

    // LED / Neopixel — upstream firmware src/neopixel.c DECL_COMMANDs
    // @ ce7002b (the host looks update/send up by exact format string).
    config.addCommand("config_neopixel oid=%c pin=%u data_size=%hu"
                      " bit_max_ticks=%u reset_min_ticks=%u")
          .addCommand("neopixel_update oid=%c pos=%hu data=%*s")
          .addCommand("neopixel_send oid=%c")
          .addResponse("neopixel_result oid=%c success=%c");

    // Buttons — upstream firmware src/buttons.c DECL_COMMANDs.
    config.addCommand("config_buttons oid=%c button_count=%c")
          .addCommand("buttons_add oid=%c pos=%c pin=%u pull_up=%c")
          .addCommand("buttons_query oid=%c clock=%u rest_ticks=%u"
                      " retransmit_count=%c invert=%c")
          .addCommand("buttons_ack oid=%c count=%c")
          .addResponse("buttons_state oid=%c ack_count=%c state=%*s");

    // Fan
    config.addCommand("set_fan_speed oid=%c speed=%hu")
          .addCommand("config_fan oid=%c pin=%u");

    // Sensor
    config.addCommand("query_sensor oid=%c")
          .addResponse("sensor_result oid=%c value=%hu");

    // Pulse counter
    config.addCommand("pulse_counter_query oid=%c")
          .addResponse("pulse_counter_result oid=%c count=%i")
          .addCommand("config_pulse_counter oid=%c pin=%u");

    // Bulk accelerometer sensors (KLIPPY-061) — upstream firmware
    // src/sensor_{adxl345,bmi160,icm20948,lis2dw,mpu9250}.c @ ce7002b.
    // All chips stream samples via sensor_bulk_data and answer their
    // query_*_status command with sensor_bulk_status.
    config.addResponse("sensor_bulk_data oid=%c sequence=%hu data=%*s")
          .addResponse("sensor_bulk_status oid=%c clock=%u query_ticks=%u"
                       " next_sequence=%hu buffered=%u"
                       " possible_overflows=%hu");

    // ADXL345 (SPI only)
    config.addCommand("config_adxl345 oid=%c spi_oid=%c")
          .addCommand("query_adxl345 oid=%c rest_ticks=%u")
          .addCommand("query_adxl345_status oid=%c");

    // BMI160 (SPI or I2C, selected by bus_oid_type)
    config.addCommand("config_bmi160 oid=%c bus_oid=%c"
                      " bus_oid_type=%c")
          .addCommand("query_bmi160 oid=%c rest_ticks=%u")
          .addCommand("query_bmi160_status oid=%c");

    // ICM20948 (I2C only)
    config.addCommand("config_icm20948 oid=%c i2c_oid=%c")
          .addCommand("query_icm20948 oid=%c rest_ticks=%u")
          .addCommand("query_icm20948_status oid=%c");

    // LIS2DW / LIS3DH (SPI or I2C, selected by bus_oid_type +
    // lis_chip_type)
    config.addCommand("config_lis2dw oid=%c bus_oid=%c"
                      " bus_oid_type=%c lis_chip_type=%c")
          .addCommand("query_lis2dw oid=%c rest_ticks=%u")
          .addCommand("query_lis2dw_status oid=%c");

    // MPU9250 (I2C only)
    config.addCommand("config_mpu9250 oid=%c i2c_oid=%c")
          .addCommand("query_mpu9250 oid=%c rest_ticks=%u")
          .addCommand("query_mpu9250_status oid=%c");

    // LDC1612 inductive distance sensor — upstream firmware
    // src/sensor_ldc1612.c (dict ids -25..-29).  I2C carries the
    // register file; samples stream via sensor_bulk_data.
    config.addCommand("config_ldc1612 oid=%c i2c_oid=%c")
          .addCommand("config_ldc1612_with_intb oid=%c i2c_oid=%c"
                      " intb_pin=%c")
          .addCommand("ldc1612_attach_trigger_analog oid=%c"
                      " trigger_analog_oid=%c")
          .addCommand("query_ldc1612 oid=%c rest_ticks=%u")
          .addCommand("query_status_ldc1612 oid=%c");
    // src/sensor_ldc1612.c DECL_ENUMERATION.
    config.addEnumValue("ldc1612_error:", "SENSOR_REPORTS_ERROR", 0);
    config.addEnumValue("ldc1612_error:", "I2C_STATUS_ERROR", 1);
    config.addEnumValue("ldc1612_error:", "I2C_DATA_ERROR", 2);
    config.addEnumValue("ldc1612_error:", "INVALID_READ_DATA", 3);

    // ADS1220 24-bit SPI ADC — upstream src/sensor_ads1220.c.
    config.addCommand("config_ads1220 oid=%c spi_oid=%c"
                      " data_ready_pin=%u")
          .addCommand("query_ads1220 oid=%c rest_ticks=%u")
          .addCommand("query_ads1220_status oid=%c")
          .addCommand("ads1220_attach_trigger_analog oid=%c"
                      " trigger_analog_oid=%c");

    // ADS131M02/M04 multi-channel SPI ADC — upstream
    // src/sensor_ads131m0x.c.
    config.addCommand("config_ads131m0x oid=%c spi_oid=%c channel=%c"
                      " num_channels=%c data_ready_pin=%u")
          .addCommand("query_ads131m0x oid=%c rest_ticks=%u")
          .addCommand("query_ads131m0x_status oid=%c")
          .addCommand("ads131m0x_attach_trigger_analog oid=%c"
                      " trigger_analog_oid=%c");
    config.addEnumValue("ads131m0x_error:", "SENSOR_ERROR_CRC", 1);
    config.addEnumValue("ads131m0x_error:", "SENSOR_ERROR_RESET", 2);

    // HX71x load-cell ADC — upstream src/sensor_hx71x.c.
    config.addCommand("config_hx71x oid=%c gain_channel=%c dout_pin=%u"
                      " sclk_pin=%u")
          .addCommand("query_hx71x oid=%c rest_ticks=%u")
          .addCommand("query_hx71x_status oid=%c")
          .addCommand("hx71x_attach_trigger_analog oid=%c"
                      " trigger_analog_oid=%c");

    // MCU analog-in trigger attachment (analog_in.c).
    config.addCommand("analog_in_attach_trigger_analog oid=%c"
                      " trigger_analog_oid=%c");

    // Trigger-analog + SOS filter — upstream src/trigger_analog.c,
    // src/sos_filter.c (dict ids -12..-21, 148).  Used by
    // probe_eddy_current's descend/tap probe sessions.
    config.addCommand("config_sos_filter oid=%c max_sections=%c")
          .addCommand("sos_filter_set_section oid=%c section_idx=%c"
                      " sos0=%i sos1=%i sos2=%i sos3=%i sos4=%i")
          .addCommand("sos_filter_set_state oid=%c section_idx=%c"
                      " state0=%i state1=%i")
          .addCommand("sos_filter_set_offset_scale oid=%c offset=%i"
                      " scale=%i scale_frac_bits=%c auto_offset=%c")
          .addCommand("sos_filter_set_active oid=%c n_sections=%c"
                      " coeff_frac_bits=%c")
          .addCommand("config_trigger_analog oid=%c sos_filter_oid=%c")
          .addCommand("trigger_analog_set_trigger oid=%c"
                      " trigger_analog_type=%c trigger_value=%i")
          .addCommand("trigger_analog_set_raw_range oid=%c raw_min=%i"
                      " raw_max=%i")
          .addCommand("trigger_analog_home oid=%c trsync_oid=%c"
                      " trigger_reason=%c error_reason=%c clock=%u"
                      " monitor_ticks=%u monitor_max=%u")
          .addCommand("trigger_analog_query_state oid=%c")
          .addResponse("trigger_analog_state oid=%c homing=%c"
                       " homing_clock=%u");
    config.addEnumValue("trigger_analog_type", "abs_ge", 0);
    config.addEnumValue("trigger_analog_type", "gt", 1);
    config.addEnumValue("trigger_analog_type", "diff_peak_gt", 2);
    config.addEnumValue("trigger_analog_error:", "RAW_RANGE", 0);
    config.addEnumValue("trigger_analog_error:", "OVERFLOW", 1);
    config.addEnumValue("trigger_analog_error:", "MONITOR", 2);
    config.addEnumValue("trigger_analog_error:", "SENSOR_SPECIFIC", 3);

    // SPI angle sensors (AS5047D/A1333/TLE5012B/MT6816/MT6826S) —
    // upstream src/spi_angle.c.
    config.addCommand("config_spi_angle oid=%c spi_oid=%c"
                      " spi_angle_type=%c")
          .addCommand("query_spi_angle oid=%c clock=%u rest_ticks=%u"
                      " time_shift=%c")
          .addCommand("spi_angle_transfer oid=%c data=%*s")
          .addResponse("spi_angle_transfer_response oid=%c clock=%u"
                       " response=%*s");
    config.addEnumValue("spi_angle_type", "a1333", 0);
    config.addEnumValue("spi_angle_type", "as5047d", 1);
    config.addEnumValue("spi_angle_type", "tle5012b", 2);
    config.addEnumValue("spi_angle_type", "mt6816", 3);
    config.addEnumValue("spi_angle_type", "mt6826s", 4);

    // TMC UART — upstream tmcuart command set (src/tmcuart.c @ ce7002b).
    config.addCommand("config_tmcuart oid=%c rx_pin=%u pull_up=%c"
                      " tx_pin=%u bit_time=%u")
          .addCommand("tmcuart_send oid=%c write=%*s read=%c")
          .addResponse("tmcuart_response oid=%c read=%*s");

    // Constants
    config.addConstant("CLOCK_FREQ", static_cast<int64_t>(clockFreqHz));
    // src/*/adc.c DECL_CONSTANT — 12-bit ADC full scale (the common
    // case; hc32f460 derives it from ADC1_PRECISION).
    config.addConstant("ADC_MAX", 4095);
    // src/*/hard_pwm.c DECL_CONSTANT("PWM_MAX", MAX_PWM) — the common
    // 15-bit timer full scale (stm32/linux/hc32f460/rp2040 all use
    // 1 << 15; avr uses 255).
    config.addConstant("PWM_MAX", 32768);
    // Float constants travel as strings (ConstantValue has no double).
    config.addConstantString("STATS_SUMSQ_BASE", "0.000256");
    config.addConstant("STEPPER_BOTH_EDGE", 1);
    config.addConstantString("MCU", "tether_klipper");

    // Standard enumerations
    config.addEnumRange("pin", "PA0", 0, 16);
    config.addEnumRange("pin", "PB0", 16, 16);
    config.addEnumRange("pin", "PC0", 32, 16);
    config.addEnumRange("pin", "PD0", 48, 16);
    config.addEnumRange("pin", "PE0", 64, 16);
    config.addEnumRange("pin", "PF0", 80, 16);
    config.addEnumRange("pin", "PG0", 96, 16);
    // RP2040-style gpio names (sim dictionary only — real firmware
    // dictionaries carry the port's own numbering).
    config.addEnumRange("pin", "gpio0", 112, 30);
    config.addEnumValue("spi_bus", "spi1", 0);
    config.addEnumValue("spi_bus", "spi2", 1);
    config.addEnumValue("spi_bus", "spi3", 2);
    // sensor_*.c DECL_ENUMERATION: bus type and LIS chip select.
    config.addEnumValue("bus_oid_type", "spi", 0);
    config.addEnumValue("bus_oid_type", "i2c", 1);
    config.addEnumValue("lis_chip_type", "LIS2DW", 0);
    config.addEnumValue("lis_chip_type", "LIS3DH", 1);

    return config;
}

/**
 * @brief Register the posdrive command/response set (direct position +
 *        velocity feedforward servo drives, MetexonKlipper posdrive
 *        protocol - see docs/Posdrive_Protocol.md there).
 *
 * Mixed operation with step/dir steppers is inherent: both command sets
 * can be registered on the same device, and the host selects per axis via
 * its drive_mode configuration.
 *
 * @param config The config builder to populate.
 * @return The config builder (for chaining).
 */
inline KlipperConfig& withPosdriveCommands(KlipperConfig& config) {
    config.addCommand("config_posdrive oid=%c underrun_ticks=%u")
          .addCommand("queue_posdrive oid=%c clock=%u count=%c data=%*s")
          .addCommand("reset_posdrive_clock oid=%c clock=%u pos=%i")
          .addCommand("posdrive_get_position oid=%c")
          .addResponse("posdrive_position oid=%c pos=%i")
          .addCommand("posdrive_get_queue oid=%c")
          .addResponse("posdrive_queue oid=%c last_clock=%u pos=%i count=%c");
    return config;
}

} // namespace tether::klipper::config
