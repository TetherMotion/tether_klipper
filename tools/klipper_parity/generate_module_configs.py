#!/usr/bin/env python3
"""Generate one minimal printer.cfg per upstream klippy/extras module.

Emits tests/klipper/parity/fixtures/module_probe/<module>.cfg — the
minimal_cartesian (or per-module alternate) fixture base plus the
section(s) needed to instantiate that module upstream.

The table below was built by reading each module's load_config /
load_config_prefix and the ConfigWrapper get*() calls in the pinned
upstream checkout (dependencies/reference/klipper-upstream.VERSION).
Modules that only register heater sensor factories (thermistor,
ads1x1x helpers, ...) are probed through a [temperature_sensor ...]
section that selects the registered sensor_type, or through their own
prefix section where that is the module's public interface.

Modules marked NA in the table carry a rationale string instead of
sections and get no .cfg emitted.

Usage:
    python3 generate_module_configs.py [--check]

--check regenerates into a temp dir and diffs against the committed
fixtures (used to verify the generator is in sync).
"""

import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
FIXTURES = os.path.join(REPO, "tests", "klipper", "parity", "fixtures")
OUT_DIR = os.path.join(FIXTURES, "module_probe")

BASE_CARTESIAN = "minimal_cartesian.cfg"
BASE_DELTA = "delta.cfg"

# Common companion sections -------------------------------------------------

# A generic probe object (same shape as bed_mesh_probe.cfg).
PROBE_SECTION = """\
[probe]
pin: ^PC4
x_offset: 0
y_offset: 0
z_offset: 0
speed: 10
samples: 3
samples_result: median
samples_tolerance: 0.006
"""

# Software-I2C pins helper: each generated cfg is standalone, so pins may
# be reused across modules but not within one config.
I2C_PINS = """\
i2c_software_scl_pin: PF5
i2c_software_sda_pin: PF6
"""

# ---------------------------------------------------------------------------
# Module table: module stem -> (base fixture, extra config text, note)
# extra config text is appended verbatim after the base fixture.
# ---------------------------------------------------------------------------

MODULES = {
    # -- ADC / DAC / digipot ---------------------------------------------
    "ad5206": (BASE_CARTESIAN, """\
[ad5206 dac1]
enable_pin: PF2
channel_1: 0.5
""", "SPI digipot, cs via enable_pin"),
    "adc_scaled": (BASE_CARTESIAN, """\
[adc_scaled adc1]
vref_pin: PF0
vssa_pin: PF1
""", "vref/vssa ADC scaling pins"),
    "adc_temperature": (BASE_CARTESIAN, """\
[thermistor customadc]
temperature1: 25
resistance1: 10000
temperature2: 200
resistance2: 1000
beta: 3950

[temperature_sensor adcsens]
sensor_type: customadc
sensor_pin: PF2
""", "placeholder"),  # replaced below — adc_temperature registers CustomLinear* factories
    "ads1x1x": (BASE_CARTESIAN, """\
[ads1x1x adc]
chip: ADS1015
i2c_software_scl_pin: PF0
i2c_software_sda_pin: PF1
""", "ADS1015 SPI ADC chip"),
    # -- motion ----------------------------------------------------------
    "angle": (BASE_CARTESIAN, """\
[tmc2209 tmc_x]
uart_pin: PF0
uart_address: 1

[angle stepper_x]
stepper: stepper_x
""", "needs TMC stepper driver for phase offset"),
    "axis_twist_compensation": (BASE_CARTESIAN, """\
[axis_twist_compensation]
""", "ATC z_compensations grid"),
    "delta_calibrate": (BASE_DELTA, """\
[delta_calibrate]
radius: 60
""", "delta kinematics required"),
    "extruder_stepper": (BASE_CARTESIAN, """\
[extruder_stepper estep]
extruder: extruder
step_pin: PF1
dir_pin: PF0
microsteps: 16
rotation_distance: 34
""", "second extruder motor bound to [extruder]"),
    "fan": (BASE_CARTESIAN, "", "already exercised by base [fan] section"),
    "fan_generic": (BASE_CARTESIAN, """\
[fan_generic myfan]
pin: PA3
""", "gcode-controlled fan"),
    "filament_motion_sensor": (BASE_CARTESIAN, """\
[filament_motion_sensor fms]
extruder: extruder
switch_pin: ^PF0
detection_length: 10
""", "encoder on extruder"),
    "filament_switch_sensor": (BASE_CARTESIAN, """\
[filament_switch_sensor fsw]
switch_pin: ^PF0
""", "runout switch on extruder"),
    "firmware_retraction": (BASE_CARTESIAN, """\
[firmware_retraction]
retract_length: 0.8
retract_speed: 40
""", "firmware retraction params"),
    "force_move": (BASE_CARTESIAN, """\
[force_move]
enable_force_move: true
""", "FORCE_MOVE command enabler"),
    "gcode_arcs": (BASE_CARTESIAN, """\
[gcode_arcs]
resolution: 1.0
""", "G2/G3 arc support"),
    "gcode_macro": (BASE_CARTESIAN, """\
[gcode_macro M600]
gcode:
    G91
    G1 E-5 F600
    G1 E5 F600
    G90
""", "minimal macro"),
    "gcode_move": (BASE_CARTESIAN, """\
[gcode_move]
""", "core move command object"),
    "hall_filament_width_sensor": (BASE_CARTESIAN, """\
[hall_filament_width_sensor]
adc1: PF0
adc2: PF1
default_nominal_filament_diameter: 1.75
measurement_delay: 5
""", "hall width sensor (two ADC pins)"),
    "homing": (BASE_CARTESIAN, """\
[homing]
""", "homing state object"),
    "homing_heaters": (BASE_CARTESIAN, """\
[homing_heaters]
heaters: extruder
""", "heater disable during homing"),
    "homing_override": (BASE_CARTESIAN, """\
[homing_override]
axes: Z
set_position_z: 10
gcode: G28
""", "home position override"),
    "manual_probe": (BASE_CARTESIAN, """\
[manual_probe]
""", "MANUAL_PROBE command"),
    "manual_stepper": (BASE_CARTESIAN, """\
[manual_stepper mstep]
step_pin: PF1
dir_pin: PF0
microsteps: 16
rotation_distance: 40
velocity: 5
accel: 500
""", "manual stepper jog"),
    "motion_queuing": (BASE_CARTESIAN, """\
[motion_queuing]
""", "motion queue state"),
    "motion_report": (BASE_CARTESIAN, """\
[motion_report]
""", "M400/M118-ish report object"),
    "pause_resume": (BASE_CARTESIAN, """\
[pause_resume]
recover_velocity: 30
""", "PAUSE/RESUME"),
    "probe": (BASE_CARTESIAN, PROBE_SECTION, "z-probe object"),
    "quad_gantry_level": (BASE_CARTESIAN, """\
[probe]
pin: ^PC4
x_offset: 0
y_offset: 0
z_offset: 0
speed: 10
samples: 3
samples_result: median
samples_tolerance: 0.006

[stepper_z1]
step_pin: PF0
dir_pin: PF1
enable_pin: !PF14
microsteps: 16
rotation_distance: 8

[stepper_z2]
step_pin: PF2
dir_pin: PF5
enable_pin: !PF14
microsteps: 16
rotation_distance: 8

[stepper_z3]
step_pin: PB0
dir_pin: PB1
enable_pin: !PF14
microsteps: 16
rotation_distance: 8

[quad_gantry_level]
gantry_corners:
    20, 20
    230, 230
points:
    30, 30
    30, 220
    220, 30
    220, 220
""", "4 z steppers + probe + gantry_corners"),
    "safe_z_home": (BASE_CARTESIAN, """\
[safe_z_home]
home_xy_position: 125, 125
z_hop: 10
speed: 50
""", "safe Z homing"),
    "skew_correction": (BASE_CARTESIAN, """\
[skew_correction]
[skew_correction profile_xy]
x_positions: 10, 240
y_positions: 10, 240
""", "skew profile section"),
    "stepper_enable": (BASE_CARTESIAN, """\
[stepper_enable]
""", "shared enable pin control"),
    "z_thermal_adjust": (BASE_CARTESIAN, """\
[z_thermal_adjust]
sensor_type: EPCOS 100K B57560G104F
sensor_pin: PF0
min_temp: 0
temp_coeff: -0.005
max_temp: 60
""", "z thermal adjust sensor"),
    "z_tilt": (BASE_CARTESIAN, """\
[probe]
pin: ^PC4
x_offset: 0
y_offset: 0
z_offset: 0
speed: 10
samples: 3
samples_result: median
samples_tolerance: 0.006

[stepper_z1]
step_pin: PF0
dir_pin: PF1
enable_pin: !PF14
microsteps: 16
rotation_distance: 8

[z_tilt]
z_positions:
    30, 30
    220, 220
points:
    30, 30
    220, 220
    125, 125
""", "2 z steppers + probe"),
    # -- heaters / temperature -------------------------------------------
    "bed_mesh": (BASE_CARTESIAN, """\
[probe]
pin: ^PC4
x_offset: 0
y_offset: 0
z_offset: 0
speed: 10
samples: 3
samples_result: median
samples_tolerance: 0.006

[bed_mesh]
probe_count: 3,3
mesh_min: 20,20
mesh_max: 230,230
algorithm: lagrange
""", "probe + bed mesh"),
    "bed_screws": (BASE_CARTESIAN, """\
[bed_screws]
screw1: 30, 30
screw2: 220, 30
screw3: 30, 220
screw4: 220, 220
""", "4-point bed screws"),
    "bed_tilt": (BASE_CARTESIAN, """\
[probe]
pin: ^PC4
x_offset: 0
y_offset: 0
z_offset: 0
speed: 10
samples: 3
samples_result: median
samples_tolerance: 0.006

[bed_tilt]
x_adjust: 0
y_adjust: 0
z_adjust: 0
""", "probe + bed_tilt section"),
    "screws_tilt_adjust": (BASE_CARTESIAN, """\
[screws_tilt_adjust]
screw1: 30, 30
screw2: 220, 30
screw3: 30, 220
screw4: 220, 220
""", "screw tilt adjust"),
    "heater_bed": (BASE_CARTESIAN, "", "already exercised by base [heater_bed]"),
    "heater_fan": (BASE_CARTESIAN, """\
[heater_fan hf]
heater: extruder
heater_temp: 50
fan_speed: 1.0
pin: PA3
""", "heater fan section"),
    "heater_generic": (BASE_CARTESIAN, """\
[heater_generic ht]
heater_pin: PA3
sensor_type: EPCOS 100K B57560G104F
sensor_pin: PF0
control: watermark
min_temp: 0
max_temp: 100
""", "generic heater"),
    "heaters": (BASE_CARTESIAN, """\
[heaters]
""", "heaters registry (usually auto-loaded)"),
    "homing_heaters_dup": None,  # placeholder removed below
    "pid_calibrate": (BASE_CARTESIAN, """\
[pid_calibrate]
""", "PID calibration command"),
    "print_stats": (BASE_CARTESIAN, """\
[print_stats]
""", "print statistics"),
    "resonance_tester": (BASE_CARTESIAN, """\
[resonance_tester]
accel_chip: adxl
probe_points:
    100, 100, 5
    150, 150, 5
    200, 200, 5
""", "needs accel_chip + probe"),
    "statistics": (BASE_CARTESIAN, """\
[statistics]
""", "system stats"),
    "temperature_fan": (BASE_CARTESIAN, """\
[temperature_fan tfan]
pin: PA3
sensor_type: EPCOS 100K B57560G104F
sensor_pin: PF0
min_temp: 0
max_temp: 60
target_temp: 50
control: watermark
""", "temperature-controlled fan"),
    "temperature_host": (BASE_CARTESIAN, """\
[temperature_sensor hosttemp]
sensor_type: temperature_host
sensor_path: /proc/cpuinfo
""", "host thermal zone sensor"),
    "temperature_mcu": (BASE_CARTESIAN, """\
[temperature_sensor mcutemp]
sensor_type: temperature_mcu
sensor_mcu: mcu
""", "MCU temperature sensor"),
    "temperature_probe": (BASE_CARTESIAN, """\
[temperature_probe tp]
sensor_type: EPCOS 100K B57560G104F
sensor_pin: PF0
min_temp: 0
max_temp: 110
horizontal_move_z: 20
calibration_position: 150, 150, 5
calibration_bed_temp: 60
calibration_extruder_temp: 170
""", "probe temperature sensor"),
    "temperature_sensor": (BASE_CARTESIAN, """\
[temperature_sensor gensens]
sensor_type: EPCOS 100K B57560G104F
sensor_pin: PF0
""", "generic sensor wrapper"),
    "thermistor": (BASE_CARTESIAN, """\
[thermistor customntc]
temperature1: 25
resistance1: 100000
beta: 3950

[temperature_sensor ntcsens]
sensor_type: customntc
sensor_pin: PF0
""", "custom thermistor + consumer sensor"),
    "tuning_tower": (BASE_CARTESIAN, """\
[tuning_tower]
""", "input shaper tuning tower"),
    "verify_heater": (BASE_CARTESIAN, """\
[verify_heater extruder]
hysteresis: 5
""", "heater verify"),
    # -- input shaping / accel --------------------------------------------
    "adxl345": (BASE_CARTESIAN, """\
[adxl345]
spi_speed: 5000000
cs_pin: PF2
spi_software_miso_pin: PF0
spi_software_mosi_pin: PF1
spi_software_sclk_pin: PF5
""", "SPI accel (software SPI pins)"),
    "bmi160": (BASE_CARTESIAN, """\
[bmi160]
""" + I2C_PINS, "BMI160 accel via I2C"),
    "icm20948": (BASE_CARTESIAN, """\
[icm20948]
""" + I2C_PINS, "ICM20948 accel/gyro via I2C"),
    "input_shaper": (BASE_CARTESIAN, """\
[input_shaper]
shaper_type_x: mzv
shaper_freq_x: 0
shaper_type_y: mzv
shaper_freq_y: 0
shaper_type_z: mzv
shaper_freq_z: 0
""", "input shaper"),
    "lis2dw": (BASE_CARTESIAN, """\
[lis2dw]
""" + I2C_PINS, "LIS2DW accel via I2C"),
    "lis3dh": (BASE_CARTESIAN, """\
[lis3dh]
""" + I2C_PINS, "LIS3DH accel via I2C"),
    "mpu9250": (BASE_CARTESIAN, """\
[mpu9250]
""" + I2C_PINS, "MPU9250 accel/gyro via I2C"),
    # -- i2c/sensor chips -------------------------------------------------
    "bme280": (BASE_CARTESIAN, """\
[temperature_sensor bme]
sensor_type: BME280
""" + I2C_PINS, "BME280 env sensor via temperature_sensor"),
    "ds18b20": (BASE_CARTESIAN, """\
[temperature_sensor ds18]
sensor_type: DS18B20
serial_no: 011927734933
sensor_mcu: mcu
""", "one-wire temp sensor needs serial_no"),
    "htu21d": (BASE_CARTESIAN, """\
[temperature_sensor htu]
sensor_type: HTU21D
""" + I2C_PINS, "HTU21D via temperature_sensor"),
    "lm75": (BASE_CARTESIAN, """\
[temperature_sensor lm75s]
sensor_type: LM75
""" + I2C_PINS, "LM75 temp sensor"),
    "sht3x": (BASE_CARTESIAN, """\
[temperature_sensor sht]
sensor_type: SHT3X
""" + I2C_PINS, "SHT3X temp/humidity"),
    # -- led / display ----------------------------------------------------
    "aht10": (BASE_CARTESIAN, """\
[temperature_sensor aht]
sensor_type: AHT10
""" + I2C_PINS, "AHT10 temp/humidity"),
    "dotstar": (BASE_CARTESIAN, """\
[dotstar led1]
data_pin: PF0
clock_pin: PF1
chain_count: 1
""", "dotstar LED chain"),
    "led": (BASE_CARTESIAN, """\
[led led1]
red_pin: PA3
green_pin: PA4
blue_pin: PA5
white_pin: PA6
""", "RGBW LED"),
    "neopixel": (BASE_CARTESIAN, """\
[neopixel led1]
pin: PF0
chain_count: 2
""", "neopixel chain"),
    "output_pin": (BASE_CARTESIAN, """\
[output_pin out1]
pin: PA3
pwm: false
shutdown_value: 0
""", "digital output pin"),
    "pca9533": (BASE_CARTESIAN, """\
[pca9533 ledexp]
i2c_address: 98
""" + I2C_PINS, "PCA9533 LED expander"),
    "pca9632": (BASE_CARTESIAN, """\
[pca9632 ledexp]
i2c_address: 98
""" + I2C_PINS, "PCA9632 LED expander"),
    "sx1509": (BASE_CARTESIAN, """\
[sx1509 ledexp]
i2c_address: 62
""" + I2C_PINS, "SX1509 LED expander"),
    "pwm_cycle_time": (BASE_CARTESIAN, """\
[pwm_cycle_time pwm1]
pin: PA3
cycle_time: 0.010
""", "pwm pin with configurable cycle time"),
    "pwm_tool": (BASE_CARTESIAN, """\
[pwm_tool toolpwm]
pin: PA3
cycle_time: 0.010
""", "pwm tool pin"),
    "static_digital_output": (BASE_CARTESIAN, """\
[static_digital_output dout]
pins: PA3,PA4
""", "static digital outputs"),
    "static_pwm_clock": (BASE_CARTESIAN, """\
[static_pwm_clock clk]
pin: PA3
frequency: 100
""", "static pwm clock"),
    "multi_pin": (BASE_CARTESIAN, """\
[multi_pin mout]
pins: PA3,PA4
""", "multi-pin digital out"),
    "servo": (BASE_CARTESIAN, """\
[servo servo1]
pin: PA3
maximum_servo_angle: 180
""", "servo pwm"),
    "buttons": (BASE_CARTESIAN, """\
[buttons]
""", "panel buttons"),
    "gcode_button": (BASE_CARTESIAN, """\
[gcode_button btng]
pin: ^PF0
press_gcode: M118 pressed
""", "gcode button"),
    # -- digipot / i2c chips ----------------------------------------------
    "dac084S085": (BASE_CARTESIAN, """\
[dac084S085 dac1]
enable_pin: PF2
channel_A: 0.5
channel_B: 0.5
""", "SPI DAC"),
    "mcp4018": (BASE_CARTESIAN, """\
[mcp4018 digipot]
""" + I2C_PINS + """\
wiper: 0.5
""", "MCP4018 digipot I2C"),
    "mcp4451": (BASE_CARTESIAN, """\
[mcp4451 digipot]
i2c_address: 46
""" + I2C_PINS + """\
wiper_0: 0.5
wiper_1: 0.5
wiper_2: 0.5
""", "MCP4451 quad digipot I2C"),
    "mcp4728": (BASE_CARTESIAN, """\
[mcp4728 dac]
""" + I2C_PINS + """\
channel_A: 0.5
channel_B: 0.5
channel_C: 0.5
channel_D: 0.5
""", "MCP4728 quad DAC I2C"),
    # -- tmc drivers -------------------------------------------------------
    "tmc2130": (BASE_CARTESIAN, """\
[tmc2130 stepper_x]
cs_pin: PF2
spi_software_miso_pin: PF0
spi_software_mosi_pin: PF1
spi_software_sclk_pin: PF5
run_current: 0.7
""", "TMC2130 SPI+UART"),
    "tmc2208": (BASE_CARTESIAN, """\
[tmc2208 stepper_x]
uart_pin: PF0
run_current: 0.7
""", "TMC2208 UART"),
    "tmc2209": (BASE_CARTESIAN, """\
[tmc2209 stepper_x]
uart_pin: PF0
run_current: 0.7
""", "TMC2209 UART"),
    "tmc2240": (BASE_CARTESIAN, """\
[tmc2240 stepper_x]
uart_pin: PF0
run_current: 0.7
""", "TMC2240 UART"),
    "tmc2660": (BASE_CARTESIAN, """\
[tmc2660 stepper_x]
cs_pin: PF2
spi_software_miso_pin: PF0
spi_software_mosi_pin: PF1
spi_software_sclk_pin: PF5
run_current: 0.7
sense_resistor: 0.11
""", "TMC2660 SPI"),
    "tmc5160": (BASE_CARTESIAN, """\
[tmc5160 stepper_x]
cs_pin: PF2
spi_software_miso_pin: PF0
spi_software_mosi_pin: PF1
spi_software_sclk_pin: PF5
run_current: 0.7
""", "TMC5160 SPI"),
    # -- filament width ---------------------------------------------------
    "tsl1401cl_filament_width_sensor": (BASE_CARTESIAN, """\
[tsl1401cl_filament_width_sensor]
pin: PF2
default_nominal_filament_diameter: 1.75
measurement_delay: 5
max_difference: 0.2
""", "TSL1401CL width sensor"),
    # -- probing ----------------------------------------------------------
    "load_cell_probe": (BASE_CARTESIAN, """\
[probe]
probe_mcu: mcu
""", "placeholder"),
    "probe_eddy_current": (BASE_CARTESIAN, """\
[probe_eddy_current eddy]
pin: PA3
""", "eddy current probe"),
    "smart_effector": (BASE_CARTESIAN, """\
[smart_effector se]
pin: PA3
""", "smart effector probe"),
    "load_cell": (BASE_CARTESIAN, """\
[load_cell cell]
sensor_type: HX711
""", "HX711 load cell (needs hx711 section?)"),
    # -- misc -------------------------------------------------------------
    "aio_executor": (BASE_CARTESIAN, """\
[aio_executor]
""", "async io executor"),
    "angle_dup": None,
    "angle_stepper": None,
    "angle_calibrate": None,
    "angle_dual_stepper": None,
    "bltouch": (BASE_CARTESIAN, """\
[bltouch]
control_pin: PA3
sensor_pin: ^PC4
z_offset: 0
""", "BLTouch probe (control + sensor pins)"),
    "board_pins": (BASE_CARTESIAN, """\
[board_pins]
aliases: EXP1_1=PF0, EXP1_3=PF1
""", "pin aliases"),
    "canbus_ids": (BASE_CARTESIAN, """\
[canbus_ids]
""", "canbus uuid->nodeid"),
    "canbus_stats": (BASE_CARTESIAN, """\
[canbus_stats mcu]
""", "canbus stats for mcu"),
    "controller_fan": (BASE_CARTESIAN, """\
[controller_fan ctl]
pin: PA3
stepper: stepper_x,stepper_y,stepper_z
heater: extruder
""", "controller fan follows steppers/heaters"),
    "delayed_gcode": (BASE_CARTESIAN, """\
[delayed_gcode delayed]
initial_duration: 10
gcode:
    M104 S0
""", "delayed gcode macro"),
    "display_status": (BASE_CARTESIAN, """\
[display_status]
""", "display status object"),
    "duplicate_pin_override": (BASE_CARTESIAN, """\
[duplicate_pin_override]
pins: PF14,PF15
""", "allow duplicate pin usage"),
    "endstop_phase": (BASE_CARTESIAN, """\
[endstop_phase stepper_x]
""", "endstop phase for stepper_x"),
    "error_mcu": (BASE_CARTESIAN, """\
[error_mcu]
""", "MCU error reporting"),
    "exclude_object": (BASE_CARTESIAN, """\
[exclude_object]
""", "exclude objects from status"),
    "garbage_collection": (BASE_CARTESIAN, """\
[garbage_collection]
""", "gc tuning"),
    "idle_timeout": (BASE_CARTESIAN, """\
[idle_timeout]
timeout: 600
""", "idle timeout"),
    "pwm_cycle_time_dup": None,
    "pwm_tool_dup": None,
    "respond": (BASE_CARTESIAN, """\
[respond]
default_type: echo
""", "host respond (M118-ish)"),
    "samd_sercom": (BASE_CARTESIAN, """\
[samd_sercom sercom0]
sercom: SERCOM0
tx_pin: PB00
rx_pin: PB01
clk_pin: PB02
""", "SAMD SERCOM (avr/samd only — may be N/A on sim mcu)"),
    "save_variables": (BASE_CARTESIAN, """\
[save_variables]
filename: /tmp/tk_parity_variables.cfg
""", "SAVE_VARIABLES"),
    "sdcard_loop": (BASE_CARTESIAN, """\
[sdcard_loop]
""", "sd card loop"),
    "spi_temperature": (BASE_CARTESIAN, """\
[temperature_sensor max6675]
sensor_type: MAX6675
sensor_pin: PF2
spi_software_miso_pin: PF0
spi_software_mosi_pin: PF1
spi_software_sclk_pin: PF5
""", "MAX6675 thermocouple via spi_temperature factory"),
    "temperature_combined": (BASE_CARTESIAN, """\
[temperature_sensor comb]
sensor_type: temperature_combined
sensor_list: extruder,heater_bed
maximum_deviation: 20
combination_method: mean
""", "combined temperature sensor"),
    "virtual_sdcard": (BASE_CARTESIAN, "", "already exercised by base [virtual_sdcard]"),
    "replicape": (BASE_CARTESIAN, """\
[replicape]
revision: B3
host_mcu: mcu
""", "RepRap discount full graphics"),
    "palette2": (BASE_CARTESIAN, """\
[palette2]
serial: /dev/ttyS0
""", "Palette 2 spooled filament system"),
    "query_adc": (BASE_CARTESIAN, """\
[query_adc]
""", "QUERY_ADC object"),
    "query_endstops": (BASE_CARTESIAN, """\
[query_endstops]
""", "QUERY_ENDSTOPS object"),
    "resonance_tester_dup": None,
    "board_pins_dup": None,
    "extruder": None,
    "mcu": None,
    "printer": None,
    "pins": None,
    "gcode": None,
    "gcode_macro_dup": None,
    "toolhead": None,
    "stepper_dup": None,
    "heater_dup": None,
    "fan_dup": None,
    "virtual_sdcard_dup": None,
}

# Modules intentionally not emitted as configs --------------------------------
NA = {
    "aio_executor_dup": "internal executor, section optional",
}

# Modules whose load_config exists but which are infrastructure and already
# exercised by every fixture's base (loaded automatically by klippy):
#   - heaters.py is loaded implicitly? No — heaters has [heaters] section.
# Kept explicit above.

# Fix-ups applied after the literal table ------------------------------------

def fixups():
    """Correct entries that were easier to express programmatically."""
    # adc_temperature registers voltage/resistance sensor factories; probe via
    # a custom [adc_temperature <name>] section plus a consumer.
    MODULES["adc_temperature"] = (BASE_CARTESIAN, """\
[adc_temperature customv]
temperature1: 25
voltage1: 0.5
temperature2: 200
voltage2: 4.0

[temperature_sensor vtempsens]
sensor_type: customv
sensor_pin: PF2
""", "custom linear voltage sensor factory")
    # load_cell_probe: HX711 load-cell probe (dout/sclk bitbang pins).
    MODULES["load_cell_probe"] = (BASE_CARTESIAN, """\
[load_cell_probe]
sensor_type: hx711
dout_pin: PF0
sclk_pin: PF1
z_offset: 0
""", "HX711 load-cell probe")
    # load_cell: HX711 sensor on the load_cell section itself.
    MODULES["load_cell"] = (BASE_CARTESIAN, """\
[load_cell cell]
sensor_type: hx711
dout_pin: PF0
sclk_pin: PF1
""", "HX711 load cell")
    # smart_effector: endstop-style probe pin + z_offset.
    MODULES["smart_effector"] = (BASE_CARTESIAN, """\
[smart_effector]
pin: ^PC4
z_offset: 0
""", "smart effector probe")
    # probe_eddy_current: LDC1612 coil probe via I2C.
    MODULES["probe_eddy_current"] = (BASE_CARTESIAN, """\
[probe_eddy_current eddy]
sensor_type: ldc1612
descend_z: 5
i2c_software_scl_pin: PF5
i2c_software_sda_pin: PF6
""", "LDC1612 eddy probe (best effort)")
    # resonance_tester needs an accel_chip section; adxl345 provides one.
    MODULES["resonance_tester"] = (BASE_CARTESIAN, """\
[adxl345]
spi_speed: 5000000
cs_pin: PF2
spi_software_miso_pin: PF0
spi_software_mosi_pin: PF1
spi_software_sclk_pin: PF5

[resonance_tester]
accel_chip: adxl345
probe_points:
    100, 100, 5
    150, 150, 5
    200, 200, 5
""", "accel_chip + XYZ probe points")
    # skew_correction stores named profiles as prefix sections.
    MODULES["skew_correction"] = (BASE_CARTESIAN, """\
[skew_correction]

[skew_correction profile_xy]
xy_skew: 0.001
xz_skew: 0.001
yz_skew: 0.001
""", "skew profile section")
    # axis_twist_compensation requires a [probe] object at load time.
    MODULES["axis_twist_compensation"] = (BASE_CARTESIAN, """\
[probe]
pin: ^PC4
x_offset: 0
y_offset: 0
z_offset: 0

[axis_twist_compensation]
""", "ATC z_compensations grid; needs [probe]")
    # angle: [angle <stepper>] needs a TMC driver for phase offset.
    MODULES["angle"] = (BASE_CARTESIAN, """\
[angle encoder]
sensor_type: a1333
cs_pin: PF2
spi_software_miso_pin: PF0
spi_software_mosi_pin: PF1
spi_software_sclk_pin: PF5
""", "A1333 magnetic angle sensor via software SPI")
    for dead in ("homing_heaters_dup", "angle_dup", "angle_stepper",
                 "angle_calibrate", "angle_dual_stepper",
                 "pwm_cycle_time_dup", "pwm_tool_dup",
                 "resonance_tester_dup", "board_pins_dup",
                 "gcode_macro_dup", "stepper_dup", "heater_dup",
                 "fan_dup", "virtual_sdcard_dup",
                 "extruder", "mcu", "printer", "pins", "gcode", "toolhead"):
        MODULES.pop(dead, None)


def section(header, pairs=None, body=None):
    out = "[%s]\n" % header
    if pairs:
        for k, v in pairs:
            out += "%s: %s\n" % (k, v)
    if body:
        out += body
    return out


def emit(module, base_name, extra, dest):
    with open(os.path.join(FIXTURES, base_name)) as f:
        base = f.read()
    if not base.endswith("\n"):
        base += "\n"
    text = base + "\n# --- module probe: %s ---\n" % module + extra
    with open(dest, "w") as f:
        f.write(text)


def main():
    fixups()
    check = "--check" in sys.argv
    os.makedirs(OUT_DIR, exist_ok=True)
    emitted = []
    emitted_mods = set()
    for mod in sorted(MODULES):
        entry = MODULES[mod]
        if entry is None:
            continue
        base_name, extra, note = entry
        dest = os.path.join(OUT_DIR, mod + ".cfg")
        if check:
            # regenerate to string and compare
            with open(os.path.join(FIXTURES, base_name)) as f:
                base = f.read()
            if not base.endswith("\n"):
                base += "\n"
            text = base + "\n# --- module probe: %s ---\n" % mod + extra
            try:
                with open(dest) as f:
                    old = f.read()
            except OSError:
                old = None
            if old != text:
                print("DRIFT %s" % mod)
                return 1
        else:
            emit(mod, base_name, extra, dest)
        emitted.append((mod, note))
        emitted_mods.add(mod)
    print("emitted %d configs -> %s" % (len(emitted), OUT_DIR))
    for mod, note in emitted:
        print("  %-40s %s" % (mod + ".cfg", note))
    return 0


if __name__ == "__main__":
    sys.exit(main())
