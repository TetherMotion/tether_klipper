# Module-coverage parity matrix

Generated 2026-12-19 by `tools/klipper_parity/generate_module_configs.py` + `validate_upstream.py`/`dump_upstream.py` (upstream klipper-upstream.VERSION pin) and `build/bin/klipper_parity_runner` (master, SimulatedMcu).

One minimal `printer.cfg` per upstream `load_config`/`load_config_prefix` module under `fixtures/module_probe/` (121 configs).  "Upstream" column is `Printer._read_config()` acceptance; master column is full `SimPrinter` startup.  Objects/Commands compare module-attributable deltas vs the shared base skeleton (intersection across all fixtures).  Motion is the runner's `G28`+`GET_POSITION` probe.

| Module | Upstream | Master startup | Result | Evidence |
| --- | --- | --- | --- | --- |
| `probe_eddy_current` | READY | ERROR [error] Option 'sensor_type' is not valid in section 'probe_eddy_current eddy' | MASTER-FAIL | missing objects: probe, probe_eddy_current eddy |
| `replicape` | READY | ERROR [error] Unknown spi_bus 'spidev1.1' | MASTER-FAIL | missing objects: replicape |
| `samd_sercom` | READY | ERROR [error] mcu 'mcu': Unknown command 'set_sercom_pin' | MASTER-FAIL | missing objects: samd_sercom sercom0 |
| `static_digital_output` | READY | ERROR [error] mcu 'mcu': Unknown command 'set_digital_out' | MASTER-FAIL | missing objects: static_digital_output dout |
| `temperature_mcu` | READY | ERROR [shutdown] Unhandled exception during run | MASTER-FAIL | missing objects: temperature_sensor mcutemp |
| `temperature_probe` | READY | ERROR [error] Option 'max_temp' in section 'temperature_probe tp' must have maximum of 0.000000 | MASTER-FAIL | missing objects: temperature_probe tp |
| `bltouch` | READY | READY | MASTER-PARTIAL | missing objects: probe |
| `htu21d` | READY | READY | MASTER-PARTIAL | status keys differ on `htu21d htu` (upstream 2, master 0); G28 timeout (i2c_response never arrives) |
| `smart_effector` | READY | READY | MASTER-PARTIAL | missing objects: probe |
| `ad5206` | READY | READY | PASS | — |
| `adc_scaled` | READY | READY | PASS | — |
| `adc_temperature` | READY | READY | PASS | — |
| `ads1x1x` | READY | READY | PASS | G28 timeout (i2c_response never arrives) |
| `adxl345` | READY | READY | PASS | — |
| `aht10` | READY | READY | PASS | G28 timeout (i2c_response never arrives) |
| `aio_executor` | READY | READY | PASS | — |
| `angle` | READY | READY | PASS | — |
| `axis_twist_compensation` | READY | READY | PASS | — |
| `bed_mesh` | READY | READY | PASS | — |
| `bed_screws` | READY | READY | PASS | — |
| `bed_tilt` | READY | READY | PASS | — |
| `bme280` | READY | READY | PASS | — |
| `bmi160` | READY | READY | PASS | — |
| `board_pins` | READY | READY | PASS | — |
| `buttons` | READY | READY | PASS | — |
| `canbus_ids` | READY | READY | PASS | — |
| `canbus_stats` | READY | READY | PASS | — |
| `controller_fan` | READY | READY | PASS | — |
| `dac084S085` | READY | READY | PASS | — |
| `delayed_gcode` | READY | READY | PASS | — |
| `delta_calibrate` | READY | READY | PASS | — |
| `display_status` | READY | READY | PASS | — |
| `dotstar` | READY | READY | PASS | — |
| `ds18b20` | READY | READY | PASS | — |
| `duplicate_pin_override` | READY | READY | PASS | — |
| `endstop_phase` | READY | READY | PASS | — |
| `error_mcu` | READY | READY | PASS | — |
| `exclude_object` | READY | READY | PASS | — |
| `extruder_stepper` | READY | READY | PASS | — |
| `fan` | READY | READY | PASS | — |
| `fan_generic` | READY | READY | PASS | — |
| `filament_motion_sensor` | READY | READY | PASS | — |
| `filament_switch_sensor` | READY | READY | PASS | — |
| `firmware_retraction` | READY | READY | PASS | — |
| `force_move` | READY | READY | PASS | — |
| `garbage_collection` | READY | READY | PASS | — |
| `gcode_arcs` | READY | READY | PASS | — |
| `gcode_button` | READY | READY | PASS | — |
| `gcode_macro` | READY | READY | PASS | — |
| `gcode_move` | READY | READY | PASS | — |
| `hall_filament_width_sensor` | READY | READY | PASS | — |
| `heater_bed` | READY | READY | PASS | — |
| `heater_fan` | READY | READY | PASS | — |
| `heater_generic` | READY | READY | PASS | — |
| `heaters` | READY | READY | PASS | — |
| `homing` | READY | READY | PASS | — |
| `homing_heaters` | READY | READY | PASS | — |
| `homing_override` | READY | READY | PASS | — |
| `icm20948` | READY | READY | PASS | — |
| `idle_timeout` | READY | READY | PASS | — |
| `input_shaper` | READY | READY | PASS | — |
| `led` | READY | READY | PASS | — |
| `lis2dw` | READY | READY | PASS | — |
| `lis3dh` | READY | READY | PASS | — |
| `lm75` | READY | READY | PASS | — |
| `load_cell` | READY | READY | PASS | — |
| `load_cell_probe` | READY | READY | PASS | — |
| `manual_probe` | READY | READY | PASS | — |
| `manual_stepper` | READY | READY | PASS | — |
| `mcp4018` | READY | READY | PASS | G28 timeout (i2c_response never arrives) |
| `mcp4451` | READY | READY | PASS | G28 timeout (i2c_response never arrives) |
| `mcp4728` | READY | READY | PASS | G28 timeout (i2c_response never arrives) |
| `motion_queuing` | READY | READY | PASS | — |
| `motion_report` | READY | READY | PASS | — |
| `mpu9250` | READY | READY | PASS | — |
| `multi_pin` | READY | READY | PASS | — |
| `neopixel` | READY | READY | PASS | — |
| `output_pin` | READY | READY | PASS | — |
| `palette2` | READY | READY | PASS | — |
| `pause_resume` | READY | READY | PASS | — |
| `pca9533` | READY | READY | PASS | G28 timeout (i2c_response never arrives) |
| `pca9632` | READY | READY | PASS | G28 timeout (i2c_response never arrives) |
| `pid_calibrate` | READY | READY | PASS | — |
| `print_stats` | READY | READY | PASS | — |
| `probe` | READY | READY | PASS | — |
| `pwm_cycle_time` | READY | READY | PASS | — |
| `pwm_tool` | READY | READY | PASS | — |
| `quad_gantry_level` | READY | READY | PASS | — |
| `query_adc` | READY | READY | PASS | — |
| `query_endstops` | READY | READY | PASS | — |
| `resonance_tester` | READY | READY | PASS | — |
| `respond` | READY | READY | PASS | — |
| `safe_z_home` | READY | READY | PASS | — |
| `save_variables` | READY | READY | PASS | — |
| `screws_tilt_adjust` | READY | READY | PASS | — |
| `sdcard_loop` | READY | READY | PASS | — |
| `servo` | READY | READY | PASS | — |
| `sht3x` | READY | READY | PASS | G28 timeout (i2c_response never arrives) |
| `skew_correction` | READY | READY | PASS | — |
| `spi_temperature` | READY | READY | PASS | — |
| `static_pwm_clock` | READY | READY | PASS | — |
| `statistics` | READY | READY | PASS | — |
| `stepper_enable` | READY | READY | PASS | — |
| `sx1509` | READY | READY | PASS | — |
| `temperature_combined` | READY | READY | PASS | — |
| `temperature_fan` | READY | READY | PASS | — |
| `temperature_host` | READY | READY | PASS | — |
| `temperature_sensor` | READY | READY | PASS | — |
| `thermistor` | READY | READY | PASS | — |
| `tmc2130` | READY | READY | PASS | G28 triggers printer shutdown ("Homing failed") |
| `tmc2208` | READY | READY | PASS | G28 triggers printer shutdown ("Homing failed") |
| `tmc2209` | READY | READY | PASS | G28 triggers printer shutdown ("Homing failed") |
| `tmc2240` | READY | READY | PASS | G28 triggers printer shutdown ("Homing failed") |
| `tmc2660` | READY | READY | PASS | — |
| `tmc5160` | READY | READY | PASS | G28 triggers printer shutdown ("Homing failed") |
| `tsl1401cl_filament_width_sensor` | READY | READY | PASS | — |
| `tuning_tower` | READY | READY | PASS | — |
| `verify_heater` | READY | READY | PASS | — |
| `virtual_sdcard` | READY | READY | PASS | — |
| `z_thermal_adjust` | READY | READY | PASS | — |
| `z_tilt` | READY | READY | PASS | — |

## Summary

- Upstream `_read_config()`: **121/121 READY** (all generated configs valid).
- Master startup: **115 READY, 6 ERROR**.
- Parity result: **112 PASS, 3 MASTER-PARTIAL, 6 MASTER-FAIL**.

### MASTER-FAIL modules

- `probe_eddy_current` — ERROR [error] Option 'sensor_type' is not valid in section 'probe_eddy_current eddy' (#57)
- `replicape` — ERROR [error] Unknown spi_bus 'spidev1.1' (#60)
- `samd_sercom` — ERROR [error] mcu 'mcu': Unknown command 'set_sercom_pin' (#59)
- `static_digital_output` — ERROR [error] mcu 'mcu': Unknown command 'set_digital_out' (#59)
- `temperature_mcu` — ERROR [shutdown] Unhandled exception during run (#59)
- `temperature_probe` — ERROR [error] Option 'max_temp' in section 'temperature_probe tp' must have maximum of 0.000000 (#56)


### Motion-level anomalies (startup still READY)

- **I2C modules** (`ads1x1x`, `aht10`, `htu21d`, `mcp4018`, `mcp4451`,
  `mcp4728`, `pca9533`, `pca9632`, `sht3x`): the simulated MCU accepts
  `i2c_transfer` but never emits `i2c_response`, so the first transfer
  raises `[reactor] exception: Unable to obtain 'i2c_response' response`
  and the printer shuts down; the `G28` probe then times out. (#61)
- **TMC drivers** (`tmc2130`, `tmc2208`, `tmc2209`, `tmc2240`,
  `tmc5160`): `motion_probe` reports ok but the motion output shows
  `Klipper state: Shutdown` / `!! Homing failed due to printer shutdown`
  with an `// mcu: stepper_x:...` dump — G28 trips an MCU fault with
  TMC drivers configured. `tmc2660` (SPI) is unaffected. (#62)

### MASTER-PARTIAL modules

- `bltouch` — missing objects: probe (#58)
- `htu21d` — status-key diffs: htu21d htu; G28 timeout (i2c_response never arrives) (#61)
- `smart_effector` — missing objects: probe (#58)
