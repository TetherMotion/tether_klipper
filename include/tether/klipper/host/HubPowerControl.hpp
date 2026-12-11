/**
 * @file HubPowerControl.hpp
 * @brief USB hub port power control for the rpi_usb MCU restart method.
 *
 * @details
 * Port of upstream klippy/chelper hub-ctrl.c (invoked by mcu.py
 * _restart_rpi_usb as `hub-ctrl -h 0 -P 2 -p <0|1>`): finds the first
 * enumerated USB hub with port power switching and sets/clears the POWER
 * feature on port 2. Requires libusb-1.0 at build time
 * (TETHER_HAVE_LIBUSB); without it the function returns false and the
 * caller logs a warning — upstream would fail to build its helper the
 * same way on systems lacking libusb-0.1.
 */

#pragma once

namespace tether::klipper::host {

/**
 * @brief Set USB hub port 2 power (upstream `hub-ctrl -h 0 -P 2 -p v`).
 * @param enablePower true = SET_PORT_FEATURE POWER, false = CLEAR.
 * @return true if the control transfer succeeded.
 */
bool setUsbHubPortPower(bool enablePower);

} // namespace tether::klipper::host
