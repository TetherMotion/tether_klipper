"""
Klipper module for Tether.

Provides Python access to the tether_klipper C++ library, including:
- Thermal control (heaters, sensors)
- Homing and probing
- Bed leveling / mesh compensation
- Peripherals (fans, LEDs, filament sensors, pulse counters)
- TMC UART stepper driver interface
- G-code line parser
- Printer state machine
- Config file parser (printer.cfg) and validator
- Debug flags and diagnostic gate
- Delta printer kinematics
- JsonValue (UDS/Moonraker protocol type)
- Peripheral device classes
"""

from ._klipper import (
    # Thermal
    ThermistorParams,
    Thermistor,
    HeaterPIDParams,
    Heater,
    # Homing
    HomingAxisConfig,
    HomingResult,
    HomingSequence,
    Probe,
    # Bed leveling
    BedMesh,
    # Peripherals
    Fan,
    LedColor,
    Neopixel,
    FilamentSensor,
    PulseCounter,
    # TMC UART
    TmcUart,
    # G-code line parser
    GcodeLine,
    parse_gcode_line,
    # Printer state machine
    PrinterState,
    PrinterStateMachine,
    printer_state_to_string,
    # Config parser
    ConfigSection,
    ConfigParser,
    # Debug
    DebugFlag,
    DebugManager,
    # JSON value (UDS protocol)
    JsonValue,
    JsonValueType,
    # Printer object base
    PrinterObject,
    # Delta printer
    DeltaGeometry,
    DeltaEndstopAdjust,
    DeltaPrinter,
    # Config validator
    ConfigValidationResult,
    ConfigValidator,
    # Peripheral device classes
    DigitalOut,
    PWMOut,
    AnalogIn,
    Spi,
    I2c,
    Endstop,
    TrsyncState,
    Trsync,
    HallFilamentSensor,
)

__all__ = [
    "ThermistorParams", "Thermistor", "HeaterPIDParams", "Heater",
    "HomingAxisConfig", "HomingResult", "HomingSequence", "Probe",
    "BedMesh",
    "Fan", "LedColor", "Neopixel", "FilamentSensor", "PulseCounter",
    "TmcUart",
    "GcodeLine", "parse_gcode_line",
    "PrinterState", "PrinterStateMachine", "printer_state_to_string",
    "ConfigSection", "ConfigParser",
    "DebugFlag", "DebugManager",
    "JsonValue", "JsonValueType",
    "PrinterObject",
    "DeltaGeometry", "DeltaEndstopAdjust", "DeltaPrinter",
    "ConfigValidationResult", "ConfigValidator",
    "DigitalOut", "PWMOut", "AnalogIn", "Spi", "I2c",
    "Endstop", "TrsyncState", "Trsync", "HallFilamentSensor",
]
