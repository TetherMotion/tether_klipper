/**
 * @file klipper_bindings.cpp
 * @brief Python bindings for the tether_klipper module.
 */

#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include <pybind11/functional.h>

#include "tether/klipper/objects/Thermal.hpp"
#include "tether/klipper/objects/Homing.hpp"
#include "tether/klipper/objects/BedLevel.hpp"
#include "tether/klipper/objects/Peripherals.hpp"
#include "tether/klipper/objects/TmcUart.hpp"
#include "tether/klipper/klippy/GCodeParser.hpp"
#include "tether/klipper/klippy/JsonValue.hpp"
#include "tether/klipper/klippy/PrinterObject.hpp"
#include "tether/klipper/klippy/PrinterStateMachine.hpp"
#include "tether/klipper/config/ConfigParser.hpp"
#include "tether/klipper/debug/Debug.hpp"
#include "tether/kinematics/DeltaPrinter.hpp"

namespace py = pybind11;
using namespace tether::klipper::objects;
using namespace tether::klipper::klippy;
using namespace tether::klipper::config;
using namespace tether::klipper::debug;
namespace objects = tether::klipper::objects;
// Delta printer types live in tether::kinematics.
using tether::kinematics::DeltaEndstopAdjust;
using tether::kinematics::DeltaGeometry;
using tether::kinematics::DeltaPrinter;

PYBIND11_MODULE(_klipper, m) {
    m.doc() = "Tether Klipper module bindings";

    // ----------------------------------------------------------------
    // Thermal
    // ----------------------------------------------------------------
    py::class_<Thermistor::Params>(m, "ThermistorParams")
        .def(py::init<>())
        .def_readwrite("pullup_resistor", &Thermistor::Params::pullupResistor)
        .def_readwrite("reference_voltage", &Thermistor::Params::referenceVoltage)
        .def_readwrite("adc_max", &Thermistor::Params::adcMax)
        .def_readwrite("resistance_at_25c", &Thermistor::Params::resistanceAt25C)
        .def_readwrite("beta", &Thermistor::Params::beta)
        .def_readwrite("min_temp", &Thermistor::Params::minTemp)
        .def_readwrite("max_temp", &Thermistor::Params::maxTemp);

    py::class_<Thermistor, std::shared_ptr<Thermistor>>(m, "Thermistor")
        .def(py::init<uint8_t, Thermistor::Params, Thermistor::AdcReadFunc>())
        .def("read", &Thermistor::read)
        .def("update", &Thermistor::update)
        .def("type", &Thermistor::type)
        .def_property_readonly("oid", &Thermistor::oid)
        .def_property_readonly("last_temperature", &Thermistor::lastTemperature);

    py::class_<HeaterPIDParams>(m, "HeaterPIDParams")
        .def(py::init<>())
        .def_readwrite("kp", &HeaterPIDParams::Kp)
        .def_readwrite("ki", &HeaterPIDParams::Ki)
        .def_readwrite("kd", &HeaterPIDParams::Kd)
        .def_readwrite("imax", &HeaterPIDParams::imax)
        .def_readwrite("pwm_min", &HeaterPIDParams::pwmMin)
        .def_readwrite("pwm_max", &HeaterPIDParams::pwmMax);

    py::class_<Heater, std::shared_ptr<Heater>>(m, "Heater")
        .def(py::init<uint8_t, Heater::PWMWriteFunc, Heater::SensorReadFunc>())
        .def("set_target", &Heater::setTarget)
        .def("control", &Heater::control)
        .def("reset", &Heater::reset)
        .def("at_target", &Heater::atTarget, py::arg("tolerance") = 2.0)
        .def("set_pid_params", &Heater::setPIDParams)
        .def("set_safety_limits", &Heater::setSafetyLimits)
        .def("set_shutdown_callback", &Heater::setShutdownCallback)
        .def("set_control_interval", &Heater::setControlInterval)
        .def_property_readonly("oid", &Heater::oid)
        .def_property_readonly("target", &Heater::target)
        .def_property_readonly("current_temp", &Heater::currentTemp);

    // ----------------------------------------------------------------
    // Homing
    // ----------------------------------------------------------------
    py::class_<HomingAxisConfig>(m, "HomingAxisConfig")
        .def(py::init<>())
        .def_readwrite("name", &HomingAxisConfig::name)
        .def_readwrite("stepper_index", &HomingAxisConfig::stepperIndex)
        .def_readwrite("search_speed", &HomingAxisConfig::searchSpeed)
        .def_readwrite("bounce_speed", &HomingAxisConfig::bounceSpeed)
        .def_readwrite("bounce_distance", &HomingAxisConfig::bounceDistance)
        .def_readwrite("home_position", &HomingAxisConfig::homePosition)
        .def_readwrite("positive_direction", &HomingAxisConfig::positiveDirection);

    py::class_<HomingResult>(m, "HomingResult")
        .def_readonly("success", &HomingResult::success)
        .def_readonly("axis", &HomingResult::axis)
        .def_readonly("final_position", &HomingResult::finalPosition)
        .def_readonly("trigger_position", &HomingResult::triggerPosition)
        .def_readonly("error_message", &HomingResult::errorMessage);

    py::class_<HomingSequence, std::shared_ptr<HomingSequence>>(m, "HomingSequence")
        .def(py::init<HomingSequence::EndstopCheckFunc,
                       HomingSequence::MoveFunc,
                       HomingSequence::SetPositionFunc,
                       HomingSequence::GetPositionFunc,
                       HomingSequence::WaitFunc>())
        .def("home_axis", &HomingSequence::homeAxis)
        .def("home_axes", &HomingSequence::homeAxes);

    py::class_<Probe, std::shared_ptr<Probe>>(m, "Probe")
        .def(py::init<uint8_t, Probe::PinReadFunc>())
        .def("triggered", &Probe::triggered)
        .def("set_z_offset", &Probe::setZOffset)
        .def("set_virtual_endstop", &Probe::setVirtualEndstop)
        .def_property_readonly("oid", &Probe::oid)
        .def_property_readonly("z_offset", &Probe::zOffset);

    // ----------------------------------------------------------------
    // Bed leveling
    // ----------------------------------------------------------------
    py::class_<BedMesh>(m, "BedMesh")
        .def(py::init<>())
        .def("configure", &BedMesh::configure)
        .def("set_point", &BedMesh::setPoint)
        .def("compensation_at", &BedMesh::compensationAt)
        .def("is_complete", &BedMesh::isComplete)
        .def("clear", &BedMesh::clear)
        .def_property_readonly("x_points", &BedMesh::xPoints)
        .def_property_readonly("y_points", &BedMesh::yPoints);

    // ----------------------------------------------------------------
    // Peripherals
    // ----------------------------------------------------------------
    py::class_<Fan, std::shared_ptr<Fan>>(m, "Fan")
        .def(py::init<uint8_t, Fan::PWMWriteFunc>())
        .def("set_speed", &Fan::setSpeed)
        .def("set_off_time", &Fan::setOffTime)
        .def_property_readonly("oid", &Fan::oid)
        .def_property_readonly("speed", &Fan::speed);

    py::class_<LedColor>(m, "LedColor")
        .def(py::init<>())
        .def(py::init<uint8_t, uint8_t, uint8_t, uint8_t>(),
             py::arg("r") = 0, py::arg("g") = 0, py::arg("b") = 0, py::arg("w") = 0)
        .def_readwrite("r", &LedColor::r)
        .def_readwrite("g", &LedColor::g)
        .def_readwrite("b", &LedColor::b)
        .def_readwrite("w", &LedColor::w);

    py::class_<Neopixel, std::shared_ptr<Neopixel>>(m, "Neopixel")
        .def(py::init<uint8_t, int, Neopixel::SpiWriteFunc, bool>(),
             py::arg("oid"), py::arg("num_leds"), py::arg("spi_write"), py::arg("has_white") = false)
        .def("set_color", &Neopixel::setColor)
        .def("set_all", &Neopixel::setAll)
        .def("update", &Neopixel::update)
        .def("clear", &Neopixel::clear)
        .def_property_readonly("oid", &Neopixel::oid)
        .def_property_readonly("num_leds", &Neopixel::numLeds);

    py::class_<FilamentSensor, std::shared_ptr<FilamentSensor>>(m, "FilamentSensor")
        .def(py::init<uint8_t, FilamentSensor::PinReadFunc>())
        .def("filament_present", &FilamentSensor::filamentPresent)
        .def("runout", &FilamentSensor::runout)
        .def("update", &FilamentSensor::update)
        .def("consume_runout_event", &FilamentSensor::consumeRunoutEvent)
        .def_property_readonly("oid", &FilamentSensor::oid);

    py::class_<PulseCounter, std::shared_ptr<PulseCounter>>(m, "PulseCounter")
        .def(py::init<uint8_t>())
        .def("on_edge", &PulseCounter::onEdge)
        .def("reset", &PulseCounter::reset)
        .def_property_readonly("oid", &PulseCounter::oid)
        .def_property_readonly("count", &PulseCounter::count);

    // ----------------------------------------------------------------
    // TMC UART
    // ----------------------------------------------------------------
    py::class_<TmcUart, std::shared_ptr<TmcUart>>(m, "TmcUart")
        .def(py::init<uint8_t, uint8_t, TmcUart::UartTransferFunc>())
        .def("read_register", &TmcUart::readRegister)
        .def("write_register", &TmcUart::writeRegister)
        .def("set_field", &TmcUart::setField)
        .def("get_field", &TmcUart::getField)
        .def_property_readonly("oid", &TmcUart::oid)
        .def_property_readonly("slave_address", &TmcUart::slaveAddress);

    // ----------------------------------------------------------------
    // G-code executor
    // ----------------------------------------------------------------
    py::enum_<PrinterState>(m, "PrinterState")
        .value("Startup", PrinterState::Startup)
        .value("Ready", PrinterState::Ready)
        .value("Printing", PrinterState::Printing)
        .value("Paused", PrinterState::Paused)
        .value("Error", PrinterState::Error)
        .value("Shutdown", PrinterState::Shutdown);

    py::class_<PrinterStateMachine, std::shared_ptr<PrinterStateMachine>>(m, "PrinterStateMachine")
        .def(py::init<>())
        .def("transition", &PrinterStateMachine::transition,
             py::arg("new_state"), py::arg("message") = "")
        .def_property_readonly("state", &PrinterStateMachine::state)
        .def_property_readonly("message", &PrinterStateMachine::message)
        .def("is_operational", &PrinterStateMachine::isOperational)
        .def("is_printing", &PrinterStateMachine::isPrinting)
        .def("is_terminal", &PrinterStateMachine::isTerminal);

    m.def("printer_state_to_string", &printerStateToString);

    // ----------------------------------------------------------------
    // G-code line parser
    // ----------------------------------------------------------------

    py::class_<GcodeLine>(m, "GcodeLine")
        .def_readonly("code", &GcodeLine::code)
        .def_readonly("comment", &GcodeLine::comment)
        .def("has", &GcodeLine::has)
        .def("get", &GcodeLine::get, py::arg("key"), py::arg("default_val") = 0.0);

    m.def("parse_gcode_line", &parseGcodeLine);

    // ----------------------------------------------------------------
    // Config parser
    // ----------------------------------------------------------------
    py::class_<ConfigSection>(m, "ConfigSection")
        .def(py::init<>())
        .def("has", &ConfigSection::has)
        .def("get", &ConfigSection::get, py::arg("key"), py::arg("default_val") = "")
        .def("get_int", &ConfigSection::getInt, py::arg("key"), py::arg("default_val") = 0)
        .def("get_double", &ConfigSection::getDouble, py::arg("key"), py::arg("default_val") = 0.0)
        .def("get_bool", &ConfigSection::getBool, py::arg("key"), py::arg("default_val") = false)
        .def_readonly("name", &ConfigSection::name);

    py::class_<ConfigParser, std::shared_ptr<ConfigParser>>(m, "ConfigParser")
        .def(py::init<>())
        .def("parse", &ConfigParser::parse)
        .def("parse_file", &ConfigParser::parseFile)
        .def("has_section", &ConfigParser::hasSection)
        .def("get_section", &ConfigParser::getSection, py::return_value_policy::reference)
        .def("section_names", &ConfigParser::sectionNames);

    // ----------------------------------------------------------------
    // Debug
    // ----------------------------------------------------------------
    py::enum_<DebugFlag>(m, "DebugFlag")
        .value("None", DebugFlag::None)
        .value("Commands", DebugFlag::Commands)
        .value("Responses", DebugFlag::Responses)
        .value("Motion", DebugFlag::Motion)
        .value("Clock", DebugFlag::Clock)
        .value("Objects", DebugFlag::Objects)
        .value("Transports", DebugFlag::Transports)
        .value("Thermal", DebugFlag::Thermal)
        .value("Homing", DebugFlag::Homing)
        .value("Probing", DebugFlag::Probing)
        .value("Config", DebugFlag::Config)
        .value("All", DebugFlag::All);

    py::class_<DebugManager, std::shared_ptr<DebugManager>>(m, "DebugManager")
        .def(py::init<>())
        .def("set_flags", &DebugManager::setFlags)
        .def("enable", &DebugManager::enable)
        .def("disable", &DebugManager::disable)
        .def("is_enabled", &DebugManager::isEnabled)
        .def("log", &DebugManager::log)
        .def("set_log_callback", &DebugManager::setLogCallback);

    // ----------------------------------------------------------------
    py::enum_<JsonValue::Type>(m, "JsonValueType")
        .value("Null", JsonValue::Type::Null)
        .value("Bool", JsonValue::Type::Bool)
        .value("Int", JsonValue::Type::Int)
        .value("Double", JsonValue::Type::Double)
        .value("String", JsonValue::Type::String)
        .value("Array", JsonValue::Type::Array)
        .value("Object", JsonValue::Type::Object);

    py::class_<JsonValue, std::shared_ptr<JsonValue>>(m, "JsonValue",
        "Lightweight JSON value for the UDS protocol.")
        .def(py::init<>())
        .def(py::init<bool>())
        .def(py::init<int64_t>())
        .def(py::init<double>())
        .def(py::init<std::string>())
        .def("type", &JsonValue::type)
        .def("is_null", &JsonValue::isNull)
        .def("is_bool", &JsonValue::isBool)
        .def("is_int", &JsonValue::isInt)
        .def("is_double", &JsonValue::isDouble)
        .def("is_string", &JsonValue::isString)
        .def("is_array", &JsonValue::isArray)
        .def("is_object", &JsonValue::isObject)
        .def("as_bool", &JsonValue::asBool)
        .def("as_int", &JsonValue::asInt)
        .def("as_double", &JsonValue::asDouble)
        .def("as_string", &JsonValue::asString, py::return_value_policy::reference)
        .def("dump", &JsonValue::dump)
        .def_static("parse", [](const std::string& s) {
            auto r = JsonValue::parse(s);
            return r ? std::optional<JsonValue>(*r) : std::optional<JsonValue>();
        });

    // ----------------------------------------------------------------
    // PrinterObject base class
    // ----------------------------------------------------------------
    py::class_<PrinterObject, std::shared_ptr<PrinterObject>>(m, "PrinterObject",
        "Base class for printer objects exposed via the UDS.")
        .def("name", &PrinterObject::name)
        .def("status", &PrinterObject::status, py::arg("fields"))
        .def("available_fields", &PrinterObject::availableFields);

    // ----------------------------------------------------------------
    // Delta printer (M665/M666)
    // ----------------------------------------------------------------
    py::class_<DeltaGeometry>(m, "DeltaGeometry",
        "Delta printer geometry parameters (M665).")
        .def(py::init<>())
        .def_readwrite("arm_length", &DeltaGeometry::armLength)
        .def_readwrite("delta_radius", &DeltaGeometry::deltaRadius)
        .def_readwrite("tower_angle_a", &DeltaGeometry::towerAngleA)
        .def_readwrite("tower_angle_b", &DeltaGeometry::towerAngleB)
        .def_readwrite("tower_angle_c", &DeltaGeometry::towerAngleC);

    py::class_<DeltaEndstopAdjust>(m, "DeltaEndstopAdjust",
        "Delta endstop adjustments (M666).")
        .def(py::init<>())
        .def_readwrite("adj_x", &DeltaEndstopAdjust::adjX)
        .def_readwrite("adj_y", &DeltaEndstopAdjust::adjY)
        .def_readwrite("adj_z", &DeltaEndstopAdjust::adjZ);

    py::class_<DeltaPrinter, std::shared_ptr<DeltaPrinter>>(m, "DeltaPrinter",
        "Delta printer configuration and kinematics.")
        .def(py::init<>())
        .def("set_geometry", &DeltaPrinter::setGeometry)
        .def("set_endstop_adjust", &DeltaPrinter::setEndstopAdjust)
        .def_property_readonly("geometry", &DeltaPrinter::geometry,
            py::return_value_policy::reference)
        .def_property_readonly("endstop_adjust", &DeltaPrinter::endstopAdjust,
            py::return_value_policy::reference)
        .def("forward_actuator_kinematics", &DeltaPrinter::forwardActuatorKinematics,
            py::arg("x"), py::arg("y"), py::arg("z"))
        .def("inverse_actuator_kinematics", &DeltaPrinter::inverseActuatorKinematics,
            py::arg("tower_a"), py::arg("tower_b"), py::arg("tower_c"));

    // ----------------------------------------------------------------
    // Config validator
    // ----------------------------------------------------------------
    py::class_<ConfigValidationResult>(m, "ConfigValidationResult",
        "Validation result for a single config section.")
        .def(py::init<>())
        .def_readwrite("section_name", &ConfigValidationResult::sectionName)
        .def_readwrite("valid", &ConfigValidationResult::valid)
        .def_readwrite("errors", &ConfigValidationResult::errors)
        .def_readwrite("warnings", &ConfigValidationResult::warnings);

    py::class_<ConfigValidator, std::shared_ptr<ConfigValidator>>(m, "ConfigValidator",
        "Validates Klipper configuration sections.")
        .def(py::init<>())
        .def("validate", &ConfigValidator::validate)
        .def("validate_section", &ConfigValidator::validateSection)
        .def("all_valid", &ConfigValidator::allValid)
        .def("format_errors", &ConfigValidator::formatErrors);

    // ----------------------------------------------------------------
    // Peripheral device classes (underlying objects for wrappers)
    // ----------------------------------------------------------------
    py::class_<objects::DigitalOut, std::shared_ptr<objects::DigitalOut>>(m, "DigitalOut",
        "Digital output pin object.")
        .def(py::init<uint8_t>())
        .def(py::init<uint8_t, objects::DigitalOut::WriteFunc>())
        .def("set_value", &objects::DigitalOut::setValue)
        .def_property_readonly("oid", &objects::DigitalOut::oid)
        .def_property_readonly("value", &objects::DigitalOut::value);

    py::class_<objects::PWMOut, std::shared_ptr<objects::PWMOut>>(m, "PWMOut",
        "PWM output pin object.")
        .def(py::init<uint8_t>())
        .def(py::init<uint8_t, objects::PWMOut::WriteFunc>())
        .def("set_duty", py::overload_cast<double>(&objects::PWMOut::setDuty))
        .def("set_duty_raw", py::overload_cast<uint32_t, uint32_t>(&objects::PWMOut::setDuty))
        .def("set_cycle_time", &objects::PWMOut::setCycleTime)
        .def("set_write_func", &objects::PWMOut::setWriteFunc)
        .def_property_readonly("oid", &objects::PWMOut::oid)
        .def_property_readonly("duty", &objects::PWMOut::duty)
        .def_property_readonly("duty_double", &objects::PWMOut::dutyDouble)
        .def_property_readonly("cycle_time", &objects::PWMOut::cycleTime);

    py::class_<objects::AnalogIn, std::shared_ptr<objects::AnalogIn>>(m, "AnalogIn",
        "Analog input pin object.")
        .def(py::init<uint8_t>())
        .def(py::init<uint8_t, objects::AnalogIn::ReadFunc>())
        .def("read", &objects::AnalogIn::read)
        .def("set_read_func", &objects::AnalogIn::setReadFunc)
        .def("set_sample", &objects::AnalogIn::setSample)
        .def("update", &objects::AnalogIn::update)
        .def_property_readonly("oid", &objects::AnalogIn::oid)
        .def_property_readonly("last_sample", &objects::AnalogIn::lastSample)
        .def_property_readonly("last_value", &objects::AnalogIn::lastValue);

    py::class_<objects::Spi, std::shared_ptr<objects::Spi>>(m, "Spi",
        "SPI peripheral.")
        .def(py::init<uint8_t>())
        .def(py::init<uint8_t, objects::Spi::TransferFunc>())
        .def("transfer", py::overload_cast<const std::vector<uint8_t>&>(&objects::Spi::transfer))
        .def("set_transfer_func", &objects::Spi::setTransferFunc)
        .def_property_readonly("oid", &objects::Spi::oid);

    py::class_<objects::I2c, std::shared_ptr<objects::I2c>>(m, "I2c",
        "I2C peripheral.")
        .def(py::init<uint8_t>())
        .def(py::init<uint8_t, objects::I2c::ReadFunc, objects::I2c::WriteFunc>())
        .def("read", py::overload_cast<uint8_t, uint8_t, size_t>(&objects::I2c::read),
             py::arg("addr"), py::arg("reg"), py::arg("len"))
        .def("read_no_register", &objects::I2c::readNoRegister)
        .def("read16", &objects::I2c::read16)
        .def("write", py::overload_cast<uint8_t, const std::vector<uint8_t>&>(&objects::I2c::write),
             py::arg("addr"), py::arg("data"))
        .def("set_read_func", &objects::I2c::setReadFunc)
        .def("set_write_func", &objects::I2c::setWriteFunc)
        .def_property_readonly("oid", &objects::I2c::oid);

    py::class_<objects::Endstop, std::shared_ptr<objects::Endstop>>(m, "Endstop",
        "Endstop peripheral.")
        .def(py::init<uint8_t>())
        .def(py::init<uint8_t, objects::Endstop::PinReadFunc>())
        .def("triggered", &objects::Endstop::triggered)
        .def("set_pin_read_func", &objects::Endstop::setPinReadFunc)
        .def("set_sample_count", &objects::Endstop::setSampleCount)
        .def("set_state", &objects::Endstop::setState)
        .def_property_readonly("oid", &objects::Endstop::oid)
        .def_property_readonly("sample_count", &objects::Endstop::sampleCount)
        .def_property_readonly("state", &objects::Endstop::state);

    py::enum_<objects::TrsyncState>(m, "TrsyncState")
        .value("Idle", objects::TrsyncState::Idle)
        .value("Armed", objects::TrsyncState::Armed)
        .value("Triggered", objects::TrsyncState::Triggered)
        .value("Sent", objects::TrsyncState::Sent);

    py::class_<objects::Trsync, std::shared_ptr<objects::Trsync>>(m, "Trsync",
        "Trsync peripheral for homing synchronization.")
        .def(py::init<uint8_t>())
        .def("arm", py::overload_cast<uint32_t>(&objects::Trsync::arm))
        .def("arm_with_report", py::overload_cast<uint32_t, uint32_t>(&objects::Trsync::arm))
        .def("tick", &objects::Trsync::tick)
        .def("trigger", &objects::Trsync::trigger)
        .def("expire", &objects::Trsync::expire)
        .def("mark_sent", &objects::Trsync::markSent)
        .def("reset", &objects::Trsync::reset)
        .def_property_readonly("oid", &objects::Trsync::oid)
        .def_property_readonly("state", &objects::Trsync::state)
        .def_property_readonly("trigger_clock", &objects::Trsync::triggerClock)
        .def_property_readonly("timeout_clock", &objects::Trsync::timeoutClock);

    py::class_<objects::HallFilamentSensor, std::shared_ptr<objects::HallFilamentSensor>>(
        m, "HallFilamentSensor",
        "Hall effect filament width sensor.")
        .def(py::init<uint8_t, objects::HallFilamentSensor::AdcReadFunc>())
        .def("diameter", &objects::HallFilamentSensor::diameter)
        .def("within_tolerance", &objects::HallFilamentSensor::withinTolerance,
            py::arg("nominal") = 1.75, py::arg("tolerance") = 0.1)
        .def_property_readonly("oid", &objects::HallFilamentSensor::oid);

}
