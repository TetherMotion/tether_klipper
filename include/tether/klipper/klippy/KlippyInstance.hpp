/**
 * @file KlippyInstance.hpp
 * @brief Integrated Klippy instance that auto-wires all components.
 *
 * The KlippyInstance is a top-level facade that connects:
 *   - KlippyServer (business logic: endpoints, state, data stores)
 *   - KlippyUdsServer (UDS transport, delegates to KlippyServer)
 *   - GCodeExecutor (G-code parsing and dispatch)
 *   - VirtualSdcard (G-code file management)
 *   - Printer objects (extruder, heater_bed, fan, toolhead, etc.)
 *   - GcodeMacroRegistry (custom macro expansion)
 *   - FirmwareRetraction (G10/G11)
 *   - PressureAdvance / InputShaper state
 *   - BedMesh (bed leveling)
 *   - Endstops (for M119/query_endstops)
 *
 * This eliminates the need for users to manually wire callbacks.
 */

#pragma once

// Generated feature flags (TETHER_ENABLE_*). Including it here keeps
// feature-gated declarations identical between the library and consumers.
#if __has_include("tether/TetherConfig.hpp")
#include "tether/TetherConfig.hpp"
#endif

#include "tether/klipper/klippy/KlippyUdsServer.hpp"
#include "tether/klipper/klippy/GCodeExecutor.hpp"
#include "tether/klipper/klippy/AdvancedObjects.hpp"
#include "tether/klipper/klippy/PrinterObjects.hpp"
#include "tether/klipper/klippy/PrinterObjectsE2.hpp"
#include "tether/klipper/klippy/PrinterObjectRegistry.hpp"
#include "tether/klipper/klippy/KlippyInstanceConfig.hpp"
#include "tether/klipper/klippy/KlippyHost.hpp"
#include "tether/klipper/device/IKlipperDevice.hpp"
#include "tether/klipper/device/KlipperDeviceConfig.hpp"
#include "tether/klipper/device/KlipperDevice.hpp" // Needed for std::make_unique in setupMotionBackend()
#include "tether/klipper/motion/MotionTranslator.hpp"
#include "tether/klipper/motion/MotionDispatcher.hpp"
#include "tether/klipper/motion/ExtrusionFlowTracker.hpp"
#include "tether/klipper/config/StandardCommands.hpp"
#if TETHER_ENABLE_PRESSURE_ADVANCE
#include "tether/control/extrusion/FlowAdaptiveHeaterController.hpp"
#include "tether/control/extrusion/LTIFrequencyDomainDeconvolver.hpp"
#include "tether/control/extrusion/OverlapAddLPVDeconvolver.hpp"
#include "tether/control/extrusion/ARXLPVInverseFilter.hpp"
#include "tether/control/extrusion/StateSpaceLPVInputEstimator.hpp"
#endif
#include "tether/klipper/objects/Thermal.hpp"
#include "tether/klipper/objects/Peripherals.hpp"
#include "tether/klipper/objects/Homing.hpp"
#include "tether/klipper/objects/BedLevel.hpp"
#include "tether/klipper/klippy/KlippyAutotuningBridge.hpp"
#include "tether/klipper/klippy/KlippyState.hpp"
#include "tether/klipper/klippy/SystemStatsProvider.hpp"
#include "tether/io/SpiDriver.hpp"
#include "tether/simulation/systems/mechanical/HomingAxisSimulator.hpp"
#include "tether/simulation/systems/mechanical/LinearMoveSimulator.hpp"

#include <chrono>
#include <cmath>
#include <fstream>
#include <memory>
#include <mutex>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <cstdlib>

namespace tether::klipper::klippy {


/**
 * @brief Config-based temperature sensor stub.
 * Reports a configurable temperature until a real hardware backend is set.
 * Used when `[temperature_sensor &lt;name&gt;]` is parsed from config but no
 * hardware sensor is registered via registerTemperatureSensor().
 */
class ConfigTemperatureSensor : public objects::TemperatureSensor {
public:
    ConfigTemperatureSensor(const std::string& name,
                             const std::string& sensorType,
                             double minTemp, double maxTemp)
        : objects::TemperatureSensor(0)
        , name_(name)
        , sensorType_(sensorType)
        , minTemp_(minTemp)
        , maxTemp_(maxTemp) {}

    double read() override { return 25.0; } // Room temperature default
    std::string type() const override { return sensorType_; }

    const std::string& sensorName() const { return name_; }
    double minTemp() const { return minTemp_; }
    double maxTemp() const { return maxTemp_; }

private:
    std::string name_;
    std::string sensorType_;
    double minTemp_ = 0.0;
    double maxTemp_ = 200.0;
};


/**
 * @brief Integrated Klippy instance.
 *
 * Wires together the UDS server, G-code executor, virtual SD card,
 * and all printer objects. Provides a single entry point for running
 * a complete Klipper-compatible host.
 *
 * @section threading Threading model
 *
 * KlippyInstance is **not internally synchronized**. The UDS server
 * runs its event loop on a dedicated thread (`eventThread_`) and calls
 * back into KlippyInstance via endpoint handlers. The UDS server
 * protects its own state with `KlippyServer::mutex_` (a
 * `std::recursive_mutex`), but KlippyInstance's state (settings,
 * motion state, heater/fan backends, etc.) is **not** protected by
 * that mutex.
 *
 * **Recommended usage:**
 * - **Single-threaded mode**: Call `start()` then `tick()` from the
 *   same thread. The UDS event loop runs on its own thread but only
 *   touches UDS-server-internal state (protected by the server's
 *   mutex). KlippyInstance state is only modified from the `tick()`
 *   thread. This is the safest mode.
 * - **Multi-threaded mode**: If you must call KlippyInstance methods
 *   from multiple threads (e.g., the UDS event thread + a main
 *   thread), use `mutex()` to synchronize all external access:
 *   ```cpp
 *   {
 *       std::lock_guard<std::mutex> lock(instance.mutex());
 *       instance.executeGcode("G28");
 *   }
 *   ```
 *   The UDS server's event loop does **not** acquire this mutex, so
 *   endpoint handlers that modify KlippyInstance state are only safe
 *   if no other thread is concurrently modifying the same state.
 *
 * Inherits privately from KlippyState which groups all extended command
 * state (servo positions, bed mesh profiles, LED colors, idle timeout,
 * delayed G-codes, etc.) into a single struct, reducing the god-object
 * problem. The .ipp callback files reference these fields by name.
 *
 * Also inherits privately from PrinterObjectRegistry which groups all
 * printer object shared_ptrs (toolhead, extruder, heater_bed, etc.)
 * into a separate struct, further reducing the god-object problem.
 */
class KlippyInstance : private KlippyState, private PrinterObjectRegistry {
public:
    explicit KlippyInstance(KlippyInstanceConfig cfg = {})
        : config_(std::move(cfg))
        , server_(config_.udsConfig)
        , udsTransport_(server_, config_.udsConfig)
        , sdcard_(std::make_shared<VirtualSdcard>(config_.sdcardDir))
        , macros_(std::make_shared<GcodeMacroRegistry>())
        , firmwareRetraction_(std::make_shared<FirmwareRetraction>())
#if TETHER_ENABLE_PRESSURE_ADVANCE
        , pressureAdvance_(std::make_shared<PressureAdvance>())
#endif
        , inputShaper_(std::make_shared<InputShaper>())
        , bedMesh_(std::make_shared<objects::BedMesh>())
        , deltaPrinter_(std::make_shared<DeltaPrinter>())
        , rotaryDeltaPrinter_(std::make_shared<RotaryDeltaPrinter>())
        , tmcConfig_(std::make_shared<TmcDriverConfig>())
        , filamentLoader_(std::make_shared<FilamentLoader>())
        , multiMcuManager_(std::make_shared<MultiMcuManager>())
        , skewCorrection_(std::make_shared<SkewCorrection>())
        , caseLight_(std::make_shared<CaseLight>())
    {
        setupObjects();
        setupCallbacks();
        if (config_.motionBackend) {
            setupMotionBackend();
        }
    }

    // ------------------------------------------------------------------
    // Accessors
    // ------------------------------------------------------------------

    /**
     * @return Reference to the instance mutex. Use for multi-threaded
     *         access synchronization (see threading model above).
     */
    std::recursive_mutex& mutex() { return instanceMutex_; }

    KlippyServer& server() { return server_; }
    KlippyUdsServer& udsTransport() { return udsTransport_; }
    GCodeExecutor& gcode() { return gcode_; }
    VirtualSdcard& sdcard() { return *sdcard_; }
    GcodeMacroRegistry& macros() { return *macros_; }
    FirmwareRetraction& firmwareRetraction() { return *firmwareRetraction_; }
#if TETHER_ENABLE_PRESSURE_ADVANCE
    PressureAdvance& pressureAdvance() { return *pressureAdvance_; }
#endif
    InputShaper& inputShaper() { return *inputShaper_; }
    objects::BedMesh& bedMesh() { return *bedMesh_; }
    KlippySettings& settings() { return settings_; }
    DeltaPrinter& deltaPrinter() { return *deltaPrinter_; }
    RotaryDeltaPrinter& rotaryDeltaPrinter() { return *rotaryDeltaPrinter_; }
    TmcDriverConfig& tmcConfig() { return *tmcConfig_; }
    FilamentLoader& filamentLoader() { return *filamentLoader_; }
    MultiMcuManager& multiMcuManager() { return *multiMcuManager_; }
    SkewCorrection& skewCorrection() { return *skewCorrection_; }
    CaseLight& caseLight() { return *caseLight_; }

    // Printer object accessors
    std::shared_ptr<ExtruderObject>& extruderObject() { return extruderObj_; }
    std::shared_ptr<HeaterBedObject>& heaterBedObject() { return heaterBedObj_; }
    std::shared_ptr<FanObject>& fanObject() { return fanObj_; }
    std::shared_ptr<PrintStatsObject>& printStatsObject() { return printStatsObj_; }
    std::shared_ptr<ToolheadObject>& toolheadObject() { return toolheadObj_; }
    std::shared_ptr<DisplayStatusObject>& displayStatusObject() { return displayStatusObj_; }
    std::shared_ptr<PauseResumeObject>& pauseResumeObject() { return pauseResumeObj_; }
    std::shared_ptr<MotionReportObject>& motionReportObject() { return motionReportObj_; }
    std::shared_ptr<BedMeshObject>& bedMeshObject() { return bedMeshObj_; }
    std::shared_ptr<QueryEndstopsObject>& queryEndstopsObject() { return queryEndstopsObj_; }
    std::shared_ptr<McuObject>& mcuObject() { return mcuObj_; }
    std::shared_ptr<SystemStatsObject>& systemStatsObject() { return systemStatsObj_; }
    std::shared_ptr<class GcodeObject>& gcodeObject() { return gcodeObj_; }
    std::shared_ptr<IdleTimeoutObject>& idleTimeoutObject() { return idleTimeoutObj_; }
    std::shared_ptr<StepperEnableObject>& stepperEnableObject() { return stepperEnableObj_; }

    /**
     * @brief Set the initial toolhead position (machine coordinates).
     * Updates motionState_, toolhead, motion_report, and gcode_move objects.
     * Use this to place the toolhead at a specific physical position before
     * homing (G28 will move from this position to the endstop).
     * @param pos Machine-space position (X, Y, Z, E).
     */
    void setToolheadPosition(const std::array<double, 4>& pos) {
        motionState_.position = pos;
        if (toolheadObj_) toolheadObj_->setPosition(pos);
        if (motionReportObj_) motionReportObj_->setPosition(pos);
        if (gcodeMoveObj_) gcodeMoveObj_->setGcodePosition(pos);
    }

    // Heater/Fan/Probe backends
    /**
     * @brief Set the heater for extruder index 0 (single-extruder convenience).
     * @param h Heater object backing the extruder.
     */
    void setExtruderHeater(std::shared_ptr<objects::Heater> h) {
        setExtruderHeater(0, h);
    }
    /**
     * @brief Set the heater for a specific extruder index (multi-extruder).
     * Updates the active extruder object if this index is the active one.
     * @param index Extruder index (0-based).
     * @param h Heater object backing that extruder.
     */
    void setExtruderHeater(int index, std::shared_ptr<objects::Heater> h) {
        extruderHeaters_[index] = h;
        if (index == activeExtruder_) {
            extruderHeater_ = h;
            refreshExtruderObject();
        }
    }
    /**
     * @brief Select the active extruder by index (T-command).
     * Updates extruderHeater_ and extruderObj_ to point at this extruder.
     * @param index Extruder to activate (0-based).
     */
    void setActiveExtruder(int index) {
        activeExtruder_ = index;
        auto it = extruderHeaters_.find(index);
        extruderHeater_ = (it != extruderHeaters_.end()) ? it->second : nullptr;
        refreshExtruderObject();
    }
    /**@return The active extruder index. */
    int activeExtruder() const { return activeExtruder_; }
    /**
     * @return The heater for a given extruder index, or nullptr.
     * @param index Extruder index (0-based).
     */
    std::shared_ptr<objects::Heater> extruderHeater(int index) const {
        auto it = extruderHeaters_.find(index);
        return (it != extruderHeaters_.end()) ? it->second : nullptr;
    }
    void setHeaterBed(std::shared_ptr<objects::Heater> h) {
        heaterBed_ = h;
    }
    void setFan(std::shared_ptr<objects::Fan> f) {
        fan_ = f;
    }
    void setProbe(std::shared_ptr<objects::Probe> p) {
        probe_ = p;
        probeObj_ = std::make_shared<ProbeObject>(p);
        server_.registerObject(probeObj_);
    }

    /**
     * @brief Register an ADC read callback for a given pin name.
     * Used by auto-wired thermistor sensors to read real ADC values.
     * @param pin Pin name (e.g. "PA4", matching sensor_pin in config).
     * @param func Callback returning the current ADC value (0..adcMax).
     */
    void registerAdcCallback(const std::string& pin, std::function<double()> func) {
        adcCallbacks_[pin] = std::move(func);
    }

    /**
     * @brief Get the ADC callback for a pin, or nullptr if not registered.
     * @param pin ADC pin name as used in the config.
     * @return Registered callback, or an empty std::function.
     */
    std::function<double()> adcCallback(const std::string& pin) const {
        auto it = adcCallbacks_.find(pin);
        return (it != adcCallbacks_.end()) ? it->second : nullptr;
    }

    /**
     * @brief Register an SPI transfer callback for a given SPI bus name.
     * Used by auto-wired thermocouple and ADXL345 sensors.
     * @param bus SPI bus name (e.g. "spi0", matching spi_bus in config).
     * @param func Callback performing a full-duplex SPI transfer.
     */
    void registerSpiCallback(const std::string& bus,
                             std::function<std::vector<uint8_t>(std::span<const uint8_t>)> func) {
        spiCallbacks_[bus] = std::move(func);
    }

    /**
     * @brief Get the SPI callback for a bus, or nullptr if not registered.
     * @param bus SPI bus name.
     * @return Registered callback, or an empty std::function.
     */
    std::function<std::vector<uint8_t>(std::span<const uint8_t>)>
    spiCallback(const std::string& bus) const {
        auto it = spiCallbacks_.find(bus);
        return (it != spiCallbacks_.end()) ? it->second : nullptr;
    }

    /**
     * @brief Register an endstop for an axis (for M119/query_endstops).
     * @param axis Axis name (e.g. "x", "y", "z").
     * @param e Endstop object backing that axis.
     */
    void setEndstop(const std::string& axis, std::shared_ptr<objects::Endstop> e) {
        endstops_[axis] = e;
    }

    /**
     * @brief Set the ADXL345 accelerometer (for input shaper calibration).
     * @param a Accelerometer backend to expose as the "adxl345" object.
     */
    void setAdxl345(std::shared_ptr<objects::Adxl345> a) {
        adxl345_ = a;
        adxl345Obj_ = std::make_shared<Adxl345Object>(a);
        server_.unregisterObject("adxl345");
        server_.registerObject(adxl345Obj_);
    }

    /**
     * @brief Set the PID autotuning method to use for M303/PID_CALIBRATE.
     * Default is RelayFeedback (Åström-Hägglund).  All Tether autotuning
     * methods are supported (see AutotuneMethod enum).
     * @param method Autotuning method used by M303/PID_CALIBRATE.
     */
    void setPIDAutotuneMethod(AutotuneMethod method) {
        pidAutotuneMethod_ = method;
    }

    /**
     * @brief Get the currently configured PID autotuning method.
     * @return Autotuning method used by M303/PID_CALIBRATE.
     */
    AutotuneMethod pidAutotuneMethod() const { return pidAutotuneMethod_; }

    /**
     * @brief Set the I2C bus (for M260/M261 I2C commands).
     * @param i2c I2C backend to expose as the "i2c" object.
     */
    void setI2cBus(std::shared_ptr<objects::I2c> i2c) {
        i2cBus_ = i2c;
        server_.registerObject(std::make_shared<I2cObject>(i2c));
    }

    /**
     * @brief Register a temperature sensor (e.g. "temperature_sensor chamber").
     * @param name Sensor object name as it appears in the config.
     * @param sensor Temperature sensor backend to expose.
     */
    void registerTemperatureSensor(const std::string& name,
                                    std::shared_ptr<objects::TemperatureSensor> sensor) {
        auto obj = std::make_shared<TemperatureSensorObject>(name, sensor);
        server_.registerObject(obj);
    }

    /**
     * @brief Register a filament switch sensor.
     * @param name Sensor object name as it appears in the config.
     * @param sensor Filament sensor backend to expose.
     */
    void registerFilamentSwitchSensor(const std::string& name,
                                       std::shared_ptr<objects::FilamentSensor> sensor) {
        auto obj = std::make_shared<FilamentSwitchSensorObject>(name, sensor);
        server_.registerObject(obj);
    }

    /**
     * @brief Register a digital output pin.
     * @param name Pin object name as it appears in the config.
     * @param dev Digital-output backend to expose.
     */
    void registerDigitalOut(const std::string& name,
                             std::shared_ptr<objects::DigitalOut> dev) {
        server_.registerObject(std::make_shared<DigitalOutObject>(dev, name));
    }

    /**
     * @brief Register a PWM output pin.
     * @param name Pin object name as it appears in the config.
     * @param dev PWM-output backend to expose.
     */
    void registerPWMOut(const std::string& name,
                         std::shared_ptr<objects::PWMOut> dev) {
        server_.registerObject(std::make_shared<PWMOutObject>(dev, name));
    }

    /**
     * @brief Register an analog input pin.
     * @param name Pin object name as it appears in the config.
     * @param dev Analog-input backend to expose.
     */
    void registerAnalogIn(const std::string& name,
                           std::shared_ptr<objects::AnalogIn> dev) {
        server_.registerObject(std::make_shared<AnalogInObject>(dev, name));
    }

    /**
     * @brief Register a Neopixel LED strip.
     * @param name Strip object name as it appears in the config.
     * @param dev Neopixel backend to expose.
     */
    void registerNeopixel(const std::string& name,
                           std::shared_ptr<objects::Neopixel> dev) {
        server_.registerObject(std::make_shared<NeopixelObject>(dev, name));
    }

    /**
     * @brief Register a pulse counter.
     * @param name Counter object name as it appears in the config.
     * @param dev Pulse-counter backend to expose.
     */
    void registerPulseCounter(const std::string& name,
                               std::shared_ptr<objects::PulseCounter> dev) {
        server_.registerObject(std::make_shared<PulseCounterObject>(dev, name));
    }

    /**
     * @brief Register a Hall filament sensor.
     * @param name Sensor object name as it appears in the config.
     * @param dev Hall-sensor backend to expose.
     */
    void registerHallFilamentSensor(const std::string& name,
                                     std::shared_ptr<objects::HallFilamentSensor> dev) {
        server_.registerObject(std::make_shared<HallFilamentSensorObject>(dev, name));
    }

    /**
     * @brief Register a TMC UART driver.
     * @param name Driver object name as it appears in the config.
     * @param dev TMC UART backend to expose.
     */
    void registerTmcUart(const std::string& name,
                          std::shared_ptr<objects::TmcUart> dev) {
        server_.registerObject(std::make_shared<TmcUartObject>(dev, name));
    }

    // ------------------------------------------------------------------
    // Lifecycle
    // ------------------------------------------------------------------

    bool start() {
        return udsTransport_.start();
    }

    void stop() {
        udsTransport_.stop();
    }

    /**@return The motion backend's KlippyHost, or nullptr if not configured. */
    klippy::KlippyHost* motionHost() { return motionHost_.get(); }

    /**
     * @return The motion backend's device interface, or nullptr if not configured
     *         or no in-process device was created.
     */
    device::IKlipperDevice* motionDevice() { return motionDevice_.get(); }

    /**@return The motion backend's MotionDispatcher, or nullptr if not configured. */
    motion::MotionDispatcher* motionDispatcher() { return motionDispatcher_.get(); }

#if TETHER_ENABLE_PRESSURE_ADVANCE
    /**
     * @return The shared extrusion-flow tracker (may be null if no motion
     *         backend is configured). Updated by the dispatcher on each move.
     */
    std::shared_ptr<motion::ExtrusionFlowTracker> extrusionFlowTracker() {
        return extrusionFlowTracker_;
    }

    /**@return The flow-adaptive heater controller, or nullptr if not enabled. */
    std::shared_ptr<tether::control::extrusion::FlowAdaptiveHeaterController>
    flowAdaptiveHeater() { return flowAdaptiveHeater_; }

    /**
     * @brief Apply the current flow-adaptive heater settings from settings_.
     * Builds the controller if enabled and wires it to the extruder heater
     * and the extrusion flow tracker. Called from applySettings() and from
     * the SET_HEATER_FLOW_COMPENSATION G-code command.
     */
    void applyFlowAdaptiveHeaterSettings() { applyFlowAdaptiveHeaterSettingsImpl(); }

    /**@return The active deconvolution controller type name, or "none". */
    const std::string& deconvolutionControllerType() const {
        return settings_.deconvolutionController;
    }

    /**@return True if the deconvolution controller is enabled at runtime. */
    bool deconvolutionEnabled() const { return settings_.deconvolutionEnabled; }

    /**@return The LTI frequency-domain deconvolver, or nullptr if not active. */
    std::shared_ptr<tether::control::extrusion::LTIFrequencyDomainDeconvolver>
    ltiDeconvolver() { return ltiDeconvolver_; }

    /**@return The overlap-add LPV deconvolver, or nullptr if not active. */
    std::shared_ptr<tether::control::extrusion::OverlapAddLPVDeconvolver>
    overlapAddDeconvolver() { return overlapAddDeconvolver_; }

    /**@return The ARX LPV inverse filter, or nullptr if not active. */
    std::shared_ptr<tether::control::extrusion::ARXLPVInverseFilter>
    arxInverseFilter() { return arxInverseFilter_; }

    /**@return The state-space LPV input estimator, or nullptr if not active. */
    std::shared_ptr<tether::control::extrusion::StateSpaceLPVInputEstimator>
    stateSpaceEstimator() { return stateSpaceEstimator_; }

    /**
     * @brief Apply the current deconvolution controller settings from
     * settings_. Builds the selected controller if enabled. Called from
     * applySettings() and from the SET_DECONVOLUTION_CONTROLLER G-code
     * command.
     */
    void applyDeconvolutionSettings() { applyDeconvolutionSettingsImpl(); }
#endif

    /**
     * @return True if the motion backend is wired and the host is ready
     *         (connected + dict downloaded + clock synced).
     */
    bool motionBackendReady() const {
        return motionHost_ && motionHost_->isReady();
    }

    /**
     * @brief Pump the motion backend: pump the device (if in-process) and
     *        the host so protocol messages flow. Call this periodically
     *        (e.g. from tick()) when using the motion backend.
     *        Also ticks the StepScheduler so queued steps can fire.
     */
    void pumpMotionBackend() {
        if (motionDevice_) {
            motionDevice_->pump();
            motionDevice_->tickStepScheduler();
        }
        if (motionHost_) motionHost_->pump();
    }

    /**
     * @brief Update motionState_/toolhead from the virtual stepper positions.
     * Converts step counts back to machine coordinates using the configured
     * steps-per-mm and the active kinematics transform.
     */
    void updateToolheadFromSteppers() {
        if (!motionDevice_ || !motionBackendCfg_) return;
        const auto& spm = motionBackendCfg_->stepsPerMm;

        std::array<double, 4> motorMm{};
        for (size_t i = 0; i < 4; ++i) {
            int32_t steps = deviceSteppers_[i]->position();
            motorMm[i] = (spm[i] != 0.0)
                ? static_cast<double>(steps) / spm[i]
                : 0.0;
        }

        auto cart = kinematicsTransform_.inverseActuatorKinematics(
            motorMm[0], motorMm[1], motorMm[2]);
        std::array<double, 4> pos = {cart[0], cart[1], cart[2], motorMm[3]};

        // Simple velocity estimate from the last tick.
        std::array<double, 4> velocity{};
        for (size_t i = 0; i < 4; ++i) {
            double dt = simTickDt_;
            if (dt > 0.0) velocity[i] = (pos[i] - lastStepperPosition_[i]) / dt;
        }
        lastStepperPosition_ = pos;

        motionState_.position = pos;
        if (toolheadObj_) toolheadObj_->setPosition(pos);
        if (motionReportObj_) {
            motionReportObj_->setPosition(pos);
            motionReportObj_->setVelocity(
                std::sqrt(velocity[0]*velocity[0] +
                          velocity[1]*velocity[1] +
                          velocity[2]*velocity[2]));
        }
    }

    /**
     * @brief Set virtual stepper counters and motion-dispatcher position
     *        to the current logical position (used after homing/G92).
     */
    void syncSteppersAndDispatcher() {
        if (!motionDevice_ || !motionBackendCfg_) return;
        const auto& spm = motionBackendCfg_->stepsPerMm;

        auto motorMm = kinematicsTransform_.forwardActuatorKinematics(
            motionState_.position[0], motionState_.position[1],
            motionState_.position[2]);

        for (size_t i = 0; i < 3; ++i) {
            int32_t steps = static_cast<int32_t>(std::llround(motorMm[i] * spm[i]));
            deviceSteppers_[i]->setPosition(steps);
        }
        deviceSteppers_[3]->setPosition(
            static_cast<int32_t>(std::llround(motionState_.position[3] * spm[3])));

        if (motionDispatcher_) {
            motionDispatcher_->setPosition(motionState_.position);
        }
        lastStepperPosition_ = motionState_.position;
    }

    /**
     * @brief Execute a G-code script.
     * @param script G-code text (may contain several lines).
     * @return true when every block executed without error.
     */
    bool executeGcode(const std::string& script) {
        std::lock_guard<std::recursive_mutex> lock(instanceMutex_);
        return gcode_.execute(script);
    }

    /**
     * @brief Register a G-code macro.
     * @param macro Macro definition (name, parameters, body).
     */
    void registerMacro(const GcodeMacro& macro) {
        macros_->registerMacro(macro);
        // Register a printer object for the macro
        auto obj = std::make_shared<GcodeMacroObject>(macro.name, macros_);
        server_.registerObject(obj);
    }

    // === Config processing (extracted to .ipp) ===
    #include "tether/klipper/klippy/KlippyInstanceConfigProcessing.ipp"

    /**
     * @brief Set up the motion backend: create KlippyHost (+ optional
     * KlipperDevice), connect, download dict, sync clock, create
     * MotionDispatcher, and override the G-code move callback to route
     * moves through the real Klipper wire protocol.
     */
    void setupMotionBackend() {
        auto& mb = *config_.motionBackend;
        motionBackendCfg_ = config_.motionBackend;

        // Build the data dictionary if not pre-provided.
        protocol::DataDictionary dict = mb.dict;
        if (dict.messages().empty()) {
            config::KlipperConfig cfg;
            config::withStandardCommands(cfg, mb.clockFreqHz);
            dict = cfg.build();
        }

        // Create the in-process device if a device transport is provided.
        if (mb.deviceTransport) {
            device::KlipperDeviceConfig dcfg;
            dcfg.clockFreqHz = mb.clockFreqHz;
            dcfg.useStepScheduler = mb.useStepScheduler;
            motionDevice_ = std::make_unique<device::KlipperDevice>(
                mb.deviceTransport, dict, dcfg);
            motionDevice_->start();
            if (mb.registerDeviceSteppers) {
                for (uint8_t i = 0; i < 4; ++i) {
                    auto s = std::make_shared<objects::Stepper>(i);
                    motionDevice_->registerStepper(s);
                    deviceSteppers_.push_back(s);
                }
                motionDevice_->enableStepperMotion();
            }
        }

        // Create the host and connect.
        motionHost_ = std::make_unique<klippy::KlippyHost>(mb.hostTransport);
        if (mb.autoConnect) {
            motionHost_->connect();
            auto devicePump = [this]() {
                if (motionDevice_) motionDevice_->pump();
            };
            if (!motionHost_->downloadDictionary(devicePump)) return;
            if (!motionHost_->syncClock(devicePump)) return;
        }

        // Create the motion dispatcher.
        motion::MotionDispatcher::Config dcfg;
        for (size_t i = 0; i < 4; ++i) {
            dcfg.axisConfigs[i] = {mb.stepsPerMm[i], mb.invertDirection[i]};
        }
        dcfg.axisOids = mb.axisOids;
        dcfg.clockFreqHz = mb.clockFreqHz;
        dcfg.sampleIntervalSec = mb.sampleIntervalSec;
        if (settings_.maxVelocity > 0.0) {
            dcfg.limits.axis.maxVelocity = {
                settings_.maxVelocity, settings_.maxVelocity,
                settings_.maxVelocity, settings_.maxVelocity};
            dcfg.limits.path.maxPathVelocity = settings_.maxVelocity;
        }
        if (settings_.maxAccel > 0.0) {
            dcfg.limits.axis.maxAcceleration = {
                settings_.maxAccel, settings_.maxAccel,
                settings_.maxAccel, settings_.maxAccel};
            dcfg.limits.path.maxPathAcceleration = settings_.maxAccel;
        }
        if (settings_.jerk > 0.0) {
            dcfg.limits.axis.maxJerk = {
                settings_.jerk, settings_.jerk,
                settings_.jerk, settings_.jerk};
            dcfg.limits.path.maxPathJerk = settings_.jerk;
        }
        // Real extruder hardware limits on the E axis. Upstream Klipper
        // applies max_extrude_only_* only to extrusion-only moves and
        // leaves printing moves unconstrained on the extruder axis; the
        // stepper hardware limit physically applies on every move, so
        // Tether wires these as genuine per-axis limits. They bind when a
        // per-axis-aware (coupling-aware) profiler is active — see the
        // profiler selection below.
        if (settings_.maxFeedrate.count("e") && settings_.maxFeedrate.at("e") > 0.0) {
            dcfg.limits.axis.maxVelocity[3] = settings_.maxFeedrate.at("e");
        }
        if (settings_.extruderMaxAccel > 0.0) {
            dcfg.limits.axis.maxAcceleration[3] = settings_.extruderMaxAccel;
        }
        // Use the fast jerk-limited S-curve profiler instead of the more
        // expensive Pareto time-energy planner, matching Klipper's trapezoidal
        // step queues and keeping step generation latency low.
        dcfg.profilerType = MotionPlanner::ProfilerType::SCurve;
#if TETHER_ENABLE_PRESSURE_ADVANCE
        dcfg.pressureAdvance.enabled = mb.pressureAdvanceEnabled;
        dcfg.pressureAdvance.pressureAdvance = mb.pressureAdvance;
        dcfg.pressureAdvance.smoothTime = mb.smoothTime;
        dcfg.pressureAdvance.filamentDiameterMm = settings_.filamentDiameter;
        // The dispatcher's setPressureAdvanceConfig centralizes the
        // planner-side coupling sync: while PA is active the extruder
        // axis carries the PA coefficient as a velocity-feedforward
        // coupling and moves are planned with the coupling-aware Pareto
        // analytical planner — constraining the *physical* extruder
        // demand (v + PA·a, a + PA·j) rather than the nominal kinematics.
        // It applies both here at construction and to runtime
        // SET_PRESSURE_ADVANCE updates, restoring the SCurve profiler
        // when PA disengages.
        if (mb.extrusionCompensationModel == "power_law") {
            dcfg.pressureAdvance.model = motion::ExtrusionCompensationModel::PowerLaw;
            dcfg.pressureAdvance.powerLawBaseGain = mb.paConsistency;
            dcfg.pressureAdvance.flowIndex = mb.paFlowIndex;
            dcfg.pressureAdvance.maxCompensation = mb.paMaxCompensation;
        } else if (mb.extrusionCompensationModel == "cross_wlf") {
            dcfg.pressureAdvance.model = motion::ExtrusionCompensationModel::CrossWlf;
            dcfg.pressureAdvance.crossWlfCompressibilityOverArea =
                mb.crossWlfCompressibilityOverArea;
            dcfg.pressureAdvance.meltTempC = mb.meltTempC;
            dcfg.pressureAdvance.maxCompensation = mb.paMaxCompensation;
        }
#endif
        motionDispatcher_ = std::make_unique<motion::MotionDispatcher>(dcfg);
        motionDispatcher_->setKinematicsTransform(kinematicsTransform_);
        motionDispatcher_->setPosition(motionState_.position);

#if TETHER_ENABLE_PRESSURE_ADVANCE
        // Create the shared extrusion-flow tracker and wire it to the
        // dispatcher so the flow-adaptive heater compensation can react.
        extrusionFlowTracker_ = std::make_shared<motion::ExtrusionFlowTracker>();
        extrusionFlowTracker_->setFilamentDiameterMm(settings_.filamentDiameter);
        motionDispatcher_->setFlowTracker(extrusionFlowTracker_);
#endif

        // Wire the dispatcher's send callback to the host's step sender.
        // Pump both device and host when the serial window is full.
        motionDispatcher_->setSendCallback(
            [this](const std::vector<motion::AxisStepSequence>& seqs) {
                return motionHost_->sendStepSequences(seqs, [this]() {
                    if (motionDevice_) motionDevice_->pump();
                    motionHost_->pump();
                });
            });

        // Wire the clock provider to the host's clock sync.
        motionDispatcher_->setClockProvider([this]() {
            return motionHost_->clockSync().isSynchronised()
                ? motionHost_->clockSync().hostToMcu(clock::HostClock::now())
                : 0u;
        });

        // Override the G-code move callback to route through the dispatcher
        // in addition to updating the printer object model.
        gcode_.callbacks().move = [this](double x, double y, double z,
                                          double e, double speed) {
            // Apply G-code offset (program-space additive) then the
            // coordinate transform (WCS + G52 + G68 rotation + G51 scale)
            // before routing to the motion dispatcher in machine coords.
            double px = x + gcodeOffset_[0];
            double py = y + gcodeOffset_[1];
            double pz = z + gcodeOffset_[2];
            auto m = motionState_.coordTransform.toMachineXYZ(px, py, pz);
            if (motionDispatcher_) {
                motionDispatcher_->move(m[0], m[1], m[2],
                                        e + gcodeOffset_[3], speed);
            }
            // Report program coordinates for gcode_move.gcode_position.
            std::array<double, 4> gpos = {px, py, pz, e + gcodeOffset_[3]};
            gcodeMoveObj_->setGcodePosition(gpos);

            // The real stepper backend will execute the move; tick() will
            // update the toolhead from the actual stepper counters. Show an
            // immediate target preview for UIs/tests.
            std::array<double, 4> target = {m[0], m[1], m[2], e + gcodeOffset_[3]};
            if (toolheadObj_) toolheadObj_->setPosition(target);
            if (motionReportObj_) {
                motionReportObj_->setPosition(target);
                motionReportObj_->setVelocity(speed);
            }

            moveQueueDepth_++;
        };
    }

#if TETHER_ENABLE_PRESSURE_ADVANCE
    /**
     * @brief Apply the current flow-adaptive heater settings from settings_.
     * Builds the controller if enabled and wires it to the extruder heater
     * and the extrusion flow tracker. Called from applySettings() and from
     * the SET_HEATER_FLOW_COMPENSATION G-code command.
     */
    void applyFlowAdaptiveHeaterSettingsImpl() {
        if (!settings_.heaterFlowPreEmphasis) {
            flowAdaptiveHeater_.reset();
            if (extruderHeater_) extruderHeater_->setFlowCompensation(nullptr);
            return;
        }
        tether::control::extrusion::FlowAdaptiveHeaterParams p;
        p.filamentHeatCapacity = settings_.filamentHeatCapacity;
        p.heaterBlockCapacitance = settings_.heaterBlockCapacitance;
        p.sensorCapacitance = settings_.sensorCapacitance;
        p.meltZoneCapacitance = settings_.meltZoneCapacitance;
        p.heaterSensorConductance = settings_.heaterSensorConductance;
        p.sensorMeltConductance = settings_.sensorMeltConductance;
        p.luenbergerGainHeater = settings_.luenbergerGainHeater;
        p.luenbergerGainSensor = settings_.luenbergerGainSensor;
        p.luenbergerGainMelt = settings_.luenbergerGainMelt;
        p.debtTimeConstant = settings_.debtTimeConstant;
        p.maxPreEmphasisPower = settings_.maxPreEmphasisPower;
        p.maxPostEmphasisPower = settings_.maxPostEmphasisPower;
        p.maxHeaterOvershoot = settings_.maxHeaterOvershoot;
        if (!flowAdaptiveHeater_) {
            flowAdaptiveHeater_ = std::make_shared<
                tether::control::extrusion::FlowAdaptiveHeaterController>(p);
            // Inherit PID gains from the extruder heater if available.
            if (extruderHeater_) {
                const auto& hp = extruderHeater_->pidParams();
                flowAdaptiveHeater_->setGains(hp.Kp, hp.Ki, hp.Kd);
            }
        } else {
            flowAdaptiveHeater_->setParams(p);
        }
        // Wire the flow tracker so the controller can read the current flow.
        // The actual per-cycle flow is fed by the application calling
        // flowAdaptiveHeater()->setFlow(...) before compute(), or by the
        // Heater hook reading from the shared tracker.
        if (extruderHeater_ && extrusionFlowTracker_) {
            extruderHeater_->setFlowCompensation(flowAdaptiveHeater_,
                                                 extrusionFlowTracker_);
        }
    }

    /**
     * @brief Apply the current deconvolution controller settings from
     * settings_. Builds the selected controller if enabled, or tears down
     * all controllers if disabled. Called from applySettings() and from
     * the SET_DECONVOLUTION_CONTROLLER G-code command.
     */
    void applyDeconvolutionSettingsImpl() {
        // Tear down all controllers when disabled or set to "none".
        const auto& type = settings_.deconvolutionController;
        if (type == "none" || !settings_.deconvolutionEnabled) {
            ltiDeconvolver_.reset();
            overlapAddDeconvolver_.reset();
            arxInverseFilter_.reset();
            stateSpaceEstimator_.reset();
            if (deconvolutionObj_) {
                deconvolutionObj_->setController("none");
                deconvolutionObj_->setEnabled(false);
            }
            return;
        }

        // Build or reconfigure the selected controller.
        if (type == "lti_freq") {
            if (!ltiDeconvolver_) {
                tether::control::extrusion::LTIDeconvolutionParams p;
                p.lambda = settings_.deconvolutionLambda;
                p.padToPowerOfTwo = settings_.ltiPadToPowerOfTwo;
                ltiDeconvolver_ = std::make_shared<
                    tether::control::extrusion::LTIFrequencyDomainDeconvolver>(p);
            } else {
                ltiDeconvolver_->setLambda(settings_.deconvolutionLambda);
            }
            // Clear other controllers.
            overlapAddDeconvolver_.reset();
            arxInverseFilter_.reset();
            stateSpaceEstimator_.reset();
        } else if (type == "overlap_add_lpv") {
            if (!overlapAddDeconvolver_) {
                tether::control::extrusion::OverlapAddLPVParams p;
                p.blockSize = settings_.overlapAddBlockSize;
                p.overlapRatio = settings_.overlapAddOverlapRatio;
                p.lambda = settings_.deconvolutionLambda;
                overlapAddDeconvolver_ = std::make_shared<
                    tether::control::extrusion::OverlapAddLPVDeconvolver>(p);
            }
            ltiDeconvolver_.reset();
            arxInverseFilter_.reset();
            stateSpaceEstimator_.reset();
        } else if (type == "arx_lpv") {
            if (!arxInverseFilter_) {
                arxInverseFilter_ = std::make_shared<
                    tether::control::extrusion::ARXLPVInverseFilter>(
                        settings_.arxNa, settings_.arxNb);
            }
            ltiDeconvolver_.reset();
            overlapAddDeconvolver_.reset();
            stateSpaceEstimator_.reset();
        } else if (type == "statespace_lpv") {
            if (!stateSpaceEstimator_) {
                tether::control::extrusion::StateSpaceLPVParams p;
                p.lambda = settings_.deconvolutionLambda;
                stateSpaceEstimator_ = std::make_shared<
                    tether::control::extrusion::StateSpaceLPVInputEstimator>(
                        settings_.stateSpaceStateDim,
                        settings_.stateSpaceInputDim,
                        settings_.stateSpaceOutputDim, p);
            } else {
                stateSpaceEstimator_->setLambda(settings_.deconvolutionLambda);
            }
            ltiDeconvolver_.reset();
            overlapAddDeconvolver_.reset();
            arxInverseFilter_.reset();
        }

        // Update the printer object.
        if (deconvolutionObj_) {
            deconvolutionObj_->setController(type);
            deconvolutionObj_->setEnabled(true);
        }
    }
#endif

    /**
     * @brief Set a custom system stats provider (for testing).
     * Pass nullptr to restore the default Linux provider.
     * @param provider Stats source to use.
     */
    void setSystemStatsProvider(std::shared_ptr<ISystemStatsProvider> provider) {
        systemStatsProvider_ = std::move(provider);
    }

    /**@brief Update system statistics (call periodically). */
    void updateSystemStats() {
        if (!systemStatsObj_) return;
        if (!systemStatsProvider_) {
            systemStatsProvider_ = std::make_shared<LinuxSystemStatsProvider>();
        }
        auto snap = systemStatsProvider_->readStats();
        systemStatsObj_->setSysload(snap.sysload);
        systemStatsObj_->setMemavail(static_cast<size_t>(snap.memAvailable * 1024.0));
    }

    /**
     * @brief Update MCU statistics (call periodically with real MCU data).
     * @param bytesRead Bytes received from the MCU since the last call.
     * @param bytesWrite Bytes sent to the MCU since the last call.
     * @param retransmits Retransmissions since the last call.
     * @param mcuAwake MCU busy time [s].
     */
    void updateMcuStats(uint32_t bytesRead, uint32_t bytesWrite,
                        uint32_t retransmits, double mcuAwake) {
        if (mcuObj_) {
            mcuObj_->setStats(mcuAwake, bytesRead, bytesWrite, retransmits);
        }
    }

    /**
     * @brief Set the simulation tick dt (seconds) used for homing steps.
     * @param dt Simulation step [s].
     */
    void setSimTickDt(double dt) { simTickDt_ = dt; }

    /**
     * @brief Step all active homing axis simulators by simTickDt_.
     * Updates toolhead/motion positions in real-time. When all axes
     * complete, marks them as homed and clears the active homing state.
     */
    void stepActiveHoming() {
        // Prevent an in-progress S-curve move from overriding homing positions
        // while axes are still seeking their endstops.
        if (!activeHomingAxes_.empty() && activeMove_) {
            activeMove_->finish();
        }
        bool allComplete = true;
        for (auto& ah : activeHomingAxes_) {
            if (!ah.sim || ah.sim->isComplete()) continue;
            // Step the simulator — use a small dt for smooth motion
            auto result = ah.sim->step(simTickDt_);
            motionState_.position[ah.axisIndex] = result.position;
            if (!result.complete) allComplete = false;
        }

        // Update printer objects with current positions
        {
            std::array<double, 4> pos = motionState_.position;
            if (toolheadObj_) toolheadObj_->setPosition(pos);
            if (motionReportObj_) motionReportObj_->setPosition(pos);
            if (gcodeMoveObj_) gcodeMoveObj_->setGcodePosition(pos);
        }

        if (allComplete) {
            // Mark axes as homed
            if (toolheadObj_) toolheadObj_->setHomedAxes(pendingHomedAxes_);
            activeHomingAxes_.clear();
            pendingHomedAxes_.clear();
            // Keep the virtual stepper counters and motion-dispatcher origin
            // in sync with the newly homed logical position.
            syncSteppersAndDispatcher();
            // Track activity for idle timeout
            lastActivityTime_ = std::chrono::steady_clock::now();
        }
    }

    /**
     * @brief Step the active S-curve linear move by simTickDt_.
     * Updates toolhead/motion positions in real-time so the simulated
     * printer reaches the target with a smooth S-curve instead of jumping.
     */
    void stepActiveMove() {
        if (!activeMove_) return;

        auto result = activeMove_->step(simTickDt_);
        motionState_.position = result.position;

        if (toolheadObj_) toolheadObj_->setPosition(result.position);
        if (motionReportObj_) {
            motionReportObj_->setPosition(result.position);
            motionReportObj_->setVelocity(result.velocity);
        }

        if (result.complete) {
            activeMove_.reset();
        }
    }

    /**
     * @brief Start a new S-curve linear move to the given machine target.
     * @param target Machine-space target (X, Y, Z, E).
     * @param speed Requested feed rate [mm/s] (clamped to the max velocity).
     */
    void startLinearMove(const std::array<double, 4>& target, double speed) {
        activeMove_ = std::make_unique<Simulation::LinearMoveSimulator>();
        double maxV = (settings_.maxVelocity > 0.0) ? settings_.maxVelocity : 300.0;
        double maxA = (settings_.maxAccel > 0.0) ? settings_.maxAccel : 3000.0;
        double v = std::min(speed, maxV);
        double a = maxA;
        double j = (settings_.jerk > 100.0) ? settings_.jerk : maxA * 10.0;
        activeMove_->start(motionState_.position, target, v, a, j);
        noteActivity();
    }

    /**
     * @brief Process due delayed G-codes (call periodically).
     * Executes any delayed G-codes whose scheduled time has passed.
     * Also checks idle timeout and executes timeout G-code if expired.
     */
    void tick() {
        std::lock_guard<std::recursive_mutex> lock(instanceMutex_);
        auto now = std::chrono::steady_clock::now();

        // Pump the motion backend so protocol messages flow.
        pumpMotionBackend();

        // Step active homing simulators (asynchronous homing)
        if (!activeHomingAxes_.empty()) {
            stepActiveHoming();
        }

        // Step active S-curve linear move
        if (activeMove_) {
            stepActiveMove();
        }

        // When the real stepper backend is active, the toolhead position is
        // derived from the virtual stepper counters (updated asynchronously
        // by the StepScheduler thread) instead of the software simulator.
        if (motionDevice_) {
            updateToolheadFromSteppers();
        }

        // Process delayed G-codes
        std::vector<std::string> toExecute;
        for (auto& [id, dg] : delayedGcodes_) {
            if (dg.enabled && now >= dg.scheduledTime) {
                toExecute.push_back(dg.gcode);
                dg.enabled = false;
            }
        }
        for (const auto& gcode : toExecute) {
            executeGcode(gcode);
        }

        // Check idle timeout
        checkIdleTimeout(now);
    }

    /**
     * @brief Check if idle timeout has expired and execute timeout G-code.
     * @param now Current steady-clock time.
     */
    void checkIdleTimeout(std::chrono::steady_clock::time_point now) {
        if (idleTimeout_ <= 0.0) return;
        if (settings_.idleTimeoutGcode.empty()) return;
        if (idleTimeoutState_ == "Printing") return;

        double idleSeconds = std::chrono::duration<double>(
            now - lastActivityTime_).count();
        if (idleSeconds >= idleTimeout_ && idleTimeoutState_ != "Idle") {
            // Transition to idle
            idleTimeoutState_ = "Idle";
            if (idleTimeoutObj_) {
                idleTimeoutObj_->setState("Idle");
            }
            executeGcode(settings_.idleTimeoutGcode);
        }
    }

    /**@brief Mark activity (resets idle timeout timer). */
    void noteActivity() {
        lastActivityTime_ = std::chrono::steady_clock::now();
        if (idleTimeoutState_ != "Printing") {
            idleTimeoutState_ = "Ready";
            if (idleTimeoutObj_) {
                idleTimeoutObj_->setState("Ready");
            }
        }
    }

    /**
     * @brief Set fan RPM from tachometer.
     * @param rpm Measured fan speed [RPM].
     */
    void setFanRpm(double rpm) {
        if (fanObj_) fanObj_->setRpm(rpm);
    }

    /**
     * @brief Set an ADC value (for QUERY_ADC to return).
     * @param name ADC pin name as used in the config.
     * @param value Raw ADC reading.
     */
    void setAdcValue(const std::string& name, double value) {
        adcValues_[name] = value;
    }

private:
    /**
     * @brief Rebuild extruderObj_ from the current active extruder heater.
     * Called after setExtruderHeater/setActiveExtruder so the printer
     * object always reflects the active extruder's heater.
     */
    void refreshExtruderObject() {
        auto newObj = std::make_shared<ExtruderObject>(extruderHeater_);
        newObj->setName("extruder");
        // Preserve settings from the old object if it existed.
        if (extruderObj_) {
#if TETHER_ENABLE_PRESSURE_ADVANCE
            newObj->setPressureAdvance(extruderObj_->pressureAdvance());
#endif
            newObj->setMinExtrudeTemp(extruderObj_->minExtrudeTemp());
            newObj->setMotionQueue(extruderObj_->motionQueue());
        }
        extruderObj_ = newObj;
        server_.unregisterObject("extruder");
        server_.registerObject(extruderObj_);
    }

    /**
     * @brief Push the tracked bed-mesh profile names into bedMeshObj_ so
     *        bed_mesh/dump_mesh reports them (KLIPPY-069).
     */
    void syncBedMeshProfilesToObject() {
        if (!bedMeshObj_) return;
        std::vector<std::string> names;
        names.reserve(bedMeshProfiles_.size());
        for (const auto& [name, prof] : bedMeshProfiles_) {
            (void)prof;
            names.push_back(name);
        }
        bedMeshObj_->setProfileNames(names);
    }

    void setupObjects() {
        // Create printer objects
        toolheadObj_ = std::make_shared<ToolheadObject>();
        displayStatusObj_ = std::make_shared<DisplayStatusObject>();
        pauseResumeObj_ = std::make_shared<PauseResumeObject>();
        printStatsObj_ = std::make_shared<PrintStatsObject>(sdcard_);
        motionReportObj_ = std::make_shared<MotionReportObject>();
        extruderObj_ = std::make_shared<ExtruderObject>(extruderHeater_);
        heaterBedObj_ = std::make_shared<HeaterBedObject>(heaterBed_);
        fanObj_ = std::make_shared<FanObject>(fan_);
        probeObj_ = std::make_shared<ProbeObject>(probe_);
        bedMeshObj_ = std::make_shared<BedMeshObject>(bedMesh_);
        mcuObj_ = std::make_shared<McuObject>();
        mcuObj_->setMcuVersion(config_.firmwareVersion);
        stepperEnableObj_ = std::make_shared<StepperEnableObject>();
        stepperEnableObj_->setStepperEnabled("stepper_x", true);
        stepperEnableObj_->setStepperEnabled("stepper_y", true);
        stepperEnableObj_->setStepperEnabled("stepper_z", true);
        stepperEnableObj_->setStepperEnabled("extruder", true);
        idleTimeoutObj_ = std::make_shared<IdleTimeoutObject>();
        systemStatsObj_ = std::make_shared<SystemStatsObject>();

        // Query endstops — wired to endstops_ map
        queryEndstopsObj_ = std::make_shared<QueryEndstopsObject>(
            [this]() {
                std::map<std::string, bool> states;
                for (const auto& [axis, es] : endstops_) {
                    states[axis] = es ? es->triggered() : false;
                }
                return states;
            });

        // ADXL345 (optional)
        if (adxl345_) {
            adxl345Obj_ = std::make_shared<Adxl345Object>(adxl345_);
        }

        auto heatersObj = std::make_shared<HeatersObject>();
        heatersObj->addHeater("extruder");
        heatersObj->addHeater("heater_bed");

        // gcode_move, configfile, webhooks, firmware_retraction
        gcodeMoveObj_ = std::make_shared<GcodeMoveObject>();
        configfileObj_ = std::make_shared<ConfigfileObject>();
        configfileObj_->setPath(config_.configPath);
        webhooksObj_ = std::make_shared<WebhooksObject>(server_);
        firmwareRetractionObj_ = std::make_shared<FirmwareRetractionObject>(firmwareRetraction_);

        // Replace the default stub objects with wired ones
        server_.unregisterObject("toolhead");
        server_.unregisterObject("pause_resume");
        server_.unregisterObject("virtual_sdcard");
        server_.unregisterObject("display_status");
        server_.unregisterObject("gcode_move");
        server_.unregisterObject("configfile");
        server_.unregisterObject("webhooks");

        // Register all objects
        server_.registerObject(toolheadObj_);
        server_.registerObject(displayStatusObj_);
        server_.registerObject(pauseResumeObj_);
        server_.registerObject(std::make_shared<VirtualSdcardObject>(sdcard_));
        server_.registerObject(printStatsObj_);
        server_.registerObject(motionReportObj_);
        server_.registerObject(extruderObj_);
        server_.registerObject(heaterBedObj_);
        server_.registerObject(fanObj_);
        server_.registerObject(heatersObj);
        server_.registerObject(mcuObj_);
        server_.registerObject(stepperEnableObj_);
        server_.registerObject(idleTimeoutObj_);
        server_.registerObject(systemStatsObj_);
        server_.registerObject(bedMeshObj_);
        server_.registerObject(queryEndstopsObj_);
        server_.registerObject(gcodeMoveObj_);
        server_.registerObject(configfileObj_);
        server_.registerObject(webhooksObj_);
        server_.registerObject(firmwareRetractionObj_);
        syncBedMeshProfilesToObject();
        if (probe_) server_.registerObject(probeObj_);
        if (adxl345Obj_) server_.registerObject(adxl345Obj_);

        // B4: Register new printer objects
        outputPinObj_ = std::make_shared<OutputPinObject>("output_pin");
        pwmToolObj_ = std::make_shared<PWMToolObject>("pwm_tool");
        temperatureFanObj_ = std::make_shared<TemperatureFanObject>("temperature_fan");
        controllerFanObj_ = std::make_shared<ControllerFanObject>("controller_fan");
        heaterFanObj_ = std::make_shared<HeaterFanObject>("heater_fan");
        fanGenericObj_ = std::make_shared<FanGenericObject>("fan_generic");
        ledObj_ = std::make_shared<LedObject>("led");
        dotstarObj_ = std::make_shared<DotstarObject>("dotstar");
        servoObj_ = std::make_shared<ServoObject>("servo");
        bltouchObj_ = std::make_shared<BltouchObject>();
        zTiltObj_ = std::make_shared<ZTiltObject>();
        quadGantryLevelObj_ = std::make_shared<QuadGantryLevelObject>();
        screwsTiltAdjustObj_ = std::make_shared<ScrewsTiltAdjustObject>();
        bedScrewsObj_ = std::make_shared<BedScrewsObject>();
        deltaCalibrateObj_ = std::make_shared<DeltaCalibrateObject>();
        skewCorrectionObj_ = std::make_shared<SkewCorrectionObject>();
        inputShaperObj_ = std::make_shared<InputShaperObject>();
#if TETHER_ENABLE_PRESSURE_ADVANCE
        pressureAdvanceObj_ = std::make_shared<PressureAdvanceObject>();
        deconvolutionObj_ = std::make_shared<DeconvolutionObject>();
#endif
        excludeObjectObj_ = std::make_shared<ExcludeObjectObject>();
        zThermalAdjustObj_ = std::make_shared<ZThermalAdjustObject>();
        heaterGenericObj_ = std::make_shared<HeaterGenericObject>("heater_generic");
        temperatureProbeObj_ = std::make_shared<TemperatureProbeObject>("temperature_probe");
        forceMoveObj_ = std::make_shared<ForceMoveObject>();
        dualCarriageObj_ = std::make_shared<DualCarriageObject>();
        extruderStepperObj_ = std::make_shared<ExtruderStepperObject>("extruder_stepper");
        manualStepperObj_ = std::make_shared<ManualStepperObject>("manual_stepper");
        endstopPhaseObj_ = std::make_shared<EndstopPhaseObject>("endstop_phase");
        safeZHomeObj_ = std::make_shared<SafeZHomeObject>();
        bedTiltObj_ = std::make_shared<BedTiltObject>();
        multiPinObj_ = std::make_shared<MultiPinObject>("multi_pin");
        buttonObj_ = std::make_shared<ButtonObject>("button");
        smartEffectorObj_ = std::make_shared<SmartEffectorObject>();
        tmcDriverObj_ = std::make_shared<TmcDriverObject>("tmc2209");

        server_.registerObject(outputPinObj_);
        server_.registerObject(pwmToolObj_);
        server_.registerObject(temperatureFanObj_);
        server_.registerObject(controllerFanObj_);
        server_.registerObject(heaterFanObj_);
        server_.registerObject(fanGenericObj_);
        server_.registerObject(ledObj_);
        server_.registerObject(dotstarObj_);
        server_.registerObject(servoObj_);
        server_.registerObject(bltouchObj_);
        server_.registerObject(zTiltObj_);
        server_.registerObject(quadGantryLevelObj_);
        server_.registerObject(screwsTiltAdjustObj_);
        server_.registerObject(bedScrewsObj_);
        server_.registerObject(deltaCalibrateObj_);
        server_.registerObject(skewCorrectionObj_);
        server_.registerObject(inputShaperObj_);
#if TETHER_ENABLE_PRESSURE_ADVANCE
        server_.registerObject(pressureAdvanceObj_);
        server_.registerObject(deconvolutionObj_);
#endif
        server_.registerObject(excludeObjectObj_);
        server_.registerObject(zThermalAdjustObj_);
        server_.registerObject(heaterGenericObj_);
        server_.registerObject(temperatureProbeObj_);
        server_.registerObject(forceMoveObj_);
        server_.registerObject(dualCarriageObj_);
        server_.registerObject(extruderStepperObj_);
        server_.registerObject(manualStepperObj_);
        server_.registerObject(endstopPhaseObj_);
        server_.registerObject(safeZHomeObj_);
        server_.registerObject(bedTiltObj_);
        server_.registerObject(multiPinObj_);
        server_.registerObject(buttonObj_);
        server_.registerObject(smartEffectorObj_);
        server_.registerObject(tmcDriverObj_);

        // D2: Register new printer objects
        manualProbeObj_ = std::make_shared<ManualProbeObject>();
        server_.registerObject(manualProbeObj_);
        filamentMotionSensorObj_ = std::make_shared<FilamentMotionSensorObject>("filament_motion_sensor");
        server_.registerObject(filamentMotionSensorObj_);
        loadCellObj_ = std::make_shared<LoadCellObject>("load_cell");
        server_.registerObject(loadCellObj_);
        canbusStatsObj_ = std::make_shared<CanbusStatsObject>("canbus_stats");
        server_.registerObject(canbusStatsObj_);
        pwmCycleTimeObj_ = std::make_shared<PWMCycleTimeObject>("pwm_cycle_time");
        server_.registerObject(pwmCycleTimeObj_);
        resonanceTesterObj_ = std::make_shared<ResonanceTesterObject>();
        server_.registerObject(resonanceTesterObj_);
        angleObj_ = std::make_shared<AngleObject>("angle");
        server_.registerObject(angleObj_);
        palette2Obj_ = std::make_shared<Palette2Object>();
        server_.registerObject(palette2Obj_);
        menuObj_ = std::make_shared<MenuObject>();
        server_.registerObject(menuObj_);
        gcodeObj_ = std::make_shared<GcodeObject>();
        server_.registerObject(gcodeObj_);

        // E4: Register new printer objects from PrinterObjectsE2.hpp
        delayedGcodeObj_ = std::make_shared<DelayedGcodeObject>("delayed_gcode");
        server_.registerObject(delayedGcodeObj_);
        saveVariablesObj_ = std::make_shared<SaveVariablesObject>();
        server_.registerObject(saveVariablesObj_);
        boardPinsObj_ = std::make_shared<BoardPinsObject>();
        server_.registerObject(boardPinsObj_);
    }


    // === G-code callbacks (extracted to .ipp) ===
    #include "tether/klipper/klippy/KlippyInstanceCallbacks.ipp"

    // === Extended command handlers (extracted to .ipp) ===
    #include "tether/klipper/klippy/KlippyInstanceExtendedCommands.ipp"


    // ------------------------------------------------------------------
    // Internal state
    // ------------------------------------------------------------------

    std::recursive_mutex instanceMutex_; /**< Protects KlippyInstance state (recursive: tick() may call executeGcode()) */
    KlippyInstanceConfig config_;
    KlippyServer server_;
    KlippyUdsServer udsTransport_;
    std::shared_ptr<ISystemStatsProvider> systemStatsProvider_; /**< Injectable system stats */
    std::shared_ptr<VirtualSdcard> sdcard_;
    std::shared_ptr<GcodeMacroRegistry> macros_;
    std::shared_ptr<FirmwareRetraction> firmwareRetraction_;
#if TETHER_ENABLE_PRESSURE_ADVANCE
    std::shared_ptr<PressureAdvance> pressureAdvance_;
#endif
    std::shared_ptr<InputShaper> inputShaper_;
    std::shared_ptr<objects::BedMesh> bedMesh_;
    std::shared_ptr<objects::Adxl345> adxl345_;

    // Motion backend (optional, wired when config_.motionBackend is set)
    std::shared_ptr<MotionBackendConfig> motionBackendCfg_;
    std::unique_ptr<klippy::KlippyHost> motionHost_;
    std::unique_ptr<device::IKlipperDevice> motionDevice_;
    std::unique_ptr<motion::MotionDispatcher> motionDispatcher_;
    std::vector<std::shared_ptr<objects::Stepper>> deviceSteppers_;
    std::array<double, 4> lastStepperPosition_{0, 0, 0, 0};
    bool steppersNeedSync_ = false;
#if TETHER_ENABLE_PRESSURE_ADVANCE
    /**
     * @brief Shared extrusion-flow tap between the dispatcher and the
     * flow-adaptive heater compensation.
     */
    std::shared_ptr<motion::ExtrusionFlowTracker> extrusionFlowTracker_;
    /**
     * @brief Optional flow-adaptive heater controller (built when
     * heater_flow_pre_emphasis is enabled in config or via G-code).
     */
    std::shared_ptr<tether::control::extrusion::FlowAdaptiveHeaterController>
        flowAdaptiveHeater_;
    /**@brief Deconvolution feedforward controllers (at most one active). */
    std::shared_ptr<tether::control::extrusion::LTIFrequencyDomainDeconvolver>
        ltiDeconvolver_;
    std::shared_ptr<tether::control::extrusion::OverlapAddLPVDeconvolver>
        overlapAddDeconvolver_;
    std::shared_ptr<tether::control::extrusion::ARXLPVInverseFilter>
        arxInverseFilter_;
    std::shared_ptr<tether::control::extrusion::StateSpaceLPVInputEstimator>
        stateSpaceEstimator_;
    /**@brief Deconvolution printer object (for status reporting). */
    std::shared_ptr<klippy::DeconvolutionObject> deconvolutionObj_;
#endif

    // Heater/Fan/Probe backends (set by user)
    std::shared_ptr<objects::Heater> extruderHeater_; /**< active extruder's heater */
    std::map<int, std::shared_ptr<objects::Heater>> extruderHeaters_; /**< per-index heaters */
    int activeExtruder_ = 0; /**< active extruder index (T-command) */
    std::shared_ptr<objects::Heater> heaterBed_;
    std::shared_ptr<objects::Fan> fan_;
    std::shared_ptr<objects::Probe> probe_;

    // Endstops (set by user)
    std::map<std::string, std::shared_ptr<objects::Endstop>> endstops_;

    // ADC/SPI callbacks (set by user for auto-wired sensors)
    std::map<std::string, std::function<double()>> adcCallbacks_;
    std::map<std::string, std::function<std::vector<uint8_t>(std::span<const uint8_t>)>> spiCallbacks_;

    // Printer objects are now inherited from PrinterObjectRegistry.

    // Advanced feature objects
    std::shared_ptr<DeltaPrinter> deltaPrinter_;
    std::shared_ptr<RotaryDeltaPrinter> rotaryDeltaPrinter_;
    std::shared_ptr<TmcDriverConfig> tmcConfig_;
    std::shared_ptr<FilamentLoader> filamentLoader_;
    std::shared_ptr<MultiMcuManager> multiMcuManager_;
    std::shared_ptr<SkewCorrection> skewCorrection_;
    std::shared_ptr<CaseLight> caseLight_;
    std::shared_ptr<objects::I2c> i2cBus_;

    // E4: Kinematics transform (wired from config)
    motion::KinematicsTransform kinematicsTransform_;

    // E4: Tracking which config-derived temp sensors have been registered
    std::set<std::string> configTempSensorsRegistered_;

    // G-code state
    PrinterMotionState motionState_;
    GCodeExecutor gcode_ = GCodeExecutor(GcodeCallbacks{});
    KlippySettings settings_;

    // Asynchronous homing state — when active, the homing simulators are
    // stepped on each tick() so the toolhead moves gradually toward the
    // endstop positions instead of jumping instantly.
    struct ActiveHomingAxis {
        std::unique_ptr<Simulation::HomingAxisSimulator> sim;
        int axisIndex = -1;
        char axisChar = '\0';
    };
    std::vector<ActiveHomingAxis> activeHomingAxes_;
    std::string pendingHomedAxes_; /**< axes to mark homed when all sims complete */
    double simTickDt_ = 0.1; /**< dt for homing simulation steps (seconds) */

    // Active S-curve linear move — when present, stepActiveMove() animates
    // the toolhead toward a target coordinate instead of jumping there.
    std::unique_ptr<Simulation::LinearMoveSimulator> activeMove_;

    // Autotuning bridges (delegate to Tether autotuning framework)
    std::unique_ptr<HeaterAutotuneBridge> extruderAutotuneBridge_;
    std::unique_ptr<HeaterAutotuneBridge> bedAutotuneBridge_;
    std::unique_ptr<ResonanceCalibrationBridge> resonanceBridge_;
    AutotuneMethod pidAutotuneMethod_ = AutotuneMethod::RelayFeedback;

    // Note: Extended command state (servo positions, bed mesh profiles,
    // LED colors, probe calibration, idle timeout, delayed G-codes,
    // exclude object state, CNC state, peripheral state, etc.) is
    // inherited from KlippyState. See KlippyState.hpp for the full list.
};

} // namespace tether::klipper::klippy
