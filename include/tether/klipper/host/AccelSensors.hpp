#ifndef TETHER_KLIPPER_HOST_ACCEL_SENSORS_HPP
#define TETHER_KLIPPER_HOST_ACCEL_SENSORS_HPP

// AccelSensors — host port of the upstream accelerometer drivers
// (pinned Klipper commit ce7002bedf37e938bb483572949f3703ac6476cb):
//   adxl345.py, bmi160.py, icm20948.py, lis2dw.py (+ lis3dh.py),
//   mpu9250.py — including the shared AccelCommandHelper /
//   AccelQueryHelper / read_axes_map helpers.
//
// Port notes:
//   - Register reads/writes and measurement start/stop are coroutines
//     (Task<>) because SPI/I2C transfers are asynchronous here; upstream
//     blocks on the reactor.
//   - G-code handlers stay synchronous: commands that need async work
//     capture a durable GcodeCommand and schedule a guarded Task
//     (same pattern as BedLeveling.cpp).
//   - batch_bulk.add_mux_endpoint (webhooks dump endpoints) is not
//     ported — the host2 webhooks object does not exist yet (same gap
//     as motion_report).
//   - AccelQueryHelper::write_to_file writes synchronously (upstream
//     uses a niceness-lowered daemon process; the data volume is small).

#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "tether/klipper/host/BulkSensor.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/PrinterObject.hpp"
#include "tether/klipper/host/ReactorTask.hpp"
#include "tether/klipper/host/StatusTypes.hpp"

namespace tether::klipper::host {

class GcodeCommand;
class Mcu;
class McuI2c;
class McuSpi;

/// Upstream adxl345.BATCH_UPDATES.
inline constexpr double kAccelBatchUpdates = 0.100;
/// Upstream FREEFALL_ACCEL variants (mm/s^2).
inline constexpr double kFreefallAccelMms2 = 9.80665 * 1000.;
/// adxl345.SCALE_XY / SCALE_Z (mm/s^2 per LSB).
inline constexpr double kAdxl345ScaleXy = 0.003774 * kFreefallAccelMms2;
inline constexpr double kAdxl345ScaleZ = 0.003906 * kFreefallAccelMms2;
/// bmi160.SCALE.
inline constexpr double kBmi160Scale = kFreefallAccelMms2 / 2048.;
/// icm20948.SCALE.
inline constexpr double kIcm20948Scale = 0.00048828125 * kFreefallAccelMms2;
/// lis2dw scales (note: FREEFALL_ACCEL=9.80665 without *1000 upstream).
inline constexpr double kLis2dwScale = 9.80665 * 1.952 / 4.;
inline constexpr double kLis3dhScale = 9.80665 * 11.718 / 16.;
/// mpu9250.SCALE.
inline constexpr double kMpu9250Scale = 0.000244140625 * kFreefallAccelMms2;

///
/// One decoded accelerometer sample after axes_map scaling
/// (upstream Accel_Measurement namedtuple).
///
struct AccelSample {
    double time = 0.;
    double x = 0., y = 0., z = 0.;
};

///
/// Upstream read_axes_map: maps axis letters (x/y/z/-x/-y/-z) to
/// (raw_position, scale) pairs.
///
struct AccelAxesEntry {
    int pos = 0;
    double scale = 0.;
};
using AccelAxesMap = std::array<AccelAxesEntry, 3>;

AccelAxesMap readAccelAxesMap(ConfigWrapper& config, double scaleX,
                              double scaleY, double scaleZ);

///
/// Upstream adxl345.AccelQueryHelper — collects batch messages between
/// ACCELEROMETER_MEASURE start/stop and produces filtered samples.
///
class AccelQueryHelper {
public:
    explicit AccelQueryHelper(Printer& printer);

    /// Upstream finish_measurements (coroutine: waits for moves).
    Task<void> finishMeasurements();
    /// Upstream handle_batch (BatchBulkHelper client callback).
    bool handleBatch(const StatusMap& msg);
    bool hasValidSamples() const;
    const std::vector<AccelSample>& getSamples();
    /// Upstream write_to_file (synchronous file write).
    void writeToFile(const std::string& filename) const;

private:
    Printer* printer_;
    bool isFinished_ = false;
    double requestStartTime_ = 0., requestEndTime_ = 0.;
    std::vector<StatusMap> msgs_;
    std::vector<AccelSample> samples_;
};

///
/// Interface implemented by each accelerometer chip for
/// AccelCommandHelper (upstream duck-typing on the chip object).
///
class IAccelChip {
public:
    virtual ~IAccelChip() = default;
    /// Upstream chip.name (last token of the section name).
    virtual const std::string& name() const = 0;
    /// Upstream chip.start_internal_client().
    virtual std::shared_ptr<AccelQueryHelper> startInternalClient() = 0;
    /// Upstream chip.read_reg(reg) (coroutine).
    virtual Task<int> readReg(int reg) = 0;
    /// Upstream chip.set_reg(reg, val, minclock=0) (coroutine).
    virtual Task<void> setReg(int reg, int val, int64_t minClock = 0) = 0;
};

///
/// Upstream adxl345.AccelCommandHelper — registers the four
/// ACCELEROMETER_* mux commands.
///
class AccelCommandHelper {
public:
    AccelCommandHelper(ConfigWrapper& config, IAccelChip& chip);

private:
    void registerCommands(const std::optional<std::string>& name);
    void cmdMeasure(GcodeCommand& gcmd);
    Task<void> cmdMeasureStop(std::shared_ptr<AccelQueryHelper> client,
                              std::string name, std::string filename,
                              std::shared_ptr<GcodeCommand> gcmd);
    void cmdQuery(GcodeCommand& gcmd);
    Task<void> cmdQueryRun(std::shared_ptr<AccelQueryHelper> client,
                           std::shared_ptr<GcodeCommand> gcmd);
    void cmdDebugRead(GcodeCommand& gcmd);
    Task<void> cmdDebugReadRun(int reg, std::shared_ptr<GcodeCommand> gcmd);
    void cmdDebugWrite(GcodeCommand& gcmd);
    Task<void> cmdDebugWriteRun(int reg, int val,
                                std::shared_ptr<GcodeCommand> gcmd);
    /// Fire-and-forget task storage.
    void schedule(Task<void> task);

    Printer* printer_ = nullptr;
    IAccelChip* chip_ = nullptr;
    std::shared_ptr<AccelQueryHelper> bgClient_;
    std::string baseName_;
    std::string name_;
    /// Durable tasks (upstream lets the reactor own them).
    std::vector<Task<void>> pendingTasks_;
};

///
/// Shared per-chip state: bus (SPI or I2C), MCU bulk-query plumbing,
/// FixedFreqReader and BatchBulkHelper.  One instance per chip class.
///
struct AccelChipBase {
    Printer* printer = nullptr;
    Mcu* mcu = nullptr;
    int oid = 0;
    std::shared_ptr<McuSpi> spi;
    std::shared_ptr<McuI2c> i2c;
    std::string busType;   // "spi" or "i2c" (upstream bus_type)
    std::string busOidType;// upstream bus_oid_type config value
    int busOid = 0;
    uint32_t cmdQueue = 0;
    AccelAxesMap axesMap{};
    int dataRate = 0;
    std::string name;      // last token of section name
    int lastErrorCount = 0;
    std::unique_ptr<FixedFreqReader> ffreader;
    std::unique_ptr<BatchBulkHelper> batchBulk;
    std::optional<McuCommand> queryCmd;
    std::string chipLabel; // for log messages ("ADXL345", "LIS3DH", ...)

    Mcu& getMcu() const { return *mcu; }
    int getBusOid() const { return busOid; }
    uint32_t getCommandQueue() const { return cmdQueue; }

    /// Emit the upstream config_<chip> command (bus fields filled by
    /// caller-specific format).
    void addConfigCmds(const std::string& chipName);

    /// Common _build_config tail: lookup query cmd + ffreader setup.
    void buildConfigTail(const std::string& queryStatusName);

    /// Upstream _process_batch body after chip-specific decode:
    /// returns {} when no samples.
    static StatusMap batchResult(const std::vector<AccelSample>& samples,
                                 int errors, int overflows);

    /// Decode helper: apply axes_map to (rx,ry,rz) raw triple.
    std::array<double, 3> applyAxesMap(int64_t rx, int64_t ry,
                                       int64_t rz) const;
};

// ---------------------------------------------------------------------------
// Chip classes
// ---------------------------------------------------------------------------

/// adxl345.py — SPI only (mode 3, 5 MHz).
class Adxl345 : public PrinterObject, public IAccelChip {
public:
    explicit Adxl345(ConfigWrapper& config);

    // IAccelChip
    std::shared_ptr<AccelQueryHelper> startInternalClient() override;
    Task<int> readReg(int reg) override;
    Task<void> setReg(int reg, int val, int64_t minClock = 0) override;

    const std::string& name() const { return base_.name; }

private:
    Task<void> startMeasurements();
    Task<void> finishMeasurements();
    Task<StatusMap> processBatch(double eventtime);
    void convertSamples(std::vector<BulkSample>& samples,
                        std::vector<AccelSample>& out);

    AccelChipBase base_;
    AccelCommandHelper cmdHelper_;
};

/// bmi160.py — SPI (mode 0, 1 MHz) when cs_pin set, else I2C 0x69.
class Bmi160 : public PrinterObject, public IAccelChip {
public:
    explicit Bmi160(ConfigWrapper& config);

    std::shared_ptr<AccelQueryHelper> startInternalClient() override;
    Task<int> readReg(int reg) override;
    Task<void> setReg(int reg, int val, int64_t minClock = 0) override;

    const std::string& name() const { return base_.name; }

private:
    Task<void> startMeasurements();
    Task<void> finishMeasurements();
    Task<StatusMap> processBatch(double eventtime);
    void convertSamples(std::vector<BulkSample>& samples,
                        std::vector<AccelSample>& out);

    AccelChipBase base_;
    AccelCommandHelper cmdHelper_;
};

/// icm20948.py — I2C 0x68 only.
class Icm20948 : public PrinterObject, public IAccelChip {
public:
    explicit Icm20948(ConfigWrapper& config);

    std::shared_ptr<AccelQueryHelper> startInternalClient() override;
    Task<int> readReg(int reg) override;
    Task<void> setReg(int reg, int val, int64_t minClock = 0) override;

    const std::string& name() const { return base_.name; }

private:
    Task<void> startMeasurements();
    Task<void> finishMeasurements();
    Task<StatusMap> processBatch(double eventtime);
    void convertSamples(std::vector<BulkSample>& samples,
                        std::vector<AccelSample>& out);

    AccelChipBase base_;
    AccelCommandHelper cmdHelper_;
};

/// lis2dw.py — LIS2DW or LIS3DH (lis_type ctor param; lis3dh.py wraps).
class Lis2dw : public PrinterObject, public IAccelChip {
public:
    Lis2dw(ConfigWrapper& config, const std::string& lisType);

    std::shared_ptr<AccelQueryHelper> startInternalClient() override;
    Task<int> readReg(int reg) override;
    Task<void> setReg(int reg, int val, int64_t minClock = 0) override;

    const std::string& name() const { return base_.name; }

    static constexpr const char* kLis2dwType = "LIS2DW";
    static constexpr const char* kLis3dhType = "LIS3DH";

private:
    Task<void> startMeasurements();
    Task<void> finishMeasurements();
    Task<StatusMap> processBatch(double eventtime);
    void convertSamples(std::vector<BulkSample>& samples,
                        std::vector<AccelSample>& out);

    AccelChipBase base_;
    std::string lisType_;
    AccelCommandHelper cmdHelper_;
};

/// lis3dh.py — upstream lis3dh.load_config returns
/// lis2dw.LIS2DW(config, LIS3DH_TYPE); the module factory does the same.

/// mpu9250.py — I2C 0x68 only.
class Mpu9250 : public PrinterObject, public IAccelChip {
public:
    explicit Mpu9250(ConfigWrapper& config);

    std::shared_ptr<AccelQueryHelper> startInternalClient() override;
    Task<int> readReg(int reg) override;
    Task<void> setReg(int reg, int val, int64_t minClock = 0) override;

    const std::string& name() const { return base_.name; }

private:
    Task<void> startMeasurements();
    Task<void> finishMeasurements();
    Task<StatusMap> processBatch(double eventtime);
    void convertSamples(std::vector<BulkSample>& samples,
                        std::vector<AccelSample>& out);

    AccelChipBase base_;
    AccelCommandHelper cmdHelper_;
};

/// Module registration (called from MotionSupport.cpp).
void registerAccelSensorModules(class ModuleRegistry& registry);

} // namespace tether::klipper::host

#endif // TETHER_KLIPPER_HOST_ACCEL_SENSORS_HPP
