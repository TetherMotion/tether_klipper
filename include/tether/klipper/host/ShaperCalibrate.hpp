#ifndef TETHER_KLIPPER_HOST_SHAPER_CALIBRATE_HPP
#define TETHER_KLIPPER_HOST_SHAPER_CALIBRATE_HPP

// ShaperCalibrate — host port of upstream klippy/extras/shaper_calibrate.py
// (pinned Klipper commit ce7002bedf37e938bb483572949f3703ac6476cb):
// automatic input-shaper calibration from accelerometer data.
//
// Port notes:
//   - numpy is replaced by plain C++: a local radix-2 complex FFT backs
//     the Welch PSD, and all vector/matrix math is hand-rolled.
//   - background_process_exec (multiprocessing) is replaced by direct
//     synchronous calls — the reactor stays responsive because the
//     fitting work is invoked from gcode handlers the same way
//     upstream offloads it; latency is bounded by the data size.
//   - AccelQueryHelper is represented by the AccelSample vector it
//     produces (upstream accepts either an ndarray or a
//     get_samples() object).

#include <complex>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "tether/klipper/host/AccelSensors.hpp"
#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/ShaperDefs.hpp"
#include "tether/klipper/host/StatusTypes.hpp"

namespace tether::klipper::host {

class Printer;
class InputShaper;
class GcodeDispatch;

/// Upstream MIN_FREQ / MAX_FREQ / WINDOW_T_SEC / MAX_SHAPER_FREQ.
inline constexpr double kShaperCalMinFreq = 5.;
inline constexpr double kShaperCalMaxFreq = 200.;
inline constexpr double kShaperCalWindowTSec = 0.5;
inline constexpr double kShaperCalMaxShaperFreq = 150.;
/// Upstream TEST_DAMPING_RATIOS.
inline const std::vector<double> kShaperCalTestDampingRatios = {
    0.075, 0.1, 0.15};
/// Upstream AUTOTUNE_SHAPERS.
inline const std::vector<std::string> kShaperCalAutotuneShapers = {
    "zv", "mzv", "ei", "2hump_ei", "3hump_ei"};

///
/// Upstream CalibrationData: per-axis and summed PSD over shared
/// frequency bins, plus child datasets merged via add_data().
///
class CalibrationData {
public:
    CalibrationData(std::string name, std::vector<double> freqBins,
                    std::vector<double> psdSum,
                    std::vector<double> psdX, std::vector<double> psdY,
                    std::vector<double> psdZ);

    const std::string& name() const { return name_; }
    const std::vector<double>& freqBins() const { return freqBins_; }
    const std::vector<double>& psdSum() const { return psdSum_; }
    const std::vector<double>& psdX() const { return psdX_; }
    const std::vector<double>& psdY() const { return psdY_; }
    const std::vector<double>& psdZ() const { return psdZ_; }

    /// Upstream add_data(other): merges other's dataset chain.
    void addData(std::shared_ptr<CalibrationData> other);
    /// Upstream normalize_to_frequencies (once per object tree).
    void normalizeToFrequencies();
    /// Upstream get_psd(axis) — "x"/"y"/"z"/"all".
    const std::vector<double>& getPsd(const std::string& axis = "all") const;
    std::vector<const CalibrationData*> getDatasets() const;
    /// Mutable access for children appended by addData.
    std::vector<std::shared_ptr<CalibrationData>>& dataSets()
    {
        return dataSets_;
    }
    bool normalized() const { return normalized_; }
    void markNormalized() { normalized_ = true; }

private:
    std::string name_;
    std::vector<double> freqBins_;
    std::vector<double> psdSum_, psdX_, psdY_, psdZ_;
    std::vector<std::shared_ptr<CalibrationData>> dataSets_;
    bool normalized_ = false;
};

/// Upstream CalibrationResult namedtuple.
struct CalibrationResult {
    std::string name;
    double freq = 0.;
    std::vector<double> freqBins;
    std::vector<double> vals;
    double vibrs = 0.;
    double smoothing = 0.;
    double score = 0.;
    double maxAccel = 0.;
};

///
/// Parameters shared by fit_shaper / find_best_shaper.  shaperFreqs may be
/// an explicit frequency list or an arange(start, end, step) spec.
///
/// Upstream tuple shaper_freqs = (start, end, step); disengaged = unset.
struct ShaperFreqSpec {
    std::optional<double> start;
    std::optional<double> end;
    std::optional<double> step;
};

struct ShaperFitParams {
    /// Explicit test frequencies (upstream non-tuple shaper_freqs).
    std::vector<double> explicitFreqs;
    /// arange spec (upstream tuple shaper_freqs).
    std::optional<ShaperFreqSpec> freqRange;
    std::optional<double> dampingRatio;
    double scv = 5.;
    std::optional<double> maxSmoothing;
    std::optional<double> maxVibrations;
    std::optional<std::vector<double>> testDampingRatios;
    std::optional<double> maxFreq;
};

class ShaperCalibrate {
public:
    explicit ShaperCalibrate(Printer* printer);

    /// Upstream process_accelerometer_data(name, data).
    /// @p samples are the decoded AccelSamples (time,x,y,z).
    std::shared_ptr<CalibrationData>
    processAccelerometerData(const std::string& name,
                             const std::vector<AccelSample>& samples);

    /// Upstream find_best_shaper.  Returns {best, all}.
    std::pair<CalibrationResult, std::vector<CalibrationResult>>
    findBestShaper(
        const std::vector<std::shared_ptr<CalibrationData>>& calibrationData,
        const std::vector<std::string>& shapers =
            kShaperCalAutotuneShapers,
        const ShaperFitParams& params = {},
        const std::function<void(const std::string&)>& logger = {});

    /// Upstream save_params (configfile.set into [input_shaper]).
    void saveParams(PrinterConfig& configfile, const std::string& axis,
                    const std::string& shaperName, double shaperFreq);

    /// Upstream apply_params: emits SET_INPUT_SHAPER through gcode.
    void applyParams(InputShaper& inputShaper, GcodeDispatch& gcode,
                     const std::string& axis, const std::string& shaperName,
                     double shaperFreq);

    /// Upstream save_calibration_data (CSV output).
    void saveCalibrationData(
        const std::string& output,
        const CalibrationData& calibrationData,
        const std::vector<CalibrationResult>* shapers = nullptr,
        std::optional<double> maxFreq = std::nullopt);

private:
    // -- numpy replacements -------------------------------------------------
    /// np.fft.rfft equivalent for real input: returns nfft/2+1 complex bins.
    static std::vector<std::complex<double>> rfft(const double* data,
                                                  size_t n);
    /// np.interp (linear, clamped ends) of fp onto x given ascending xp.
    static double interp(double x, const std::vector<double>& xp,
                         const std::vector<double>& fp);
    /// Kaiser window (beta=6) of length n.
    static std::vector<double> kaiserWindow(size_t n, double beta);
    /// Modified Bessel I0 via series (numpy.i0 equivalent).
    static double besselI0(double x);

    /// Upstream _psd(x, fs, nfft) -> (freqs, psd).
    std::pair<std::vector<double>, std::vector<double>>
    psd(const std::vector<double>& x, double fs, size_t nfft);
    /// Upstream calc_freq_response.
    std::shared_ptr<CalibrationData>
    calcFreqResponse(const std::string& name,
                     const std::vector<AccelSample>& samples);

    /// Upstream _estimate_shaper.
    std::vector<double> estimateShaper(const ShaperDef& shaper,
                                       double testDampingRatio,
                                       const std::vector<double>& testFreqs);
    /// Upstream _estimate_remaining_vibrations -> (ratio, vals).
    std::pair<double, std::vector<double>> estimateRemainingVibrations(
        const ShaperDef& shaper, double testDampingRatio,
        const std::vector<double>& freqBins,
        const std::vector<double>& psd);
    /// Upstream _get_shaper_smoothing.
    double getShaperSmoothing(const ShaperDef& shaper, double accel = 5000.,
                              double scv = 5.) const;
    /// Upstream fit_shaper -> [selected] + results.
    std::vector<CalibrationResult> fitShaper(
        const std::string& shaperName,
        const std::vector<std::shared_ptr<CalibrationData>>& dataSets,
        const ShaperFitParams& params);
    /// Upstream _bisect.
    static double bisect(const std::function<bool(double)>& func);
    /// Upstream find_shaper_max_accel.
    double findShaperMaxAccel(const ShaperDef& shaper, double scv) const;

    /// Upstream _escape_for_csv.
    static std::string escapeForCsv(const std::string& name);

    Printer* printer_ = nullptr;
};

} // namespace tether::klipper::host

#endif // TETHER_KLIPPER_HOST_SHAPER_CALIBRATE_HPP
