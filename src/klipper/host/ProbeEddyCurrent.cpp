// ProbeEddyCurrent.cpp — KLIPPY-065 master port of
// klippy/extras/probe_eddy_current.py (pinned Klipper commit
// ce7002bedf37e938bb483572949f3703ac6476cb).
//
// Eddy-current Z probe on top of the LDC1612 sensor: frequency->height
// calibration table, descend probing via trigger_analog, "tap" probing
// with an SOS-filtered diff_peak trigger plus piecewise least-squares
// pullback analysis, and METHOD=scan/rapid_scan sessions.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <format>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "tether/klipper/host/AdvancedProbes.hpp"
#include "tether/klipper/host/BedLeveling.hpp" // solveLinearEquations
#include "tether/klipper/host/BulkSensor.hpp"
#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/EddyDriftCompensation.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/GcodeCommand.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/GcodeMove.hpp"
#include "tether/klipper/host/Homing.hpp"
#include "tether/klipper/host/Kinematics.hpp"
#include "tether/klipper/host/Ldc1612.hpp"
#include "tether/klipper/host/ManualProbe.hpp"
#include "tether/klipper/host/MCUStepper.hpp"
#include "tether/klipper/host/Mcu.hpp"
#include "tether/klipper/host/ModuleRegistry.hpp"
#include "tether/klipper/host/Pins.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/ReactorTask.hpp"
#include "tether/klipper/host/StatusTypes.hpp"
#include "tether/klipper/host/ToolHead.hpp"
#include "tether/klipper/host/TriggerAnalog.hpp"

namespace tether::klipper::host {

namespace {

constexpr double kOutOfRange = 99.9;
constexpr int32_t kMaxValidRawValue = 0x03ffffff;
constexpr double kFracHz = 1000.;

std::string eddyLowerAscii(std::string s)
{
    for (char& c : s)
        c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return s;
}

/// Extract a double from a StatusValue leaf (double/int64/string).
double eddyStatusDouble(const StatusValue& v, double def = 0.)
{
    if (const auto* d = std::get_if<double>(&v.data))
        return *d;
    if (const auto* i = std::get_if<int64_t>(&v.data))
        return static_cast<double>(*i);
    if (const auto* s = std::get_if<std::string>(&v.data)) {
        try {
            return std::stod(*s);
        }
        catch (...) {
            return def;
        }
    }
    return def;
}

const StatusMap* eddyStatusMapChild(const StatusMap& m,
                                    const std::string& key)
{
    auto it = m.items.find(key);
    if (it == m.items.end())
        return nullptr;
    const auto* p =
        std::get_if<std::unique_ptr<StatusMap>>(&it->second.data);
    return p ? p->get() : nullptr;
}

// ---------------------------------------------------------------------------
// mathutil matrix helpers (local copies — same pattern as BedLeveling.cpp /
// ShaperDefs.cpp; needed by TapBestFit's optimized least-squares builder).
// ---------------------------------------------------------------------------

using EddyMatrix = std::vector<std::vector<double>>;

EddyMatrix eddyMatTransp(const EddyMatrix& a)
{
    if (a.empty())
        return {};
    const size_t cols = a[0].size();
    EddyMatrix out(cols);
    for (size_t i = 0; i < cols; ++i)
        for (const auto& row : a)
            out[i].push_back(row[i]);
    return out;
}

/// Standard matrix product a * b.
std::optional<EddyMatrix> eddyMatMul(const EddyMatrix& a,
                                     const EddyMatrix& b)
{
    if (a.empty() || a[0].empty() || b.empty() ||
        a[0].size() != b.size())
        return std::nullopt;
    EddyMatrix out(a.size(), std::vector<double>(b[0].size(), 0.));
    for (size_t i = 0; i < a.size(); ++i)
        for (size_t j = 0; j < b[0].size(); ++j)
            for (size_t k = 0; k < a[i].size(); ++k)
                out[i][j] += a[i][k] * b[k][j];
    return out;
}

/// Upstream gaussian_solve with allow_underdetermined=false.
std::optional<EddyMatrix> eddyGaussianSolve(EddyMatrix m, EddyMatrix res)
{
    const size_t rowsM = m.size();
    for (size_t ii = rowsM; ii-- > 0;) {
        const size_t i = ii;
        size_t piv = 0;
        double best = std::abs(m[0][i]);
        for (size_t k = 1; k <= i; ++k) {
            const double v = std::abs(m[k][i]);
            if (v > best) {
                best = v;
                piv = k;
            }
        }
        if (i != piv) {
            std::swap(m[i], m[piv]);
            std::swap(res[i], res[piv]);
        }
        const double diag = m[i][i];
        if (std::abs(diag) < 1e-10)
            return std::nullopt;
        const double recipr = 1. / diag;
        std::vector<double> m_i(m[i].begin(), m[i].begin() + i);
        for (auto& v : m_i)
            v *= recipr;
        for (auto& v : res[i])
            v *= recipr;
        for (size_t j = 0; j < i; ++j) {
            const double c = m[j][i];
            for (size_t k = 0; k < i; ++k)
                m[j][k] -= c * m_i[k];
            m[j].resize(i);
            for (size_t k = 0; k < res[j].size(); ++k)
                res[j][k] -= c * res[i][k];
        }
        m[i] = std::move(m_i);
    }
    EddyMatrix rest = eddyMatTransp(res);
    if (rest.empty())
        return res;
    for (auto& restK : rest)
        for (size_t i = 1; i < rowsM; ++i) {
            double s = 0.;
            for (size_t k = 0; k < i; ++k)
                s += m[i][k] * restK[k];
            restK[i] -= s;
        }
    return eddyMatTransp(rest);
}

// Drift compensation interface moved to
// include/tether/klipper/host/EddyDriftCompensation.hpp (shared with
// [temperature_probe]).

// ---------------------------------------------------------------------------
// EddyCalibration — upstream EddyCalibration (Ldc1612Calibration iface).
// ---------------------------------------------------------------------------

class EddyCalibration final : public Ldc1612Calibration {
public:
    explicit EddyCalibration(ConfigWrapper& config)
    {
        driftComp_ = std::make_shared<EddyDummyDriftCompensation>();
        const auto cal = config.getOr("calibrate", std::nullopt);
        if (cal.has_value()) {
            // "pos:freq,pos:freq,..." (entries may span newlines).
            std::vector<std::pair<double, double>> pairs; // (freq, zpos)
            size_t pos = 0;
            while (pos <= cal->size()) {
                const size_t comma = cal->find(',', pos);
                const std::string entry = cal->substr(
                    pos, comma == std::string::npos
                             ? std::string::npos
                             : comma - pos);
                const size_t colon = entry.find(':');
                if (colon != std::string::npos) {
                    try {
                        const double p =
                            std::stod(entry.substr(0, colon));
                        const double f =
                            std::stod(entry.substr(colon + 1));
                        pairs.emplace_back(f, p);
                    }
                    catch (...) {
                    }
                }
                if (comma == std::string::npos)
                    break;
                pos = comma + 1;
            }
            // Upstream sorts by (freq, zpos).
            std::sort(pairs.begin(), pairs.end());
            for (const auto& [f, z] : pairs) {
                calFreqs_.push_back(f);
                calZpos_.push_back(z);
            }
        }
    }

    // -- Ldc1612Calibration ---------------------------------------------------
    std::pair<std::vector<double>, std::vector<double>>
    getCalibration() const override
    {
        return {calFreqs_, calZpos_};
    }
    void applyCalibration(std::vector<BulkSample>& samples) override
    {
        // Ldc1612 stores milli-units: values[0] = freq*1000,
        // values[1] = z*1000 (placeholder until calibrated here).
        const double curTemp = driftComp_->getTemperature();
        for (auto& s : samples) {
            if (s.values.size() < 2)
                continue;
            const double freq = s.values[0] / 1000.;
            const double adjFreq =
                driftComp_->adjustFreq(freq, curTemp);
            double zpos = heightFromAdjFreq(adjFreq);
            // Upstream round(zpos, 6).
            zpos = std::round(zpos * 1e6) / 1e6;
            s.values[1] =
                static_cast<int64_t>(std::llround(zpos * 1000.));
        }
    }

    // -- drift compensation ---------------------------------------------------
    void registerDriftCompensation(
        std::shared_ptr<EddyDriftCompensation> comp)
    {
        driftComp_ = std::move(comp);
    }
    void noteZCalibrationStart() { driftComp_->noteZCalibrationStart(); }
    void noteZCalibrationFinish() { driftComp_->noteZCalibrationFinish(); }

    void verifyCalibrated() const
    {
        if (calFreqs_.size() <= 2)
            throw CommandError(
                "Must calibrate probe_eddy_current first");
    }

    /// Upstream freq_to_height.
    double freqToHeight(double freq)
    {
        const double curTemp = driftComp_->getTemperature();
        return heightFromAdjFreq(
            driftComp_->adjustFreq(freq, curTemp));
    }

    /// Upstream height_to_freq.
    double heightToFreq(double height)
    {
        const std::vector<double> revZpos(calZpos_.rbegin(),
                                          calZpos_.rend());
        const std::vector<double> revFreqs(calFreqs_.rbegin(),
                                           calFreqs_.rend());
        const auto posIt = std::upper_bound(revZpos.begin(),
                                            revZpos.end(), height);
        const size_t pos =
            static_cast<size_t>(posIt - revZpos.begin());
        if (pos == 0 || pos >= revZpos.size())
            throw CommandError("Invalid probe_eddy_current height");
        const double thisFreq = revFreqs[pos];
        const double prevFreq = revFreqs[pos - 1];
        const double thisZpos = revZpos[pos];
        const double prevZpos = revZpos[pos - 1];
        const double gain =
            (thisFreq - prevFreq) / (thisZpos - prevZpos);
        const double offset = prevFreq - prevZpos * gain;
        const double freq = height * gain + offset;
        return driftComp_->unadjustFreq(freq);
    }

private:
    /// Shared bisect+interpolate used by apply_calibration/freq_to_height.
    double heightFromAdjFreq(double adjFreq) const
    {
        const auto posIt = std::upper_bound(calFreqs_.begin(),
                                            calFreqs_.end(), adjFreq);
        const size_t pos =
            static_cast<size_t>(posIt - calFreqs_.begin());
        if (pos >= calZpos_.size())
            return -kOutOfRange;
        if (pos == 0)
            return kOutOfRange;
        const double thisFreq = calFreqs_[pos];
        const double prevFreq = calFreqs_[pos - 1];
        const double thisZpos = calZpos_[pos];
        const double prevZpos = calZpos_[pos - 1];
        const double gain =
            (thisZpos - prevZpos) / (thisFreq - prevFreq);
        const double offset = prevZpos - prevFreq * gain;
        return adjFreq * gain + offset;
    }

    std::shared_ptr<EddyDriftCompensation> driftComp_;
    std::vector<double> calFreqs_;
    std::vector<double> calZpos_;
};

// ---------------------------------------------------------------------------
// Measurement collection (upstream EddyGatherSamples).
// ---------------------------------------------------------------------------

/// One sensor row: (samp_time, sensor_freq, sensor_z).
struct EddyMeasure {
    double time = 0.;
    double freq = 0.;
    double z = 0.;
};

/// One status message's 'data' rows.
struct EddySensorMsg {
    std::vector<EddyMeasure> data;
};

using EddyAnalysisCb =
    std::function<ProbeResult(const std::vector<EddyMeasure>&)>;

/// Extract the 'data' rows of a sensor status message.
EddySensorMsg eddyExtractMsg(const StatusMap& msg)
{
    EddySensorMsg out;
    auto it = msg.items.find("data");
    if (it == msg.items.end())
        return out;
    const auto* list =
        std::get_if<std::unique_ptr<StatusList>>(&it->second.data);
    if (!list)
        return out;
    for (const StatusValue& rowV : (*list)->items) {
        const auto* row =
            std::get_if<std::unique_ptr<StatusList>>(&rowV.data);
        if (!row || (*row)->items.size() < 3)
            continue;
        EddyMeasure m;
        m.time = eddyStatusDouble((*row)->items[0]);
        m.freq = eddyStatusDouble((*row)->items[1]);
        m.z = eddyStatusDouble((*row)->items[2]);
        out.data.push_back(m);
    }
    return out;
}

class EddyGatherSamples
    : public std::enable_shared_from_this<EddyGatherSamples> {
public:
    static std::shared_ptr<EddyGatherSamples> create(
        Printer& printer, Ldc1612& sensor)
    {
        auto self = std::shared_ptr<EddyGatherSamples>(
            new EddyGatherSamples(printer, sensor));
        auto weak = std::weak_ptr<EddyGatherSamples>(self);
        sensor.addClient(
            [weak](const StatusMap& msg) -> bool {
                auto self = weak.lock();
                if (!self)
                    return false;
                return self->addSensorMessage(msg);
            });
        return self;
    }

    void finish() { needStop_ = true; }

    void addProbeRequest(EddyAnalysisCb cb, double startTime,
                         double endTime)
    {
        probeRequests_.push_back(
            Request{std::move(cb), startTime, endTime});
        checkSensorMessages();
    }

    /// Upstream pull_probed (coroutine form of _await_sensor_messages).
    Task<std::vector<ProbeResult>> pullProbed()
    {
        co_await awaitSensorMessages();
        std::vector<ProbeResult> results;
        for (auto& entry : analysisResults_) {
            if (entry.errmsg.has_value())
                throw CommandError(*entry.errmsg);
            if (entry.res.has_value())
                results.push_back(*entry.res);
        }
        analysisResults_.clear();
        co_return results;
    }

private:
    EddyGatherSamples(Printer& printer, Ldc1612& sensor)
        : printer_(&printer), sensor_(&sensor)
    {
    }

    bool addSensorMessage(const StatusMap& msg)
    {
        if (needStop_) {
            sensorMessages_.clear();
            return false;
        }
        sensorMessages_.push_back(eddyExtractMsg(msg));
        checkSensorMessages();
        return true;
    }

    /// Upstream _pull_measurements.
    std::vector<EddyMeasure> pullMeasurements(double startTime,
                                              double endTime)
    {
        std::vector<EddyMeasure> measures;
        size_t msgNum = 0, discardMsgs = 0;
        while (msgNum < sensorMessages_.size()) {
            const EddySensorMsg& msg = sensorMessages_[msgNum];
            ++msgNum;
            const auto& data = msg.data;
            if (data.empty())
                continue;
            if (data.front().time > endTime)
                break;
            if (data.back().time < startTime) {
                discardMsgs = msgNum;
                continue;
            }
            for (const auto& measure : data) {
                if (measure.time < startTime)
                    continue;
                if (measure.time > endTime)
                    break;
                measures.push_back(measure);
            }
        }
        sensorMessages_.erase(
            sensorMessages_.begin(),
            sensorMessages_.begin() +
                static_cast<std::ptrdiff_t>(discardMsgs));
        return measures;
    }

    /// Upstream _check_sensor_messages.
    void checkSensorMessages()
    {
        while (!sensorMessages_.empty() && !probeRequests_.empty()) {
            const Request& req = probeRequests_.front();
            const auto& lastData = sensorMessages_.back().data;
            if (lastData.empty() || lastData.back().time < req.endTime)
                break;
            auto measures =
                pullMeasurements(req.startTime, req.endTime);
            std::optional<ProbeResult> res;
            std::optional<std::string> errmsg;
            try {
                res = req.cb(measures);
            }
            catch (const CommandError& e) {
                // Defer raising of errors to pull_probed().
                errmsg = e.what();
            }
            analysisResults_.push_back(
                {std::move(res), std::move(errmsg)});
            probeRequests_.pop_front();
        }
    }

    /// Upstream _await_sensor_messages (coroutine form).
    Task<void> awaitSensorMessages()
    {
        auto& reactor = printer_->reactor();
        Mcu* mcu = sensor_->getMcu();
        while (!probeRequests_.empty()) {
            const Request& req = probeRequests_.front();
            const double systime = reactor.monotonic();
            const double estPrintTime =
                mcu->estimatedPrintTime(systime);
            if (estPrintTime > req.endTime + 1.0)
                throw CommandError(
                    "probe_eddy_current sensor outage");
            if (mcu->isFileoutput()) {
                // In debugging mode - just create dummy response.
                analysisResults_.push_back(
                    {createProbeResult({0., 0., 0.}), std::nullopt});
                probeRequests_.pop_front();
                continue;
            }
            co_await reactorSleep(reactor, 0.010);
        }
        co_return;
    }

    struct Request {
        EddyAnalysisCb cb;
        double startTime;
        double endTime;
    };
    struct ResultEntry {
        std::optional<ProbeResult> res;
        std::optional<std::string> errmsg;
    };

    Printer* printer_ = nullptr;
    Ldc1612* sensor_ = nullptr;
    std::deque<EddySensorMsg> sensorMessages_;
    bool needStop_ = false;
    std::deque<Request> probeRequests_;
    std::vector<ResultEntry> analysisResults_;
};

// ---------------------------------------------------------------------------
// probe_results_from_avg (upstream module function).
// ---------------------------------------------------------------------------

ProbeResult eddyProbeResultsFromAvg(
    const std::vector<EddyMeasure>& measures, const Coord& toolheadPos,
    EddyCalibration& calibration,
    const std::array<double, 3>& offsets)
{
    if (measures.empty())
        throw CommandError(
            "Unable to obtain probe_eddy_current sensor readings");
    double freqSum = 0.;
    for (const auto& m : measures)
        freqSum += m.freq;
    const double freqAvg = freqSum / measures.size();
    const double sensorZ = calibration.freqToHeight(freqAvg);
    if (sensorZ <= -kOutOfRange || sensorZ >= kOutOfRange)
        throw CommandError(
            "probe_eddy_current sensor not in valid range");
    return createProbeResult(toolheadPos,
                             {offsets[0], offsets[1], sensorZ});
}

// ---------------------------------------------------------------------------
// TapBestFit (upstream piecewise least-squares fit for "tap" analysis).
// ---------------------------------------------------------------------------

class EddyTapBestFit {
public:
    struct FitResult {
        double zContact = 0.;
        double freqContact = 0.;
        double depressSlope = 0.;
        double slope = 0.;
        double slope2 = 0.;
    };

    FitResult findBestFit(
        const std::vector<std::pair<double, Coord>>& data)
    {
        cache_.clear();
        const double baseZ =
            0.5 * (data.front().second[2] + data.back().second[2]);
        const double baseFreq =
            0.5 * (data.front().first + data.back().first);
        // samples: (z - base_z, freq - base_freq)
        std::vector<std::pair<double, double>> samples;
        samples.reserve(data.size());
        for (const auto& d : data)
            samples.emplace_back(d.second[2] - baseZ,
                                 d.first - baseFreq);

        double minZ = samples.front().first;
        double bestZ = minZ;
        double maxZ = samples.back().first;
        double bestErr = std::numeric_limits<double>::max();
        EddyMatrix bestCoeffs = {{0.}, {0.}, {0.}, {0.}};
        while (maxZ - minZ > 0.000050) {
            const double midZ = (minZ + maxZ) * .5;
            const double guessZ = bestZ < midZ
                                      ? (bestZ + maxZ) * .5
                                      : (minZ + bestZ) * .5;
            auto [guessErr, coeffs] = calcLeastSquares(samples, guessZ);
            if (guessErr < bestErr) {
                if (guessZ > bestZ)
                    minZ = bestZ;
                else
                    maxZ = bestZ;
                bestZ = guessZ;
                bestErr = guessErr;
                bestCoeffs = std::move(coeffs);
            }
            else {
                if (guessZ > bestZ)
                    maxZ = guessZ;
                else
                    minZ = guessZ;
            }
        }
        cache_.clear();

        const double bc0 = bestCoeffs[0][0];
        const double bc1 = bestCoeffs[1][0];
        const double bc2 = bestCoeffs[2][0];
        const double bc3 = bestCoeffs[3][0];
        const double zContact = baseZ + bestZ;
        const double freqContact =
            baseFreq + bc0 + bestZ * bc2 + bestZ * bestZ * bc3;
        const double depressSlope = bc1;
        const double slope = bc2 + 2. * bestZ * bc3;
        const double slope2 = bc3;
        return {zContact, freqContact, depressSlope, slope, slope2};
    }

private:
    struct Sums {
        double leZ = 0., leZ2 = 0., leFreq = 0., leFreqZ = 0.;
        double gtZ = 0., gtZ2 = 0., gtZ3 = 0., gtZ4 = 0.;
        double gtFreq = 0., gtFreqZ = 0., gtFreqZ2 = 0.;
    };

    /// Upstream bisect.bisect(samples, (ezc, sys.float_info.max)) —
    /// literal bisect_right; the tuple compare reduces to `ezc < z`
    /// because float_info.max is never < freq.
    size_t bisectSamples(
        const std::vector<std::pair<double, double>>& samples,
        double ezc) const
    {
        size_t lo = 0, hi = samples.size();
        while (lo < hi) {
            const size_t mid = lo + (hi - lo) / 2;
            const bool less =
                ezc < samples[mid].first ||
                (ezc == samples[mid].first &&
                 std::numeric_limits<double>::max() <
                     samples[mid].second);
            if (less)
                hi = mid;
            else
                lo = mid + 1;
        }
        return lo;
    }

    Sums buildSums(
        const std::vector<std::pair<double, double>>& samples,
        size_t numLe) const
    {
        Sums s;
        for (size_t i = 0; i < numLe; ++i) {
            const double z = samples[i].first;
            const double f = samples[i].second;
            s.leZ += z;
            s.leZ2 += z * z;
            s.leFreq += f;
            s.leFreqZ += f * z;
        }
        for (size_t i = numLe; i < samples.size(); ++i) {
            const double z = samples[i].first;
            const double f = samples[i].second;
            s.gtZ += z;
            s.gtZ2 += z * z;
            s.gtZ3 += z * z * z;
            s.gtZ4 += z * z * z * z;
            s.gtFreq += f;
            s.gtFreqZ += f * z;
            s.gtFreqZ2 += f * z * z;
        }
        return s;
    }

    /// Upstream _build_ls_matrix_opt — returns (eqst_eqs 4x4, eqst_ans
    /// 4x1).
    std::pair<EddyMatrix, EddyMatrix> buildLsMatrixOpt(
        const std::vector<std::pair<double, double>>& samples,
        double ezc)
    {
        const size_t numLe = bisectSamples(samples, ezc);
        auto it = cache_.find(static_cast<int>(numLe));
        if (it == cache_.end()) {
            it = cache_
                     .emplace(static_cast<int>(numLe),
                              buildSums(samples, numLe))
                     .first;
        }
        const Sums& s = it->second;
        const double ezc2 = ezc * ezc;
        const double ezc3 = ezc2 * ezc;
        const double ezc4 = ezc2 * ezc2;
        const double numSamples =
            static_cast<double>(samples.size());
        const double numLeD = static_cast<double>(numLe);

        EddyMatrix eqstEqs(4, std::vector<double>(4, 0.));
        eqstEqs[0][0] = numSamples;
        eqstEqs[1][1] = s.leZ2 - 2. * ezc * s.leZ + numLeD * ezc2;
        eqstEqs[2][2] = s.gtZ2 + numLeD * ezc2;
        eqstEqs[3][3] = s.gtZ4 + numLeD * ezc4;
        eqstEqs[0][1] = eqstEqs[1][0] = s.leZ - numLeD * ezc;
        eqstEqs[0][2] = eqstEqs[2][0] = s.gtZ + numLeD * ezc;
        eqstEqs[0][3] = eqstEqs[3][0] = s.gtZ2 + numLeD * ezc2;
        eqstEqs[2][3] = eqstEqs[3][2] = s.gtZ3 + numLeD * ezc3;
        eqstEqs[2][1] = eqstEqs[1][2] = ezc * eqstEqs[0][1];
        eqstEqs[3][1] = eqstEqs[1][3] = ezc2 * eqstEqs[0][1];

        EddyMatrix eqstAns(4, std::vector<double>(1, 0.));
        eqstAns[0][0] = s.leFreq + s.gtFreq;
        eqstAns[1][0] = s.leFreqZ - ezc * s.leFreq;
        eqstAns[2][0] = s.gtFreqZ + ezc * s.leFreq;
        eqstAns[3][0] = s.gtFreqZ2 + ezc2 * s.leFreq;
        return {std::move(eqstEqs), std::move(eqstAns)};
    }

    /// Upstream _calc_least_squares — returns (rel_err, coeffs 4x1).
    std::pair<double, EddyMatrix> calcLeastSquares(
        const std::vector<std::pair<double, double>>& samples,
        double ezc)
    {
        auto [eqstEqs, eqstAns] = buildLsMatrixOpt(samples, ezc);
        auto coeffs = eddyGaussianSolve(eqstEqs, eqstAns);
        if (coeffs.has_value() && (*coeffs)[3][0] < 0.) {
            // z**2 factor can't be negative - retry using only linear.
            EddyMatrix altEqs(3, std::vector<double>(3, 0.));
            for (size_t i = 0; i < 3; ++i)
                for (size_t j = 0; j < 3; ++j)
                    altEqs[i][j] = eqstEqs[i][j];
            EddyMatrix altAns(3, std::vector<double>(1, 0.));
            for (size_t i = 0; i < 3; ++i)
                altAns[i][0] = eqstAns[i][0];
            coeffs = eddyGaussianSolve(altEqs, altAns);
            if (coeffs.has_value())
                coeffs->push_back({0.});
        }
        if (!coeffs.has_value())
            return {std::numeric_limits<double>::max(),
                    {{0.}, {0.}, {0.}, {0.}}};
        double relErr = 0.;
        for (size_t i = 0; i < 4; ++i)
            relErr -= (*coeffs)[i][0] * eqstAns[i][0];
        return {relErr, std::move(*coeffs)};
    }

    std::map<int, Sums> cache_;
};

// ---------------------------------------------------------------------------
// Shared session plumbing.
// ---------------------------------------------------------------------------

/// Kinematics position at a print time (upstream _lookup_toolhead_pos).
Coord eddyLookupToolheadPos(ToolHead& toolhead, double posTime)
{
    Kinematics* kin = toolhead.getKinematics();
    StepperPositions kinSpos;
    for (MCUStepper* s : kin->getSteppers()) {
        const int64_t mcuPos = s->getPastMcuPosition(posTime);
        kinSpos[s->getName()] = s->mcuToCommandedPosition(mcuPos);
    }
    return kin->calcPosition(kinSpos);
}

/// Coord -> manualMove argument.
std::vector<std::optional<double>> eddyToMoveCoord(const Coord& pos)
{
    std::vector<std::optional<double>> out;
    out.reserve(pos.size());
    for (double v : pos)
        out.push_back(v);
    return out;
}

/// Keep a fire-and-forget Task alive on the printer-lifetime manual_probe
/// object (or detach as a last resort).
void eddySchedule(Printer& printer, Task<void> task)
{
    auto obj = printer.lookupObject("manual_probe", nullptr);
    auto* mp = obj ? dynamic_cast<ManualProbe*>(obj.get()) : nullptr;
    if (mp) {
        mp->addPendingTask(std::move(task));
    }
    else {
        task.detach();
    }
}

// ---------------------------------------------------------------------------
// EddyProbeOffsets / EddyParameterHelper (upstream helpers — defined before
// the sessions that consume them).
// ---------------------------------------------------------------------------

/// Upstream EddyProbeOffsets — does not store z_offset.
class EddyProbeOffsets {
public:
    explicit EddyProbeOffsets(ConfigWrapper& config)
    {
        xOffset_ = config.getFloatOr("x_offset", 0.).value_or(0.);
        yOffset_ = config.getFloatOr("y_offset", 0.).value_or(0.);
    }
    std::array<double, 3> getOffsets() const
    {
        return {xOffset_, yOffset_, 0.};
    }

private:
    double xOffset_ = 0.;
    double yOffset_ = 0.;
};

/// Upstream EddyParameterHelper — METHOD=scan/rapid_scan/tap override.
class EddyParameterHelper final : public ProbeParameterHelper {
public:
    explicit EddyParameterHelper(ConfigWrapper& config)
        : ProbeParameterHelper(config)
    {
    }

    ProbeParams getProbeParams(const GcodeCommand* gcmd) const override
    {
        std::string method;
        if (gcmd)
            method = eddyLowerAscii(gcmd->get("METHOD", ""));
        if (method != "scan" && method != "rapid_scan" &&
            method != "tap")
            return ProbeParameterHelper::getProbeParams(gcmd);
        ProbeParams p;
        p.probeSpeed = gcmd->getFloat("PROBE_SPEED", 5.0, std::nullopt,
                                      std::nullopt, 0., std::nullopt);
        p.liftSpeed = gcmd->getFloat("LIFT_SPEED", 5.0, std::nullopt,
                                     std::nullopt, 0., std::nullopt);
        p.samples = static_cast<int>(
            gcmd->getInt("SAMPLES", 1, 1, std::nullopt));
        p.sampleRetractDist = 0.;
        p.samplesTolerance = gcmd->getFloat(
            "SAMPLES_TOLERANCE", 0.100, 0., std::nullopt, std::nullopt,
            std::nullopt);
        p.samplesRetries = static_cast<int>(gcmd->getInt(
            "SAMPLES_TOLERANCE_RETRIES", 0, 0, std::nullopt));
        p.samplesResult = gcmd->get("SAMPLES_RESULT", "average");
        return p;
    }
};

// ---------------------------------------------------------------------------
// EddyDescend — upstream EddyDescend (IProbeHwSession).
// ---------------------------------------------------------------------------

class EddyDescend final : public IProbeHwSession {
public:
    EddyDescend(ConfigWrapper& config, Ldc1612& sensor,
                EddyCalibration& calibration,
                EddyProbeOffsets& offsets,
                EddyParameterHelper& paramHelper,
                McuTriggerAnalog& triggerAnalog)
        : printer_(config.getPrinter()), sensor_(&sensor),
          calibration_(&calibration), offsets_(&offsets),
          paramHelper_(&paramHelper), triggerAnalog_(&triggerAnalog)
    {
        // Upstream z_offset -> descend_z deprecation dance.
        const auto zOffset =
            config.getOr("z_offset", std::nullopt, false);
        const auto descendZ =
            config.getOr("descend_z", std::nullopt, false);
        if (zOffset.has_value() && !descendZ.has_value()) {
            config.deprecate("z_offset");
            descendZ_ = config.getFloat("z_offset", std::nullopt,
                                        std::nullopt, 0.,
                                        std::nullopt);
        }
        else {
            descendZ_ = config.getFloat("descend_z", std::nullopt,
                                        std::nullopt, 0.,
                                        std::nullopt);
        }
        zMinPosition_ = advLookupMinimumZ(config);
        virtualEndstop_ =
            advRegisterVirtualEndstop(config, descendZ_);
    }

    IProbeHwSession& startProbeSession(GcodeCommand& gcmd) override
    {
        calibration_->verifyCalibrated();
        prepTriggerAnalog();
        gather_ = EddyGatherSamples::create(*printer_, *sensor_);
        (void)gcmd;
        return *this;
    }

    Task<void> runProbe(std::shared_ptr<GcodeCommand> gcmd) override
    {
        ToolHead* toolhead = advLookupToolHead(*printer_);
        Coord pos = toolhead->getPosition();
        if (pos.size() < 3)
            pos.resize(3, 0.);
        pos[2] = zMinPosition_;
        const ProbeParams params =
            paramHelper_->getProbeParams(gcmd.get());
        const double speed = params.probeSpeed;
        PrinterHoming* phoming = advLookupHoming(*printer_);
        const bool checkMovement =
            !PrinterHoming::checkProbeFirstHome(*gcmd);
        co_await phoming->probingMove(*triggerAnalog_, pos, speed,
                                      checkMovement);
        // Extract samples
        const double startTime =
            triggerAnalog_->getLastTriggerTime() + 0.050;
        const double endTime = startTime + 0.100;
        const Coord toolheadPos = toolhead->getPosition();
        const auto offsets = offsets_->getOffsets();
        EddyCalibration* cal = calibration_;
        gather_->addProbeRequest(
            [cal, toolheadPos, offsets](
                const std::vector<EddyMeasure>& measures) {
                return eddyProbeResultsFromAvg(measures, toolheadPos,
                                               *cal, offsets);
            },
            startTime, endTime);
        pendingResults_ = co_await gather_->pullProbed();
        co_return;
    }

    std::vector<ProbeResult> pullProbedResults() override
    {
        std::vector<ProbeResult> res = std::move(pendingResults_);
        pendingResults_.clear();
        return res;
    }

    Task<void> endProbeSession() override
    {
        if (gather_) {
            gather_->finish();
            gather_.reset();
        }
        co_return;
    }

private:
    void prepTriggerAnalog()
    {
        TaMcuSosFilter* sosFilter = triggerAnalog_->getSosFilter();
        sosFilter->clearFilterDesign(); // upstream set_filter_design(None)
        sosFilter->setOffsetScale(0, 1.);
        triggerAnalog_->setRawRange(0, kMaxValidRawValue);
        const double triggerFreq = calibration_->heightToFreq(descendZ_);
        const int64_t convFreq =
            sensor_->convertFrequencyToRaw(triggerFreq);
        triggerAnalog_->setTrigger("gt",
                                   static_cast<int32_t>(convFreq));
    }

    Printer* printer_ = nullptr;
    Ldc1612* sensor_ = nullptr;
    EddyCalibration* calibration_ = nullptr;
    EddyProbeOffsets* offsets_ = nullptr;
    EddyParameterHelper* paramHelper_ = nullptr;
    McuTriggerAnalog* triggerAnalog_ = nullptr;
    double descendZ_ = 0.;
    double zMinPosition_ = 0.;
    std::shared_ptr<ProbeVirtualEndstop> virtualEndstop_;
    std::shared_ptr<EddyGatherSamples> gather_;
    std::vector<ProbeResult> pendingResults_;
};

// ---------------------------------------------------------------------------
// EddyTap — upstream EddyTap (IProbeHwSession, "tap" probing).
// ---------------------------------------------------------------------------

/// Upstream _last_tap tuple: (status, depress_dist, coeffs[5]).
struct EddyTapInfo {
    std::string status;
    double depressDist = 0.;
    std::array<double, 5> coeffs{};
};

class EddyTap final : public IProbeHwSession {
public:
    EddyTap(ConfigWrapper& config, Ldc1612& sensor,
            EddyParameterHelper& paramHelper,
            McuTriggerAnalog& triggerAnalog)
        : printer_(config.getPrinter()), sensor_(&sensor),
          paramHelper_(&paramHelper), triggerAnalog_(&triggerAnalog)
    {
        zMinPosition_ = advLookupMinimumZ(config);
        tapZOffset_ =
            config.getFloatOr("tap_z_offset", 0.).value_or(0.);
        tapThreshold_ =
            config.getFloatOr("tap_threshold", 0., std::nullopt,
                              std::nullopt, 0., std::nullopt)
                .value_or(0.);
        setupTap();
    }

    const std::optional<EddyTapInfo>& getLastTapInfo() const
    {
        return lastTap_;
    }

    IProbeHwSession& startProbeSession(GcodeCommand& gcmd) override
    {
        prepTriggerAnalogTap(gcmd);
        gather_ = EddyGatherSamples::create(*printer_, *sensor_);
        return *this;
    }

    Task<void> runProbe(std::shared_ptr<GcodeCommand> gcmd) override
    {
        ToolHead* toolhead = advLookupToolHead(*printer_);
        Coord pos = toolhead->getPosition();
        if (pos.size() < 3)
            pos.resize(3, 0.);
        pos[2] = zMinPosition_;
        const ProbeParams params =
            paramHelper_->getProbeParams(gcmd.get());
        const double speed = params.probeSpeed;
        const double liftSpeed = params.liftSpeed;
        const double liftDist = gcmd->getFloat(
            "SAMPLE_RETRACT_DIST", 4., std::nullopt, std::nullopt, 0.,
            std::nullopt);
        PrinterHoming* phoming = advLookupHoming(*printer_);
        co_await phoming->probingMove(*triggerAnalog_, pos, speed);
        // Perform lifting move
        Coord haltPos = toolhead->getPosition();
        if (haltPos.size() < 3)
            haltPos.resize(3, 0.);
        haltPos[2] += liftDist;
        const double retractStartTime = toolhead->getLastMoveTime();
        toolhead->manualMove(eddyToMoveCoord(haltPos), liftSpeed);
        // Extract retract samples
        const double startTime = retractStartTime - 0.010;
        const double endTime = retractStartTime + 0.150;
        const double st = startTime, et = endTime;
        gather_->addProbeRequest(
            [this, st, et](const std::vector<EddyMeasure>& measures) {
                return analyzePullback(measures, st, et);
            },
            startTime, endTime);
        pendingResults_ = co_await gather_->pullProbed();
        co_return;
    }

    std::vector<ProbeResult> pullProbedResults() override
    {
        std::vector<ProbeResult> res = std::move(pendingResults_);
        pendingResults_.clear();
        return res;
    }

    Task<void> endProbeSession() override
    {
        if (gather_) {
            gather_->finish();
            gather_.reset();
        }
        co_return;
    }

private:
    /// Upstream _setup_tap.
    void setupTap()
    {
        const double sps = sensor_->getSamplesPerSecond();
        TaDigitalFilter design(
            sps, [](const std::string& m) { throw ConfigError(m); });
        design.addLowpass(25.0, 4);
        design.addDerivative();
        filterDesign_ = design;
        const uint32_t cmdQueue =
            triggerAnalog_->getDispatch()->getCommandQueue();
        Mcu* mcu = sensor_->getMcu();
        const int filterSize = static_cast<int>(design.getSize());
        triggerAnalog_->setupSosFilter(
            std::make_unique<TaMcuSosFilter>(*mcu, cmdQueue,
                                             filterSize));
    }

    /// Upstream _prep_trigger_analog_tap.
    void prepTriggerAnalogTap(GcodeCommand& gcmd)
    {
        const double tapThreshold = gcmd.getFloat(
            "TAP_THRESHOLD", tapThreshold_, std::nullopt, std::nullopt,
            0., std::nullopt);
        if (!tapThreshold)
            throw CommandError("Tap not configured");
        const ProbeParams params =
            paramHelper_->getProbeParams(&gcmd);
        TaMcuSosFilter* sosFilter = triggerAnalog_->getSosFilter();
        sosFilter->setFilterDesign(*filterDesign_);
        const double s = kFracHz * sensor_->convertRawToFrequency(1);
        sosFilter->setOffsetScale(0, s, true);
        triggerAnalog_->setRawRange(0, kMaxValidRawValue);
        const double sps = sensor_->getSamplesPerSecond();
        const double adjThresh =
            tapThreshold * params.probeSpeed / sps;
        const int32_t sampThresh =
            static_cast<int32_t>(kFracHz * adjThresh + 0.5);
        triggerAnalog_->setTrigger("diff_peak_gt", sampThresh);
        currentTapThreshold_ = tapThreshold;
    }

    /// Upstream _validate_samples_time.
    void validateSamplesTime(const std::vector<EddyMeasure>& measures,
                             double startTime, double endTime) const
    {
        if (measures.size() < 2)
            throw CommandError(
                "Unable to obtain probe_eddy_current sensor readings");
        std::vector<double> ts;
        ts.reserve(measures.size() + 2);
        ts.push_back(startTime);
        for (const auto& m : measures)
            ts.push_back(m.time);
        ts.push_back(endTime);
        double tmax = 0.;
        double tmin = std::numeric_limits<double>::max();
        for (size_t i = 1; i < ts.size(); ++i) {
            const double d = ts[i] - ts[i - 1];
            tmax = std::max(tmax, d);
            // tdiffs[1:-1] — skip the first and last diffs.
            if (i > 1 && i + 1 < ts.size())
                tmin = std::min(tmin, d);
        }
        const double cycleTime =
            1.0 / sensor_->getSamplesPerSecond();
        if (tmax > cycleTime * 1.25)
            throw CommandError(
                std::format("Eddy: Gaps in the data: {:.3f} > {:.3f}",
                            tmax, cycleTime * 1.25));
        if (tmin < cycleTime * 0.75)
            throw CommandError(
                std::format(
                    "Eddy: CLKIN frequency too low: {:.3f} < {:.3f}",
                    tmin, cycleTime * 0.75));
    }

    /// Upstream _error_detect.
    [[noreturn]] void errorDetect(const std::string& msg) const
    {
        throw CommandError(
            std::format("Unable to detect tap: {}", msg));
    }

    /// Upstream _analyze_pullback (runs as a gather callback).
    ProbeResult analyzePullback(const std::vector<EddyMeasure>& measures,
                                double startTime, double endTime)
    {
        lastTap_ = std::nullopt;
        validateSamplesTime(measures, startTime, endTime);
        // Correlate measurements to toolhead position at time of
        // measurement
        ToolHead* toolhead = advLookupToolHead(*printer_);
        std::vector<std::pair<double, Coord>> data;
        data.reserve(measures.size());
        for (const auto& m : measures)
            data.emplace_back(
                m.freq, eddyLookupToolheadPos(*toolhead, m.time));
        const double minZ = data.front().second[2];
        const double maxZ = data.back().second[2];
        if (maxZ - minZ < 0.350)
            errorDetect(std::format(
                "insufficient lift ({:.6f} vs {:.6f})", maxZ - minZ,
                0.350));
        EddyTapBestFit tapFit;
        const auto coeffs = tapFit.findBestFit(data);
        lastTap_ = EddyTapInfo{
            "fail", coeffs.zContact - minZ,
            {coeffs.zContact, coeffs.freqContact,
             coeffs.depressSlope, coeffs.slope, coeffs.slope2}};
        const double contactSlopeDelta =
            coeffs.depressSlope - coeffs.slope;
        if (contactSlopeDelta < currentTapThreshold_)
            errorDetect(std::format(
                "no contact found at z={:.3f} (slope delta {:.6f} vs "
                "{:.6f}",
                minZ, contactSlopeDelta, currentTapThreshold_));
        if (coeffs.slope >= 0. || coeffs.slope2 < 0.)
            errorDetect(std::format(
                "invalid free air slope (s={:.6f} s2={:.6f})",
                coeffs.slope, coeffs.slope2));
        if (coeffs.zContact - minZ < 0.030 ||
            coeffs.zContact - minZ > 0.250)
            errorDetect(std::format(
                "invalid depress distance ({:.6f} vs {:.6f}:{:.6f})",
                coeffs.zContact - minZ, 0.030, 0.250));
        lastTap_ = EddyTapInfo{
            "success", coeffs.zContact - minZ,
            {coeffs.zContact, coeffs.freqContact,
             coeffs.depressSlope, coeffs.slope, coeffs.slope2}};
        // Report probe position
        size_t trigIdx = data.size() - 1;
        while (trigIdx > 0 &&
               data[trigIdx - 1].second[2] > coeffs.zContact)
            --trigIdx;
        const Coord& trigPos = data[trigIdx].second;
        const double adjZContact = coeffs.zContact - tapZOffset_;
        return ProbeResult{trigPos[0], trigPos[1], adjZContact,
                           trigPos[0], trigPos[1], trigPos[2]};
    }

    Printer* printer_ = nullptr;
    Ldc1612* sensor_ = nullptr;
    EddyParameterHelper* paramHelper_ = nullptr;
    McuTriggerAnalog* triggerAnalog_ = nullptr;
    double zMinPosition_ = 0.;
    double tapZOffset_ = 0.;
    double tapThreshold_ = 0.;
    double currentTapThreshold_ = 0.;
    std::optional<TaDigitalFilter> filterDesign_;
    std::shared_ptr<EddyGatherSamples> gather_;
    std::vector<ProbeResult> pendingResults_;
    std::optional<EddyTapInfo> lastTap_;
};

// ---------------------------------------------------------------------------
// EddyScanningProbe — upstream EddyScanningProbe (METHOD=scan/rapid_scan).
// ---------------------------------------------------------------------------

class EddyScanningProbe final : public IProbeHwSession {
public:
    EddyScanningProbe(ConfigWrapper& config, Ldc1612& sensor,
                      EddyCalibration& calibration,
                      EddyProbeOffsets& offsets)
        : printer_(config.getPrinter()), sensor_(&sensor),
          calibration_(&calibration), offsets_(offsets.getOffsets())
    {
        printer_->registerEventHandler(
            "gcode:command_error", [this](const EventArgs&) {
                handleCommandError();
                return statusNull();
            });
    }

    IProbeHwSession& startProbeSession(GcodeCommand& gcmd) override
    {
        calibration_->verifyCalibrated();
        gather_ = EddyGatherSamples::create(*printer_, *sensor_);
        sampleTime_ = gcmd.getFloat("SAMPLE_TIME", 0.100,
                                    std::nullopt, std::nullopt, 0.,
                                    std::nullopt);
        isRapid_ = eddyLowerAscii(gcmd.get("METHOD", "scan")) ==
                   "rapid_scan";
        return *this;
    }

    Task<void> runProbe(std::shared_ptr<GcodeCommand> /*gcmd*/) override
    {
        ToolHead* toolhead = advLookupToolHead(*printer_);
        if (isRapid_) {
            toolhead->registerLookaheadCallback(
                [this](double printtime) { rapidLookaheadCb(printtime); });
            // Flush lookahead so queued-move callbacks fire now (upstream
            // does this in pull_probed_results before pull_probed).
            toolhead->getLastMoveTime();
        }
        else {
            const double printtime = toolhead->getLastMoveTime();
            toolhead->dwell(sampleTimeDelay_ + sampleTime_);
            const double startTime = printtime + sampleTimeDelay_;
            const double endTime = startTime + sampleTime_;
            const double posTime = startTime;
            gather_->addProbeRequest(
                [this, posTime](const std::vector<EddyMeasure>& ms) {
                    return analyzeScan(ms, posTime);
                },
                startTime, endTime);
        }
        pendingResults_ = co_await gather_->pullProbed();
        co_return;
    }

    std::vector<ProbeResult> pullProbedResults() override
    {
        // Allow axis_twist_compensation to update results (upstream
        // send_event("probe:update_results", results) mutates the live
        // list; Printer::applyProbeResultAdjusters is the master hook).
        printer_->applyProbeResultAdjusters(pendingResults_);
        StatusList resList;
        for (const auto& r : pendingResults_) {
            StatusMap resObj;
            resObj.items["bed_x"] = statusDouble(r.bedX);
            resObj.items["bed_y"] = statusDouble(r.bedY);
            resObj.items["bed_z"] = statusDouble(r.bedZ);
            resObj.items["test_x"] = statusDouble(r.testX);
            resObj.items["test_y"] = statusDouble(r.testY);
            resObj.items["test_z"] = statusDouble(r.testZ);
            resList.items.push_back(statusObject(std::move(resObj)));
        }
        EventArgs args;
        args.push_back(statusArray(std::move(resList)));
        printer_->sendEvent("probe:update_results", args);
        std::vector<ProbeResult> res = std::move(pendingResults_);
        pendingResults_.clear();
        return res;
    }

    Task<void> endProbeSession() override
    {
        finishGather();
        co_return;
    }

private:
    void handleCommandError()
    {
        if (gather_)
            finishGather();
    }

    void finishGather()
    {
        if (gather_) {
            gather_->finish();
            gather_.reset();
        }
    }

    ProbeResult analyzeScan(const std::vector<EddyMeasure>& measures,
                            double posTime)
    {
        ToolHead* toolhead = advLookupToolHead(*printer_);
        const Coord toolheadPos =
            eddyLookupToolheadPos(*toolhead, posTime);
        return eddyProbeResultsFromAvg(measures, toolheadPos,
                                       *calibration_, offsets_);
    }

    void rapidLookaheadCb(double printtime)
    {
        if (!gather_)
            return;
        const double startTime = printtime - sampleTime_ / 2;
        const double endTime = startTime + sampleTime_;
        const double posTime = printtime;
        gather_->addProbeRequest(
            [this, posTime](const std::vector<EddyMeasure>& ms) {
                return analyzeScan(ms, posTime);
            },
            startTime, endTime);
    }

    Printer* printer_ = nullptr;
    Ldc1612* sensor_ = nullptr;
    EddyCalibration* calibration_ = nullptr;
    std::array<double, 3> offsets_{};
    std::shared_ptr<EddyGatherSamples> gather_;
    double sampleTimeDelay_ = 0.050;
    double sampleTime_ = 0.;
    bool isRapid_ = false;
    std::vector<ProbeResult> pendingResults_;
};

// ---------------------------------------------------------------------------
// EddyCalibrationTool — PROBE_EDDY_CURRENT_CALIBRATE +
// Z_OFFSET_APPLY_PROBE.
// ---------------------------------------------------------------------------

/// Per-position stats from calc_freqs.
struct EddyPosStats {
    double freqAvg = 0.;
    double mad = 0.;
    int count = 0;
};

/// Filtered calibration row from validate_calibration_data.
struct EddyFilteredRow {
    double pos = 0.;
    double freq = 0.;
    double madHz = 0.;
    double madMm = 0.;
};

class EddyCalibrationTool
    : public std::enable_shared_from_this<EddyCalibrationTool> {
public:
    EddyCalibrationTool(ConfigWrapper& config,
                        EddyCalibration& calibration)
        : printer_(config.getPrinter()), name_(config.getName()),
          calibration_(&calibration)
    {
        gcode_ = advLookupGcode(*printer_);
        if (!gcode_)
            throw ConfigError("gcode object not available");
        const std::string cname = advLastWord(name_);
        gcode_->registerMuxCommand(
            "PROBE_EDDY_CURRENT_CALIBRATE", "CHIP", cname,
            [this](GcodeCommand& gcmd) { cmdEddyCalibrate(gcmd); },
            "Calibrate eddy current probe");
        gcode_->registerCommand(
            "Z_OFFSET_APPLY_PROBE",
            [this](GcodeCommand& gcmd) { cmdZOffsetApplyProbe(gcmd); },
            false, "Adjust the probe's z_offset");
    }

private:
    /// Upstream _median.
    static double median(std::vector<double> values)
    {
        std::sort(values.begin(), values.end());
        const size_t n = values.size();
        if (n % 2 == 0)
            return (values[n / 2 - 1] + values[n / 2]) / 2.0;
        return values[n / 2];
    }

    /// Upstream _save_calibration.
    void saveCalibration(
        const std::vector<std::pair<double, double>>& zFreqPairs)
    {
        gcode_->respondInfo(
            "The SAVE_CONFIG command will update the printer config "
            "file\nand restart the printer.");
        std::string calContents;
        for (size_t i = 0; i < zFreqPairs.size(); ++i) {
            if (i % 3 == 0)
                calContents += '\n';
            calContents += std::format("{:.6f}:{:.3f}",
                                       zFreqPairs[i].first,
                                       zFreqPairs[i].second);
            calContents += ',';
        }
        if (!calContents.empty() && calContents.back() == ',')
            calContents.pop_back();
        auto* configfile = advLookupConfigFile(*printer_);
        if (configfile)
            configfile->set(name_, "calibrate", calContents);
    }

    /// Upstream do_calibration_moves (coroutine form).  Returns
    /// {kin_z_pos: [freqs]}.
    Task<std::map<double, std::vector<double>>> doCalibrationMoves(
        double moveSpeed)
    {
        ToolHead* toolhead = advLookupToolHead(*printer_);
        Kinematics* kin = toolhead->getKinematics();
        // State shared with the sensor client callback — heap-allocated
        // so it outlives the coroutine frame.
        struct CalCollectState {
            std::vector<EddySensorMsg> msgs;
            bool finished = false;
        };
        auto state = std::make_shared<CalCollectState>();
        auto* sensorObj = printer_->lookupObject(name_, nullptr).get();
        auto* sensor = dynamic_cast<Ldc1612*>(sensorObj);
        if (!sensor)
            throw ConfigError(
                "probe_eddy_current sensor object not available");
        // Start data collection
        sensor->addClient(
            [state](const StatusMap& msg) -> bool {
                if (state->finished)
                    return false;
                state->msgs.push_back(eddyExtractMsg(msg));
                return true;
            });
        toolhead->dwell(1.);
        calibration_->noteZCalibrationStart();
        // Move to each 40um position
        const double maxZ = 4.0;
        const double sampDist = 0.040;
        const int numSteps = static_cast<int>(maxZ / sampDist) + 1;
        struct TimeEntry {
            double start, end, z;
        };
        std::vector<TimeEntry> times;
        times.reserve(numSteps);
        const Coord startPos = toolhead->getPosition();
        for (int i = 0; i < numSteps; ++i) {
            const double zpos = i * sampDist;
            // Move to next position (always descending to reduce
            // backlash)
            Coord hopPos = startPos;
            if (hopPos.size() < 3)
                hopPos.resize(3, 0.);
            hopPos[2] += zpos + 0.500;
            toolhead->manualMove(eddyToMoveCoord(hopPos), moveSpeed);
            Coord nextPos = startPos;
            nextPos[2] += zpos;
            toolhead->manualMove(eddyToMoveCoord(nextPos), moveSpeed);
            // Note sample timing
            const double startQueryTime =
                toolhead->getLastMoveTime() + 0.050;
            const double endQueryTime = startQueryTime + 0.100;
            toolhead->dwell(0.200);
            // Find Z position based on actual commanded stepper
            // position
            toolhead->flushStepGeneration();
            StepperPositions kinSpos;
            for (MCUStepper* s : kin->getSteppers())
                kinSpos[s->getName()] = s->getCommandedPosition();
            const Coord kinPos = kin->calcPosition(kinSpos);
            times.push_back({startQueryTime, endQueryTime,
                             kinPos.size() > 2 ? kinPos[2] : 0.});
        }
        toolhead->dwell(1.0);
        co_await toolhead->waitMovesTask();
        calibration_->noteZCalibrationFinish();
        // Finish data collection
        state->finished = true;
        // Correlate query responses
        std::map<double, std::vector<double>> cal;
        size_t step = 0;
        for (const auto& msg : state->msgs) {
            for (const auto& measure : msg.data) {
                const double queryTime = measure.time;
                const double freq = measure.freq;
                while (step < times.size() &&
                       queryTime > times[step].end)
                    ++step;
                if (step < times.size() &&
                    queryTime >= times[step].start)
                    cal[times[step].z].push_back(freq);
            }
        }
        if (cal.size() != times.size())
            throw CommandError(
                "Failed calibration - incomplete sensor data");
        co_return cal;
    }

    /// Upstream calc_freqs.
    std::map<double, EddyPosStats> calcFreqs(
        const std::map<double, std::vector<double>>& meas) const
    {
        std::map<double, EddyPosStats> positions;
        for (const auto& [pos, freqs] : meas) {
            double freqSum = 0.;
            for (double f : freqs)
                freqSum += f;
            const double freqAvg = freqSum / freqs.size();
            std::vector<double> mads;
            mads.reserve(freqs.size());
            for (double f : freqs)
                mads.push_back(std::abs(f - freqAvg));
            positions[pos] = EddyPosStats{freqAvg, median(mads),
                                          static_cast<int>(freqs.size())};
        }
        return positions;
    }

    /// Upstream validate_calibration_data.
    std::vector<EddyFilteredRow> validateCalibrationData(
        const std::map<double, EddyPosStats>& positions) const
    {
        double lastFreq = 40000000.;
        double lastPos = 0., lastMad = 0.;
        std::vector<EddyFilteredRow> filtered;
        double madHzTotal = 0., madMmTotal = 0.;
        int samplesCount = 0;
        for (const auto& [pos, st] : positions) {
            if (st.freqAvg > lastFreq) {
                gcode_->respondInfo(std::format(
                    "Frequency stops decreasing at step {:.3f}",
                    pos));
                break;
            }
            const double diffMad =
                std::sqrt(lastMad * lastMad + st.mad * st.mad);
            const double freqDiff = lastFreq - st.freqAvg;
            lastFreq = st.freqAvg;
            if (freqDiff < 2.5 * diffMad) {
                gcode_->respondInfo(std::format(
                    "Frequency too noisy at step {:.3f} -> {:.3f}",
                    lastPos, pos));
                gcode_->respondInfo(std::format(
                    "Frequency diff: {:.3f}, MAD_Hz: {:.3f} -> "
                    "MAD_Hz: {:.3f}",
                    freqDiff, lastMad, st.mad));
                break;
            }
            lastMad = st.mad;
            const double deltaDist = pos - lastPos;
            lastPos = pos;
            // MAD is Median Absolute Deviation to Frequency avg ~
            // delta_hz_1; Signal is delta_hz_2 / delta_dist;
            // SNR ~= delta_hz_1 / (delta_hz_2 / delta_mm).
            const double madMm = st.mad * deltaDist / freqDiff;
            filtered.push_back({pos, st.freqAvg, st.mad, madMm});
            madHzTotal += st.mad;
            madMmTotal += madMm;
            samplesCount += st.count;
        }
        const double avgMad = madHzTotal / filtered.size();
        const double avgMadMm = madMmTotal / filtered.size();
        gcode_->respondInfo(std::format(
            "probe_eddy_current: noise {:.6f}mm, MAD_Hz={:.3f} in {} "
            "queries\n",
            avgMadMm, avgMad, samplesCount));
        double freqMin = std::numeric_limits<double>::max();
        double freqMax = std::numeric_limits<double>::lowest();
        for (const auto& f : filtered) {
            freqMin = std::min(freqMin, f.freq);
            freqMax = std::max(freqMax, f.freq);
        }
        gcode_->respondInfo(std::format(
            "Total frequency range: {:.3f} Hz\n", freqMax - freqMin));
        std::vector<double> points = {0.25, 0.5, 1.0, 2.0, 3.0};
        for (const auto& f : filtered) {
            if (!points.empty() && points.front() <= f.pos) {
                points.erase(points.begin());
                gcode_->respondInfo(std::format(
                    "z: {:.3f} # noise {:.6f}mm, MAD_Hz={:.3f}\n",
                    f.pos, f.madMm, f.madHz));
            }
        }
        return filtered;
    }

    /// Upstream post_manual_probe (coroutine form).
    Task<void> postManualProbe(
        const std::optional<ProbeResult>& mpresult)
    {
        if (!mpresult.has_value())
            co_return; // Manual Probe was aborted
        ToolHead* toolhead = advLookupToolHead(*printer_);
        Coord curpos = {mpresult->bedX, mpresult->bedY,
                        mpresult->bedZ};
        const double probeCalibrateZ = curpos[2];
        // Move away from the bed
        curpos[2] += 5.;
        toolhead->manualMove(eddyToMoveCoord(curpos), probeSpeed_);
        // Move sensor over nozzle position
        auto probeObj = printer_->lookupObject("probe", nullptr);
        auto* pprobe =
            probeObj ? dynamic_cast<IProbeInterface*>(probeObj.get())
                     : nullptr;
        if (!pprobe)
            throw ConfigError("probe object has wrong type");
        const auto offsets = pprobe->getOffsets(nullptr);
        curpos[0] -= offsets[0];
        curpos[1] -= offsets[1];
        toolhead->manualMove(eddyToMoveCoord(curpos), probeSpeed_);
        // Descend back to bed
        curpos[2] -= 5. - 0.050;
        toolhead->manualMove(eddyToMoveCoord(curpos), probeSpeed_);
        // Perform calibration movement and capture
        auto cal = co_await doCalibrationMoves(probeSpeed_);
        // Calculate each sample position average and variance
        const auto positions0 = calcFreqs(cal);
        // Fix Z position offset
        std::map<double, EddyPosStats> positions;
        for (const auto& [k, v] : positions0)
            positions[k - probeCalibrateZ] = v;
        const auto filtered = validateCalibrationData(positions);
        if (filtered.size() <= 8)
            throw CommandError(
                "Failed calibration - No usable data");
        std::vector<std::pair<double, double>> zFreqPairs;
        zFreqPairs.reserve(filtered.size());
        for (const auto& f : filtered)
            zFreqPairs.emplace_back(f.pos, f.freq);
        saveCalibration(zFreqPairs);
        co_return;
    }

    /// Upstream cmd_EDDY_CALIBRATE.
    void cmdEddyCalibrate(GcodeCommand& gcmd)
    {
        probeSpeed_ = gcmd.getFloat("PROBE_SPEED", 5., std::nullopt,
                                    std::nullopt, 0., std::nullopt);
        auto durable = advDurableGcmd(*gcode_, gcmd);
        auto self = shared_from_this();
        ManualProbeHelper::create(
            *printer_, std::move(durable),
            [self](const std::optional<ProbeResult>& mpresult) {
                auto task = self->postManualProbe(mpresult);
                eddySchedule(
                    *self->printer_,
                    advRunGuarded(std::move(task), *self->printer_,
                                  *self->gcode_,
                                  "PROBE_EDDY_CURRENT_CALIBRATE"));
            });
    }

    /// Upstream _save_tap_z_offset.
    void saveTapZOffset(GcodeCommand& gcmd, double homingZ)
    {
        auto* configfile = advLookupConfigFile(*printer_);
        double tapZOffset = 0.;
        if (configfile) {
            const StatusMap cstatus = configfile->getStatus();
            if (const StatusMap* settings =
                    eddyStatusMapChild(cstatus, "settings")) {
                if (const StatusMap* section =
                        eddyStatusMapChild(*settings, name_)) {
                    auto it = section->items.find("tap_z_offset");
                    if (it != section->items.end())
                        tapZOffset =
                            eddyStatusDouble(it->second, 0.);
                }
            }
        }
        const double newCalibrate = tapZOffset - homingZ;
        gcmd.responder()->respondInfo(std::format(
            "{}: tap_z_offset: {:.3f}\n"
            "The SAVE_CONFIG command will update the printer config "
            "file\nwith the above and restart the printer.",
            name_, newCalibrate));
        if (configfile)
            configfile->set(name_, "tap_z_offset",
                            std::format("{:.3f}", newCalibrate));
    }

    /// Upstream cmd_Z_OFFSET_APPLY_PROBE.
    void cmdZOffsetApplyProbe(GcodeCommand& gcmd)
    {
        auto gmObj = printer_->lookupObject("gcode_move", nullptr);
        auto* gcodeMove =
            gmObj ? dynamic_cast<GCodeMove*>(gmObj.get()) : nullptr;
        double offset = 0.;
        if (gcodeMove) {
            const StatusMap st =
                gcodeMove->getStatus(printer_->reactor().monotonic());
            auto it = st.items.find("homing_origin");
            if (it != st.items.end()) {
                if (const auto* l =
                        std::get_if<std::unique_ptr<StatusList>>(
                            &it->second.data)) {
                    if ((*l)->items.size() > 2)
                        offset = eddyStatusDouble((*l)->items[2]);
                }
            }
        }
        if (offset == 0.) {
            gcmd.responder()->respondInfo(
                "Nothing to do: Z Offset is 0");
            return;
        }
        if (eddyLowerAscii(gcmd.get("METHOD", "")) == "tap") {
            saveTapZOffset(gcmd, offset);
            return;
        }
        auto [calFreqs, calZpos] = calibration_->getCalibration();
        std::vector<std::pair<double, double>> zFreqPairs;
        zFreqPairs.reserve(calFreqs.size());
        for (size_t i = 0; i < calFreqs.size(); ++i)
            zFreqPairs.emplace_back(calZpos[i] - offset, calFreqs[i]);
        std::sort(zFreqPairs.begin(), zFreqPairs.end());
        saveCalibration(zFreqPairs);
    }

    Printer* printer_ = nullptr;
    std::string name_;
    EddyCalibration* calibration_ = nullptr;
    GcodeDispatch* gcode_ = nullptr;
    double probeSpeed_ = 0.;
};

// ---------------------------------------------------------------------------
// EddyTapCalibration — PROBE_EDDY_CURRENT_TAP_CALIBRATE.
// ---------------------------------------------------------------------------

class EddyTapCalibration {
public:
    EddyTapCalibration(ConfigWrapper& config,
                       EddyCalibration& calibration, EddyTap& eddyTap)
        : printer_(config.getPrinter()), name_(config.getName()),
          calibration_(&calibration), eddyTap_(&eddyTap)
    {
        gcode_ = advLookupGcode(*printer_);
        if (!gcode_)
            throw ConfigError("gcode object not available");
        gcode_->registerCommand(
            "PROBE_EDDY_CURRENT_TAP_CALIBRATE",
            [this](GcodeCommand& gcmd) {
                auto durable = advDurableGcmd(*gcode_, gcmd);
                const std::string cmdName = gcmd.command();
                eddySchedule(
                    *printer_,
                    advRunGuarded(cmdTapCalibrate(durable),
                                  *printer_, *gcode_, cmdName));
            },
            false, "Calibrate tap_threshold for 'tap' probing");
    }

private:
    /// Upstream _analyze_main_calibration.
    std::optional<EddyMatrix> analyzeMainCalibration() const
    {
        auto [freqs, zpos] = calibration_->getCalibration();
        if (freqs.size() < 2)
            return std::nullopt;
        std::vector<std::vector<double>> eqs, ans;
        for (size_t i = 0; i < freqs.size(); ++i) {
            const double z = zpos[i];
            if (z <= 0.750) {
                ans.push_back({freqs[i]});
                eqs.push_back({1., z, z * z});
            }
        }
        return solveLinearEquations(eqs, ans);
    }

    std::vector<std::string> describeMainCalibration(
        const std::optional<EddyMatrix>& coeffs) const
    {
        if (!coeffs.has_value() || (*coeffs).size() < 3 ||
            (*coeffs)[0].empty() || (*coeffs)[1].empty() ||
            (*coeffs)[2].empty())
            return {"Main calibration data not available.", ""};
        const EddyMatrix& c = *coeffs;
        return {std::format("Calibration: f={:.3f} s={:.3f} "
                            "q={:.3f}",
                            c[0][0], c[1][0], c[2][0]),
                ""};
    }

    std::vector<std::string> describeLastTap(
        const std::optional<EddyTapInfo>& lastTap) const
    {
        if (!lastTap.has_value())
            return {"Run tap probe for last tap analysis."};
        const EddyTapInfo& lt = *lastTap;
        const double zContact = lt.coeffs[0];
        const double freqContact = lt.coeffs[1];
        const double depressSlope = lt.coeffs[2];
        const double slope = lt.coeffs[3];
        const double slope2 = lt.coeffs[4];
        const double contactSlopeDelta = depressSlope - slope;
        std::vector<std::string> msgs = {
            std::format(
                "Last tap: z={:.6f} f={:.3f} s={:.3f} q={:.3f}",
                zContact, freqContact, slope, slope2),
            std::format("  depress_dist={:.6f} depress_slope={:.3f}",
                        lt.depressDist, depressSlope),
            std::format("  contact_slope_delta={:.3f}",
                        contactSlopeDelta)};
        if (lt.status != "success") {
            msgs.push_back("");
            msgs.push_back("Warning! Last tap did not succeed.");
        }
        return msgs;
    }

    /// Upstream _try_tap (coroutine form).
    Task<void> tryTap(std::shared_ptr<GcodeCommand> gcmd,
                      double tapThreshold, int samples = 1)
    {
        ParamMap foParams = gcmd->params();
        const std::string tapStr = std::format("{:.3f}", tapThreshold);
        const std::string samplesStr = std::to_string(samples);
        foParams.set("METHOD", "tap");
        foParams.set("TAP_THRESHOLD", tapStr);
        foParams.set("SAMPLES", samplesStr);
        auto foGcmd = gcode_->createGcodeCommand("", "", foParams);
        gcmd->responder()->respondInfo(std::format(
            "Tap probing with TAP_THRESHOLD={} SAMPLES={}", tapStr,
            samplesStr));
        // Run "tap" probe
        auto probeObj = printer_->lookupObject("probe", nullptr);
        auto* probe =
            probeObj ? dynamic_cast<IProbeInterface*>(probeObj.get())
                     : nullptr;
        if (!probe)
            throw ConfigError("probe object has wrong type");
        IProbeHwSession& session = probe->startProbeSession(*foGcmd);
        co_await session.runProbe(foGcmd);
        const auto positions = session.pullProbedResults();
        co_await session.endProbeSession();
        if (positions.empty())
            throw CommandError("Tap probing returned no results");
        gcmd->responder()->respondInfo(std::format(
            "Tap probing reports z={:.6f}", positions.front().bedZ));
        co_return;
    }

    /// Upstream _save_tap_threshold.
    void saveTapThreshold(GcodeCommand& gcmd, double tapThreshold)
    {
        auto* configfile = advLookupConfigFile(*printer_);
        gcmd.responder()->respondInfo(std::format(
            "{}: tap_threshold: {:.3f}\n"
            "The SAVE_CONFIG command will update the printer config "
            "file\nwith the above and restart the printer.",
            name_, tapThreshold));
        if (configfile)
            configfile->set(name_, "tap_threshold",
                            std::format("{:.3f}", tapThreshold));
    }

    /// Upstream cmd_TAP_CALIBRATE (coroutine form).
    Task<void> cmdTapCalibrate(std::shared_ptr<GcodeCommand> gcmd)
    {
        const auto mcCoeffs = analyzeMainCalibration();
        const auto& lastTap = eddyTap_->getLastTapInfo();
        std::optional<std::string> tapTest;
        if (const std::string* p = gcmd->params().find("TAP"))
            tapTest = *p;
        if (!tapTest.has_value()) {
            // Provide technical information
            auto msgs = describeMainCalibration(mcCoeffs);
            auto ltMsgs = describeLastTap(lastTap);
            msgs.insert(msgs.end(), ltMsgs.begin(), ltMsgs.end());
            std::string joined;
            for (size_t i = 0; i < msgs.size(); ++i) {
                if (i)
                    joined += '\n';
                joined += msgs[i];
            }
            gcmd->responder()->respondInfo(joined);
            co_return;
        }
        const std::string tt = eddyLowerAscii(*tapTest);
        if (tt == "guess") {
            // Attempt tap based on main calibration
            refineTapThreshold_ = std::nullopt;
            if (!mcCoeffs.has_value() || (*mcCoeffs).size() < 2 ||
                (*mcCoeffs)[1].empty())
                throw CommandError(
                    "Must complete PROBE_EDDY_CURRENT_CALIBRATE "
                    "first");
            co_await tryTap(gcmd, (*mcCoeffs)[1][0] * -0.15);
        }
        else if (tt == "refine") {
            // Attempt tap based on change in slope observed during
            // last tap
            refineTapThreshold_ = std::nullopt;
            if (!lastTap.has_value() || lastTap->status != "success")
                throw CommandError("Must complete valid 'tap' probe "
                                   "first");
            const double contactSlopeDelta =
                lastTap->coeffs[2] - lastTap->coeffs[3];
            const double tryTapThreshold = contactSlopeDelta * 0.20;
            const double maxSafeThreshold = contactSlopeDelta * 0.90;
            gcmd->responder()->respondInfo(std::format(
                "TAP_THRESHOLD tests should remain below {:.3f}",
                maxSafeThreshold));
            co_await tryTap(gcmd, tryTapThreshold);
            refineTapThreshold_ = tryTapThreshold;
        }
        else if (tt == "verify") {
            // Retry tap several times to verify it is stable
            if (!refineTapThreshold_.has_value())
                throw CommandError(
                    "Must complete valid 'refine' step first");
            co_await tryTap(gcmd, *refineTapThreshold_, 5);
            saveTapThreshold(*gcmd, *refineTapThreshold_);
        }
        else {
            throw CommandError("Please provide a valid TAP parameter");
        }
        co_return;
    }

    Printer* printer_ = nullptr;
    std::string name_;
    EddyCalibration* calibration_ = nullptr;
    EddyTap* eddyTap_ = nullptr;
    GcodeDispatch* gcode_ = nullptr;
    std::optional<double> refineTapThreshold_;
};

// ---------------------------------------------------------------------------
// ITaSensor adapter for Ldc1612.
// ---------------------------------------------------------------------------

class EddyTaSensor final : public ITaSensor {
public:
    explicit EddyTaSensor(Ldc1612& sensor) : sensor_(&sensor) {}
    Mcu* getMcu() override { return sensor_->getMcu(); }
    void setupTriggerAnalog(int oid) override {
        sensor_->setupTriggerAnalog(oid);
    }
    double getSamplesPerSecond() override {
        return sensor_->getSamplesPerSecond();
    }
    std::string lookupSensorError(int code) override {
        return sensor_->lookupSensorError(code);
    }

private:
    Ldc1612* sensor_;
};

// ---------------------------------------------------------------------------
// PrinterEddyProbe — upstream PrinterEddyProbe.
// ---------------------------------------------------------------------------

class PrinterEddyProbe final : public PrinterObject,
                               public IProbeInterface,
                               public IEddyDriftProbe,
                               public std::enable_shared_from_this<
                                   PrinterEddyProbe> {
public:
    explicit PrinterEddyProbe(ConfigWrapper& config)
        : PrinterObject(config.getPrinter()),
          calibration_(config),
          calTool_(std::make_shared<EddyCalibrationTool>(config,
                                                        calibration_)),
          sensor_(std::make_unique<Ldc1612>(config, &calibration_)),
          taSensor_(std::make_unique<EddyTaSensor>(*sensor_)),
          trigAnalog_(std::make_unique<McuTriggerAnalog>(*taSensor_)),
          probeOffsets_(config),
          paramHelper_(config),
          eddyDescend_(std::make_unique<EddyDescend>(
              config, *sensor_, calibration_, probeOffsets_,
              paramHelper_, *trigAnalog_)),
          eddyTap_(std::make_unique<EddyTap>(
              config, *sensor_, paramHelper_, *trigAnalog_)),
          eddyScan_(std::make_unique<EddyScanningProbe>(
              config, *sensor_, calibration_, probeOffsets_)),
          cmdHelper_(std::make_unique<GenericProbeCommandHelper>(
              config, this,
              std::function<Task<int>(double)>{}, false))
    {
        printer_ = config.getPrinter();
        gcode_ = advLookupGcode(*printer_);
        // Upstream LookupZSteppers(config, dispatch.add_stepper).  Keep
        // the helper alive: it registers the klippy:mcu_identify handler
        // that binds z steppers to the trigger_analog dispatch.
        zSteppers_ = std::make_unique<LookupZSteppers>(
            config, [disp = trigAnalog_->getDispatch()](
                        TriggerStepper* s) { disp->addStepper(s); });
        eddyDescendSession_ =
            std::make_unique<GenericSampleAveraging>(
                *printer_, paramHelper_,
                [this](GcodeCommand& g) -> IProbeHwSession& {
                    return eddyDescend_->startProbeSession(g);
                });
        tapCal_ = std::make_unique<EddyTapCalibration>(
            config, calibration_, *eddyTap_);
        eddyTapSession_ =
            std::make_unique<GenericSampleAveraging>(
                *printer_, paramHelper_,
                [this](GcodeCommand& g) -> IProbeHwSession& {
                    return eddyTap_->startProbeSession(g);
                });
        // Register with main probe interface + manual "tap" method.
        // (probe alias deferred to registerProbeAlias: shared_from_this
        // cannot run inside the ctor.)
        auto mprobeObj = printer_->lookupObject("manual_probe", nullptr);
        auto* mprobe =
            mprobeObj ? dynamic_cast<ManualProbe*>(mprobeObj.get())
                      : nullptr;
        if (mprobe)
            mprobe->registerManualMethodTask(
                "tap", [this](GcodeCommand& g) {
                    return handleManualProbeViaTap(g);
                });
    }

    /// Upstream add_object('probe', self) — called by the module
    /// factory once the shared_ptr exists.
    void registerProbeAlias()
    {
        printer_->addObject("probe", shared_from_this());
    }

    // -- IProbeInterface -------------------------------------------------------
    ProbeParams getProbeParams(
        const GcodeCommand* gcmd) const override
    {
        return paramHelper_.getProbeParams(gcmd);
    }
    std::array<double, 3> getOffsets(
        const GcodeCommand* gcmd) const override
    {
        if (gcmd) {
            const std::string method =
                eddyLowerAscii(gcmd->get("METHOD", ""));
            if (method == "tap")
                return {0., 0., 0.};
        }
        return probeOffsets_.getOffsets();
    }
    IProbeHwSession& startProbeSession(GcodeCommand& gcmd) override
    {
        const std::string method =
            eddyLowerAscii(gcmd.get("METHOD", "automatic"));
        if (method == "scan" || method == "rapid_scan")
            return eddyScan_->startProbeSession(gcmd);
        if (method == "tap")
            return eddyTapSession_->startProbeSession(gcmd);
        return eddyDescendSession_->startProbeSession(gcmd);
    }

    // -- PrinterObject ---------------------------------------------------------
    bool hasGetStatus() const override { return true; }
    StatusMap getStatus(double eventtime) override
    {
        return cmdHelper_->getStatus(eventtime);
    }

    /// Upstream add_client passthrough.
    void addClient(BatchBulkHelper::ClientCallback cb) override
    {
        sensor_->addClient(std::move(cb));
    }
    /// Upstream register_drift_compensation.
    void registerDriftCompensation(
        std::shared_ptr<EddyDriftCompensation> comp) override
    {
        calibration_.registerDriftCompensation(std::move(comp));
    }

private:
    /// Upstream _handle_manual_probe_via_tap (coroutine form).
    Task<std::optional<ProbeResult>> handleManualProbeViaTap(
        GcodeCommand& gcmd)
    {
        ParamMap foParams = gcmd.params();
        foParams.set("METHOD", "tap");
        auto foGcmd =
            gcode_->createGcodeCommand("PROBE", "PROBE", foParams);
        IProbeHwSession& session =
            eddyTapSession_->startProbeSession(*foGcmd);
        co_await session.runProbe(foGcmd);
        const auto positions = session.pullProbedResults();
        co_await session.endProbeSession();
        if (positions.empty())
            throw CommandError("Tap probing returned no results");
        co_return positions.front();
    }

    Printer* printer_ = nullptr;
    GcodeDispatch* gcode_ = nullptr;
    EddyCalibration calibration_;
    std::shared_ptr<EddyCalibrationTool> calTool_;
    std::unique_ptr<Ldc1612> sensor_;
    std::unique_ptr<EddyTaSensor> taSensor_;
    std::unique_ptr<McuTriggerAnalog> trigAnalog_;
    EddyProbeOffsets probeOffsets_;
    EddyParameterHelper paramHelper_;
    std::unique_ptr<EddyDescend> eddyDescend_;
    std::unique_ptr<GenericSampleAveraging> eddyDescendSession_;
    std::unique_ptr<EddyTap> eddyTap_;
    std::unique_ptr<EddyTapCalibration> tapCal_;
    std::unique_ptr<GenericSampleAveraging> eddyTapSession_;
    std::unique_ptr<EddyScanningProbe> eddyScan_;
    std::unique_ptr<GenericProbeCommandHelper> cmdHelper_;
    std::unique_ptr<LookupZSteppers> zSteppers_;
};

std::shared_ptr<PrinterObject> eddyProbeFactory(ConfigWrapper& config)
{
    // Upstream add_object('probe', self) inside __init__.
    auto probe = std::make_shared<PrinterEddyProbe>(config);
    probe->registerProbeAlias();
    return probe;
}

} // namespace

void registerEddyCurrentModules(ModuleRegistry& registry)
{
    // Upstream probe_eddy_current.py — load_config_prefix only.
    registry.registerModule("probe_eddy_current",
                            ModuleKind::PrefixRequired, eddyProbeFactory);
}

} // namespace tether::klipper::host

