// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file ShaperCalibrate.cpp
 * @brief Host port of klippy/extras/shaper_calibrate.py (pinned Klipper
 *        commit ce7002bedf37e938bb483572949f3703ac6476cb).
 *        numpy replaced by a local radix-2 FFT + hand-rolled vector math.
 */

#include "tether/klipper/host/ShaperCalibrate.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <complex>
#include <cstdio>
#include <format>
#include <fstream>
#include <numeric>

#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/GcodeCommand.hpp"
#include "tether/klipper/host/GcodeDispatch.hpp"
#include "tether/klipper/host/InputShaper.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/ShaperDefs.hpp"
#include "tether/klipper/host/StatusTypes.hpp"

namespace tether::klipper::host {
namespace {

constexpr double kPi = 3.14159265358979323846;

std::vector<double> arange(double start, double end, double step)
{
    std::vector<double> out;
    for (double v = start; v < end; v += step)
        out.push_back(v);
    return out;
}

double vecMin(const std::vector<double>& v)
{
    return *std::min_element(v.begin(), v.end());
}
double vecMax(const std::vector<double>& v)
{
    return *std::max_element(v.begin(), v.end());
}

/// np.maximum(a, b) elementwise (a may be scalar).
void vecMaxInto(std::vector<double>& a, const std::vector<double>& b)
{
    for (size_t i = 0; i < a.size(); ++i)
        a[i] = std::max(a[i], b[i]);
}

} // namespace

// ---------------------------------------------------------------------------
// CalibrationData
// ---------------------------------------------------------------------------

CalibrationData::CalibrationData(std::string name,
                                 std::vector<double> freqBins,
                                 std::vector<double> psdSum,
                                 std::vector<double> psdX,
                                 std::vector<double> psdY,
                                 std::vector<double> psdZ)
    : name_(std::move(name))
    , freqBins_(std::move(freqBins))
    , psdSum_(std::move(psdSum))
    , psdX_(std::move(psdX))
    , psdY_(std::move(psdY))
    , psdZ_(std::move(psdZ))
{
}

void CalibrationData::addData(std::shared_ptr<CalibrationData> other)
{
    if (!other)
        return;
    dataSets_.push_back(other);
    for (auto& child : other->dataSets_)
        dataSets_.push_back(child);
}

void CalibrationData::normalizeToFrequencies()
{
    if (!normalized_) {
        auto normalize = [&](std::vector<double>& psd) {
            if (psd.empty())
                return;
            for (size_t i = 0; i < psd.size(); ++i) {
                const double f = freqBins_[i];
                psd[i] /= f + .1;
                if (f < 2. * kShaperCalMinFreq) {
                    const double arg =
                        -(2. * kShaperCalMinFreq / (f + .1)) *
                            (2. * kShaperCalMinFreq / (f + .1)) +
                        1.;
                    psd[i] *= std::exp(arg);
                }
            }
        };
        normalize(psdSum_);
        normalize(psdX_);
        normalize(psdY_);
        normalize(psdZ_);
        normalized_ = true;
    }
    for (auto& other : dataSets_)
        other->normalizeToFrequencies();
}

const std::vector<double>&
CalibrationData::getPsd(const std::string& axis) const
{
    if (axis == "x")
        return psdX_;
    if (axis == "y")
        return psdY_;
    if (axis == "z")
        return psdZ_;
    return psdSum_;
}

std::vector<const CalibrationData*> CalibrationData::getDatasets() const
{
    std::vector<const CalibrationData*> out;
    out.reserve(1 + dataSets_.size());
    out.push_back(this);
    for (const auto& d : dataSets_)
        out.push_back(d.get());
    return out;
}

namespace {

/// Iterative Cooley-Tukey radix-2 FFT (in-place), numpy.fft.fft sign
/// convention (negative exponent).
void fftInPlace(std::vector<std::complex<double>>& a)
{
    // Iterative Cooley-Tukey radix-2 (in-place), forward sign convention
    // matching numpy.fft.fft.
    const size_t n = a.size();
    for (size_t i = 1, j = 0; i < n; ++i) {
        size_t bit = n >> 1;
        for (; j & bit; bit >>= 1)
            j ^= bit;
        j ^= bit;
        if (i < j)
            std::swap(a[i], a[j]);
    }
    for (size_t len = 2; len <= n; len <<= 1) {
        const double ang = -2. * kPi / static_cast<double>(len);
        const std::complex<double> wlen(std::cos(ang), std::sin(ang));
        for (size_t i = 0; i < n; i += len) {
            std::complex<double> w(1., 0.);
            for (size_t j = 0; j < len / 2; ++j) {
                const std::complex<double> u = a[i + j];
                const std::complex<double> v =
                    a[i + j + len / 2] * w;
                a[i + j] = u + v;
                a[i + j + len / 2] = u - v;
                w *= wlen;
            }
        }
    }
}

} // namespace

// ---------------------------------------------------------------------------
// FFT / spectral helpers (numpy replacements)
// ---------------------------------------------------------------------------

std::vector<std::complex<double>>
ShaperCalibrate::rfft(const double* data, size_t n)
{
    std::vector<std::complex<double>> buf(n);
    for (size_t i = 0; i < n; ++i)
        buf[i] = {data[i], 0.};
    fftInPlace(buf);
    buf.resize(n / 2 + 1);
    return buf;
}

double ShaperCalibrate::besselI0(double x)
{
    // numpy.i0: I0(x) = sum_k (x^2/4)^k / (k!)^2
    const double y = x * x * 0.25;
    double term = 1., sum = 1.;
    for (int k = 1; k < 100; ++k) {
        term *= y / (static_cast<double>(k) * k);
        sum += term;
        if (std::abs(term) < std::abs(sum) * 1e-16)
            break;
    }
    return sum;
}

std::vector<double> ShaperCalibrate::kaiserWindow(size_t n, double beta)
{
    // np.kaiser(M, beta): w[i] = I0(beta*sqrt(1-((2i-M+1)/(M-1))^2))/I0(beta)
    std::vector<double> w(n);
    if (n == 1) {
        w[0] = 1.;
        return w;
    }
    const double denom = static_cast<double>(n) - 1.;
    const double i0beta = besselI0(beta);
    for (size_t i = 0; i < n; ++i) {
        const double t =
            (2. * static_cast<double>(i) - denom) / denom;
        w[i] = besselI0(beta * std::sqrt(std::max(0., 1. - t * t))) /
               i0beta;
    }
    return w;
}

double ShaperCalibrate::interp(double x, const std::vector<double>& xp,
                               const std::vector<double>& fp)
{
    // np.interp: linear, clamped to fp ends outside [xp.front, xp.back].
    if (xp.empty())
        return 0.;
    if (x <= xp.front())
        return fp.front();
    if (x >= xp.back())
        return fp.back();
    auto it = std::upper_bound(xp.begin(), xp.end(), x);
    const size_t i = static_cast<size_t>(it - xp.begin()); // xp[i-1] <= x < xp[i]
    const double x0 = xp[i - 1], x1 = xp[i];
    const double f0 = fp[i - 1], f1 = fp[i];
    if (x1 == x0)
        return f0;
    return f0 + (f1 - f0) * (x - x0) / (x1 - x0);
}

std::pair<std::vector<double>, std::vector<double>>
ShaperCalibrate::psd(const std::vector<double>& x, double fs, size_t nfft)
{
    // Upstream _psd: Welch periodogram with Kaiser(beta=6) window,
    // 50% overlap, rfft, one-sided doubling.
    const std::vector<double> window = kaiserWindow(nfft, 6.);
    double winPow = 0.;
    for (double w : window)
        winPow += w * w;
    const double scale = 1.0 / winPow;

    const size_t overlap = nfft / 2;
    const size_t step = nfft - overlap;
    const size_t nWindows =
        x.size() >= overlap ? (x.size() - overlap) / step : 0;
    const size_t nBins = nfft / 2 + 1;
    std::vector<double> psd(nBins, 0.);

    std::vector<std::complex<double>> buf(nfft);
    for (size_t w = 0; w < nWindows; ++w) {
        const size_t off = w * step;
        double mean = 0.;
        for (size_t i = 0; i < nfft; ++i)
            mean += x[off + i];
        mean /= static_cast<double>(nfft);
        for (size_t i = 0; i < nfft; ++i)
            buf[i] = {(x[off + i] - mean) * window[i], 0.};
        fftInPlace(buf);
        for (size_t k = 0; k < nBins; ++k) {
            const double re = buf[k].real(), im = buf[k].imag();
            double p = (re * re + im * im) * scale / fs;
            if (k >= 1 && k < nBins - 1)
                p *= 2.;
            psd[k] += p;
        }
    }
    if (nWindows)
        for (double& p : psd)
            p /= static_cast<double>(nWindows);

    std::vector<double> freqs(nBins);
    for (size_t k = 0; k < nBins; ++k)
        freqs[k] = static_cast<double>(k) * fs / nfft;
    return {freqs, psd};
}

// ---------------------------------------------------------------------------
// ShaperCalibrate
// ---------------------------------------------------------------------------

ShaperCalibrate::ShaperCalibrate(Printer* printer) : printer_(printer) {}

std::shared_ptr<CalibrationData>
ShaperCalibrate::calcFreqResponse(const std::string& name,
                                  const std::vector<AccelSample>& samples)
{
    if (samples.empty())
        return nullptr;
    const size_t N = samples.size();
    const double T = samples.back().time - samples.front().time;
    if (T <= 0.)
        return nullptr;
    const double samplingFreq = static_cast<double>(N) / T;
    // Upstream: M = 1 << int(SAMPLING_FREQ * WINDOW_T_SEC - 1).bit_length()
    const double v = samplingFreq * kShaperCalWindowTSec - 1.;
    int n = static_cast<int>(v);
    int bits = 0;
    while (n > 0) {
        ++bits;
        n >>= 1;
    }
    const size_t M = size_t{1} << bits;
    if (N <= M)
        return nullptr;

    std::vector<double> xs(N), ys(N), zs(N);
    for (size_t i = 0; i < N; ++i) {
        xs[i] = samples[i].x;
        ys[i] = samples[i].y;
        zs[i] = samples[i].z;
    }
    auto [fx, px] = psd(xs, samplingFreq, M);
    auto fyRes = psd(ys, samplingFreq, M);
    auto fzRes = psd(zs, samplingFreq, M);
    const auto& py = fyRes.second;
    const auto& pz = fzRes.second;
    std::vector<double> psum(px.size());
    for (size_t i = 0; i < px.size(); ++i)
        psum[i] = px[i] + py[i] + pz[i];
    return std::make_shared<CalibrationData>(name, std::move(fx),
                                            std::move(psum), std::move(px),
                                            std::move(py), std::move(pz));
}

std::shared_ptr<CalibrationData>
ShaperCalibrate::processAccelerometerData(
    const std::string& name, const std::vector<AccelSample>& samples)
{
    auto data = calcFreqResponse(name, samples);
    if (!data)
        throw CommandError("Internal error processing accelerometer data " +
                           name);
    return data;
}

// -- _estimate_shaper ------------------------------------------------------

std::vector<double> ShaperCalibrate::estimateShaper(
    const ShaperDef& shaper, double testDampingRatio,
    const std::vector<double>& testFreqs)
{
    const auto& A = shaper.A;
    const auto& T = shaper.T;
    const double sumA = std::accumulate(A.begin(), A.end(), 0.);
    const double invD = 1. / sumA;
    const double tLast = T.back();
    const size_t n = A.size();

    std::vector<double> out(testFreqs.size());
    for (size_t fi = 0; fi < testFreqs.size(); ++fi) {
        const double omega = 2. * kPi * testFreqs[fi];
        const double damping = testDampingRatio * omega;
        const double omegaD =
            omega * std::sqrt(1. - testDampingRatio * testDampingRatio);
        double sSum = 0., cSum = 0.;
        for (size_t i = 0; i < n; ++i) {
            const double w =
                A[i] * std::exp(-damping * (tLast - T[i]));
            sSum += w * std::sin(omegaD * T[i]);
            cSum += w * std::cos(omegaD * T[i]);
        }
        out[fi] = std::sqrt(sSum * sSum + cSum * cSum) * invD;
    }
    return out;
}

// -- _estimate_remaining_vibrations -----------------------------------------

std::pair<double, std::vector<double>>
ShaperCalibrate::estimateRemainingVibrations(
    const ShaperDef& shaper, double testDampingRatio,
    const std::vector<double>& freqBins,
    const std::vector<double>& psd)
{
    auto vals = estimateShaper(shaper, testDampingRatio, freqBins);
    const double vibrThreshold =
        vecMax(psd) / kShaperVibrationReduction;
    double remaining = 0., all = 0.;
    for (size_t i = 0; i < psd.size(); ++i) {
        remaining += std::max(vals[i] * psd[i] - vibrThreshold, 0.);
        all += std::max(psd[i] - vibrThreshold, 0.);
    }
    const double ratio = all > 0. ? remaining / all : 0.;
    return {ratio, vals};
}

// -- _get_shaper_smoothing ---------------------------------------------------

double ShaperCalibrate::getShaperSmoothing(const ShaperDef& shaper,
                                           double accel,
                                           double scv) const
{
    const double halfAccel = accel * .5;
    const auto& A = shaper.A;
    const auto& T = shaper.T;
    const double invD = 1. / std::accumulate(A.begin(), A.end(), 0.);
    const size_t n = T.size();
    double ts = 0.;
    for (size_t i = 0; i < n; ++i)
        ts += A[i] * T[i];
    ts *= invD;
    double offset90 = 0., offset180 = 0.;
    for (size_t i = 0; i < n; ++i) {
        if (T[i] >= ts)
            offset90 += A[i] * (scv + halfAccel * (T[i] - ts)) *
                        (T[i] - ts);
        offset180 += A[i] * halfAccel * (T[i] - ts) * (T[i] - ts);
    }
    offset90 *= invD * std::sqrt(2.);
    offset180 *= invD;
    return std::max(offset90, offset180);
}

// -- fit_shaper --------------------------------------------------------------

std::vector<CalibrationResult>
ShaperCalibrate::fitShaper(
    const std::string& shaperName,
    const std::vector<std::shared_ptr<CalibrationData>>& calibrationData,
    const ShaperFitParams& params)
{
    // Build dataset view: [self]+children of each passed dataset.
    std::vector<const CalibrationData*> datasets;
    for (const auto& d : calibrationData)
        for (const CalibrationData* ds : d->getDatasets())
            datasets.push_back(ds);

    // Upstream `damping_ratio or DEFAULT_DAMPING_RATIO` — 0 is falsy.
    const double dampingRatio =
        (params.dampingRatio && *params.dampingRatio != 0.)
            ? *params.dampingRatio
            : kDefaultDampingRatio;
    // Upstream `x or DEFAULT` treats empty as unset.
    const std::vector<double> testDampingRatios =
        (params.testDampingRatios && !params.testDampingRatios->empty())
            ? *params.testDampingRatios
            : kShaperCalTestDampingRatios;

    // test_freqs
    std::vector<double> testFreqs;
    if (!params.explicitFreqs.empty()) {
        testFreqs = params.explicitFreqs;
    } else {
        const ShaperCfg* cfg = getShaperCfg(shaperName);
        double end = kShaperCalMaxShaperFreq, start = 0., step = .2;
        if (params.freqRange) {
            // Upstream `x or DEFAULT` — 0/None both fall back.
            if (params.freqRange->end && *params.freqRange->end != 0.)
                end = *params.freqRange->end;
            if (params.freqRange->start && *params.freqRange->start != 0.)
                start = *params.freqRange->start;
            if (params.freqRange->step && *params.freqRange->step != 0.)
                step = *params.freqRange->step;
        }
        const double cfgMin =
            cfg ? cfg->minFreq : kShaperCalMinFreq;
        const double freqStart =
            std::min(start != 0. ? start : cfgMin, end - 1e-7);
        testFreqs = arange(freqStart, end, step);
    }
    if (testFreqs.empty())
        return {};

    double maxFreq = params.maxFreq.value_or(kShaperCalMaxFreq);
    maxFreq = std::max(maxFreq, vecMax(testFreqs));

    double minFreq = maxFreq;
    for (const CalibrationData* d : datasets)
        if (!d->freqBins().empty())
            minFreq = std::min(minFreq, vecMin(d->freqBins()));

    std::optional<CalibrationResult> bestRes;
    std::vector<CalibrationResult> results;
    const std::vector<double> shaperFreqBins =
        arange(minFreq, maxFreq, 0.2);

    for (auto it = testFreqs.rbegin(); it != testFreqs.rend(); ++it) {
        const double testFreq = *it;
        double shaperVibrations = 0.;
        ShaperDef shaper = initShaper(shaperName, testFreq, dampingRatio);
        const double shaperSmoothing =
            getShaperSmoothing(shaper, 5000., params.scv);
        // Upstream `if max_smoothing and ...` — 0.0 is falsy.
        if (params.maxSmoothing && *params.maxSmoothing != 0. &&
            shaperSmoothing > *params.maxSmoothing && bestRes) {
            // Upstream: return [best_res] + results (skips 'optimal'
            // selection below).
            std::vector<CalibrationResult> early;
            early.push_back(*bestRes);
            early.insert(early.end(), results.begin(), results.end());
            return early;
        }
        const double maxAccel = findShaperMaxAccel(shaper, params.scv);

        // Per-dataset (freq_bins<=max_freq, psd_sum) shaper vals.
        struct DSVals {
            std::vector<double> freqBins;
            std::vector<double> vals;
        };
        std::vector<DSVals> allShaperVals;
        for (const CalibrationData* data : datasets) {
            std::vector<double> fb, psdV;
            for (size_t i = 0; i < data->freqBins().size(); ++i) {
                if (data->freqBins()[i] <= maxFreq) {
                    fb.push_back(data->freqBins()[i]);
                    psdV.push_back(data->psdSum()[i]);
                }
            }
            std::vector<double> shaperVals(fb.size(), 0.);
            for (double dr : testDampingRatios) {
                auto [vibrations, vals] = estimateRemainingVibrations(
                    shaper, dr, fb, psdV);
                vecMaxInto(shaperVals, vals);
                shaperVibrations =
                    std::max(shaperVibrations, vibrations);
            }
            allShaperVals.push_back({std::move(fb), std::move(shaperVals)});
        }
        const double shaperScore =
            shaperSmoothing *
            (std::pow(shaperVibrations, 1.5) + shaperVibrations * .2 +
             .01);
        std::vector<double> gridVals(shaperFreqBins.size(), 0.);
        for (const auto& sv : allShaperVals) {
            for (size_t i = 0; i < shaperFreqBins.size(); ++i)
                gridVals[i] = std::max(
                    gridVals[i],
                    interp(shaperFreqBins[i], sv.freqBins, sv.vals));
        }
        CalibrationResult res;
        res.name = shaperName;
        res.freq = testFreq;
        res.freqBins = shaperFreqBins;
        res.vals = gridVals;
        res.vibrs = shaperVibrations;
        res.smoothing = shaperSmoothing;
        res.score = shaperScore;
        res.maxAccel = maxAccel;
        results.push_back(res);
        if (!bestRes || bestRes->vibrs > res.vibrs)
            bestRes = res;
    }

    // 'Optimal' selection: prefer much-lower smoothing at similar vibrs.
    CalibrationResult selected = *bestRes;
    for (auto it = results.rbegin(); it != results.rend(); ++it) {
        const auto& res = *it;
        if (res.vibrs < bestRes->vibrs * 1.1 + .0005 &&
            (res.score < selected.score ||
             (params.maxVibrations && bestRes->vibrs > *params.maxVibrations)))
            selected = res;
    }
    std::vector<CalibrationResult> out;
    out.push_back(selected);
    out.insert(out.end(), results.begin(), results.end());
    return out;
}

double ShaperCalibrate::bisect(const std::function<bool(double)>& func)
{
    double left = 1., right = 1.;
    if (!func(1e-9))
        return 0.;
    while (!func(left)) {
        right = left;
        left *= .5;
    }
    if (right == left) {
        while (func(right))
            right *= 2.;
    }
    while (right - left > 1e-8) {
        const double middle = (left + right) * .5;
        if (func(middle))
            left = middle;
        else
            right = middle;
    }
    return left;
}

double ShaperCalibrate::findShaperMaxAccel(const ShaperDef& shaper,
                                           double scv) const
{
    constexpr double kTargetSmoothing = 0.12;
    return bisect([&](double testAccel) {
        return getShaperSmoothing(shaper, testAccel, scv) <=
               kTargetSmoothing;
    });
}

// -- find_best_shaper --------------------------------------------------------

std::pair<CalibrationResult, std::vector<CalibrationResult>>
ShaperCalibrate::findBestShaper(
    const std::vector<std::shared_ptr<CalibrationData>>& calibrationData,
    const std::vector<std::string>& shapers,
    const ShaperFitParams& params,
    const std::function<void(const std::string&)>& logger)
{
    std::optional<CalibrationResult> bestShaper;
    std::vector<CalibrationResult> allShapers;
    for (const std::string& shaperName : shapers) {
        const ShaperCfg* shaperCfg = getShaperCfg(shaperName);
        if (!shaperCfg) {
            if (logger)
                logger("Unknown shaper " + shaperName);
            continue;
        }
        try {
            initShaper(shaperName, shaperCfg->minFreq,
                       kDefaultDampingRatio);
        } catch (const std::exception& e) {
            if (logger)
                logger(std::string("Cannot initialize shaper ") +
                       shaperName + ": " + e.what());
            continue;
        }
        auto fitResults = fitShaper(shaperName, calibrationData, params);
        if (fitResults.empty())
            continue;
        CalibrationResult shaper = fitResults.front();
        std::vector<CalibrationResult> results(fitResults.begin() + 1,
                                               fitResults.end());
        if (!bestShaper ||
            shaper.score * 1.2 < bestShaper->score ||
            (shaper.score * 1.05 < bestShaper->score &&
             shaper.smoothing * 1.1 < bestShaper->smoothing) ||
            (params.maxVibrations &&
             bestShaper->vibrs > *params.maxVibrations &&
             shaper.vibrs < bestShaper->vibrs)) {
            bestShaper = shaper;
        }
        for (auto it = results.rbegin(); it != results.rend(); ++it) {
            const auto& s = *it;
            if (s.vibrs < bestShaper->vibrs &&
                s.smoothing < bestShaper->smoothing)
                bestShaper = shaper = s;
        }
        if (logger) {
            logger(std::format(
                "Fitted shaper '{}' frequency = {:.1f} Hz "
                "(vibrations = {:.1f}%, smoothing ~= {:.3f})",
                shaper.name, shaper.freq, shaper.vibrs * 100.,
                shaper.smoothing));
            logger(std::format(
                "To avoid too much smoothing with '{}', suggested "
                "max_accel <= {:.0f} mm/sec^2",
                shaper.name,
                std::round(shaper.maxAccel / 100.) * 100.));
        }
        allShapers.push_back(shaper);
    }
    if (!bestShaper)
        throw CommandError("No usable shaper found");
    if (bestShaper->name == "zv") {
        for (const auto& tuned : allShapers) {
            if (tuned.name != "zv" && tuned.vibrs * 1.1 < bestShaper->vibrs) {
                bestShaper = tuned;
                break;
            }
        }
    }
    return {*bestShaper, allShapers};
}

// -- save_params / apply_params ----------------------------------------------

void ShaperCalibrate::saveParams(PrinterConfig& configfile,
                                 const std::string& axis,
                                 const std::string& shaperName,
                                 double shaperFreq)
{
    if (axis == "xy") {
        saveParams(configfile, "x", shaperName, shaperFreq);
        saveParams(configfile, "y", shaperName, shaperFreq);
        return;
    }
    configfile.set("input_shaper", "shaper_type_" + axis, shaperName);
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%.1f", shaperFreq);
    configfile.set("input_shaper", "shaper_freq_" + axis, buf);
}

void ShaperCalibrate::applyParams(InputShaper& inputShaper,
                                  GcodeDispatch& gcode,
                                  const std::string& axis,
                                  const std::string& shaperName,
                                  double shaperFreq)
{
    if (axis == "xy") {
        applyParams(inputShaper, gcode, "x", shaperName, shaperFreq);
        applyParams(inputShaper, gcode, "y", shaperName, shaperFreq);
        return;
    }
    std::string upper = axis;
    std::transform(upper.begin(), upper.end(), upper.begin(),
                   [](unsigned char c) { return std::toupper(c); });
    ParamMap params;
    params.set("SHAPER_TYPE_" + upper, shaperName);
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%.1f", shaperFreq);
    params.set("SHAPER_FREQ_" + upper, buf);
    auto gcmd = gcode.createGcodeCommand("SET_INPUT_SHAPER",
                                         "SET_INPUT_SHAPER", params);
    inputShaper.cmdSetInputShaper(*gcmd);
}

// -- save_calibration_data ----------------------------------------------------

std::string ShaperCalibrate::escapeForCsv(const std::string& name)
{
    std::string out;
    out.reserve(name.size());
    bool hasComma = false;
    for (char c : name) {
        if (c == '"')
            out += "\"\"";
        else
            out += c;
        if (c == ',')
            hasComma = true;
    }
    if (hasComma)
        return "\"" + out + "\"";
    return out;
}

void ShaperCalibrate::saveCalibrationData(
    const std::string& output, const CalibrationData& calibrationData,
    const std::vector<CalibrationResult>* shapers,
    std::optional<double> maxFreq)
{
    const double maxF = maxFreq.value_or(kShaperCalMaxFreq);
    auto datasets = calibrationData.getDatasets();
    std::vector<double> freqBins;
    std::vector<std::vector<double>> psdToWrite;
    if (datasets.size() > 1) {
        if (shapers && !shapers->empty()) {
            freqBins = shapers->front().freqBins;
        } else {
            double minF = maxF;
            for (const CalibrationData* d : datasets)
                if (!d->freqBins().empty())
                    minF = std::min(minF, vecMin(d->freqBins()));
            freqBins = arange(minF, maxF, 0.2);
        }
        for (const CalibrationData* d : datasets)
            psdToWrite.push_back([&] {
                std::vector<double> out(freqBins.size());
                for (size_t i = 0; i < freqBins.size(); ++i)
                    out[i] = interp(freqBins[i], d->freqBins(),
                                    d->psdSum());
                return out;
            }());
    } else {
        freqBins = calibrationData.freqBins();
        psdToWrite = {calibrationData.psdX(), calibrationData.psdY(),
                      calibrationData.psdZ(), calibrationData.psdSum()};
    }
    std::ofstream csv(output);
    if (!csv)
        throw CommandError("Error writing to file '" + output + "'");
    csv << "freq,";
    if (datasets.size() > 1) {
        for (size_t i = 0; i < datasets.size(); ++i) {
            if (i)
                csv << ',';
            csv << escapeForCsv(datasets[i]->name());
        }
    } else {
        csv << "psd_x,psd_y,psd_z,psd_xyz";
    }
    if (shapers) {
        csv << ",shapers:";
        for (const auto& s : *shapers)
            csv << ',' << escapeForCsv(
                       std::format("{}({:.1f})", s.name, s.freq));
    }
    csv << "\n";
    for (size_t i = 0; i < freqBins.size(); ++i) {
        if (freqBins[i] >= maxF)
            break;
        char buf[256];
        std::snprintf(buf, sizeof(buf), "%.1f", freqBins[i]);
        csv << buf;
        for (const auto& psd : psdToWrite) {
            std::snprintf(buf, sizeof(buf), ",%.3e", psd[i]);
            csv << buf;
        }
        if (shapers) {
            csv << ',';
            for (const auto& s : *shapers) {
                // interp shaper vals onto this freq bin grid is implicit:
                // upstream writes shaper.vals[i] directly (same grid).
                std::snprintf(buf, sizeof(buf), ",%.3f",
                              i < s.vals.size() ? s.vals[i] : 0.);
                csv << buf;
            }
        }
        csv << "\n";
    }
}

} // namespace tether::klipper::host
