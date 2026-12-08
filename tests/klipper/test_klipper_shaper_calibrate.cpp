// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file test_klipper_shaper_calibrate.cpp
 * @brief Tests for KLIPPY-061 — shaper_calibrate.py / resonance_tester.py:
 *        CalibrationData normalization, Welch PSD via
 *        processAccelerometerData, findBestShaper fitting, CSV output,
 *        TestAxis matching, and the vibration/sweeping test generators.
 */

#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "tether/klipper/host/ConfigFile.hpp"
#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/GcodeCommand.hpp"
#include "tether/klipper/host/Printer.hpp"
#include "tether/klipper/host/Reactor.hpp"
#include "tether/klipper/host/ResonanceTester.hpp"
#include "tether/klipper/host/ShaperCalibrate.hpp"

using namespace tether::klipper::host;
namespace {

/// ConfigFile + tracking + wrapper kept alive together (ConfigWrapper
/// holds raw pointers into fc/tracking).
struct CfgFixture {
    ConfigFile fc;
    ConfigAccessTrackingPtr tracking =
        std::make_shared<ConfigAccessTracking>();
    ConfigWrapper cfg;
    CfgFixture(const std::string& data, const std::string& section,
               Printer* printer = nullptr)
        : fc(ConfigFileReader::buildFileconfig(data, "test.cfg")),
          cfg(printer, &fc, tracking, section)
    {
    }
};

GcodeCommand makeGcmd(std::initializer_list<std::pair<const char*, const char*>> params)
{
    ParamMap pm;
    for (const auto& [k, v] : params)
        pm.set(k, v);
    return GcodeCommand("TEST", "TEST", pm, false, nullptr);
}

std::vector<double> arange(double start, double end, double step)
{
    std::vector<double> out;
    for (double v = start; v < end; v += step)
        out.push_back(v);
    return out;
}

} // namespace

// -- TestAxis ---------------------------------------------------------------

TEST(ResonanceTesterTest, TestAxisUnitDirections)
{
    TestAxis x("x"), y("y"), z("z");
    EXPECT_EQ(x.getName(), "x");
    EXPECT_TRUE(x.matches("xy"));
    EXPECT_TRUE(x.matches("x"));
    EXPECT_FALSE(x.matches("yz"));
    EXPECT_TRUE(y.matches("xy"));
    EXPECT_FALSE(y.matches("xz"));
    EXPECT_TRUE(z.matches("z"));
    EXPECT_FALSE(z.matches("xy"));
    const auto p = x.getPoint(2.);
    EXPECT_DOUBLE_EQ(p[0], 2.);
    EXPECT_DOUBLE_EQ(p[1], 0.);
    EXPECT_DOUBLE_EQ(p[2], 0.);
}

TEST(ResonanceTesterTest, TestAxisVectorDirection)
{
    TestAxis diag(std::array<double, 3>{3., 4., 0.}); // -> (0.6,0.8,0)
    EXPECT_EQ(diag.getName(), "axis=0.600,0.800,0.000");
    EXPECT_TRUE(diag.matches("xy"));
    EXPECT_TRUE(diag.matches("yz")); // 'y' component
    EXPECT_FALSE(diag.matches("z")); // no z component
    const auto p = diag.getPoint(5.);
    EXPECT_NEAR(p[0], 3., 1e-9);
    EXPECT_NEAR(p[1], 4., 1e-9);
    EXPECT_NEAR(p[2], 0., 1e-9);
}

// -- Generators -------------------------------------------------------------

TEST(ResonanceTesterTest, VibrationPulseGenTest)
{
    CfgFixture fix("[resonance_tester]\n", "resonance_tester");
    VibrationPulseTestGenerator gen(fix.cfg);
    auto gcmd = makeGcmd({{"FREQ_START", "10"}, {"FREQ_END", "12"},
                          {"ACCEL_PER_HZ", "50"}, {"HZ_PER_SEC", "1"}});
    gen.prepareTest(gcmd, false);
    const auto seq = gen.genTest();
    ASSERT_FALSE(seq.empty());
    // First pair: t=.025 a=+500 f=10, t=.05 a=-500 f=10
    EXPECT_NEAR(seq[0].t, .025, 1e-9);
    EXPECT_NEAR(seq[0].accel, 500., 1e-9);
    EXPECT_DOUBLE_EQ(seq[0].freq, 10.);
    EXPECT_NEAR(seq[1].t, .05, 1e-9);
    EXPECT_NEAR(seq[1].accel, -500., 1e-9);
    // Times strictly increase; freqs stay in [10, 12].
    for (size_t i = 1; i < seq.size(); ++i) {
        EXPECT_GT(seq[i].t, seq[i - 1].t);
        EXPECT_GE(seq[i].freq, 10. - 1e-9);
        EXPECT_LE(seq[i].freq, 12. + 1e-9);
    }
    EXPECT_DOUBLE_EQ(gen.getMaxFreq(), 12.);
}

TEST(ResonanceTesterTest, SweepingGenTestNoPeriod)
{
    CfgFixture fix("[resonance_tester]\n", "resonance_tester");
    SweepingVibrationsTestGenerator gen(fix.cfg);
    auto gcmd = makeGcmd({{"FREQ_START", "10"}, {"FREQ_END", "10.05"},
                          {"ACCEL_PER_HZ", "50"}, {"HZ_PER_SEC", "1"},
                          {"SWEEPING_PERIOD", "0"}});
    gen.prepareTest(gcmd, false);
    const auto seq = gen.genTest();
    ASSERT_FALSE(seq.empty());
    // With period 0 the sweep accel is disabled -> identical to pulse seq.
    VibrationPulseTestGenerator vib(fix.cfg);
    vib.prepareTest(gcmd, false);
    const auto ref = vib.genTest();
    ASSERT_EQ(seq.size(), ref.size());
    for (size_t i = 0; i < seq.size(); ++i) {
        EXPECT_NEAR(seq[i].t, ref[i].t, 1e-9);
        EXPECT_NEAR(seq[i].accel, ref[i].accel, 1e-9);
    }
}

TEST(ResonanceTesterTest, SweepingGenTestWithPeriod)
{
    CfgFixture fix("[resonance_tester]\n", "resonance_tester");
    SweepingVibrationsTestGenerator gen(fix.cfg);
    auto gcmd = makeGcmd({{"FREQ_START", "10"}, {"FREQ_END", "11"},
                          {"ACCEL_PER_HZ", "50"}, {"HZ_PER_SEC", "1"},
                          {"SWEEPING_ACCEL", "100"},
                          {"SWEEPING_PERIOD", "1.2"}});
    gen.prepareTest(gcmd, false);
    const auto seq = gen.genTest();
    ASSERT_FALSE(seq.empty());
    // Some entries must carry the sweeping offset (+/-100).
    bool sawOffset = false;
    for (const auto& s : seq)
        if (std::fabs(std::fabs(s.accel) - 600.) < 1e-6 ||
            std::fabs(std::fabs(s.accel) - 400.) < 1e-6)
            sawOffset = true;
    EXPECT_TRUE(sawOffset);
}

// -- CalibrationData ---------------------------------------------------------

TEST(ShaperCalibrateTest, NormalizeToFrequencies)
{
    auto freqBins = arange(0., 20., 0.2);
    std::vector<double> psd(freqBins.size(), 1.0);
    CalibrationData data("test", freqBins, psd, psd, psd, psd);
    data.normalizeToFrequencies();
    // psd[i] = 1/(f+.1); at f=10.2 -> ~0.097.
    // NB: bin 50 is f=9.999999999999998 (<10Hz) so it picks up the
    // low-frequency gaussian suppression — use a bin clearly above it.
    const size_t i10 = 51; // f=10.2
    EXPECT_NEAR(data.psdSum()[i10], 1. / 10.3, 1e-9);
    // Low frequencies (<10Hz) get extra gaussian suppression.
    EXPECT_LT(data.psdSum()[0], 1. / 0.1 * 0.5);
    // Idempotent.
    const double before = data.psdSum()[i10];
    data.normalizeToFrequencies();
    EXPECT_DOUBLE_EQ(data.psdSum()[i10], before);
}

TEST(ShaperCalibrateTest, ProcessAccelerometerDataFindsPeak)
{
    ShaperCalibrate helper(nullptr);
    // 2000 samples at 1 kHz: 40 Hz sine on x, tiny on y/z.
    std::vector<AccelSample> samples;
    samples.reserve(2000);
    for (int i = 0; i < 2000; ++i) {
        const double t = i * 0.001;
        AccelSample s;
        s.time = t;
        s.x = 1000. * std::sin(2. * M_PI * 40. * t);
        s.y = 1.0;
        s.z = 0.5;
        samples.push_back(s);
    }
    auto data = helper.processAccelerometerData("sine", samples);
    ASSERT_NE(data, nullptr);
    ASSERT_FALSE(data->freqBins().empty());
    // Find the dominant PSD bin.
    size_t best = 0;
    for (size_t i = 1; i < data->psdX().size(); ++i)
        if (data->psdX()[i] > data->psdX()[best])
            best = i;
    const double peakFreq = data->freqBins()[best];
    EXPECT_NEAR(peakFreq, 40., 3.);
    // x PSD dominates y/z.
    EXPECT_GT(data->psdX()[best], data->psdY()[best] * 100.);
}

TEST(ShaperCalibrateTest, FindBestShaperSynthetic)
{
    ShaperCalibrate helper(nullptr);
    // Synthetic resonance: narrow peak at 45 Hz.
    auto freqBins = arange(0.2, 60., 0.2);
    std::vector<double> psd(freqBins.size());
    for (size_t i = 0; i < freqBins.size(); ++i) {
        const double d = freqBins[i] - 45.;
        psd[i] = 1e-4 + 10. * std::exp(-d * d / 0.5);
    }
    auto data = std::make_shared<CalibrationData>(
        "synth", freqBins, psd, psd, psd, psd);
    data->normalizeToFrequencies();
    ShaperFitParams params;
    params.explicitFreqs = {40., 45., 50., 55.};
    params.maxFreq = 60.;
    params.scv = 5.;
    auto [best, all] = helper.findBestShaper({data}, {"zv", "2hump_ei"},
                                            params);
    EXPECT_FALSE(all.empty());
    EXPECT_TRUE(best.name == "zv" || best.name == "2hump_ei");
    EXPECT_GE(best.freq, 40.);
    EXPECT_LE(best.freq, 60.);
    EXPECT_GE(best.vibrs, 0.);
    EXPECT_GT(best.score, 0.);
    EXPECT_GT(best.maxAccel, 0.);
}

TEST(ShaperCalibrateTest, SaveCalibrationDataCsv)
{
    ShaperCalibrate helper(nullptr);
    auto freqBins = arange(0.2, 10., 0.2);
    std::vector<double> psdX(freqBins.size(), 1e-3),
        psdY(freqBins.size(), 2e-3), psdZ(freqBins.size(), 3e-3),
        psdSum(freqBins.size(), 6e-3);
    CalibrationData data("axis=x", freqBins, psdSum, psdX, psdY, psdZ);
    std::vector<CalibrationResult> shapers;
    CalibrationResult r;
    r.name = "zv";
    r.freq = 45.3;
    r.freqBins = freqBins;
    r.vals.assign(freqBins.size(), 0.5);
    r.vibrs = 0.1;
    r.smoothing = 0.05;
    r.score = 0.01;
    r.maxAccel = 1000.;
    shapers.push_back(r);
    const std::string path = "/tmp/test_shaper_cal.csv";
    helper.saveCalibrationData(path, data, &shapers);
    std::ifstream in(path);
    ASSERT_TRUE(in.good());
    std::stringstream ss;
    ss << in.rdbuf();
    const std::string csv = ss.str();
    EXPECT_NE(csv.find("freq,psd_x,psd_y,psd_z,psd_xyz"),
              std::string::npos);
    EXPECT_NE(csv.find("shapers:"), std::string::npos);
    EXPECT_NE(csv.find("zv(45.3)"), std::string::npos);
    std::remove(path.c_str());
}

// -- ResonanceTester helpers ---------------------------------------------------

TEST(ResonanceTesterTest, IsValidNameSuffix)
{
    EXPECT_TRUE(ResonanceTester::isValidNameSuffix("20240101_120000"));
    EXPECT_TRUE(ResonanceTester::isValidNameSuffix("test-name_1"));
    EXPECT_FALSE(ResonanceTester::isValidNameSuffix(""));
    EXPECT_FALSE(ResonanceTester::isValidNameSuffix("bad name"));
    EXPECT_FALSE(ResonanceTester::isValidNameSuffix("bad/name"));
}

TEST(ResonanceTesterTest, GetFilename)
{
    Reactor reactor;
    StartArgs args;
    Printer printer(reactor, args);
    CfgFixture fix("[resonance_tester]\naccel_chip = fake\n"
                   "probe_points = 0, 0, 0\n",
                   "resonance_tester", &printer);
    ResonanceTester tester(fix.cfg);
    TestAxis x("x");
    EXPECT_EQ(tester.getFilename("resonances", "sfx", &x),
              "/tmp/resonances_x_sfx.csv");
    EXPECT_EQ(tester.getFilename(
                  "raw_data", "sfx", &x,
                  std::optional<std::array<double, 3>>(
                      std::array<double, 3>{1.5, 2.5, 3.5}),
                  "my chip"),
              "/tmp/raw_data_x_my_chip_1.500_2.500_3.500_sfx.csv");
    EXPECT_EQ(tester.getFilename("resonances", "sfx"),
              "/tmp/resonances_sfx.csv");
}
