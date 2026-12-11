/**
 * @file test_klipper_temperature_probe.cpp
 * @brief KLIPPY-040 — [temperature_probe] module: Polynomial2d fit and
 * drift-compensation polynomial helpers.
 */

#include <gtest/gtest.h>

#include <memory>
#include <utility>
#include <vector>

#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/ModuleRegistry.hpp"
#include "tether/klipper/host/TemperatureModules.hpp"
#include "tether/klipper/host/TemperatureProbe.hpp"

using namespace tether::klipper::host;

namespace {

TEST(Polynomial2d, FitRecoversQuadratic)
{
    // y(x) = 3x^2 + 2x + 1  ->  a=1, b=2, c=3
    std::vector<std::pair<double, double>> coords;
    for (double x = -4.; x <= 4.; x += 0.5) {
        const double y = 3. * x * x + 2. * x + 1.;
        coords.emplace_back(x, y);
    }
    const Polynomial2d poly = Polynomial2d::fit(coords);
    EXPECT_NEAR(poly.a, 1., 1e-9);
    EXPECT_NEAR(poly.b, 2., 1e-9);
    EXPECT_NEAR(poly.c, 3., 1e-9);
    EXPECT_NEAR(poly(2.5), 3. * 6.25 + 2. * 2.5 + 1., 1e-9);
}

TEST(Polynomial2d, FitLinearDataGivesZeroQuadratic)
{
    // y(x) = 5x - 2 -> c ~ 0
    std::vector<std::pair<double, double>> coords;
    for (double x = 0.; x <= 10.; x += 1.)
        coords.emplace_back(x, 5. * x - 2.);
    const Polynomial2d poly = Polynomial2d::fit(coords);
    EXPECT_NEAR(poly.a, -2., 1e-9);
    EXPECT_NEAR(poly.b, 5., 1e-9);
    EXPECT_NEAR(poly.c, 0., 1e-9);
}

TEST(Polynomial2d, FitTooFewPointsThrows)
{
    // 2 points cannot determine 3 coefficients (underdetermined).
    EXPECT_THROW(
        Polynomial2d::fit({{0., 1.}, {1., 2.}}), CommandError);
}

TEST(TemperatureProbeModule, RegisteredAsPrefixModule)
{
    ModuleRegistry registry;
    registerTemperatureModules(registry);
    const auto* entry = registry.find("temperature_probe");
    ASSERT_NE(entry, nullptr);
    EXPECT_EQ(entry->kind, ModuleKind::PrefixRequired);
}

} // namespace
