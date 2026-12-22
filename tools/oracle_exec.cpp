// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file oracle_exec.cpp
 * @brief CLI driver for the execution oracle: reads a G-code file and
 *        machine parameters, executes the oracle, and emits the
 *        resolved per-move trapezoid timeline as CSV on stdout.
 *
 * The CSV rows mirror what the upstream-tap differential harness
 * emits from real klippy batch runs, enabling numerical comparison:
 *
 *   xyz,<print_time>,<accel_t>,<cruise_t>,<decel_t>,<sx>,<sy>,<sz>,
 *       <xr>,<yr>,<zr>,<start_v>,<cruise_v>,<accel>
 *   ext,<print_time>,<accel_t>,<cruise_t>,<decel_t>,<e_pos>,<can_pa>,
 *       <start_v>,<cruise_v>,<accel>
 *
 * Usage: oracle_exec <gcode-file> [--max-velocity V] [--max-accel A]
 *        [--scv V] [--mcr R] [--extrude-only-velocity V]
 *        [--extrude-only-accel A] [--pa P] [--pa-smooth T]
 *        [--icv V] [--nozzle-diameter D] [--filament-diameter D]
 */

#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>

#include "tether/klipper/oracle/GCodeStream.hpp"

using tether::klipper::oracle::GCodeStream;
using tether::klipper::oracle::OracleConfig;

namespace {

void usage()
{
    std::cerr << "usage: oracle_exec <gcode-file> [options]\n"
              << "  --max-velocity V (300)   --max-accel A (3000)\n"
              << "  --scv V (5)              --mcr R (0.5)\n"
              << "  --extrude-only-velocity V (30)\n"
              << "  --extrude-only-accel A (600)\n"
              << "  --pa P (0)               --pa-smooth T (0.04)\n"
              << "  --icv V (1)              --nozzle-diameter D (0.4)\n"
              << "  --filament-diameter D (1.75)\n";
}

} // namespace

int main(int argc, char** argv)
{
    double physESamples = 0.0;
    if (argc < 2) {
        usage();
        return 2;
    }
    OracleConfig cfg;
    cfg.maxVelocity = 300.;
    cfg.maxAccel = 3000.;
    cfg.squareCornerVelocity = 5.;
    cfg.minCruiseRatio = 0.5;
    cfg.maxExtrudeOnlyVelocity = 30.;
    cfg.maxExtrudeOnlyAccel = 600.;
    cfg.instantCornerVelocity = 1.;

    std::string gcodeFile = argv[1];
    for (int i = 2; i + 1 < argc + 1 && i < argc; i += 2) {
        if (i + 1 >= argc) {
            usage();
            return 2;
        }
        const std::string key = argv[i];
        const double val = std::atof(argv[i + 1]);
        if (key == "--max-velocity") cfg.maxVelocity = val;
        else if (key == "--max-accel") cfg.maxAccel = val;
        else if (key == "--scv") cfg.squareCornerVelocity = val;
        else if (key == "--mcr") cfg.minCruiseRatio = val;
        else if (key == "--extrude-only-velocity") cfg.maxExtrudeOnlyVelocity = val;
        else if (key == "--extrude-only-accel") cfg.maxExtrudeOnlyAccel = val;
        else if (key == "--pa") cfg.pressureAdvance = val;
        else if (key == "--phys-e") physESamples = val;
        else if (key == "--pa-smooth") cfg.pressureAdvanceSmoothTime = val;
        else if (key == "--icv") cfg.instantCornerVelocity = val;
        else if (key == "--nozzle-diameter") cfg.nozzleDiameter = val;
        else if (key == "--filament-diameter") cfg.filamentDiameter = val;
        else if (key == "--max-z-velocity") cfg.maxZVelocity = val;
        else if (key == "--max-z-accel") cfg.maxZAccel = val;
        else if (key == "--max-extrude-xs") cfg.maxExtrudeCrossSection = val;
        else {
            std::cerr << "unknown option: " << key << "\n";
            usage();
            return 2;
        }
    }

    std::ifstream in(gcodeFile);
    if (!in) {
        std::cerr << "cannot open " << gcodeFile << "\n";
        return 2;
    }
    std::stringstream ss;
    ss << in.rdbuf();

    GCodeStream stream(cfg);
    try {
        stream.feed(ss.str());
        stream.finish();
    } catch (const std::exception& e) {
        std::cerr << "oracle error: " << e.what() << "\n";
        return 1;
    }

    if (physESamples > 0.0) {
        // Physical extruder timeline (PA applied through the validated
        // extruder stepper kinematics) — the channel where pressure
        // advance is actually observable; trapq rows are nominal on
        // both upstream and oracle.
        const double totalT = stream.oracle().totalTime();
        for (double t = 0.0; t <= totalT; t += physESamples) {
            std::printf("physe,%.9g,%.9g,%.9g\n", t,
                        stream.oracle().extruderPhysicalPosition(t),
                        stream.oracle().extruderPhysicalVelocity(t));
        }
        return 0;
    }

    std::printf("# moves=%zu ignored=%zu total_time=%.6f\n",
                stream.oracle().moves().size(), stream.ignoredCount(),
                stream.oracle().totalTime());
    for (const auto& m : stream.oracle().moves()) {
        if (m.isKinematicMove) {
            std::printf("xyz,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,"
                        "%.9g,%.9g,%.9g,%.9g,%.9g,%.9g\n",
                        m.printTime, m.accelT, m.cruiseT, m.decelT,
                        m.startPos[0], m.startPos[1], m.startPos[2],
                        m.axesR[0], m.axesR[1], m.axesR[2],
                        m.startV, m.cruiseV, m.accel);
        }
        if (m.hasEMotion) {
            std::printf("ext,%.9g,%.9g,%.9g,%.9g,%.9g,%d,"
                        "%.9g,%.9g,%.9g\n",
                        m.printTime, m.accelT, m.cruiseT, m.decelT,
                        m.startPos[3],
                        m.canPressureAdvance ? 1 : 0,
                        m.eStartV, m.eCruiseV, m.eAccel);
        }
    }
    return 0;
}
