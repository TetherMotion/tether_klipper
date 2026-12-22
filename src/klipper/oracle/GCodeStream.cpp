// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file GCodeStream.cpp
 * @brief Modal G-code frontend for the planner oracle — original C++
 *        implemented from observed upstream behavior (licensing
 *        policy: see AGENTS.md).
 */

#include "tether/klipper/oracle/GCodeStream.hpp"

#include <cmath>
#include <sstream>
#include <stdexcept>

#include "tether/klipper/klippy/GCodeParser.hpp"

namespace tether::klipper::oracle {

namespace {

double parseDouble(const std::string& s, double fallback)
{
    try {
        return std::stod(s);
    } catch (...) {
        return fallback;
    }
}

} // namespace

GCodeStream::GCodeStream(const OracleConfig& cfg)
    : paAdvance_(cfg.pressureAdvance)
    , paSmoothTime_(cfg.pressureAdvanceSmoothTime)
    , oracle_(cfg)
{
}

void GCodeStream::noteIgnored(const std::string& code)
{
    ++ignoredCount_;
    ++ignoredCommands_[code];
}

void GCodeStream::feed(std::string_view text)
{
    std::istringstream in{std::string(text)};
    std::string line;
    while (std::getline(in, line))
        feedLine(line);
}

void GCodeStream::finish()
{
    oracle_.flush();
}

void GCodeStream::cmdLinearMove(const std::map<char, double>& params)
{
    // Mirror upstream cmd_G1: axis words update last_position in the
    // machine frame; E scaled by extrude_factor; E is relative unless
    // both absolute coordinates AND absolute extrude are active.
    for (char axis : {'X', 'Y', 'Z', 'E'}) {
        auto it = params.find(axis);
        if (it == params.end())
            continue;
        const int pos = axis == 'X' ? 0 : axis == 'Y' ? 1 : axis == 'Z' ? 2 : 3;
        double v = it->second;
        bool absolute = absoluteCoord_;
        if (axis == 'E') {
            v *= extrudeFactor_;
            if (!allowAbsoluteExtrude_)
                absolute = false;
        }
        if (!absolute)
            lastPosition_[pos] += v;
        else
            lastPosition_[pos] = v + basePosition_[pos];
    }
    auto fIt = params.find('F');
    if (fIt != params.end()) {
        if (fIt->second <= 0.)
            throw std::runtime_error("Invalid speed (F <= 0)");
        speed_ = fIt->second * speedFactor_;
    }
    oracle_.addMove(lastPosition_, speed_);
    ++moveCount_;
}

void GCodeStream::cmdArc(bool clockwise,
                         const std::map<char, double>& params,
                         const std::map<std::string, std::string>&)
{
    // Mirror upstream gcode_arcs planArc: segmentation at
    // mm_per_arc_segment, even E distribution, exact final endpoint.
    if (!absoluteCoord_)
        throw std::runtime_error("G2/G3 does not support relative move mode");
    if (params.count('R'))
        throw std::runtime_error("G2/G3 does not support R moves");

    // Logical gcode position (upstream works in that frame and routes
    // the generated segments back through cmd_G1).
    std::array<double, 4> gcodePos;
    for (int i = 0; i < 4; ++i)
        gcodePos[i] = lastPosition_[i] - basePosition_[i];
    gcodePos[3] /= extrudeFactor_;

    auto paramOr = [&](char axis, double fallback) {
        auto it = params.find(axis);
        return it == params.end() ? fallback : it->second;
    };
    std::array<double, 3> target = {paramOr('X', gcodePos[0]),
                                    paramOr('Y', gcodePos[1]),
                                    paramOr('Z', gcodePos[2])};

    const double i = paramOr('I', 0.), j = paramOr('J', 0.);
    const double k = paramOr('K', 0.);
    // Plane axis mapping: (alpha, beta, helical) in XYZ indices.
    int alpha = 0, beta = 1, helical = 2;
    double off0 = i, off1 = j;
    if (arcPlane_ == 1) { // XZ plane
        alpha = 0; beta = 2; helical = 1;
        off1 = k;
    } else if (arcPlane_ == 2) { // YZ plane
        alpha = 1; beta = 2; helical = 0;
        off0 = j; off1 = k;
    }
    if (off0 == 0. && off1 == 0.)
        throw std::runtime_error("G2/G3 requires IJ, IK or JK parameters");

    const double rP = -off0, rQ = -off1;
    const double centerP = gcodePos[alpha] - rP;
    const double centerQ = gcodePos[beta] - rQ;
    const double rtAlpha = target[alpha] - centerP;
    const double rtBeta = target[beta] - centerQ;
    double angularTravel = std::atan2(rP * rtBeta - rQ * rtAlpha,
                                      rP * rtAlpha + rQ * rtBeta);
    if (angularTravel < 0.)
        angularTravel += 2. * M_PI;
    if (clockwise)
        angularTravel -= 2. * M_PI;
    if (angularTravel == 0. &&
        gcodePos[alpha] == target[alpha] &&
        gcodePos[beta] == target[beta])
        angularTravel = 2. * M_PI; // full circle

    const double linearTravel = target[helical] - gcodePos[helical];
    const double radius = std::hypot(rP, rQ);
    const double flatMm = radius * angularTravel;
    const double mmOfTravel =
        linearTravel != 0. ? std::hypot(flatMm, linearTravel)
                           : std::fabs(flatMm);
    const int segments =
        std::max(1, static_cast<int>(std::floor(mmOfTravel / arcResolution_)));

    const double thetaPerSegment = angularTravel / segments;
    const double linearPerSegment = linearTravel / segments;

    double eBase = 0., ePerMove = 0.;
    const bool absExtrude = allowAbsoluteExtrude_ && absoluteCoord_;
    auto eIt = params.find('E');
    if (eIt != params.end()) {
        if (absExtrude)
            eBase = gcodePos[3];
        ePerMove = (eIt->second - eBase) / segments;
    }

    for (int seg = 1; seg <= segments; ++seg) {
        const double cTheta = seg * thetaPerSegment;
        const double cosT = std::cos(cTheta), sinT = std::sin(cTheta);
        const double rp = -off0 * cosT + off1 * sinT;
        const double rq = -off0 * sinT - off1 * cosT;
        std::array<double, 3> c;
        c[alpha] = centerP + rp;
        c[beta] = centerQ + rq;
        c[helical] = gcodePos[helical] + seg * linearPerSegment;
        std::map<char, double> segParams;
        if (seg == segments) {
            segParams['X'] = target[0];
            segParams['Y'] = target[1];
            segParams['Z'] = target[2];
        } else {
            segParams['X'] = c[0];
            segParams['Y'] = c[1];
            segParams['Z'] = c[2];
        }
        if (eIt != params.end() && ePerMove != 0.) {
            // Upstream emits cumulative absolute E positions when M82
            // is active, constant relative increments otherwise; both
            // routes flow back through the normal move handler.
            if (absExtrude) {
                eBase += ePerMove;
                segParams['E'] = eBase;
            } else {
                segParams['E'] = ePerMove;
            }
        }
        auto fIt = params.find('F');
        if (fIt != params.end())
            segParams['F'] = fIt->second;
        cmdLinearMove(segParams);
    }
}

void GCodeStream::feedLine(std::string_view line)
{
    auto parsed = klippy::parseGcodeLine(line);
    if (!parsed)
        return; // blank/comment-only
    const std::string& code = parsed->code;
    const auto& params = parsed->params;
    const auto& named = parsed->namedParams;

    auto namedFloat = [&](const std::string& key)
        -> std::optional<double> {
        std::string upper;
        for (char c : key)
            upper += static_cast<char>(std::toupper(c));
        auto it = named.find(upper);
        if (it == named.end())
            return std::nullopt;
        return parseDouble(it->second, 0.);
    };

    if (code == "G0" || code == "G1") {
        cmdLinearMove(params);
    } else if (code == "G2") {
        cmdArc(true, params, named);
    } else if (code == "G3") {
        cmdArc(false, params, named);
    } else if (code == "G17") {
        arcPlane_ = 0;
    } else if (code == "G18") {
        arcPlane_ = 1;
    } else if (code == "G19") {
        arcPlane_ = 2;
    } else if (code == "G90") {
        absoluteCoord_ = true;
    } else if (code == "G91") {
        absoluteCoord_ = false;
    } else if (code == "M82") {
        allowAbsoluteExtrude_ = true;
    } else if (code == "M83") {
        allowAbsoluteExtrude_ = false;
    } else if (code == "G92") {
        // Set position: rebase logical frame, no motion.
        bool any = false;
        for (char axis : {'X', 'Y', 'Z', 'E'}) {
            auto it = params.find(axis);
            if (it == params.end())
                continue;
            any = true;
            const int pos = axis == 'X' ? 0 : axis == 'Y' ? 1
                            : axis == 'Z' ? 2 : 3;
            double offset = it->second;
            if (pos == 3)
                offset *= extrudeFactor_;
            basePosition_[pos] = lastPosition_[pos] - offset;
        }
        if (!any)
            for (int i = 0; i < 4; ++i)
                basePosition_[i] = lastPosition_[i];
    } else if (code == "M220") {
        // Speed factor override percent; rescales current speed so the
        // effective speed is continuous across the change (upstream).
        const double s = params.count('S') ? params.at('S') : 100.;
        const double value = s / (60. * 100.);
        speed_ = (speed_ / speedFactor_) * value;
        speedFactor_ = value;
    } else if (code == "M221") {
        const double s = params.count('S') ? params.at('S') : 100.;
        const double newFactor = s / 100.;
        const double lastE = lastPosition_[3];
        const double eValue =
            (lastE - basePosition_[3]) / extrudeFactor_;
        basePosition_[3] = lastE - eValue * newFactor;
        extrudeFactor_ = newFactor;
    } else if (code == "G4") {
        const double p = params.count('P') ? params.at('P') : 0.;
        oracle_.dwell(p / 1000.);
    } else if (code == "M400") {
        oracle_.flush();
    } else if (code == "M204") {
        // S wins; otherwise min(P,T) with both required.
        double accel = 0.;
        bool valid = false;
        if (params.count('S') && params.at('S') > 0.) {
            accel = params.at('S');
            valid = true;
        } else {
            const bool hasP = params.count('P') && params.at('P') > 0.;
            const bool hasT = params.count('T') && params.at('T') > 0.;
            if (hasP && hasT) {
                accel = std::min(params.at('P'), params.at('T'));
                valid = true;
            }
        }
        if (valid)
            oracle_.setVelocityLimits(std::nullopt, accel, std::nullopt,
                                      std::nullopt);
        else
            noteIgnored(code); // invalid form — upstream only complains
    } else if (code == "SET_VELOCITY_LIMIT") {
        oracle_.setVelocityLimits(namedFloat("VELOCITY"),
                                  namedFloat("ACCEL"),
                                  namedFloat("SQUARE_CORNER_VELOCITY"),
                                  namedFloat("MINIMUM_CRUISE_RATIO"));
    } else if (code == "SET_PRESSURE_ADVANCE") {
        // Upstream defaults are the current values, not constants.
        paAdvance_ = namedFloat("ADVANCE").value_or(paAdvance_);
        paSmoothTime_ = namedFloat("SMOOTH_TIME").value_or(paSmoothTime_);
        oracle_.setPressureAdvance(paAdvance_, paSmoothTime_);
    } else {
        noteIgnored(code);
    }
}

} // namespace tether::klipper::oracle
