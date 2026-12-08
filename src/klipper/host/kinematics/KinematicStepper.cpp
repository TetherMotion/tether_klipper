/**
 * @file KinematicStepper.cpp
 * @brief KLIPPY-060 — klippy/kinematics/kinematic_stepper.py port.
 */

#include "tether/klipper/host/kinematics/KinematicStepper.hpp"

#include <cctype>

#include "tether/klipper/host/ConfigWrapper.hpp"
#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/kinematics/KinCartesianSteppers.hpp"

namespace tether::klipper::host {
namespace {

/// Upstream term_lst[0].startswith('-'/'+' handling in
/// parse_carriages_string — strip one leading sign char.
std::string_view stripSign(std::string_view s)
{
    if (!s.empty() && (s.front() == '-' || s.front() == '+'))
        s.remove_prefix(1);
    return s;
}

/// Python float() semantics for the coefficient term: surrounding
/// whitespace tolerated, full-string parse required.
double parseCoeff(const std::string& s, const KinReportError& reportError)
{
    try {
        size_t used = 0;
        // std::stod skips leading whitespace; check the remainder is
        // only trailing whitespace to match float().
        const double v = std::stod(s, &used);
        for (size_t i = used; i < s.size(); ++i)
            if (!std::isspace(static_cast<unsigned char>(s[i])))
                throw std::invalid_argument("trailing");
        return v;
    } catch (const std::exception&) {
        reportError("Invalid float '" + s + "'");
    }
    return 0.; // unreachable — reportError throws
}

} // namespace

std::pair<std::array<double, 3>, std::vector<GenericCarriage*>>
parseCarriagesString(const std::string& carriagesStr,
                     const std::map<std::string, GenericCarriage*>&
                         printerCarriages,
                     const KinReportError& reportError)
{
    // Upstream: pat = re.compile('[+-]'); terms are split at each sign
    // found searching from nxt+1 (a leading sign belongs to its term).
    std::array<double, 3> coeffs = {0., 0., 0.};
    std::vector<GenericCarriage*> refCarriages;
    size_t nxt = 0;
    const size_t len = carriagesStr.size();
    while (nxt < len) {
        // pat.search(carriages_str, nxt+1)
        size_t end = len;
        for (size_t i = nxt + 1; i < len; ++i) {
            if (carriagesStr[i] == '+' || carriagesStr[i] == '-') {
                end = i;
                break;
            }
        }
        // term = carriages_str[nxt:end].strip()
        size_t t0 = nxt, t1 = end;
        while (t0 < t1 &&
               std::isspace(static_cast<unsigned char>(carriagesStr[t0])))
            ++t0;
        while (t1 > t0 &&
               std::isspace(static_cast<unsigned char>(carriagesStr[t1 - 1])))
            --t1;
        const std::string term(carriagesStr.substr(t0, t1 - t0));
        // term_lst = term.split('*')
        std::vector<std::string> termLst;
        size_t start = 0;
        for (;;) {
            const size_t star = term.find('*', start);
            if (star == std::string::npos) {
                termLst.push_back(term.substr(start));
                break;
            }
            termLst.push_back(term.substr(start, star - start));
            start = star + 1;
        }
        if (termLst.size() != 1 && termLst.size() != 2)
            reportError("Invalid term '" + term + "' in '" +
                        carriagesStr + "'");
        double coeff;
        if (termLst.size() == 2) {
            coeff = parseCoeff(termLst[0], reportError);
        } else {
            const std::string_view t0v = termLst[0];
            coeff = (!t0v.empty() && t0v.front() == '-') ? -1. : 1.;
        }
        // c = term_lst[-1]; upstream strips a leading sign only in the
        // single-term case.
        std::string carriageName = termLst.back();
        if (termLst.size() == 1)
            carriageName = std::string(stripSign(carriageName));
        auto it = printerCarriages.find(carriageName);
        if (it == printerCarriages.end())
            reportError("Invalid '" + carriageName +
                        "' carriage referenced in '" + carriagesStr + "'");
        GenericCarriage* carriage = it->second;
        const int axis = carriage->getAxis();
        if (coeffs[axis] != 0.)
            reportError("Axis '" + std::string(1, static_cast<char>('x' + axis)) +
                        "' was referenced multiple times by carriages in '" +
                        carriagesStr + "'");
        coeffs[axis] = coeff;
        refCarriages.push_back(carriage);
        nxt = end;
    }
    return {coeffs, refCarriages};
}

// ---------------------------------------------------------------------------
// KinematicStepper (upstream kinematic_stepper.KinematicStepper)
// ---------------------------------------------------------------------------

KinematicStepper::KinematicStepper(
    ConfigWrapper& config,
    const std::map<std::string, GenericCarriage*>& printerCarriages)
{
    stepper_ = PrinterStepper(config);
    const auto [coeffs, carriages] = parseCarriagesString(
        config.get("carriages"), printerCarriages,
        [](const std::string& msg) { throw ConfigError(msg); });
    kinCoeffs_ = coeffs;
    carriages_ = carriages;
    if (!getActiveAxes().size())
        throw ConfigError("'" + stepper_->getName() +
                          "' must provide a valid 'carriages' configuration");
    // Upstream setup_itersolve('generic_cartesian_stepper_alloc', ...)
    stepperSk_ = kinematics::genericCartesianStepperAlloc(
        kinCoeffs_[0], kinCoeffs_[1], kinCoeffs_[2]);
    stepper_->setStepperKinematics(
        stepperSk_, kinematics::genericCartesianStepperFree);
    // Add stepper to the carriages it references
    for (auto* c : carriages_)
        c->addStepper(*this);
}

std::string KinematicStepper::getName(bool shortName) const
{
    std::string name =
        shortName ? stepper_->getNameShort() : stepper_->getName();
    if (shortName && name.rfind("stepper ", 0) == 0)
        name = name.substr(8);
    return name;
}

std::vector<int> KinematicStepper::getActiveAxes() const
{
    std::vector<int> out;
    for (int i = 0; i < 3; ++i)
        if (kinCoeffs_[i] != 0.)
            out.push_back(i);
    return out;
}

void KinematicStepper::updateKinCoeffs(
    const std::array<double, 3>& kinCoeffs)
{
    kinCoeffs_ = kinCoeffs;
    kinematics::genericCartesianStepperSetCoeffs(stepperSk_, kinCoeffs_[0],
                                                 kinCoeffs_[1],
                                                 kinCoeffs_[2]);
}

void KinematicStepper::updateCarriages(
    const std::string& carriagesStr,
    const std::map<std::string, GenericCarriage*>& printerCarriages,
    const KinReportError& reportError)
{
    const auto [coeffs, carriages] = parseCarriagesString(
        carriagesStr, printerCarriages, reportError);
    if (reportError &&
        coeffs[0] == 0. && coeffs[1] == 0. && coeffs[2] == 0.)
        reportError("A valid string that references at least one carriage"
                    " must be provided for '" +
                    getName() + "'");
    carriages_ = carriages;
    updateKinCoeffs(coeffs);
}

void KinematicStepper::setPosition(const Coord& coord)
{
    stepper_->setPosition(coord[0], coord[1], coord[2]);
}

} // namespace tether::klipper::host
