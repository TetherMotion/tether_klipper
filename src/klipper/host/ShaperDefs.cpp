// SPDX-License-Identifier: Apache-2.0 OR MIT
/**
 * @file ShaperDefs.cpp
 * @brief Port of klippy/extras/shaper_defs.py + the mathutil helpers it
 *        uses (mat_transp, mat_mat_mul, mat_mul_transp, gaussian_solve,
 *        pseudo_inverse) at the pinned Klipper commit.
 */

#include "tether/klipper/host/ShaperDefs.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <format>
#include <initializer_list>
#include <map>
#include <optional>
#include <regex>
#include <stdexcept>

namespace tether::klipper::host {
namespace {

using Matrix = std::vector<std::vector<double>>;

// -- mathutil.py ports ---------------------------------------------------------

/// mat_transp
Matrix matTransp(const Matrix& a)
{
    if (a.empty())
        return {};
    const size_t rows = a[0].size(), cols = a.size();
    Matrix out(rows, std::vector<double>(cols));
    for (size_t i = 0; i < rows; ++i)
        for (size_t j = 0; j < cols; ++j)
            out[i][j] = a[j][i];
    return out;
}

/// mat_mat_mul (upstream returns None on dimension mismatch).
std::optional<Matrix> matMatMul(const Matrix& a, const Matrix& b)
{
    if (a.empty() || b.empty() || a[0].size() != b.size())
        return std::nullopt;
    const Matrix bt = matTransp(b);
    Matrix out(a.size(), std::vector<double>(bt.size(), 0.));
    for (size_t i = 0; i < a.size(); ++i)
        for (size_t j = 0; j < bt.size(); ++j) {
            double s = 0.;
            for (size_t k = 0; k < a[i].size(); ++k)
                s += a[i][k] * bt[j][k];
            out[i][j] = s;
        }
    return out;
}

/// mat_mul_transp — optimized a * a^T (result symmetric).
Matrix matMulTransp(const Matrix& a)
{
    const size_t n = a.size();
    if (n == 0)
        return {};
    Matrix res(n);
    for (size_t i = 0; i < n; ++i) {
        res[i].resize(i + 1, 0.);
        for (size_t j = 0; j <= i; ++j) {
            double s = 0.;
            for (size_t k = 0; k < a[i].size(); ++k)
                s += a[i][k] * a[j][k];
            res[i][j] = s;
        }
    }
    // Fill upper right
    for (size_t i = 0; i < n; ++i)
        for (size_t j = i + 1; j < n; ++j)
            res[i].push_back(res[j][i]);
    return res;
}

/// gaussian_solve (upstream returns None on failure).
std::optional<Matrix> gaussianSolve(Matrix a, Matrix res,
                                    bool allowUnderdetermined = false)
{
    const size_t rowsM = a.size();
    if (rowsM == 0)
        return res;
    for (size_t ii = rowsM; ii-- > 0;) {
        // Find a pivot and swap the corresponding rows
        size_t j = 0;
        double best = -1.;
        for (size_t k = 0; k <= ii; ++k) {
            const double v = std::fabs(a[k][ii]);
            if (v > best) {
                best = v;
                j = k;
            }
        }
        if (ii != j) {
            std::swap(a[ii], a[j]);
            std::swap(res[ii], res[j]);
        }
        // Scale the i-th row (and drop last column)
        std::vector<double>& m_i = a[ii];
        double recipr;
        if (std::fabs(m_i[ii]) < 1e-10) {
            if (!allowUnderdetermined)
                return std::nullopt;
            recipr = 0.;
        } else {
            recipr = 1. / m_i[ii];
        }
        const size_t keep = ii; // m_i[:i] in python
        for (size_t k = 0; k < keep; ++k)
            m_i[k] *= recipr;
        for (size_t k = 0; k < res[ii].size(); ++k)
            res[ii][k] *= recipr;
        // Zero-out the last column in rows prior to i
        for (size_t jj = 0; jj < ii; ++jj) {
            const double c = a[jj][ii];
            for (size_t k = 0; k < keep; ++k)
                a[jj][k] -= c * m_i[k];
            for (size_t k = 0; k < res[jj].size(); ++k)
                res[jj][k] -= c * res[ii][k];
        }
    }
    // Solve the system with the lower-triangular matrix
    Matrix rest = matTransp(res);
    if (rest.empty())
        return res;
    const size_t ncols = rest[0].size();
    for (auto& rest_k : rest)
        for (size_t i = 1; i < rowsM && i < ncols; ++i) {
            double s = 0.;
            for (size_t k = 0; k < i; ++k)
                s += a[i][k] * rest_k[k];
            rest_k[i] -= s;
        }
    return matTransp(rest);
}

/// pseudo_inverse
std::optional<Matrix> pseudoInverse(const Matrix& m)
{
    const Matrix mt = matTransp(m);
    const Matrix mtm = matMulTransp(mt);
    return gaussianSolve(mtm, mt);
}

// -- shaper_defs.py ports ------------------------------------------------------

ShaperDef getZvShaper(double shaperFreq, double dampingRatio)
{
    const double df = std::sqrt(1. - dampingRatio * dampingRatio);
    const double K = std::exp(-dampingRatio * M_PI / df);
    const double t_d = 1. / (shaperFreq * df);
    return {{1., K}, {0., .5 * t_d}};
}

ShaperDef getZvdShaper(double shaperFreq, double dampingRatio)
{
    const double df = std::sqrt(1. - dampingRatio * dampingRatio);
    const double K = std::exp(-dampingRatio * M_PI / df);
    const double t_d = 1. / (shaperFreq * df);
    return {{1., 2. * K, K * K}, {0., .5 * t_d, t_d}};
}

/// get_mzv_coeffs(n, t)
std::pair<std::vector<double>, std::vector<double>>
getMzvCoeffs(int n, double t)
{
    if (n < 3)
        throw ShaperError(std::format("Too small n={}, must be at least 3", n));
    if (n <= 2 * t + 1 + 1e-7)
        throw ShaperError(std::format(
            "Too large t={:.6f} for n={}, must be less than {:.6f}",
            t, n, 0.5 * (n - 1)));
    // Projected shaper duration with n -> \infinity for computing
    // shaper zeros
    const double tau = t * (n - 2.) / (n - 2. * t - 1.);
    std::vector<double> T(n);
    for (int i = 0; i < n; ++i)
        T[i] = i * t / (n - 1.);
    // Build a system of equations for A. The first equation is sum(A) = 1
    Matrix M;
    std::vector<double> F;
    M.push_back(std::vector<double>(n, 1.));
    F.push_back(1.);
    // Ensure correct placement of shaper zeros. Note that the system is
    // not over-constrained, as the extra equations are linearly-dependent.
    for (int i = 0; i < n - 1; ++i) {
        std::vector<double> W(n);
        for (int j = 0; j < n; ++j)
            W[j] = 2. * M_PI * (1. + i / tau) * T[j];
        std::vector<double> crow(n), srow(n);
        for (int j = 0; j < n; ++j) {
            crow[j] = std::cos(W[j]);
            srow[j] = std::sin(W[j]);
        }
        M.push_back(crow);
        M.push_back(srow);
        F.push_back(0.);
        F.push_back(0.);
    }
    auto M_inv = pseudoInverse(M);
    if (!M_inv)
        throw ShaperError(std::format("Ill-formed shaper with n={}, t={:.6f}", n, t));
    auto prod = matMatMul(Matrix{F}, matTransp(*M_inv));
    if (!prod || prod->empty() || (*prod)[0].size() != static_cast<size_t>(n))
        throw ShaperError(std::format("Ill-formed shaper with n={}, t={:.6f}", n, t));
    std::vector<double> A = (*prod)[0];
    for (double a : A)
        if (a < -0.00001)
            throw ShaperError(std::format(
                "Negative-valued shaper with n={}, t={:.6f}", n, t));
    return {A, T};
}

/// get_mzv_shaper(shaper_freq, damping_ratio, n=3, t=0.0, tau=0.0)
ShaperDef getMzvShaper(double shaperFreq, double dampingRatio, int n = 3,
                       double t = 0.0, double tau = 0.0)
{
    if (!tau && !t)
        t = 0.75;
    else if (tau)
        // Infer total shaper duration from a projected shaper duration
        // with n -> \infinity
        t = tau * (n - 1.) / (n + 2. * tau - 2.);
    auto [A, T] = getMzvCoeffs(n, t);
    // Apply damping
    const double df = std::sqrt(1. - dampingRatio * dampingRatio);
    const double K = std::exp(-2. * t * dampingRatio * M_PI /
                              ((n - 1.) * df));
    const double t_d = 1. / (shaperFreq * df);
    double Kp = K;
    for (int i = 1; i < n; ++i) {
        T[i] *= t_d;
        A[i] *= Kp;
        Kp *= K;
    }
    return {A, T};
}

/// get_ei_shaper(shaper_freq, damping_ratio, v_tol=1/SHAPER_VIBRATION_REDUCTION)
ShaperDef getEiShaper(double shaperFreq, double dampingRatio,
                      double vTol = 1. / kShaperVibrationReduction)
{
    const double df = std::sqrt(1. - dampingRatio * dampingRatio);
    const double t_d = 1. / (shaperFreq * df);
    const double dr = dampingRatio;

    const double a1 = (0.24968 + 0.24961 * vTol) +
                      ((0.80008 + 1.23328 * vTol) +
                       (0.49599 + 3.17316 * vTol) * dr) *
                          dr;
    const double a3 = (0.25149 + 0.21474 * vTol) +
                      ((-0.83249 + 1.41498 * vTol) +
                       (0.85181 - 4.90094 * vTol) * dr) *
                          dr;
    const double a2 = 1. - a1 - a3;

    const double t2 =
        0.4999 +
        (((0.46159 + 8.57843 * vTol) * vTol) +
         (((4.26169 - 108.644 * vTol) * vTol) +
          ((1.75601 + 336.989 * vTol) * vTol) * dr) *
             dr) *
            dr;

    return {{a1, a2, a3}, {0., t2 * t_d, t_d}};
}

/// _get_shaper_from_expansion_coeffs(shaper_freq, damping_ratio, t, a)
ShaperDef getShaperFromExpansionCoeffs(double shaperFreq,
                                       double dampingRatio,
                                       const std::vector<std::vector<double>>& t,
                                       const std::vector<std::vector<double>>& a)
{
    const double tau = 1. / shaperFreq;
    std::vector<double> T, A;
    const size_t n = a.size();
    const size_t k = a[0].size();
    for (size_t i = 0; i < n; ++i) {
        double u = t[i][k - 1];
        double v = a[i][k - 1];
        for (size_t j = 0; j < k - 1; ++j) {
            u = u * dampingRatio + t[i][k - j - 2];
            v = v * dampingRatio + a[i][k - j - 2];
        }
        T.push_back(u * tau);
        A.push_back(v);
    }
    return {A, T};
}

/// get_2hump_ei_shaper
ShaperDef get2HumpEiShaper(double shaperFreq, double dampingRatio)
{
    static const std::vector<std::vector<double>> t = {
        {0., 0., 0., 0.},
        {0.49890, 0.16270, -0.54262, 6.16180},
        {0.99748, 0.18382, -1.58270, 8.17120},
        {1.49920, -0.09297, -0.28338, 1.85710}};
    static const std::vector<std::vector<double>> a = {
        {0.16054, 0.76699, 2.26560, -1.22750},
        {0.33911, 0.45081, -2.58080, 1.73650},
        {0.34089, -0.61533, -0.68765, 0.42261},
        {0.15997, -0.60246, 1.00280, -0.93145}};
    return getShaperFromExpansionCoeffs(shaperFreq, dampingRatio, t, a);
}

/// get_3hump_ei_shaper
ShaperDef get3HumpEiShaper(double shaperFreq, double dampingRatio)
{
    static const std::vector<std::vector<double>> t = {
        {0., 0., 0., 0.},
        {0.49974, 0.23834, 0.44559, 12.4720},
        {0.99849, 0.29808, -2.36460, 23.3990},
        {1.49870, 0.10306, -2.01390, 17.0320},
        {1.99960, -0.28231, 0.61536, 5.40450}};
    static const std::vector<std::vector<double>> a = {
        {0.11275, 0.76632, 3.29160, -1.44380},
        {0.23698, 0.61164, -2.57850, 4.85220},
        {0.30008, -0.19062, -2.14560, 0.13744},
        {0.23775, -0.73297, 0.46885, -2.08650},
        {0.11244, -0.45439, 0.96382, -1.46000}};
    return getShaperFromExpansionCoeffs(shaperFreq, dampingRatio, t, a);
}

// INPUT_SHAPERS — min_freq chosen for projected max_accel ~= 1500
const ShaperCfg kInputShapers[] = {
    {"zv", 21., 0.99},
    {"mzv", 23., 0.99},
    {"zvd", 29., 0.99},
    {"ei", 29., 0.4},
    {"2hump_ei", 39., 0.3},
    {"3hump_ei", 48., 0.2},
};

// -- name(args) parsing (upstream re patterns) ---------------------------------

/// re.match(r"(\w+)\s*\((.*)\)$", name)
struct ParsedShaperName {
    std::string name;
    std::string args; // contents inside parens, "" when absent
    bool hasArgs = false;
};

ParsedShaperName parseShaperName(const std::string& shaperName)
{
    ParsedShaperName out{shaperName, "", false};
    const size_t lp = shaperName.find('(');
    if (lp == std::string::npos || shaperName.empty() ||
        shaperName.back() != ')')
        return out;
    out.name = shaperName.substr(0, lp);
    // Trim trailing whitespace before '('
    while (!out.name.empty() &&
           std::isspace(static_cast<unsigned char>(out.name.back())))
        out.name.pop_back();
    out.args = shaperName.substr(lp + 1, shaperName.size() - lp - 2);
    out.hasArgs = true;
    // \w+ check on the base name
    if (out.name.empty() ||
        !std::all_of(out.name.begin(), out.name.end(), [](char c) {
            return std::isalnum(static_cast<unsigned char>(c)) || c == '_';
        }))
        return ParsedShaperName{shaperName, "", false};
    return out;
}

/// re.findall(r"(?:(\w+)\s*=\s*)?\s*([\d.]+)", args) — non-overlapping
/// matches scanned forward; unmatched text between tokens is skipped,
/// matching Python findall semantics.
struct ShaperArgs {
    std::vector<double> positional;
    std::map<std::string, double> named;
};

double parseShaperNumber(const std::string& s)
{
    // Upstream parse_val: float when '.' present else int — both land in
    // Python numbers; C++ uses double throughout.
    size_t used = 0;
    const double v = std::stod(s, &used);
    if (used != s.size())
        throw ShaperError(std::format("Unable to parse shaper parameter '{}'", s));
    return v;
}

ShaperArgs parseShaperArgs(const std::string& args)
{
    static const std::regex kArgRe(R"((?:(\w+)\s*=\s*)?\s*([\d.]+))");
    ShaperArgs out;
    for (std::sregex_iterator it(args.begin(), args.end(), kArgRe), end;
         it != end; ++it) {
        const std::string key = (*it)[1].matched ? (*it)[1].str() : "";
        const double v = parseShaperNumber((*it)[2].str());
        if (key.empty())
            out.positional.push_back(v);
        else
            out.named[key] = v;
    }
    if (!out.positional.empty() && !out.named.empty())
        throw ShaperError(
            "Mixing named and non-named shaper parameters is not supported");
    return out;
}

/// Fetch a numeric shaper parameter by position-then-name with default.
double shaperParam(const ShaperArgs& args, size_t posIndex,
                   const std::string& name, double def)
{
    if (!args.positional.empty()) {
        if (posIndex < args.positional.size())
            return args.positional[posIndex];
        // Upstream: missing positional falls back to the Python default.
        return def;
    }
    auto it = args.named.find(name);
    return it == args.named.end() ? def : it->second;
}

void rejectShaperArgs(const ShaperArgs& args, const std::string& shaperName)
{
    if (!args.positional.empty() || !args.named.empty())
        throw ShaperError(std::format("Shaper '{}' does not take parameters",
                          shaperName));
}

/// Upstream forwards *args/**kwargs to the init function, so unknown
/// named parameters raise TypeError — reject them as ShaperError here.
void checkNamedArgs(const ShaperArgs& args, const std::string& shaperName,
                    std::initializer_list<const char*> allowed)
{
    for (const auto& [key, v] : args.named) {
        (void)v;
        bool ok = false;
        for (const char* a : allowed)
            if (key == a) {
                ok = true;
                break;
            }
        if (!ok)
            throw ShaperError(std::format(
                "Shaper '{}' got an unexpected named parameter '{}'",
                shaperName, key));
    }
}

} // namespace

const ShaperCfg* getShaperCfg(const std::string& shaperName)
{
    const std::string base = parseShaperName(shaperName).name;
    for (const auto& s : kInputShapers)
        if (base == s.name)
            return &s;
    return nullptr;
}

ShaperDef initShaper(const std::string& shaperName, double shaperFreq,
                     double dampingRatio)
{
    const ParsedShaperName parsed = parseShaperName(shaperName);
    const ShaperCfg* cfg = nullptr;
    for (const auto& s : kInputShapers)
        if (parsed.name == s.name)
            cfg = &s;
    if (!cfg)
        return {}; // upstream returns None; callers treat as unsupported
    const ShaperArgs args =
        parsed.hasArgs ? parseShaperArgs(parsed.args) : ShaperArgs{};
    const std::string& nm = cfg->name;
    if (nm == "zv") {
        rejectShaperArgs(args, nm);
        return getZvShaper(shaperFreq, dampingRatio);
    }
    if (nm == "zvd") {
        rejectShaperArgs(args, nm);
        return getZvdShaper(shaperFreq, dampingRatio);
    }
    if (nm == "mzv") {
        checkNamedArgs(args, nm, {"n", "t", "tau"});
        const int n = static_cast<int>(
            std::llround(shaperParam(args, 0, "n", 3.)));
        const double t = shaperParam(args, 1, "t", 0.);
        const double tau = shaperParam(args, 2, "tau", 0.);
        return getMzvShaper(shaperFreq, dampingRatio, n, t, tau);
    }
    if (nm == "ei") {
        checkNamedArgs(args, nm, {"v_tol"});
        const double vTol = shaperParam(args, 0, "v_tol",
                                        1. / kShaperVibrationReduction);
        return getEiShaper(shaperFreq, dampingRatio, vTol);
    }
    if (nm == "2hump_ei") {
        rejectShaperArgs(args, nm);
        return get2HumpEiShaper(shaperFreq, dampingRatio);
    }
    if (nm == "3hump_ei") {
        rejectShaperArgs(args, nm);
        return get3HumpEiShaper(shaperFreq, dampingRatio);
    }
    return {};
}

} // namespace tether::klipper::host
