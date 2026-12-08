/**
 * @file ServiceBackend.cpp
 * @brief Docker-backed implementation of ServiceBackend.
 */

#include "tether/klipper/klippy/ServiceBackend.hpp"

#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <optional>
#include <string>

namespace tether::klipper::klippy {
namespace {

/**@brief Run a shell command, returning the exit code; output captured. */
int runCommand(const std::string& cmd, std::string* output = nullptr) {
    FILE* fp = popen((cmd + " 2>&1").c_str(), "r");
    if (!fp) return -1;
    char buf[512];
    std::string out;
    while (fgets(buf, sizeof(buf), fp)) out += buf;
    int status = pclose(fp);
    if (output) *output = out;
    if (status < 0) return -1;
    if (WIFEXITED(status)) return WEXITSTATUS(status);
    return -1;
}

/**@brief POSIX single-quote a string for safe shell interpolation. */
std::string shellQuote(const std::string& s) {
    std::string out = "'";
    for (char c : s) {
        if (c == '\'') out += "'\\''";
        else out += c;
    }
    out += "'";
    return out;
}

/**@brief Docker container names: [a-zA-Z0-9][a-zA-Z0-9_.-]* */
bool validContainerName(const std::string& name) {
    if (name.empty()) return false;
    for (size_t i = 0; i < name.size(); ++i) {
        const unsigned char c = static_cast<unsigned char>(name[i]);
        const bool ok = std::isalnum(c) || c == '_' || c == '.' || c == '-';
        if (!ok || (i == 0 && !std::isalnum(c))) return false;
    }
    return true;
}

std::string trim(const std::string& s) {
    size_t b = s.find_first_not_of(" \t\r\n");
    if (b == std::string::npos) return {};
    size_t e = s.find_last_not_of(" \t\r\n");
    return s.substr(b, e - b + 1);
}

/**@brief Inspect a container's status; nullopt when it does not exist. */
std::optional<std::string> inspectState(const std::string& container) {
    std::string out;
    const int rc = runCommand(
        "docker container inspect -f '{{.State.Status}}' " +
            shellQuote(container),
        &out);
    if (rc != 0) return std::nullopt;
    std::string state = trim(out);
    if (state.empty()) return std::nullopt;
    return state;
}

/**@brief Map a docker state onto Moonraker active/sub states. */
void mapState(const std::string& state, ServiceActionResult& res) {
    if (state == "running") {
        res.activeState = "active";
        res.subState = "running";
    } else if (state == "restarting" || state == "created") {
        res.activeState = "activating";
        res.subState = state;
    } else {
        res.activeState = "inactive";
        res.subState = state.empty() ? "dead" : state;
    }
}

/**@brief `docker run -d` a fresh container for the spec. */
bool runContainer(const ServiceSpec& spec, const std::string& container,
                  const std::string& serviceName, std::string* err) {
    std::string image = spec.image;
    if (image.empty()) {
        if (const char* env = std::getenv("TETHER_SERVICE_IMAGE"))
            image = env;
    }
    if (image.empty()) {
        *err = "service '" + serviceName +
               "' has no docker image configured (set ServiceSpec::image "
               "or TETHER_SERVICE_IMAGE)";
        return false;
    }

    std::string cmd = "docker run -d --name " + shellQuote(container) +
                      " --label " + shellQuote("tether.service=" + serviceName) +
                      " " + shellQuote(image);
    for (const auto& a : spec.runArgs)
        cmd += " " + shellQuote(a);

    std::string out;
    const int rc = runCommand(cmd, &out);
    if (rc != 0) {
        *err = "docker run for service '" + serviceName + "' failed (rc=" +
               std::to_string(rc) + "): " + trim(out);
        return false;
    }
    return true;
}

} // namespace

ServiceActionResult DockerServiceBackend::apply(const ServiceSpec& spec,
                                                const std::string& serviceName,
                                                const std::string& action) {
    ServiceActionResult res;

    const std::string container =
        spec.container.empty() ? serviceName : spec.container;
    if (!validContainerName(container)) {
        res.error = "invalid docker container name '" + container + "'";
        return res;
    }

    const auto state = inspectState(container);

    if (action == "stop") {
        if (!state.has_value()) {
            // Already absent — idempotent stop, mirrors systemctl semantics.
            res.ok = true;
            res.activeState = "inactive";
            res.subState = "dead";
            return res;
        }
        std::string out;
        const int rc = runCommand("docker stop " + shellQuote(container), &out);
        if (rc != 0) {
            res.error = "docker stop " + container + " failed (rc=" +
                        std::to_string(rc) + "): " + trim(out);
            return res;
        }
        res.ok = true;
        if (const auto after = inspectState(container))
            mapState(*after, res);
        else {
            res.activeState = "inactive";
            res.subState = "dead";
        }
        return res;
    }

    if (action == "start") {
        if (state.has_value()) {
            std::string out;
            const int rc =
                runCommand("docker start " + shellQuote(container), &out);
            if (rc != 0) {
                res.error = "docker start " + container + " failed (rc=" +
                            std::to_string(rc) + "): " + trim(out);
                return res;
            }
        } else {
            // Self-setup: create the container on first start.
            if (!runContainer(spec, container, serviceName, &res.error))
                return res;
        }
        res.ok = true;
        if (const auto after = inspectState(container))
            mapState(*after, res);
        else {
            res.activeState = "active";
            res.subState = "running";
        }
        return res;
    }

    if (action == "restart") {
        // Full recreate: remove any existing container, then run fresh.
        runCommand("docker rm -f " + shellQuote(container));
        if (!runContainer(spec, container, serviceName, &res.error))
            return res;
        res.ok = true;
        if (const auto after = inspectState(container))
            mapState(*after, res);
        else {
            res.activeState = "active";
            res.subState = "running";
        }
        return res;
    }

    res.error = "unsupported service action '" + action + "'";
    return res;
}

} // namespace tether::klipper::klippy
