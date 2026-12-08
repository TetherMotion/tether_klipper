#pragma once

/**
 * @file ServiceBackend.hpp
 * @brief Pluggable backend for Moonraker `machine/services/*` actions.
 *
 * Services are backed by Docker containers — never by host systemd units.
 * The default `DockerServiceBackend` drives the `docker` CLI; tests may
 * install a fake via `KlippyServer::setServiceBackend`.
 */

#include <expected>
#include <string>
#include <vector>

namespace tether::klipper::klippy {

/**@brief How a service maps onto a Docker container. */
struct ServiceSpec {
    /**@brief Container name; empty means "use the service name". */
    std::string container;

    /**@brief Image used when the container must be created.  When empty the
     *        backend falls back to the `TETHER_SERVICE_IMAGE` environment
     *        variable; if still empty, create/start actions fail. */
    std::string image;

    /**@brief Command + arguments passed to `docker run` after the image. */
    std::vector<std::string> runArgs;
};

/**@brief Result of applying start/stop/restart to a service. */
struct ServiceActionResult {
    bool ok = false;
    std::string error;
    std::string activeState = "inactive";
    std::string subState = "dead";
};

/**@brief Applies service actions (start/stop/restart) to a backend. */
class ServiceBackend {
public:
    virtual ~ServiceBackend() = default;

    /**
     * @brief Apply `action` ("start" | "stop" | "restart") to the service
     *        described by `spec`/`serviceName`.
     */
    virtual ServiceActionResult apply(const ServiceSpec& spec,
                                      const std::string& serviceName,
                                      const std::string& action) = 0;
};

/**
 * @brief Docker-backed service manager.
 *
 * - `start`: `docker start` an existing container, or `docker run -d` to
 *   create it when absent (self-setup).
 * - `stop`: `docker stop`; a missing container is treated as already
 *   stopped (idempotent, like `systemctl stop` on an inactive unit).
 * - `restart`: full recreate — `docker rm -f` then `docker run -d`.
 *
 * After each successful action the container state is re-inspected and
 * mapped onto Moonraker active/sub states.
 */
class DockerServiceBackend : public ServiceBackend {
public:
    ServiceActionResult apply(const ServiceSpec& spec,
                              const std::string& serviceName,
                              const std::string& action) override;
};

} // namespace tether::klipper::klippy
