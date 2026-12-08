/**
 * @file KinematicsRegistry.cpp
 * @brief KLIPPY-031 — kinematics.<name> module registry port.
 */

#include "tether/klipper/host/Kinematics.hpp"

#include "tether/klipper/host/Errors.hpp"
#include "tether/klipper/host/kinematics/CartesianKinematics.hpp"
#include "tether/klipper/host/kinematics/CoreXYKinematics.hpp"
#include "tether/klipper/host/kinematics/CoreXZKinematics.hpp"
#include "tether/klipper/host/kinematics/DeltaKinematics.hpp"
#include "tether/klipper/host/kinematics/DeltesianKinematics.hpp"
#include "tether/klipper/host/kinematics/GenericCartesianKinematics.hpp"
#include "tether/klipper/host/kinematics/HybridCoreXYKinematics.hpp"
#include "tether/klipper/host/kinematics/HybridCoreXZKinematics.hpp"
#include "tether/klipper/host/kinematics/NoneKinematics.hpp"
#include "tether/klipper/host/kinematics/PolarKinematics.hpp"
#include "tether/klipper/host/kinematics/RotaryDeltaKinematics.hpp"
#include "tether/klipper/host/kinematics/WinchKinematics.hpp"

namespace tether::klipper::host {

KinematicsRegistry& KinematicsRegistry::instance()
{
    static KinematicsRegistry registry;
    return registry;
}

void KinematicsRegistry::registerKinematics(const std::string& name,
                                            KinematicsFactory factory)
{
    factories_[name] = std::move(factory);
}

std::unique_ptr<Kinematics> KinematicsRegistry::load(
    const std::string& name, ToolHead& toolhead,
    ConfigWrapper& config) const
{
    ensureBuiltins();
    auto it = factories_.find(name);
    if (it == factories_.end())
        throw ConfigError("Unknown kinematics '" + name + "'");
    return it->second(toolhead, config);
}

bool KinematicsRegistry::has(const std::string& name) const
{
    ensureBuiltins();
    return factories_.count(name) != 0;
}

void KinematicsRegistry::ensureBuiltins() const
{
    if (builtinsLoaded_)
        return;
    builtinsLoaded_ = true;
    auto& self = const_cast<KinematicsRegistry&>(*this);
    self.registerKinematics("cartesian", loadCartesianKinematics);
    self.registerKinematics("none", loadNoneKinematics);
    // KLIPPY-060 core family.
    self.registerKinematics("corexy", loadCoreXYKinematics);
    self.registerKinematics("corexz", loadCoreXZKinematics);
    self.registerKinematics("hybrid_corexy", loadHybridCoreXYKinematics);
    self.registerKinematics("hybrid_corexz", loadHybridCoreXZKinematics);
    self.registerKinematics("generic_cartesian",
                            loadGenericCartesianKinematics);
    // KLIPPY-060 advanced family.
    self.registerKinematics("delta", loadDeltaKinematics);
    self.registerKinematics("deltesian", loadDeltesianKinematics);
    self.registerKinematics("rotary_delta", loadRotaryDeltaKinematics);
    self.registerKinematics("polar", loadPolarKinematics);
    self.registerKinematics("winch", loadWinchKinematics);
}

void registerBuiltinKinematics()
{
    KinematicsRegistry::instance().ensureBuiltins();
}

} // namespace tether::klipper::host
