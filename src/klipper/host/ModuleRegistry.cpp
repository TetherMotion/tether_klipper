// SPDX-License-Identifier: Apache-2.0 OR MIT
// ModuleRegistry.cpp — module factory registry (klippy.py extras import)

#include "tether/klipper/host/ModuleRegistry.hpp"

namespace tether::klipper::host {

void ModuleRegistry::registerModule(const std::string& name, ModuleKind kind,
                                    Factory factory)
{
    Entry& e = modules_[name];
    e.kind = kind;
    if (kind == ModuleKind::PrefixRequired)
        e.loadConfigPrefix = std::move(factory);
    else
        e.loadConfig = std::move(factory);
}

void ModuleRegistry::registerModule(const std::string& name, ModuleKind kind,
                                    Factory loadConfig,
                                    Factory loadConfigPrefix)
{
    Entry& e = modules_[name];
    e.kind = kind;
    e.loadConfig = std::move(loadConfig);
    e.loadConfigPrefix = std::move(loadConfigPrefix);
}

bool ModuleRegistry::hasModule(const std::string& name) const
{
    return modules_.count(name) != 0;
}

const ModuleRegistry::Entry* ModuleRegistry::find(const std::string& name) const
{
    auto it = modules_.find(name);
    return it == modules_.end() ? nullptr : &it->second;
}

ModuleRegistry::Entry* ModuleRegistry::find(const std::string& name)
{
    auto it = modules_.find(name);
    return it == modules_.end() ? nullptr : &it->second;
}

} // namespace tether::klipper::host
