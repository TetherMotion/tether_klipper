// Development helper for KLIPPY-001 parity inventory.
// Scans tests/klipper/parity/fixtures/*.cfg and prints a Markdown inventory
// skeleton. It is intentionally dependency-free and is not a runtime Klipper
// component.

#include <algorithm>
#include <filesystem>
#include <iostream>
#include <string>
#include <vector>

#include "inventory_scan.hpp"

namespace fs = std::filesystem;
using tether::klipper::parity::FixtureInfo;

namespace {

void printTable(const std::vector<FixtureInfo>& infos) {
    std::cout << "| Fixture | Sections | Options | Macro sections | Variable options |\n";
    std::cout << "| --- | ---: | ---: | --- | --- |\n";
    for (const auto& info : infos) {
        size_t optionCount = 0;
        for (const auto& [sec, keys] : info.options) optionCount += keys.size();
        std::cout << "| `" << fs::path(info.path).filename().string() << "` | "
                  << info.sections.size() << " | " << optionCount << " | "
                  << info.macroNames.size() << " | " << info.variableOptions.size()
                  << " |\n";
    }
}

void printDetails(const std::vector<FixtureInfo>& infos) {
    for (const auto& info : infos) {
        std::cout << "\n### " << fs::path(info.path).filename().string() << "\n\n";
        std::cout << "Sections:\n";
        for (const auto& section : info.sections)
            std::cout << "- `" << section << "`\n";
        if (!info.macroNames.empty()) {
            std::cout << "Macro sections with `gcode`:\n";
            for (const auto& name : info.macroNames)
                std::cout << "- `" << name << "`\n";
        }
        if (!info.variableOptions.empty()) {
            std::cout << "Macro variable options:\n";
            for (const auto& key : info.variableOptions)
                std::cout << "- `" << key << "`\n";
        }
    }
}

} // namespace

int main(int argc, char** argv) {
    fs::path dir = argc > 1 ? fs::path(argv[1]) : fs::path("tests/klipper/parity/fixtures");
    std::vector<FixtureInfo> infos;
    for (const auto& entry : fs::directory_iterator(dir)) {
        if (entry.is_regular_file() && entry.path().extension() == ".cfg")
            infos.push_back(tether::klipper::parity::scanFixture(entry.path()));
    }
    std::sort(infos.begin(), infos.end(), [](const auto& a, const auto& b) {
        return fs::path(a.path).filename() < fs::path(b.path).filename();
    });
    if (argc > 2 && std::string(argv[2]) == "--details")
        printDetails(infos);
    else
        printTable(infos);
    return 0;
}
