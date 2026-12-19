// Dependency-free scanner for the KLIPPY-001 parity inventory.
// Shared by tools/klipper_parity/generate_inventory.cpp and the
// test_klipper_parity_inventory.cpp regression test.
//
// Parses upstream Klipper config syntax: 'key = value' and
// 'key: value' separators, '#' / ';' comments, '[section]' headers, and
// multiline values continued on lines indented with whitespace
// (Python configparser semantics — indented lines extend the previous
// option's value and are never new options).

#pragma once

#include <filesystem>
#include <fstream>
#include <map>
#include <set>
#include <string>
#include <vector>

namespace tether::klipper::parity {

struct FixtureInfo {
    std::string path;
    std::vector<std::string> sections;
    std::map<std::string, std::vector<std::string>> options;
    std::vector<std::string> macroNames;
    std::set<std::string> variableOptions;
};

inline std::string trimConfigLine(const std::string& in) {
    size_t first = in.find_first_not_of(" \t\r\n");
    if (first == std::string::npos) return {};
    size_t last = in.find_last_not_of(" \t\r\n");
    return in.substr(first, last - first + 1);
}

inline FixtureInfo scanFixture(const std::filesystem::path& path) {
    FixtureInfo info;
    info.path = path.string();
    std::ifstream in(path);
    std::string currentSection;
    std::string line;
    while (std::getline(in, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        std::string t = trimConfigLine(line);
        if (t.empty() || t[0] == '#' || t[0] == ';') continue;
        // Indented lines are continuations of the previous option's
        // value (e.g. gcode_macro bodies) — never new options.
        if (!line.empty() && (line[0] == ' ' || line[0] == '\t')) continue;
        if (t.front() == '[' && t.back() == ']') {
            currentSection = t.substr(1, t.size() - 2);
            info.sections.push_back(currentSection);
            continue;
        }
        if (currentSection.empty()) continue;
        // Upstream accepts both '=' and ':' as key/value separators;
        // the earliest one on the line wins.
        size_t eq = line.find('=');
        size_t colon = line.find(':');
        size_t sep = std::min(eq, colon);
        if (sep == std::string::npos) continue;
        std::string key = trimConfigLine(line.substr(0, sep));
        if (key.empty()) continue;
        info.options[currentSection].push_back(key);
        if (currentSection.rfind("gcode_macro", 0) == 0) {
            if (key == "gcode") info.macroNames.push_back(currentSection);
            if (key.rfind("variable_", 0) == 0) info.variableOptions.insert(key);
        }
    }
    return info;
}

} // namespace tether::klipper::parity
