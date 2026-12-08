// Development helper for KLIPPY-001 parity inventory.
// Scans tests/klipper/parity/fixtures/*.cfg and prints a Markdown inventory
// skeleton. It is intentionally dependency-free and is not a runtime Klipper
// component.

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <vector>

namespace fs = std::filesystem;

namespace {

struct FixtureInfo {
    std::string path;
    std::vector<std::string> sections;
    std::map<std::string, std::vector<std::string>> options;
    std::vector<std::string> macroNames;
    std::set<std::string> variableOptions;
};

std::string trim(const std::string& in) {
    size_t first = in.find_first_not_of(" \t\r\n");
    if (first == std::string::npos) return {};
    size_t last = in.find_last_not_of(" \t\r\n");
    return in.substr(first, last - first + 1);
}

FixtureInfo scan(const fs::path& path) {
    FixtureInfo info;
    info.path = path.string();
    std::ifstream in(path);
    std::string currentSection;
    std::string line;
    while (std::getline(in, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        std::string t = trim(line);
        if (t.empty() || t[0] == '#' || t[0] == ';') continue;
        if (t.front() == '[' && t.back() == ']') {
            currentSection = t.substr(1, t.size() - 2);
            info.sections.push_back(currentSection);
            continue;
        }
        if (currentSection.empty()) continue;
        size_t eq = line.find('=');
        if (eq == std::string::npos) continue;
        std::string key = trim(line.substr(0, eq));
        std::string value = trim(line.substr(eq + 1));
        info.options[currentSection].push_back(key);
        if (currentSection.rfind("gcode_macro", 0) == 0) {
            if (key == "gcode") info.macroNames.push_back(currentSection);
            if (key.rfind("variable_", 0) == 0) info.variableOptions.insert(key);
        }
    }
    return info;
}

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
            infos.push_back(scan(entry.path()));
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
