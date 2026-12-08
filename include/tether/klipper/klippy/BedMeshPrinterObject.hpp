#pragma once

/**
 * @file BedMeshPrinterObject.hpp
 * @brief BedMesh, QueryEndstops, MotionReport, Adxl345 printer objects for UDS
 */

#include "tether/klipper/objects/BedLevel.hpp"
#include "tether/klipper/objects/Peripherals.hpp"
#include "tether/klipper/klippy/KlippyUdsServer.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace tether::klipper::klippy {

/**@brief Printer object exposing bed_mesh status via UDS. */
class BedMeshObject : public PrinterObject {
public:
    explicit BedMeshObject(std::shared_ptr<objects::BedMesh> mesh)
        : mesh_(std::move(mesh)) {}

    std::string name() const override { return "bed_mesh"; }

    /**
     * @brief Upstream bed_mesh.get_status() shape.
     *
     * klippy/extras/bed_mesh.py::update_status reports
     *   {profile_name, mesh_min, mesh_max, probed_matrix, mesh_matrix,
     *    profiles}
     * with ""/(0,0)/[[]] placeholders until a mesh is built, and matrices
     * oriented as [y_line][x] with values rounded to 6 decimals.
     */
    std::map<std::string, JsonValue> status(
        const std::vector<std::string>& fields) const override {
        std::map<std::string, JsonValue> result;
        auto addField = [&](const std::string& n, JsonValue v) {
            if (fields.empty() || std::find(fields.begin(), fields.end(), n) != fields.end())
                result[n] = std::move(v);
        };
        const bool haveMesh = mesh_ && mesh_->xPoints() > 0
            && mesh_->anyProbed();
        addField("profile_name",
                 JsonValue(haveMesh ? profileName_ : std::string("")));
        addField("mesh_min", JsonValue(std::vector<JsonValue>{
            JsonValue(haveMesh ? mesh_->minX() : 0.0),
            JsonValue(haveMesh ? mesh_->minY() : 0.0)
        }));
        addField("mesh_max", JsonValue(std::vector<JsonValue>{
            JsonValue(haveMesh ? mesh_->maxX() : 0.0),
            JsonValue(haveMesh ? mesh_->maxY() : 0.0)
        }));
        addField("probed_matrix",
                 haveMesh ? probedMatrixJson() : emptyMatrixJson());
        addField("mesh_matrix",
                 haveMesh ? meshMatrixJson() : emptyMatrixJson());
        // Upstream also reports pmgr.get_profiles() here; profiles_ already
        // carries the {name: {points, mesh_params}} shape used by dump_mesh.
        addField("profiles", JsonValue(profiles_));
        return result;
    }

    std::vector<std::string> availableFields() const override {
        return {"profile_name", "mesh_min", "mesh_max",
                "probed_matrix", "mesh_matrix", "profiles"};
    }

    void setProfileName(const std::string& name) { profileName_ = name; }

    /**
     * @brief Set the stored bed-mesh profiles reported by dump_mesh.
     *
     * Upstream ProfileManager::get_profiles() returns
     * `{name: {"points": [...], "mesh_params": {...}}}`.  The facade only
     * tracks profile names (and a loaded flag), so entries carry empty
     * `points`/`mesh_params` containers until real profile data is wired.
     */
    void setProfileNames(const std::vector<std::string>& names) {
        profiles_.clear();
        for (const auto& n : names) {
            std::map<std::string, JsonValue> entry;
            entry["points"] = JsonValue(std::vector<JsonValue>{});
            entry["mesh_params"] =
                JsonValue(std::map<std::string, JsonValue>{});
            profiles_[n] = JsonValue(std::move(entry));
        }
    }

    /**@brief Replace the profiles map verbatim (full-fidelity override). */
    void setProfiles(std::map<std::string, JsonValue> profiles) {
        profiles_ = std::move(profiles);
    }

    const std::map<std::string, JsonValue>& profiles() const {
        return profiles_;
    }

    /**@brief Probe offsets reported by dump_mesh (default [0,0,0]). */
    void setProbeOffsets(std::vector<double> offsets) {
        probeOffsets_ = std::move(offsets);
    }

    /**@brief Toolhead axis limits reported by dump_mesh. */
    void setAxisLimits(std::vector<double> minimum,
                       std::vector<double> maximum) {
        axisMinimum_ = std::move(minimum);
        axisMaximum_ = std::move(maximum);
    }

    /**
     * @brief Build the upstream `bed_mesh/dump_mesh` response.
     *
     * Shape (klippy/extras/bed_mesh.py::_handle_dump_request):
     *   {"current_mesh": {} | {"name","probed_matrix","mesh_matrix",
     *                          "mesh_params"},
     *    "profiles": {name: {"points": [...], "mesh_params": {...}}},
     *    "calibration": {"points","config","probe_path","rapid_path"},
     *    "probe_offsets": [x,y,z],
     *    "axis_minimum": [...], "axis_maximum": [...]}
     *
     * `calibration` and the axis limits have no backing data in the facade
     * yet and are emitted as empty containers / configured vectors.
     */
    JsonValue dumpMesh() const {
        std::map<std::string, JsonValue> out;
        out["profiles"] = JsonValue(profiles_);

        const bool haveMesh = mesh_ && mesh_->xPoints() > 0
            && mesh_->anyProbed();
        if (!haveMesh) {
            out["current_mesh"] =
                JsonValue(std::map<std::string, JsonValue>{});
        } else {
            std::map<std::string, JsonValue> cm;
            cm["name"] = JsonValue(profileName_);
            cm["probed_matrix"] = probedMatrixJson();
            cm["mesh_matrix"] = meshMatrixJson();
            cm["mesh_params"] = meshParamsJson();
            out["current_mesh"] = JsonValue(std::move(cm));
        }

        // Upstream dump_calibration() shape; the facade has no live
        // calibration session, so emit empty containers.
        std::map<std::string, JsonValue> calib;
        calib["points"] = JsonValue(std::vector<JsonValue>{});
        calib["config"] = JsonValue(std::map<std::string, JsonValue>{});
        calib["probe_path"] = JsonValue(std::vector<JsonValue>{});
        calib["rapid_path"] = JsonValue(std::vector<JsonValue>{});
        out["calibration"] = JsonValue(std::move(calib));

        out["probe_offsets"] = doublesJson(probeOffsets_);
        out["axis_minimum"] = doublesJson(axisMinimum_);
        out["axis_maximum"] = doublesJson(axisMaximum_);
        return JsonValue(std::move(out));
    }

private:
    static JsonValue doublesJson(const std::vector<double>& v) {
        std::vector<JsonValue> arr;
        arr.reserve(v.size());
        for (double d : v) arr.emplace_back(d);
        return JsonValue(std::move(arr));
    }

    /**@brief Round to 6 decimals like upstream get_mesh_matrix(). */
    static double round6(double v) {
        return std::round(v * 1e6) / 1e6;
    }

    /**@brief Upstream "[[]]" placeholder used before a mesh is built. */
    static JsonValue emptyMatrixJson() {
        return JsonValue(std::vector<JsonValue>{
            JsonValue(std::vector<JsonValue>{})});
    }

    /**
     * @brief Emit the stored [x][y] mesh transposed to the upstream
     *        [y_line][x] orientation, values rounded to 6 decimals like
     *        ZMesh::get_mesh_matrix()/get_probed_matrix().
     */
    JsonValue meshMatrixJson() const {
        std::vector<JsonValue> rows;
        const auto& mat = mesh_->matrix();  // [x][y]
        const size_t yCount = mat.empty() ? 0 : mat[0].size();
        rows.reserve(yCount);
        for (size_t y = 0; y < yCount; ++y) {
            std::vector<JsonValue> row;
            row.reserve(mat.size());
            for (size_t x = 0; x < mat.size(); ++x)
                row.emplace_back(round6(mat[x][y]));
            rows.emplace_back(std::move(row));
        }
        return JsonValue(std::move(rows));
    }

    /**@brief Probed matrix: unprobed cells report JSON null. */
    JsonValue probedMatrixJson() const {
        std::vector<JsonValue> rows;
        const auto& mat = mesh_->matrix();  // [x][y]
        const size_t yCount = mat.empty() ? 0 : mat[0].size();
        rows.reserve(yCount);
        for (size_t y = 0; y < yCount; ++y) {
            std::vector<JsonValue> row;
            row.reserve(mat.size());
            for (size_t x = 0; x < mat.size(); ++x) {
                if (mesh_->isProbed(static_cast<int>(x),
                                    static_cast<int>(y))) {
                    row.emplace_back(round6(mat[x][y]));
                } else {
                    row.emplace_back(JsonValue());
                }
            }
            rows.emplace_back(std::move(row));
        }
        return JsonValue(std::move(rows));
    }

    JsonValue meshParamsJson() const {
        std::map<std::string, JsonValue> p;
        p["min_x"] = JsonValue(mesh_->minX());
        p["max_x"] = JsonValue(mesh_->maxX());
        p["min_y"] = JsonValue(mesh_->minY());
        p["max_y"] = JsonValue(mesh_->maxY());
        p["x_count"] = JsonValue(static_cast<int64_t>(mesh_->xPoints()));
        p["y_count"] = JsonValue(static_cast<int64_t>(mesh_->yPoints()));
        return JsonValue(std::move(p));
    }

    std::shared_ptr<objects::BedMesh> mesh_;
    std::string profileName_ = "default";
    std::map<std::string, JsonValue> profiles_;
    std::vector<double> probeOffsets_ = {0.0, 0.0, 0.0};
    std::vector<double> axisMinimum_;
    std::vector<double> axisMaximum_;
};

/**@brief Printer object exposing endstop states via UDS. */
class QueryEndstopsObject : public PrinterObject {
public:
    using EndstopStateFunc = std::function<std::map<std::string, bool>()>;

    explicit QueryEndstopsObject(EndstopStateFunc func)
        : func_(std::move(func)) {}

    std::string name() const override { return "query_endstops"; }

    std::map<std::string, JsonValue> status(
        const std::vector<std::string>& fields) const override {
        std::map<std::string, JsonValue> result;
        auto states = func_ ? func_() : std::map<std::string, bool>{};
        for (const auto& [axis, triggered] : states) {
            if (fields.empty() || std::find(fields.begin(), fields.end(), axis) != fields.end()) {
                result[axis] = JsonValue(triggered ? "TRIGGERED" : "open");
            }
        }
        return result;
    }

    std::vector<std::string> availableFields() const override {
        return {"x", "y", "z"};
    }

private:
    EndstopStateFunc func_;
};

/**@brief Printer object exposing motion statistics via UDS. */
class MotionReportObject : public PrinterObject {
public:
    std::string name() const override { return "motion_report"; }

    std::map<std::string, JsonValue> status(
        const std::vector<std::string>& fields) const override {
        std::map<std::string, JsonValue> result;
        auto addField = [&](const std::string& n, JsonValue v) {
            if (fields.empty() || std::find(fields.begin(), fields.end(), n) != fields.end())
                result[n] = std::move(v);
        };
        addField("live_position", JsonValue(std::vector<JsonValue>{
            JsonValue(position_[0]), JsonValue(position_[1]),
            JsonValue(position_[2]), JsonValue(position_[3])
        }));
        addField("live_velocity", JsonValue(velocity_));
        addField("live_extruder_velocity", JsonValue(extruderVelocity_));
        addField("steppers", JsonValue(std::vector<JsonValue>{
            JsonValue("stepper_x"), JsonValue("stepper_y"),
            JsonValue("stepper_z"), JsonValue("extruder")
        }));
        return result;
    }

    std::vector<std::string> availableFields() const override {
        return {"live_position", "live_velocity", "live_extruder_velocity", "steppers"};
    }

    void setPosition(const std::array<double, 4>& pos) { position_ = pos; }
    void setVelocity(double v) { velocity_ = v; }
    void setExtruderVelocity(double v) { extruderVelocity_ = v; }

private:
    std::array<double, 4> position_ = {0, 0, 0, 0};
    double velocity_ = 0.0;
    double extruderVelocity_ = 0.0;
};

/**@brief Printer object exposing ADXL345 accelerometer data via UDS. */
class Adxl345Object : public PrinterObject {
public:
    explicit Adxl345Object(std::shared_ptr<objects::Adxl345> adxl)
        : adxl_(std::move(adxl)) {}

    std::string name() const override { return "adxl345"; }

    std::map<std::string, JsonValue> status(
        const std::vector<std::string>& fields) const override {
        std::map<std::string, JsonValue> result;
        auto addField = [&](const std::string& n, JsonValue v) {
            if (fields.empty() || std::find(fields.begin(), fields.end(), n) != fields.end())
                result[n] = std::move(v);
        };
        addField("measuring", JsonValue(adxl_ && adxl_->isMeasuring()));
        if (adxl_ && !adxl_->samples().empty()) {
            const auto& acc = adxl_->samples().back();
            addField("last_x", JsonValue(acc.x));
            addField("last_y", JsonValue(acc.y));
            addField("last_z", JsonValue(acc.z));
        }
        addField("samples", JsonValue(static_cast<int64_t>(
            adxl_ ? static_cast<int64_t>(adxl_->samples().size()) : 0)));
        return result;
    }

    std::vector<std::string> availableFields() const override {
        return {"measuring", "last_x", "last_y", "last_z", "samples"};
    }

private:
    std::shared_ptr<objects::Adxl345> adxl_;
};

} // namespace tether::klipper::klippy
