#pragma once

/**
 * @file StatusTypes.hpp
 * @brief Recursive status values shared by host2 printer objects,
 * config access tracking, events, and the Jinja template engine.
 *
 * This is the dependency-free status vocabulary extracted from
 * TemplateEngine.hpp so core host objects (PrinterObject, ConfigWrapper)
 * can use it without depending on the template engine.
 */

#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <variant>
#include <vector>

namespace tether::klipper::host {

/**@brief Recursive JSON-like status value used by host2 objects and templates. */
struct StatusValue;
struct StatusList;
struct StatusMap;

struct StatusValue {
    using Storage = std::variant<
        std::monostate,
        bool,
        int64_t,
        double,
        std::string,
        std::unique_ptr<StatusList>,
        std::unique_ptr<StatusMap>
    >;

    Storage data;

    StatusValue() = default;
    StatusValue(std::nullptr_t) {}
    StatusValue(bool value) : data(value) {}
    StatusValue(int value) : data(static_cast<int64_t>(value)) {}
    StatusValue(int64_t value) : data(value) {}
    StatusValue(double value) : data(value) {}
    StatusValue(const char* value) : data(std::string(value)) {}
    StatusValue(const std::string& value) : data(value) {}
    StatusValue(std::string&& value) : data(std::move(value)) {}
    StatusValue(StatusList&& value);
    StatusValue(StatusMap&& value);
    StatusValue(const StatusValue&) = delete;
    StatusValue& operator=(const StatusValue&) = delete;
    StatusValue(StatusValue&&) noexcept = default;
    StatusValue& operator=(StatusValue&&) noexcept = default;
};

/**@brief Ordered list of status values. */
struct StatusList {
    std::vector<StatusValue> items;
};

/**@brief Object/dictionary of status values. */
struct StatusMap {
    std::map<std::string, StatusValue> items;
};

inline StatusValue::StatusValue(StatusList&& value)
    : data(std::make_unique<StatusList>(std::move(value))) {}

inline StatusValue::StatusValue(StatusMap&& value)
    : data(std::make_unique<StatusMap>(std::move(value))) {}

/**@brief Convenience constructors for StatusValue leaves/containers. */
inline StatusValue statusNull() { return StatusValue{}; }
inline StatusValue statusBool(bool value) { return StatusValue(value); }
inline StatusValue statusInt(int64_t value) { return StatusValue(value); }
inline StatusValue statusDouble(double value) { return StatusValue(value); }
inline StatusValue statusString(std::string value) { return StatusValue(std::move(value)); }
inline StatusValue statusArray(StatusList value) { return StatusValue(std::move(value)); }
inline StatusValue statusObject(StatusMap value) { return StatusValue(std::move(value)); }

inline StatusValue cloneStatusValue(const StatusValue& src);

/**@brief Deep copy of a StatusList. */
inline StatusList cloneStatusList(const StatusList& src)
{
    StatusList out;
    out.items.reserve(src.items.size());
    for (const auto& item : src.items)
        out.items.push_back(cloneStatusValue(item));
    return out;
}

/**@brief Deep copy of a StatusMap. */
inline StatusMap cloneStatusMap(const StatusMap& src)
{
    StatusMap out;
    for (const auto& [k, v] : src.items)
        out.items[k] = cloneStatusValue(v);
    return out;
}

/**@brief Deep copy of a StatusValue (StatusValue itself is move-only). */
inline StatusValue cloneStatusValue(const StatusValue& src)
{
    return std::visit(
        [](const auto& v) -> StatusValue {
            using T = std::decay_t<decltype(v)>;
            if constexpr (std::is_same_v<T, std::monostate>)
                return StatusValue{};
            else if constexpr (std::is_same_v<T, bool> ||
                               std::is_same_v<T, int64_t> ||
                               std::is_same_v<T, double> ||
                               std::is_same_v<T, std::string>)
                return StatusValue(v);
            else if constexpr (std::is_same_v<T, std::unique_ptr<StatusList>>)
            {
                StatusList out;
                out.items.reserve(v->items.size());
                for (const auto& item : v->items)
                    out.items.push_back(cloneStatusValue(item));
                return StatusValue(std::move(out));
            }
            else // unique_ptr<StatusMap>
            {
                StatusMap out;
                for (const auto& [k, item] : v->items)
                    out.items[k] = cloneStatusValue(item);
                return StatusValue(std::move(out));
            }
        },
        src.data);
}

/**@brief Status-capable printer object exposed to macro templates. */
class IStatusObject {
public:
    virtual ~IStatusObject() = default;

    /**@return true when this object provides a Klipper-style get_status(). */
    virtual bool hasGetStatus() const = 0;

    /**
     * @brief Return a deep, by-value snapshot of this object's status.
     * @param eventtime Event time fixed for the current template render.
     */
    virtual StatusMap getStatus(double eventtime) = 0;
};

} // namespace tether::klipper::host
