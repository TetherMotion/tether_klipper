#pragma once

/**
 * @file StatusJson.hpp
 * @brief Converters between master StatusValue and klippy::JsonValue.
 *
 * The master object model (host::StatusMap/StatusValue) and the legacy
 * facade object model (klippy::JsonValue) describe the same JSON value
 * space.  These helpers let the two stacks interoperate — e.g. the
 * master→KlippyServer bridge exposes master get_status() snapshots through
 * the facade PrinterObject interface.
 */

#include "tether/klipper/host/StatusTypes.hpp"
#include "tether/klipper/klippy/JsonValue.hpp"

#include <map>
#include <string>
#include <vector>

namespace tether::klipper {

using klippy::JsonValue;
using host::StatusList;
using host::StatusMap;
using host::StatusValue;

/// json.loads -> StatusValue.
inline StatusValue jsonToStatusValue(const JsonValue& v)
{
    if (v.isNull())
        return host::statusNull();
    if (auto b = v.tryBool())
        return host::statusBool(*b);
    if (auto i = v.tryInt())
        return host::statusInt(*i);
    if (auto d = v.tryDouble())
        return host::statusDouble(*d);
    if (const auto* s = v.tryString())
        return host::statusString(*s);
    if (const auto* arr = v.tryArray()) {
        StatusList l;
        for (const auto& item : *arr)
            l.items.push_back(jsonToStatusValue(item));
        return host::statusArray(std::move(l));
    }
    if (const auto* obj = v.tryObject()) {
        StatusMap m;
        for (const auto& [k, item] : *obj)
            m.items[k] = jsonToStatusValue(item);
        return host::statusObject(std::move(m));
    }
    return host::statusNull();
}

/// StatusValue -> klippy::JsonValue.
inline JsonValue statusValueToJson(const StatusValue& v)
{
    return std::visit(
        [](const auto& x) -> JsonValue {
            using T = std::decay_t<decltype(x)>;
            if constexpr (std::is_same_v<T, std::monostate>)
                return JsonValue();
            else if constexpr (std::is_same_v<T, bool>)
                return JsonValue(x);
            else if constexpr (std::is_same_v<T, int64_t>)
                return JsonValue(x);
            else if constexpr (std::is_same_v<T, double>)
                return JsonValue(x);
            else if constexpr (std::is_same_v<T, std::string>)
                return JsonValue(x);
            else if constexpr (std::is_same_v<T,
                                              std::unique_ptr<StatusList>>) {
                std::vector<JsonValue> arr;
                for (const auto& item : x->items)
                    arr.push_back(statusValueToJson(item));
                return JsonValue(std::move(arr));
            } else {
                std::map<std::string, JsonValue> obj;
                for (const auto& [k, item] : x->items)
                    obj[k] = statusValueToJson(item);
                return JsonValue(std::move(obj));
            }
        },
        v.data);
}

/// Convenience: whole StatusMap -> JsonValue object.
inline JsonValue statusMapToJson(const StatusMap& m)
{
    std::map<std::string, JsonValue> obj;
    for (const auto& [k, item] : m.items)
        obj[k] = statusValueToJson(item);
    return JsonValue(std::move(obj));
}

} // namespace tether::klipper
