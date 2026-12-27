#pragma once

#include <simdjson.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>

namespace omo::rt::json {
using Value = simdjson::dom::element;
using Array = simdjson::dom::array;
using Object = simdjson::dom::object;
using Key = std::string_view;

inline void require(bool ok, const char* message) {
    if (!ok) throw std::invalid_argument(message);
}

inline void check_keys(Value value, int depth = 0) {
    require(depth <= 64, "JSON nesting exceeds 64");
    if (value.is_object()) {
        std::set<Key> keys;
        auto fields = value.get_object().value();
        for (auto field : fields) {
            require(keys.insert(field.key).second, "duplicate JSON key");
            check_keys(field.value, depth + 1);
        }
    } else if (value.is_array()) {
        auto items = value.get_array().value();
        for (auto item : items) check_keys(item, depth + 1);
    }
}

inline void only(Value object, std::initializer_list<Key> allowed) {
    auto fields = object.get_object().value();
    for (auto field : fields)
        if (std::find(allowed.begin(), allowed.end(), field.key) == allowed.end())
            throw std::invalid_argument("unsupported field: " + std::string(field.key));
}

inline bool has(Value object, Key key) {
    return object.get_object().value()[key].error() == simdjson::SUCCESS;
}

inline Value field(Value object, Key key) {
    Value result;
    if (object[key].get(result)) throw std::invalid_argument("missing field: " + std::string(key));
    return result;
}

inline std::string string(Value v) {
    auto s = v.get_string().value();
    require(!s.empty() && s.find('\0') == Key::npos, "invalid string");
    return std::string(s);
}

inline std::string str(Value object, Key key) { return string(field(object, key)); }

inline std::size_t count(Value v, std::size_t limit = 65536) {
    auto n = v.get_uint64().value();
    require(n > 0 && n <= limit, "invalid dimension or count");
    return static_cast<std::size_t>(n);
}

inline float number(Value v) {
    double n = v.get_double().value();
    require(std::isfinite(n) && std::abs(n) <= std::numeric_limits<float>::max(),
            "expected a finite float");
    return static_cast<float>(n);
}

template<class T>
void read_vector(Value value, T& target) {
    auto array = value.get_array().value();
    require(array.size() == target.size(), "wrong array dimension");
    auto it = target.begin();
    for (auto item : array) *it++ = number(item);
}
}  // namespace omo::rt::json
