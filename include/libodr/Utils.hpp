#pragma once
#include "libodr/Lane.h"
#include "libodr/LaneSection.h"
#include "libodr/Math.hpp"
#include "libodr/Road.h"
#include "libodr/RoadObject.h"

#include "fmt/format.h"
#include "magic_enum/magic_enum.hpp"
#include "pugixml.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <initializer_list>
#include <iterator>
#include <map>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <type_traits>
#include <utility>
#include <vector>

namespace odr
{

template<class... Args>
inline void require_or_throw(bool ok, fmt::format_string<Args...> fmt, Args&&... args)
{
    if (!ok)
        throw std::runtime_error(fmt::format(fmt, std::forward<Args>(args)...));
}

template<typename T, typename Node>
std::conditional_t<std::is_const_v<Node>, const T, T>* get_parent_or_throw(Node& node)
{
    auto* parent = node.parent();
    require_or_throw(parent != nullptr, "node has no parent");
    using Parent = std::conditional_t<std::is_const_v<Node>, const T, T>;
    Parent* typed_parent = dynamic_cast<Parent*>(parent);
    require_or_throw(typed_parent != nullptr, "node has unexpected parent type");
    return typed_parent;
}

template<class K, class V>
std::set<K> get_map_keys(const std::map<K, V>& input_map)
{
    std::set<K> retval;
    std::transform(input_map.begin(), input_map.end(), std::inserter(retval, retval.end()), [](auto pair) { return pair.first; });
    return retval;
}

template<class Map>
void insert_map_keys_if_in_range(std::set<double>& target_set, const Map& input_map, double lower, double upper)
{
    for (auto iter = input_map.upper_bound(lower); iter != input_map.end() && iter->first < upper; ++iter)
        target_set.insert(iter->first);
}

template<template<typename...> class Map, typename K, typename V>
V try_get_val(const Map<K, V>& m, const K& key, const V& default_val)
{
    auto iter = m.find(key);
    if (iter == m.end())
        return default_val;
    else
        return iter->second;
}

template<typename Error>
void refine_samples(std::set<double>& samples, double eps, const char* name, const Error& error)
{
    if (samples.size() < 2)
        return;

    auto start_iter = samples.begin();
    auto end_iter = std::next(start_iter);
    while (end_iter != samples.end())
    {
        if (error(*start_iter, *end_iter) < eps)
        {
            start_iter = end_iter;
            ++end_iter;
            continue;
        }

        const double mid = 0.5 * (*start_iter + *end_iter);
        require_or_throw(mid > *start_iter && mid < *end_iter, "eps {} is too small to represent {}", eps, name);
        end_iter = samples.insert(end_iter, mid); // refine the left half first
    }
}

template<typename T, std::size_t Dim, typename std::enable_if_t<std::is_arithmetic<T>::value>* = nullptr>
std::vector<T> approximate_linear_quad_bezier(const std::array<Vec<T, Dim>, 3>& ctrl_pts, T eps)
{
    require_or_throw(std::isfinite(eps) && eps > 0, "eps must be finite and greater than 0 (got {})", eps);

    Vec<T, Dim> param_c;
    for (std::size_t dim = 0; dim < Dim; dim++)
        param_c[dim] = ctrl_pts[0][dim] - 2 * ctrl_pts[1][dim] + ctrl_pts[2][dim];

    const T step_size = std::min(std::sqrt((4 * eps) / norm(param_c)), 1.0);

    std::vector<T> p_vals;
    for (T p = 0; p < 1; p += step_size)
        p_vals.push_back(p);
    if (p_vals.back() != 1)
        p_vals.push_back(1);

    return p_vals;
}

template<typename T>
inline std::vector<T> get_triangle_strip_outline_indices(std::size_t num_vertices)
{
    if (num_vertices < 3)
        return {};

    std::vector<T> out_indices;
    out_indices.reserve(num_vertices + 4);

    for (std::size_t idx = 0; idx < num_vertices - 2; idx += 2)
    {
        out_indices.push_back(idx);
        out_indices.push_back(idx + 2);
    }
    for (std::size_t idx = 0 + 1; idx < num_vertices - 2; idx += 2)
    {
        out_indices.push_back(idx);
        out_indices.push_back(idx + 2);
    }

    out_indices.push_back(0);
    out_indices.push_back(1);
    out_indices.push_back(num_vertices - 2);
    out_indices.push_back(num_vertices - 1);

    return out_indices;
}

inline int next_towards_zero(int value)
{
    if (value > 0)
        return value - 1;
    else if (value < 0)
        return value + 1;
    return 0;
}

inline const Lane& get_inner_non_level_lane(const Lane& lane)
{
    const LaneSection& lane_section = *get_parent_or_throw<LaneSection>(lane);

    int inner_lane_id = next_towards_zero(lane.id);
    while (inner_lane_id != 0 && lane_section.id_to_lane.at(inner_lane_id).level.value_or(false))
        inner_lane_id = next_towards_zero(inner_lane_id);
    return lane_section.id_to_lane.at(inner_lane_id);
}

inline double get_superelevation_compensation(const Road& road, const Lane& lane, double s, double t)
{
    const double theta = road.superelevation.evaluate(s).value_or(0.0);
    const double t_base = get_inner_non_level_lane(lane).get_border_t(s, true);
    return -std::tan(theta) * (t - t_base);
}

// {inner, outer}, linearly interpolated between <height> records, starting at zero
inline Vec2D get_height_offset(const Lane& lane, double s)
{
    const auto next_iter = lane.s_to_height_offset.upper_bound(s); // first element > s
    if (next_iter == lane.s_to_height_offset.begin())              // no records or s before first <height> record
    {
        if (next_iter == lane.s_to_height_offset.end())
            return {0.0, 0.0};

        // s before first <height>: ramp up from zero at the lane section start
        const auto& [s_first, first] = *next_iter;
        const double p = std::max(0.0, 1 - (s_first - s) / first.s_offset);
        return {p * first.inner, p * first.outer};
    }

    const auto& [s_prev, prev] = *std::prev(next_iter);
    if (next_iter == lane.s_to_height_offset.end())
        return {prev.inner, prev.outer};

    const auto& [s_next, next] = *next_iter;
    const double p = (s - s_prev) / (s_next - s_prev);
    return {prev.inner + p * (next.inner - prev.inner), prev.outer + p * (next.outer - prev.outer)};
}

inline bool parse_bool(std::string_view s)
{
    return s == "1" || s == "true" || s == "yes";
}

template<typename T>
std::optional<T> try_get_attribute(const pugi::xml_node& node,
                                   const char*           attr_name,
                                   bool                  treat_value_zero_as_missing = false,
                                   std::optional<T>      value_as_missing = std::nullopt)
{
    const auto attr = node.attribute(attr_name);
    if (!attr)
        return std::nullopt;

    const char* value = attr.value();
    T           result{};
    if constexpr (std::is_same_v<T, std::string>)
    {
        result = value;
    }
    else if constexpr (std::is_same_v<T, bool>)
    {
        result = parse_bool(value);
    }
    else if constexpr (std::is_arithmetic_v<T>)
    {
        const char* end = value + std::strlen(value);
        auto [ptr, ec] = std::from_chars(value, end, result);
        if (ec != std::errc{} || ptr != end)
            return std::nullopt;

        if (treat_value_zero_as_missing && result == T{})
            return std::nullopt;
    }
    else
    {
        static_assert(std::is_same_v<T, void>, "unsupported T");
    }

    if (value_as_missing && result == *value_as_missing)
        return std::nullopt;
    return result;
}

template<typename T>
std::optional<T>
try_get_attribute(const pugi::xml_node& node, const char* attr_name, bool treat_value_zero_as_missing, std::initializer_list<T> values_as_missing)
{
    std::optional<T> value = try_get_attribute<T>(node, attr_name, treat_value_zero_as_missing);
    if (value && std::find(values_as_missing.begin(), values_as_missing.end(), *value) != values_as_missing.end())
        return std::nullopt;
    return value;
}

template<typename T>
std::optional<T> try_get_enum(const pugi::xml_node node, const char* attr_name, bool remove_whitespace = false)
{
    std::optional<std::string> enum_str = try_get_attribute<std::string>(node, attr_name, false);
    if (!enum_str)
        return std::nullopt;

    if (remove_whitespace)
        enum_str->erase(std::remove_if(enum_str->begin(), enum_str->end(), [](unsigned char ch) { return std::isspace(ch) != 0; }), enum_str->end());

    return magic_enum::enum_cast<T>(*enum_str, magic_enum::case_insensitive);
}

inline std::optional<RoadLink::ElementDir> try_get_element_dir(const pugi::xml_node node, const char* attr_name)
{
    const std::optional<std::string> element_dir = try_get_attribute<std::string>(node, attr_name);
    if (!element_dir)
        return std::nullopt;

    if (element_dir == "+")
        return RoadLink::ElementDir::Positive;
    if (element_dir == "-")
        return RoadLink::ElementDir::Negative;

    return std::nullopt;
}

inline std::optional<RoadObject::Orientation> try_get_orientation(const pugi::xml_node node, const char* attr_name)
{
    std::optional<std::string> orient_str = try_get_attribute<std::string>(node, attr_name, false);
    if (!orient_str)
        return std::nullopt;

    if (orient_str == "+")
        return RoadObject::Orientation::Positive;
    if (orient_str == "-")
        return RoadObject::Orientation::Negative;
    if (orient_str == "none")
        return RoadObject::Orientation::None;

    return std::nullopt;
};

inline bool is_zero(double x)
{
    return std::abs(x) < 1e-9;
}

template<typename T>
std::optional<int> find_first_gap_in_keys(const std::map<int, T>& map)
{
    const auto it = std::adjacent_find(map.begin(), map.end(), [](const auto& a, const auto& b) { return b.first != a.first + 1; });
    if (it == map.end())
        return std::nullopt;
    return it->first + 1;
}

constexpr RoadLink::ElementDir operator!(RoadLink::ElementDir element_dir) noexcept
{
    return element_dir == RoadLink::ElementDir::Positive ? RoadLink::ElementDir::Negative : RoadLink::ElementDir::Positive;
}

} // namespace odr
