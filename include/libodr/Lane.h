#pragma once
#include "libodr/Geometries/CubicSpline.h"
#include "libodr/Math.hpp"
#include "libodr/Mesh.h"
#include "libodr/OdrNode.h"
#include "libodr/RoadMark.h"

#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <ostream>
#include <string>
#include <string_view>
#include <vector>

namespace odr
{

struct HeightOffset : public OdrNode
{
    HeightOffset(double s_offset, double inner, double outer);

    double s_offset;
    double inner;
    double outer;
};

struct LaneMaterial : public OdrNode
{
    LaneMaterial(double                     s_offset,
                 std::optional<std::string> surface = std::nullopt,
                 std::optional<double>      friction = std::nullopt,
                 std::optional<double>      roughness = std::nullopt);

    double                     s_offset;
    std::optional<std::string> surface;
    std::optional<double>      friction;
    std::optional<double>      roughness;
};

struct LaneSpeed : public OdrNode
{
    LaneSpeed(double s_offset, double max, std::optional<std::string> unit = std::nullopt);

    double                     s_offset;
    double                     max;
    std::optional<std::string> unit;
};

struct LaneAccess : public OdrNode
{
    enum class Restriction
    {
        AutonomousTraffic,
        Bicycle,
        Bus,
        Delivery,
        Emergency,
        Motorcycle,
        None,
        PassengerCar,
        Pedestrian,
        Simulator,
        Taxi,
        ThroughTraffic,
        Truck
    };

    enum class Rule
    {
        Allow,
        Deny
    };

    LaneAccess(double s_offset, Restriction restriction, std::optional<Rule> rule = std::nullopt);

    double              s_offset;
    Restriction         restriction;
    std::optional<Rule> rule;
};

struct LaneRule : public OdrNode
{
    LaneRule(double s_offset, const std::string& value);

    double      s_offset;
    std::string value;
};

struct LaneKey
{
    LaneKey(const std::string& road_id, double lane_section_s, int lane_id);
    std::string to_string() const;

    std::string road_id = "";
    double      lane_section_s = 0;
    int         lane_id = 0;

    bool operator==(const LaneKey& other) const
    {
        return this->road_id == other.road_id && this->lane_section_s == other.lane_section_s && this->lane_id == other.lane_id;
    }

    bool operator!=(const LaneKey& other) const
    {
        return !(*this == other);
    }
};

inline std::ostream& operator<<(std::ostream& os, const LaneKey& lk)
{
    return os << lk.to_string();
}

struct Lane : public OdrNode
{
    enum class Type
    {
        HOV,
        Bidirectional,
        Biking,
        Border,
        Bus,
        ConnectingRamp,
        Curb,
        Driving,
        Entry,
        Exit,
        Median,
        MwyEntry,
        MwyExit,
        None,
        OffRamp,
        OnRamp,
        Parking,
        Rail,
        Restricted,
        RoadWorks,
        Shared,
        Shoulder,
        Sidewalk,
        SlipLane,
        Special1,
        Special2,
        Special3,
        Stop,
        Taxi,
        Tram,
        Walking
    };

    Lane(int id, std::optional<Type> type = std::nullopt, std::optional<bool> level = std::nullopt);

    Vec3D get_surface_pt(double s, double t, double h_offset = 0, bool allow_extrapolate = true) const;
    Vec3D get_border_pt(double s, bool outer) const; // unambiguous for lanes with zero-width
    Vec3D get_centerline_pt(double s) const;

    double get_border_t(double s, bool outer) const;
    Vec2D  get_height_offset(double s) const; // {inner, outer}, linearly interpolated between <height> records, starting at zero

    bool follows_road_direction() const;

    Mesh3D get_mesh(double eps, std::vector<uint32_t>* outline_indices = nullptr) const;

    int id;

    std::optional<Type> type;
    std::optional<bool> level;
    std::optional<int>  predecessor;
    std::optional<int>  successor;

    CubicProfile border; // derived from lane widths and lane offset

    std::map<double, HeightOffset>    s_to_height_offset;
    std::map<double, LaneMaterial>    s_to_material;
    std::map<double, LaneSpeed>       s_to_speed;
    std::map<double, RoadMark>        s_to_road_mark;
    std::multimap<double, LaneRule>   s_to_rule;
    std::multimap<double, LaneAccess> s_to_access;
};

} // namespace odr

namespace std
{
template<>
struct hash<odr::LaneKey>
{
    size_t operator()(const odr::LaneKey& key) const
    {
        return ((hash<string>()(key.road_id) ^ (hash<double>()(key.lane_section_s) << 1)) >> 1) ^ (hash<int>()(key.lane_id) << 1);
    }
};

template<>
struct equal_to<odr::LaneKey>
{
    bool operator()(const odr::LaneKey& lhs, const odr::LaneKey& rhs) const
    {
        return (lhs.road_id == rhs.road_id) && (lhs.lane_section_s == rhs.lane_section_s) && (lhs.lane_id == rhs.lane_id);
    }
};

template<>
struct less<odr::LaneKey>
{
    bool operator()(const odr::LaneKey& lhs, const odr::LaneKey& rhs) const
    {
        if (lhs.road_id != rhs.road_id)
            return lhs.road_id < rhs.road_id;
        if (lhs.lane_section_s != rhs.lane_section_s)
            return lhs.lane_section_s < rhs.lane_section_s;
        if (lhs.lane_id != rhs.lane_id)
            return lhs.lane_id < rhs.lane_id;
        return false;
    }
};
} // namespace std
