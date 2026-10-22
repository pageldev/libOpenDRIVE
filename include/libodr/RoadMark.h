#pragma once
#include "libodr/Mesh.h"
#include "libodr/OdrNode.h"

#include <optional>
#include <string>
#include <vector>

namespace odr
{

struct RoadMarkLine : public OdrNode
{
    RoadMarkLine(double                     s_offset,
                 double                     t_offset,
                 double                     length,
                 std::optional<double>      width = std::nullopt,
                 std::optional<double>      space = std::nullopt,
                 std::optional<std::string> color = std::nullopt,
                 std::optional<std::string> rule = std::nullopt);

    double s_offset;
    double t_offset;
    double length;

    std::optional<double> width;
    std::optional<double> space;

    std::optional<std::string> color;
    std::optional<std::string> rule;
};

struct RoadMarkType : public OdrNode
{
    RoadMarkType(const std::string& name, std::optional<double> width = std::nullopt);

    std::string           name;
    std::optional<double> width; // can be superseded by RoadMarkLine width (Rev. 1.4, 5.3.7.2.1.1.4.1.1)

    std::vector<RoadMarkLine> lines;
};

struct RoadMark : public OdrNode
{
    RoadMark(double                     s_offset,
             const std::string&         type,
             const std::string&         color,
             std::optional<double>      width = std::nullopt,
             std::optional<double>      height = std::nullopt,
             std::optional<std::string> weight = std::nullopt,
             std::optional<std::string> material = std::nullopt,
             std::optional<std::string> lane_change = std::nullopt);

    Mesh3D get_mesh(double eps, bool enforce_road_bounds = false) const;

    static constexpr double StandardWidth = 0.12;
    static constexpr double BoldWidth = 0.25;

    double s_offset;

    std::string type;
    std::string color;

    std::optional<double> width;
    std::optional<double> height;

    std::optional<std::string> weight;
    std::optional<std::string> material;
    std::optional<std::string> lane_change;

    std::optional<RoadMarkType> type_elem;
};

} // namespace odr
