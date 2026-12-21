#pragma once
#include "libodr/Mesh.h"
#include "libodr/OdrNode.h"

#include <optional>
#include <string>
#include <vector>

namespace odr
{

struct RoadMarkLine;

struct RoadMarkType : public OdrNode
{
    RoadMarkType(const std::string& name, std::optional<double> width = std::nullopt);

    std::string           name;
    std::optional<double> width;

    std::vector<RoadMarkLine> lines;
};

struct RoadMarkExplicit : public OdrNode
{
    std::vector<RoadMarkLine> lines;
};

struct RoadMark : public OdrNode
{
    enum class Color
    {
        Standard,
        White,
        Yellow,
        Red,
        Blue,
        Green,
        Orange,
        Violet,
        Black
    };

    enum class Weight
    {
        Standard,
        Bold
    };

    enum class LaneChange
    {
        Both,
        Decrease,
        Increase,
        None
    };

    enum class Type
    {
        None,
        Solid,
        Broken,
        SolidSolid,
        SolidBroken,
        BrokenSolid,
        BrokenBroken,
        BottsDots,
        Grass,
        Curb,
        Custom,
        Edge
    };

    RoadMark(double                     s_offset,
             std::optional<Color>       color = std::nullopt,
             std::optional<Type>        type = std::nullopt,
             std::optional<double>      width = std::nullopt,
             std::optional<double>      height = std::nullopt,
             std::optional<Weight>      weight = std::nullopt,
             std::optional<std::string> material = std::nullopt,
             std::optional<LaneChange>  lane_change = std::nullopt);

    Mesh3D get_mesh(double eps, bool enforce_road_bounds = false) const;

    // helper: generates a single line or a repeating line pattern
    Mesh3D get_line_mesh(
        double s_offset, double t_offset, double length, double width, double space, double eps, bool repeat, bool enforce_road_bounds = false) const;

    static constexpr double StandardWidth = 0.12;
    static constexpr double BoldWidth = 0.25;

    double s_offset;

    std::optional<Color>  color;
    std::optional<Type>   type;
    std::optional<double> width;
    std::optional<double> height;

    std::optional<Weight>      weight;
    std::optional<std::string> material;
    std::optional<LaneChange>  lane_change;

    std::optional<RoadMarkType>     type_elem;
    std::optional<RoadMarkExplicit> explicit_elem;
};

struct RoadMarkLine : public OdrNode
{
    enum class Rule
    {
        Caution,
        NoPassing,
        None
    };

    RoadMarkLine(double                         s_offset,
                 double                         t_offset,
                 double                         length,
                 std::optional<double>          width = std::nullopt,
                 std::optional<double>          space = std::nullopt,
                 std::optional<RoadMark::Color> color = std::nullopt,
                 std::optional<Rule>            rule = std::nullopt);

    Mesh3D get_mesh(double eps, bool enforce_road_bounds = false) const;

    double s_offset;
    double t_offset;
    double length;

    std::optional<double> width;
    std::optional<double> space;

    std::optional<RoadMark::Color> color;
    std::optional<Rule>            rule;
};

} // namespace odr
