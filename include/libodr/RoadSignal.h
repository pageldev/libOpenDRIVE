#pragma once
#include "libodr/LaneValidity.h"
#include "libodr/Mesh.h"
#include "libodr/OdrNode.h"
#include "libodr/RoadObject.h"

#include <optional>
#include <string>
#include <vector>

namespace odr
{

struct RoadSignalDependency : public OdrNode
{
    RoadSignalDependency(const std::string& id, std::optional<std::string> type = std::nullopt);

    std::string id;

    std::optional<std::string> type;
};

struct RoadSignalReference : public OdrNode
{
    enum class ElementType
    {
        Object,
        Signal
    };

    RoadSignalReference(const std::string& element_id, ElementType element_type, std::optional<std::string> type = std::nullopt);

    std::string element_id;
    ElementType element_type;

    std::optional<std::string> type;
};

struct RoadSignal : public OdrNode
{
    RoadSignal(const std::string&         id,
               double                     s,
               double                     t,
               double                     z_offset,
               bool                       is_dynamic,
               RoadObject::Orientation    orientation,
               std::optional<double>      value = std::nullopt,
               std::optional<double>      height = std::nullopt,
               std::optional<double>      width = std::nullopt,
               std::optional<double>      hOffset = std::nullopt,
               std::optional<double>      pitch = std::nullopt,
               std::optional<double>      roll = std::nullopt,
               std::optional<std::string> type = std::nullopt,
               std::optional<std::string> subtype = std::nullopt,
               std::optional<std::string> name = std::nullopt,
               std::optional<std::string> unit = std::nullopt,
               std::optional<std::string> text = std::nullopt,
               std::optional<std::string> country = std::nullopt);

    Mesh3D get_mesh(double                    default_width = 0.6,
                    double                    default_height = 0.6,
                    double                    default_thickness = 0.003,
                    bool                      enforce_road_bounds = false,
                    std::vector<std::string>* warnings = nullptr) const;

    static Mesh3D get_box(double width, double length, double height);

    std::string id;

    double s;
    double t;
    double z_offset;
    bool   is_dynamic;

    RoadObject::Orientation orientation;

    std::optional<double> value;
    std::optional<double> height;
    std::optional<double> width;
    std::optional<double> hOffset;
    std::optional<double> pitch;
    std::optional<double> roll;

    std::optional<std::string> type;
    std::optional<std::string> subtype;
    std::optional<std::string> name;
    std::optional<std::string> unit;
    std::optional<std::string> text;
    std::optional<std::string> country;

    std::vector<LaneValidity>         lane_validities;
    std::vector<RoadSignalDependency> dependencies;
    std::vector<RoadSignalReference>  references;
};

} // namespace odr
