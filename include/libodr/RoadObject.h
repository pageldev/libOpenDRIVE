#pragma once
#include "libodr/Lane.h"
#include "libodr/Math.hpp"
#include "libodr/Mesh.h"
#include "libodr/OdrNode.h"
#include "libodr/Validity.h"

#include <optional>
#include <string>
#include <vector>

namespace odr
{

struct RoadObjectRepeat : public OdrNode
{
    RoadObjectRepeat(double                s,
                     double                length,
                     double                distance,
                     std::optional<double> t_start = std::nullopt,
                     std::optional<double> t_end = std::nullopt,
                     std::optional<double> height_start = std::nullopt,
                     std::optional<double> height_end = std::nullopt,
                     std::optional<double> z_offset_start = std::nullopt,
                     std::optional<double> z_offset_end = std::nullopt,
                     std::optional<double> width_start = std::nullopt,
                     std::optional<double> width_end = std::nullopt);

    double s;
    double length; // length of repeat area, not object
    double distance;

    // required but often treated as optional
    std::optional<double> t_start;
    std::optional<double> t_end;
    std::optional<double> height_start;
    std::optional<double> height_end;
    std::optional<double> z_offset_start;
    std::optional<double> z_offset_end;

    std::optional<double> width_start;
    std::optional<double> width_end;
};

struct RoadObjectCorner : public OdrNode
{
    enum class Type
    {
        Local_RelZ, // z relative to road’s reference line
        Local_AbsZ, // absolute z value
        Road
    };

    RoadObjectCorner(Vec3D pt, double height, Type type, std::optional<int> id = std::nullopt);

    Vec3D  pt;
    double height;
    Type   type;

    std::optional<int> id;
};

struct RoadObjectOutline : public OdrNode
{
    enum class FillType
    {
        Grass,
        Concrete,
        Cobble,
        Asphalt,
        Pavement,
        Gravel,
        Soil
    };

    RoadObjectOutline(std::optional<int>        id = std::nullopt,
                      std::optional<FillType>   fill_type = std::nullopt,
                      std::optional<Lane::Type> lane_type = std::nullopt,
                      std::optional<bool>       outer = std::nullopt,
                      std::optional<bool>       closed = std::nullopt);

    std::optional<int>        id;
    std::optional<FillType>   fill_type;
    std::optional<Lane::Type> lane_type;
    std::optional<bool>       outer;
    std::optional<bool>       closed;

    std::vector<RoadObjectCorner> outline;
};

struct RoadObjectMaterial : public OdrNode
{
    RoadObjectMaterial(std::optional<std::string> surface = std::nullopt,
                       std::optional<double>      friction = std::nullopt,
                       std::optional<double>      roughness = std::nullopt);

    std::optional<std::string> surface;
    std::optional<double>      friction;
    std::optional<double>      roughness;
};

struct RoadObject : public OdrNode
{
    enum class Orientation
    {
        None,
        Positive,
        Negative
    };

    RoadObject(const std::string&         id,
               std::optional<double>      s = std::nullopt,
               std::optional<double>      t = std::nullopt,
               std::optional<double>      z_offset = std::nullopt,
               std::optional<double>      length = std::nullopt,
               std::optional<double>      valid_length = std::nullopt,
               std::optional<double>      width = std::nullopt,
               std::optional<double>      radius = std::nullopt,
               std::optional<double>      height = std::nullopt,
               std::optional<double>      hdg = std::nullopt,
               std::optional<double>      pitch = std::nullopt,
               std::optional<double>      roll = std::nullopt,
               std::optional<std::string> type = std::nullopt,
               std::optional<std::string> name = std::nullopt,
               std::optional<std::string> subtype = std::nullopt,
               std::optional<Orientation> orientation = std::nullopt,
               std::optional<bool>        is_dynamic = std::nullopt);

    Mesh3D get_mesh(double                    eps,
                    double                    default_h = 0,
                    double                    default_z_offset = 0,
                    double                    default_cube_size = 1.0,
                    bool                      enforce_road_bounds = false,
                    bool                      extrude_zero_height_lines = true,
                    std::vector<std::string>* warnings = nullptr) const;

    static Mesh3D get_cylinder(double eps, double radius, double height);
    static Mesh3D get_cube(double width, double length, double height);

    std::string id;

    // can be superseded by Object Repeat Record (Rev. 1.4, 5.3.8.1.1)
    std::optional<double> s;
    std::optional<double> t;
    std::optional<double> z_offset;

    std::optional<double> length;       // physical length vs.
    std::optional<double> valid_length; // validity range, has no influence on shape
    std::optional<double> width;
    std::optional<double> radius;
    std::optional<double> height;
    std::optional<double> hdg;
    std::optional<double> pitch;
    std::optional<double> roll;

    std::optional<std::string> type;
    std::optional<std::string> name;
    std::optional<std::string> subtype;

    std::optional<Orientation> orientation;

    std::optional<bool> is_dynamic;

    std::vector<RoadObjectRepeat>   repeats;
    std::vector<RoadObjectOutline>  outlines;
    std::vector<RoadObjectMaterial> materials;
    std::vector<Validity>           validities;
};

} // namespace odr
