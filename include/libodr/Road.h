#pragma once
#include "libodr/Geometries/CubicSpline.h"
#include "libodr/LaneSection.h"
#include "libodr/Math.hpp"
#include "libodr/OdrNode.h"
#include "libodr/RefLine.h"
#include "libodr/RoadObject.h"
#include "libodr/RoadSignal.h"
#include "libodr/Validity.h"

#include <map>
#include <optional>
#include <string>
#include <vector>

namespace odr
{

struct RoadLink : public OdrNode
{
    enum class Type
    {
        Road,
        Junction
    };

    enum class ContactPoint
    {
        Start,
        End
    };

    enum class ElementDir
    {
        Positive,
        Negative
    };

    RoadLink(const std::string&          element_id,
             Type                        element_type,
             std::optional<ContactPoint> contact_point = std::nullopt,
             std::optional<double>       element_s = std::nullopt,
             std::optional<ElementDir>   element_dir = std::nullopt);

    std::string element_id;
    Type        element_type;

    std::optional<ContactPoint> contact_point; // takes precedence over element_s when both are present
    std::optional<double>       element_s;
    std::optional<ElementDir>   element_dir;
};

struct Speed : public OdrNode
{
    Speed(const std::string& max, const std::string& unit);

    std::string max = "";
    std::string unit = "";
};

struct ObjectReference : public OdrNode
{
    ObjectReference(const std::string&                     id,
                    double                                 s,
                    double                                 t,
                    std::optional<RoadObject::Orientation> orientation = std::nullopt,
                    std::optional<double>                  z_offset = std::nullopt,
                    std::optional<double>                  valid_length = std::nullopt);

    std::string id;
    double      s;
    double      t;

    std::optional<RoadObject::Orientation> orientation;

    std::optional<double> z_offset;
    std::optional<double> valid_length;

    std::vector<Validity> validities;
};

struct Bridge : public OdrNode
{
    enum class Type
    {
        Brick,
        Concrete,
        Steel,
        Wood
    };

    Bridge(const std::string& id, double s, double length, std::optional<Type> type = std::nullopt, std::optional<std::string> name = std::nullopt);

    std::string id;

    double s;
    double length;

    std::optional<Type>        type;
    std::optional<std::string> name;

    std::vector<Validity> validities;
};

struct Tunnel : public OdrNode
{
    enum class Type
    {
        Standard,
        Underpass
    };

    Tunnel(const std::string&         id,
           double                     s,
           double                     length,
           std::optional<Type>        type = std::nullopt,
           std::optional<std::string> name = std::nullopt,
           std::optional<double>      lighting = std::nullopt,
           std::optional<double>      daylight = std::nullopt);

    std::string id;

    double s;
    double length;

    std::optional<Type>        type;
    std::optional<std::string> name;
    std::optional<double>      lighting;
    std::optional<double>      daylight;

    std::vector<Validity> validities;
};

struct SignalReference : public OdrNode
{
    SignalReference(const std::string& id, double s, double t, RoadObject::Orientation orientation);

    std::string id;
    double      s;
    double      t;

    RoadObject::Orientation orientation;

    std::vector<Validity> validities;
};

struct ShapeProfile
{
    struct Slice
    {
        double evaluate(double t) const;

        const CubicProfile* first = nullptr;
        const CubicProfile* second = nullptr;
        double              weight = 0;
    };

    bool   empty() const;
    bool   add(double s, const CubicPoly& poly);
    Slice  get_slice(double s) const;
    double evaluate(double s, double t) const;

    std::map<double, CubicProfile> stations; // s -> height profile in t
};

class Road : public OdrNode
{
public:
    enum class TrafficRule
    {
        LHT,
        RHT
    };

    Road(const std::string&         id,
         double                     length,
         std::optional<std::string> junction = std::nullopt,
         std::optional<TrafficRule> traffic_rule = std::nullopt,
         std::optional<std::string> name = std::nullopt);

    const LaneSection* get_lane_section(double s, bool prefer_previous_at_boundary = false) const;
    LaneSection*       get_lane_section(double s, bool prefer_previous_at_boundary = false);

    Vec3D
    get_xyz(double s, double t, double h, Vec3D* e_s = nullptr, Vec3D* e_t = nullptr, Vec3D* e_h = nullptr, bool allow_extrapolate = true) const;
    Vec3D get_surface_pt(double s, double t, double h_offset = 0, bool allow_extrapolate = true) const;

    std::string id;
    double      length;

    std::optional<std::string> junction;
    std::optional<TrafficRule> rule;
    std::optional<std::string> name;

    std::optional<RoadLink> predecessor;
    std::optional<RoadLink> successor;

    CubicProfile superelevation;
    ShapeProfile shape;
    RefLine      ref_line;

    std::map<double, LaneSection>     s_to_lane_section;
    std::map<double, std::string>     s_to_type;
    std::map<double, Speed>           s_to_speed;
    std::map<std::string, RoadObject> id_to_object;
    std::vector<ObjectReference>      object_references;
    std::vector<Bridge>               bridges;
    std::vector<Tunnel>               tunnels;
    std::map<std::string, RoadSignal> id_to_signal;
    std::vector<SignalReference>      signal_references;
};

} // namespace odr
