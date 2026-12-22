#include "libodr/OpenDriveMap.h"
#include "fmt/format.h"
#include "libodr/Geometries/Arc.h"
#include "libodr/Geometries/CubicSpline.h"
#include "libodr/Geometries/Line.h"
#include "libodr/Geometries/ParamPoly3.h"
#include "libodr/Geometries/Poly3.h"
#include "libodr/Geometries/RoadGeometry.h"
#include "libodr/Geometries/Spiral.h"
#include "libodr/Junction.h"
#include "libodr/Lane.h"
#include "libodr/LaneSection.h"
#include "libodr/Math.hpp"
#include "libodr/RefLine.h"
#include "libodr/Road.h"
#include "libodr/RoadMark.h"
#include "libodr/RoadObject.h"
#include "libodr/RoadSignal.h"
#include "libodr/Utils.hpp"
#include "libodr/Validity.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <initializer_list>
#include <iterator>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

namespace odr
{

OpenDriveMapHeaderOffset::OpenDriveMapHeaderOffset(double x, double y, double z, double hdg) : x(x), y(y), z(z), hdg(hdg)
{
    require_or_throw(std::isfinite(x), "x must be finite");
    require_or_throw(std::isfinite(y), "y must be finite");
    require_or_throw(std::isfinite(z), "z must be finite");
    require_or_throw(std::isfinite(hdg), "hdg must be finite");
}

OpenDriveMapHeader::OpenDriveMapHeader(std::optional<int>                      rev_major,
                                       std::optional<int>                      rev_minor,
                                       std::optional<double>                   north,
                                       std::optional<double>                   east,
                                       std::optional<double>                   south,
                                       std::optional<double>                   west,
                                       std::optional<std::string>              date,
                                       std::optional<std::string>              name,
                                       std::optional<std::string>              vendor,
                                       std::optional<std::string>              version,
                                       std::optional<std::string>              geo_reference,
                                       std::optional<OpenDriveMapHeaderOffset> offset) :
    rev_major(rev_major),
    rev_minor(rev_minor),
    north(north),
    east(east),
    south(south),
    west(west),
    date(date),
    name(name),
    vendor(vendor),
    version(version),
    geo_reference(geo_reference),
    offset(offset)
{
}

XodrParseResult OpenDriveMap::load(const pugi::xml_document& xml_doc,
                                   bool                      with_road_objects,
                                   bool                      with_lateral_profile,
                                   bool                      with_lane_height,
                                   bool                      local_road_object_outlines_use_absolute_z,
                                   bool                      fix_spiral_edge_cases,
                                   bool                      with_road_signals,
                                   bool                      treat_value_zero_as_missing)
{
    XodrParseResult      result;
    const pugi::xml_node odr_node = xml_doc.child("OpenDRIVE");
    this->xml_offset = odr_node.offset_debug();

    const pugi::xml_node header_node = odr_node.child("header");
    const pugi::xml_node georef_node = header_node.child("geoReference");

    this->header = OpenDriveMapHeader(try_get_attribute<int>(header_node, "revMajor"),
                                      try_get_attribute<int>(header_node, "revMinor"),
                                      try_get_attribute<double>(header_node, "north"),
                                      try_get_attribute<double>(header_node, "east"),
                                      try_get_attribute<double>(header_node, "south"),
                                      try_get_attribute<double>(header_node, "west"),
                                      try_get_attribute<std::string>(header_node, "date"),
                                      try_get_attribute<std::string>(header_node, "name"),
                                      try_get_attribute<std::string>(header_node, "vendor"),
                                      try_get_attribute<std::string>(header_node, "version"),
                                      georef_node ? std::optional<std::string>(georef_node.text().as_string("")) : std::nullopt);
    this->header.xml_offset = header_node.offset_debug();

    if (const pugi::xml_node offset_node = header_node.child("offset"))
    {
        try
        {
            this->header.offset.emplace(try_get_attribute<double>(offset_node, "x").value_or(NAN),
                                        try_get_attribute<double>(offset_node, "y").value_or(NAN),
                                        try_get_attribute<double>(offset_node, "z").value_or(NAN),
                                        try_get_attribute<double>(offset_node, "hdg").value_or(NAN));
            this->header.offset->xml_offset = offset_node.offset_debug();
        }
        catch (const std::exception& ex)
        {
            result.errors.push_back({offset_node, ex.what()});
        }
    }

    // Roads
    if (!odr_node.child("road"))
        result.errors.push_back({odr_node, "no roads found"});
    for (const pugi::xml_node road_node : odr_node.children("road"))
    {
        const std::optional<std::string> road_id = try_get_attribute<std::string>(road_node, "id");
        if (!road_id)
        {
            result.errors.push_back({road_node, "required attribute 'id' is missing"});
            continue;
        }
        if (this->id_to_road.find(*road_id) != this->id_to_road.end())
        {
            result.errors.push_back({road_node, "attribute 'id' has a duplicate value"});
            continue;
        }

        std::optional<Road> road;
        try
        {
            road.emplace(*road_id,
                         try_get_attribute<double>(road_node, "length").value_or(NAN),
                         try_get_attribute<std::string>(road_node, "junction", false, "-1"),
                         try_get_enum<Road::TrafficRule>(road_node, "rule"),
                         try_get_attribute<std::string>(road_node, "name"));
        }
        catch (const std::exception& ex)
        {
            result.errors.push_back({road_node, ex.what()});
            continue;
        }
        road->xml_offset = road_node.offset_debug();

        // parse road links
        const pugi::xml_node link_node = road_node.child("link");
        for (const bool is_predecessor : {true, false})
        {
            const pugi::xml_node next_link_node = is_predecessor ? link_node.child("predecessor") : link_node.child("successor");
            if (!next_link_node)
                continue;

            std::optional<RoadLink>& link = is_predecessor ? road->predecessor : road->successor;
            try
            {
                const std::optional<RoadLink::Type> element_type = try_get_enum<RoadLink::Type>(next_link_node, "elementType");
                require_or_throw((bool)element_type, "link elementType '{}' invalid", next_link_node.attribute("elementType").as_string(""));
                link.emplace(next_link_node.attribute("elementId").as_string(""),
                             *element_type,
                             try_get_enum<RoadLink::ContactPoint>(next_link_node, "contactPoint"),
                             try_get_attribute<double>(next_link_node, "elementS"),
                             try_get_element_dir(next_link_node, "elementDir"));
            }
            catch (const std::exception& ex)
            {
                result.errors.push_back({next_link_node, ex.what()});
                continue;
            }
            link->xml_offset = next_link_node.offset_debug();
        }
        if (const pugi::xml_node neighbor_node = link_node.child("neighbor"))
            result.errors.push_back({neighbor_node, "<neighbor> is not supported"});

        // parse road type and speed
        for (const pugi::xml_node road_type_node : road_node.children("type"))
        {
            const double      s = try_get_attribute<double>(road_type_node, "s").value_or(NAN);
            const std::string type = road_type_node.attribute("type").as_string("");
            if (!std::isfinite(s) || s < 0)
            {
                result.errors.push_back({road_type_node, "s must be greater than or equal to 0"});
                continue;
            }
            if (!road->s_to_type.insert_or_assign(s, type).second)
            {
                result.errors.push_back({road_type_node, "duplicate 's': replacing previous road type and its speed"});
                road->s_to_speed.erase(s);
            }

            if (const pugi::xml_node node = road_type_node.child("speed"))
            {
                const std::string speed_record_max = node.attribute("max").as_string("");
                const std::string speed_record_unit = node.attribute("unit").as_string("");
                Speed             speed(speed_record_max, speed_record_unit);
                speed.xml_offset = node.offset_debug();
                road->s_to_speed.emplace(s, std::move(speed));
            }
        }

        // make ref_line - parse road geometries
        bool                 invalid_geometry = false;
        const pugi::xml_node plan_view_node = road_node.child("planView");
        for (const pugi::xml_node geometry_hdr_node : plan_view_node.children("geometry"))
        {
            const double s = try_get_attribute<double>(geometry_hdr_node, "s").value_or(NAN);
            double       hdg = try_get_attribute<double>(geometry_hdr_node, "hdg").value_or(NAN);
            const double length = try_get_attribute<double>(geometry_hdr_node, "length").value_or(NAN);
            double       x = try_get_attribute<double>(geometry_hdr_node, "x").value_or(NAN);
            double       y = try_get_attribute<double>(geometry_hdr_node, "y").value_or(NAN);

            if (this->header.offset)
            {
                const double cos_hdg = std::cos(this->header.offset->hdg);
                const double sin_hdg = std::sin(this->header.offset->hdg);
                const double x_world = x * cos_hdg - y * sin_hdg + this->header.offset->x;
                y = x * sin_hdg + y * cos_hdg + this->header.offset->y;
                x = x_world;
                hdg += this->header.offset->hdg;
            }

            const pugi::xml_node          geometry_node = geometry_hdr_node.first_child();
            const std::string             geometry_type = geometry_node.name();
            std::unique_ptr<RoadGeometry> geometry;
            try
            {
                if (geometry_type == "line")
                {
                    geometry = std::make_unique<Line>(s, x, y, hdg, length);
                }
                else if (geometry_type == "spiral")
                {
                    const double curv_start = try_get_attribute<double>(geometry_node, "curvStart").value_or(NAN);
                    const double curv_end = try_get_attribute<double>(geometry_node, "curvEnd").value_or(NAN);
                    if (!fix_spiral_edge_cases)
                    {
                        geometry = std::make_unique<Spiral>(s, x, y, hdg, length, curv_start, curv_end);
                    }
                    else
                    {
                        if (std::abs(curv_start) < 1e-6 && std::abs(curv_end) < 1e-6)
                        {
                            // In effect a line
                            geometry = std::make_unique<Line>(s, x, y, hdg, length);
                        }
                        else if (std::abs(curv_end - curv_start) < 1e-6)
                        {
                            // In effect an arc
                            geometry = std::make_unique<Arc>(s, x, y, hdg, length, curv_start);
                        }
                        else
                        {
                            // True spiral
                            geometry = std::make_unique<Spiral>(s, x, y, hdg, length, curv_start, curv_end);
                        }
                    }
                }
                else if (geometry_type == "arc")
                {
                    const double curvature = try_get_attribute<double>(geometry_node, "curvature").value_or(NAN);
                    geometry = std::make_unique<Arc>(s, x, y, hdg, length, curvature);
                }
                else if (geometry_type == "paramPoly3")
                {
                    const std::optional<ParamPoly3::PRange> p_range_geom = try_get_enum<ParamPoly3::PRange>(geometry_node, "pRange");
                    const std::optional<ParamPoly3::PRange> p_range_hdr = try_get_enum<ParamPoly3::PRange>(geometry_hdr_node, "pRange");

                    // pRange from <paramPoly3> takes precedence over <geometry, default to 'normalized'
                    const ParamPoly3::PRange p_range = p_range_geom ? *p_range_geom : p_range_hdr.value_or(ParamPoly3::PRange::Normalized);
                    geometry = std::make_unique<ParamPoly3>(s,
                                                            x,
                                                            y,
                                                            hdg,
                                                            length,
                                                            try_get_attribute<double>(geometry_node, "aU").value_or(NAN),
                                                            try_get_attribute<double>(geometry_node, "bU").value_or(NAN),
                                                            try_get_attribute<double>(geometry_node, "cU").value_or(NAN),
                                                            try_get_attribute<double>(geometry_node, "dU").value_or(NAN),
                                                            try_get_attribute<double>(geometry_node, "aV").value_or(NAN),
                                                            try_get_attribute<double>(geometry_node, "bV").value_or(NAN),
                                                            try_get_attribute<double>(geometry_node, "cV").value_or(NAN),
                                                            try_get_attribute<double>(geometry_node, "dV").value_or(NAN),
                                                            p_range);
                }
                else if (geometry_type == "poly3")
                {
                    geometry = std::make_unique<Poly3>(s,
                                                       x,
                                                       y,
                                                       hdg,
                                                       length,
                                                       try_get_attribute<double>(geometry_node, "a").value_or(NAN),
                                                       try_get_attribute<double>(geometry_node, "b").value_or(NAN),
                                                       try_get_attribute<double>(geometry_node, "c").value_or(NAN),
                                                       try_get_attribute<double>(geometry_node, "d").value_or(NAN));
                }
                else
                {
                    result.errors.push_back({geometry_node, "unknown geometry type"});
                    invalid_geometry = true;
                    continue;
                }
            }
            catch (const std::exception& ex)
            {
                result.errors.push_back({geometry_hdr_node, ex.what()});
                invalid_geometry = true;
                continue;
            }
            if (!road->ref_line.s_to_geometry.insert_or_assign(s, std::move(geometry)).second)
                result.errors.push_back({geometry_hdr_node, "duplicate 's': replacing previous road geometry"});
        }
        if (road->ref_line.s_to_geometry.empty())
        {
            result.errors.push_back({plan_view_node ? plan_view_node : road_node, "no road geometries found"});
            invalid_geometry = true;
        }
        if (invalid_geometry)
            continue; // discard road

        CubicProfile lane_offset; // only needed during parsing, will shift lane #0 border

        std::map<std::string /*x path query*/, CubicProfile&> cubic_profile_fields{
            {".//elevationProfile//elevation", road->ref_line.elevation_profile}, {".//lanes//laneOffset", lane_offset}};
        if (with_lateral_profile)
        {
            cubic_profile_fields.insert({".//lateralProfile//superelevation", road->superelevation});
            const pugi::xml_node lateral_profile_node = road_node.child("lateralProfile");
            if (const pugi::xml_node crossfall_node = lateral_profile_node.child("crossfall"))
                result.errors.push_back({crossfall_node, "<crossfall> is not supported"});
            for (const pugi::xml_node shape_node : lateral_profile_node.children("shape"))
            {
                const double s = try_get_attribute<double>(shape_node, "s").value_or(NAN);
                const double t = try_get_attribute<double>(shape_node, "t").value_or(NAN);
                try
                {
                    if (!road->shape.add(s, parse_cubic_poly(shape_node, t)))
                        result.errors.push_back({shape_node, "duplicate 's' and 't': replacing previous shape"});
                }
                catch (const std::exception& ex)
                {
                    result.errors.push_back({shape_node, ex.what()});
                }
            }
        }

        // parse elevation profiles, lane offsets, superelevation
        bool invalid_cubic = false;
        for (auto& [xpath_query_str, cubic_profile] : cubic_profile_fields)
        {
            pugi::xpath_node_set xnodes = road_node.select_nodes(xpath_query_str.c_str());
            xnodes.sort();
            for (pugi::xpath_node xnode : xnodes)
            {
                const pugi::xml_node node = xnode.node();
                const double         s = try_get_attribute<double>(node, "s").value_or(NAN);

                CubicPoly cubic_poly;
                try
                {
                    require_or_throw(s >= 0, "s must be greater than or equal to 0 (got {})", s);
                    cubic_poly = parse_cubic_poly(node, s);
                }
                catch (const std::exception& ex)
                {
                    result.errors.push_back({node, ex.what()});
                    invalid_cubic = true;
                    continue;
                }

                if (!cubic_profile.s_to_poly.insert_or_assign(s, cubic_poly).second)
                    result.errors.push_back({node, fmt::format("duplicate 's': replacing previous <{}>", node.name())});
            }
        }
        if (invalid_cubic)
            continue; // discard road

        if (this->header.offset && this->header.offset->z != 0)
        {
            auto& elevations = road->ref_line.elevation_profile.s_to_poly;
            if (elevations.empty())
                elevations.emplace(0.0, CubicPoly{});
            for (auto& [s, poly] : elevations)
                poly.a += this->header.offset->z;
        }

        // parse road lane sections and lanes
        bool invalid_lane_section = false;
        for (const pugi::xml_node lane_section_node : road_node.child("lanes").children("laneSection"))
        {
            if (try_get_attribute<bool>(lane_section_node, "singleSide").value_or(false))
                result.errors.push_back({lane_section_node, "'singleSide' lane sections are not supported"});

            std::optional<LaneSection> lane_section;
            try
            {
                lane_section.emplace(try_get_attribute<double>(lane_section_node, "s").value_or(NAN));
            }
            catch (const std::exception& ex)
            {
                result.errors.push_back({lane_section_node, ex.what()});
                invalid_lane_section = true;
                continue;
            }
            lane_section->xml_offset = lane_section_node.offset_debug();

            std::set<int> lane_ids_using_border;
            for (const pugi::xpath_node lane_xpath_node : lane_section_node.select_nodes(".//lane"))
            {
                const pugi::xml_node     lane_node = lane_xpath_node.node();
                const std::optional<int> lane_id = try_get_attribute<int>(lane_node, "id");
                if (!lane_id)
                {
                    result.errors.push_back({lane_node, "required attribute 'id' is missing"});
                    continue;
                }

                const auto [lane_iter, inserted] = lane_section->id_to_lane.try_emplace(
                    *lane_id, *lane_id, try_get_enum<Lane::Type>(lane_node, "type"), try_get_attribute<bool>(lane_node, "level"));
                if (!inserted)
                {
                    result.errors.push_back({lane_node, "attribute 'id' has a duplicate value"});
                    continue;
                }

                if (const pugi::xml_node visibility_node = lane_node.child("visibility"))
                    result.errors.push_back({visibility_node, "<visibility> is not supported"});

                Lane& lane = lane_iter->second;
                lane.xml_offset = lane_node.offset_debug();

                const pugi::xml_node lane_link_node = lane_node.child("link");
                for (const pugi::xml_node node : lane_link_node.children("predecessor"))
                {
                    if (const std::optional<int> id = try_get_attribute<int>(node, "id"))
                        lane.predecessors.push_back(*id);
                    else
                        result.errors.push_back({node, "required attribute 'id' is missing or invalid"});
                }
                for (const pugi::xml_node node : lane_link_node.children("successor"))
                {
                    if (const std::optional<int> id = try_get_attribute<int>(node, "id"))
                        lane.successors.push_back(*id);
                    else
                        result.errors.push_back({node, "required attribute 'id' is missing or invalid"});
                }

                // v1.8.1 §11.6.2: a border gives the signed outer t directly; width takes precedence.
                const pugi::xml_node border_node = lane.id == 0 ? pugi::xml_node{} : lane_node.child("border");
                const bool           use_border = border_node && !lane_node.child("width");
                if (border_node)
                {
                    if (use_border)
                        lane_ids_using_border.insert(lane.id);
                    else
                        result.errors.push_back({border_node, "lane has both <width> and <border>, using <width>"});
                    if (!lane_offset.s_to_poly.empty())
                        result.errors.push_back({border_node, "<border> must not be used with <laneOffset>"});
                }

                for (const pugi::xml_node node : lane_node.children(use_border ? "border" : "width"))
                {
                    const double s_offset = try_get_attribute<double>(node, "sOffset").value_or(NAN);
                    const double s = lane_section->s + s_offset;

                    CubicPoly poly;
                    try
                    {
                        require_or_throw(s_offset >= 0, "sOffset must be greater than or equal to 0 (got {})", s_offset);
                        poly = parse_cubic_poly(node, s);
                    }
                    catch (const std::exception& ex)
                    {
                        result.errors.push_back({node, ex.what()});
                        invalid_lane_section = true;
                        continue;
                    }

                    // v1.8.1 §11.6.1: the center lane must not contain a <width> element
                    if (lane.id == 0)
                    {
                        if (!poly.is_zero())
                            result.errors.push_back({node, "width must be 0 for lane 0"});
                        continue;
                    }

                    if (!use_border && lane.id < 0)
                        poly.negate();
                    if (!lane.border.s_to_poly.insert_or_assign(s, poly).second)
                        result.errors.push_back({node, fmt::format("duplicate 'sOffset': replacing previous lane {}", node.name())});
                }

                if (with_lane_height)
                {
                    for (const pugi::xml_node lane_height_node : lane_node.children("height"))
                    {
                        std::optional<HeightOffset> height_offset;
                        try
                        {
                            height_offset.emplace(try_get_attribute<double>(lane_height_node, "sOffset").value_or(NAN),
                                                  try_get_attribute<double>(lane_height_node, "inner").value_or(NAN),
                                                  try_get_attribute<double>(lane_height_node, "outer").value_or(NAN)

                            );
                        }
                        catch (const std::exception& ex)
                        {
                            result.errors.push_back({lane_height_node, ex.what()});
                            continue;
                        }
                        height_offset->xml_offset = lane_height_node.offset_debug();
                        if (!lane.s_to_height_offset.insert_or_assign(lane_section->s + height_offset->s_offset, *height_offset).second)
                            result.errors.push_back({lane_height_node, "duplicate 'sOffset': replacing previous lane height"});
                    }
                }

                for (const pugi::xml_node material_node : lane_node.children("material"))
                {
                    std::optional<LaneMaterial> material;
                    try
                    {
                        material.emplace(try_get_attribute<double>(material_node, "sOffset").value_or(NAN),
                                         try_get_attribute<std::string>(material_node, "surface"),
                                         try_get_attribute<double>(material_node, "friction"),
                                         try_get_attribute<double>(material_node, "roughness"));
                    }
                    catch (const std::exception& ex)
                    {
                        result.errors.push_back({material_node, ex.what()});
                        continue;
                    }
                    material->xml_offset = material_node.offset_debug();
                    if (!lane.s_to_material.insert_or_assign(lane_section->s + material->s_offset, std::move(*material)).second)
                        result.errors.push_back({material_node, "duplicate 'sOffset': replacing previous lane material"});
                }

                for (const pugi::xml_node speed_node : lane_node.children("speed"))
                {
                    std::optional<LaneSpeed> speed;
                    try
                    {
                        speed.emplace(try_get_attribute<double>(speed_node, "sOffset").value_or(NAN),
                                      try_get_attribute<double>(speed_node, "max").value_or(NAN),
                                      try_get_attribute<std::string>(speed_node, "unit"));
                    }
                    catch (const std::exception& ex)
                    {
                        result.errors.push_back({speed_node, ex.what()});
                        continue;
                    }
                    speed->xml_offset = speed_node.offset_debug();
                    if (!lane.s_to_speed.insert_or_assign(lane_section->s + speed->s_offset, std::move(*speed)).second)
                        result.errors.push_back({speed_node, "duplicate 'sOffset': replacing previous lane speed"});
                }

                for (const pugi::xml_node access_node : lane_node.children("access"))
                {
                    std::optional<LaneAccess> access;
                    try
                    {
                        const auto restriction = try_get_enum<LaneAccess::Restriction>(access_node, "restriction", true);
                        require_or_throw((bool)restriction, "restriction '{}' invalid", access_node.attribute("restriction").as_string(""));
                        access.emplace(try_get_attribute<double>(access_node, "sOffset").value_or(NAN),
                                       *restriction,
                                       try_get_enum<LaneAccess::Rule>(access_node, "rule"));
                    }
                    catch (const std::exception& ex)
                    {
                        result.errors.push_back({access_node, ex.what()});
                        continue;
                    }
                    access->xml_offset = access_node.offset_debug();
                    lane.s_to_access.emplace(lane_section->s + access->s_offset, std::move(*access));
                }

                for (const pugi::xml_node rule_node : lane_node.children("rule"))
                {
                    std::optional<LaneRule> rule;
                    try
                    {
                        rule.emplace(try_get_attribute<double>(rule_node, "sOffset").value_or(NAN), rule_node.attribute("value").as_string(""));
                    }
                    catch (const std::exception& ex)
                    {
                        result.errors.push_back({rule_node, ex.what()});
                        continue;
                    }
                    rule->xml_offset = rule_node.offset_debug();
                    lane.s_to_rule.emplace(lane_section->s + rule->s_offset, std::move(*rule));
                }

                for (const pugi::xml_node roadmark_node : lane_node.children("roadMark"))
                {
                    if (const pugi::xml_node sway_node = roadmark_node.child("sway"))
                        result.errors.push_back({sway_node, "<sway> is not supported"});

                    std::optional<RoadMark> roadmark;
                    try
                    {
                        roadmark.emplace(try_get_attribute<double>(roadmark_node, "sOffset").value_or(NAN),
                                         try_get_enum<RoadMark::Color>(roadmark_node, "color"),
                                         try_get_enum<RoadMark::Type>(roadmark_node, "type", true),
                                         try_get_attribute<double>(roadmark_node, "width"),
                                         try_get_attribute<double>(roadmark_node, "height", treat_value_zero_as_missing),
                                         try_get_enum<RoadMark::Weight>(roadmark_node, "weight"),
                                         try_get_attribute<std::string>(roadmark_node, "material"),
                                         try_get_enum<RoadMark::LaneChange>(roadmark_node, "laneChange"));
                    }
                    catch (const std::exception& ex)
                    {
                        result.errors.push_back({roadmark_node, ex.what()});
                        continue;
                    }
                    roadmark->xml_offset = roadmark_node.offset_debug();

                    const auto parse_roadmark_lines = [&](const pugi::xml_node group_node, auto& group)
                    {
                        group.xml_offset = group_node.offset_debug();
                        constexpr bool is_explicit = std::is_same_v<decltype(group), RoadMarkExplicit&>;
                        for (const pugi::xml_node line_node : group_node.children("line"))
                        {
                            try
                            {
                                RoadMarkLine& line =
                                    group.lines.emplace_back(try_get_attribute<double>(line_node, "sOffset").value_or(NAN),
                                                             try_get_attribute<double>(line_node, "tOffset").value_or(NAN),
                                                             try_get_attribute<double>(line_node, "length").value_or(NAN),
                                                             try_get_attribute<double>(line_node, "width", treat_value_zero_as_missing),
                                                             is_explicit ? std::nullopt : try_get_attribute<double>(line_node, "space"),
                                                             is_explicit ? std::nullopt : try_get_enum<RoadMark::Color>(line_node, "color"),
                                                             try_get_enum<RoadMarkLine::Rule>(line_node, "rule", true));
                                line.xml_offset = line_node.offset_debug();
                            }
                            catch (const std::exception& ex)
                            {
                                result.errors.push_back({line_node, ex.what()});
                            }
                        }
                    };

                    if (const pugi::xml_node type_node = roadmark_node.child("type"))
                    {
                        try
                        {
                            roadmark->type_elem.emplace(type_node.attribute("name").as_string(""),
                                                        try_get_attribute<double>(type_node, "width", treat_value_zero_as_missing));
                            parse_roadmark_lines(type_node, *roadmark->type_elem);
                        }
                        catch (const std::exception& ex)
                        {
                            result.errors.push_back({type_node, ex.what()});
                        }
                    }
                    if (const pugi::xml_node explicit_node = roadmark_node.child("explicit"))
                        parse_roadmark_lines(explicit_node, roadmark->explicit_elem.emplace());

                    if (!roadmark->type && (!roadmark->type_elem || roadmark->type_elem->lines.empty()) &&
                        (!roadmark->explicit_elem || roadmark->explicit_elem->lines.empty()))
                    {
                        result.errors.push_back({roadmark_node, "road mark requires a type or detailed line definitions"});
                        continue;
                    }

                    if (!lane.s_to_road_mark.insert_or_assign(lane_section->s + roadmark->s_offset, std::move(*roadmark)).second)
                        result.errors.push_back({roadmark_node, "duplicate 'sOffset': replacing previous road mark"});
                }
            }

            if (const std::optional<int> missing_lane_id = find_first_gap_in_keys(lane_section->id_to_lane))
            {
                result.errors.push_back({lane_section_node, fmt::format("lane {} is missing", *missing_lane_id)});
                invalid_lane_section = true;
                continue;
            }

            const auto id_lane_iter0 = lane_section->id_to_lane.find(0);
            if (id_lane_iter0 == lane_section->id_to_lane.end())
            {
                result.errors.push_back({lane_section_node, "lane 0 is missing"});
                invalid_lane_section = true;
                continue;
            }

            id_lane_iter0->second.border = lane_offset; // <laneOffset> shifts the center lane (v1.8.1 §11.4)

            // derive lane borders from <width> and <border> records
            const auto derive_borders_for_side = [&](auto begin_iter, auto end_iter)
            {
                for (auto iter = begin_iter; iter != end_iter; iter++)
                {
                    CubicProfile& border = iter->second.border;
                    auto&         polys = border.s_to_poly;

                    if (!polys.empty()) // extrapolate the first width or border to the section start
                        polys.try_emplace(lane_section->s, polys.begin()->second);

                    if (!lane_ids_using_border.count(iter->first)) // using <width>
                        border = std::prev(iter)->second.border.add(border);
                }
            };
            derive_borders_for_side(std::next(id_lane_iter0), lane_section->id_to_lane.end());
            derive_borders_for_side(std::make_reverse_iterator(id_lane_iter0), lane_section->id_to_lane.rend());

            if (!road->s_to_lane_section.insert_or_assign(lane_section->s, std::move(*lane_section)).second)
                result.errors.push_back({lane_section_node, "duplicate 's': replacing previous lane section"});
        }
        if (invalid_lane_section)
            continue; // discard road

        const auto parse_validities = [&result](const pugi::xml_node parent, std::vector<Validity>& validities)
        {
            for (const pugi::xml_node validity_node : parent.children("validity"))
            {
                const std::optional<int> from_lane = try_get_attribute<int>(validity_node, "fromLane");
                const std::optional<int> to_lane = try_get_attribute<int>(validity_node, "toLane");
                if (!from_lane || !to_lane)
                {
                    result.errors.push_back({validity_node, "attributes 'fromLane' and 'toLane' are required"});
                    continue;
                }
                validities.emplace_back(*from_lane, *to_lane).xml_offset = validity_node.offset_debug();
            }
        };

        // parse road objects
        if (with_road_objects)
        {
            const pugi::xml_node         objects_node = road_node.child("objects");
            const RoadObjectCorner::Type default_local_outline_type =
                local_road_object_outlines_use_absolute_z ? RoadObjectCorner::Type::Local_AbsZ : RoadObjectCorner::Type::Local_RelZ;

            for (const pugi::xml_node object_node : objects_node.children("object"))
            {
                const std::optional<std::string> object_id = try_get_attribute<std::string>(object_node, "id");
                if (!object_id)
                {
                    result.errors.push_back({object_node, "required attribute 'id' is missing"});
                    continue;
                }
                if (road->id_to_object.find(*object_id) != road->id_to_object.end())
                {
                    result.errors.push_back({object_node, "attribute 'id' has a duplicate value"});
                    continue;
                }

                std::optional<RoadObject> road_object;
                try
                {
                    road_object.emplace(*object_id,
                                        try_get_attribute<double>(object_node, "s"),
                                        try_get_attribute<double>(object_node, "t"),
                                        try_get_attribute<double>(object_node, "zOffset"),
                                        try_get_attribute<double>(object_node, "length", treat_value_zero_as_missing),
                                        try_get_attribute<double>(object_node, "validLength"),
                                        try_get_attribute<double>(object_node, "width"),
                                        try_get_attribute<double>(object_node, "radius", treat_value_zero_as_missing),
                                        try_get_attribute<double>(object_node, "height"),
                                        try_get_attribute<double>(object_node, "hdg"),
                                        try_get_attribute<double>(object_node, "pitch"),
                                        try_get_attribute<double>(object_node, "roll"),
                                        try_get_attribute<std::string>(object_node, "type"),
                                        try_get_attribute<std::string>(object_node, "name"),
                                        try_get_attribute<std::string>(object_node, "subtype"),
                                        try_get_orientation(object_node, "orientation"),
                                        try_get_attribute<bool>(object_node, "dynamic"));
                }
                catch (const std::exception& ex)
                {
                    result.errors.push_back({object_node, ex.what()});
                    continue;
                }
                road_object->xml_offset = object_node.offset_debug();

                for (const pugi::xml_node repeat_node : object_node.children("repeat"))
                {
                    try
                    {
                        road_object->repeats.emplace_back(try_get_attribute<double>(repeat_node, "s").value_or(NAN),
                                                          try_get_attribute<double>(repeat_node, "length").value_or(NAN),
                                                          try_get_attribute<double>(repeat_node, "distance").value_or(NAN),
                                                          try_get_attribute<double>(repeat_node, "tStart"),
                                                          try_get_attribute<double>(repeat_node, "tEnd"),
                                                          try_get_attribute<double>(repeat_node, "heightStart"),
                                                          try_get_attribute<double>(repeat_node, "heightEnd"),
                                                          try_get_attribute<double>(repeat_node, "zOffsetStart"),
                                                          try_get_attribute<double>(repeat_node, "zOffsetEnd"),
                                                          try_get_attribute<double>(repeat_node, "widthStart"),
                                                          try_get_attribute<double>(repeat_node, "widthEnd"));
                        road_object->repeats.back().xml_offset = repeat_node.offset_debug();
                    }
                    catch (const std::exception& ex)
                    {
                        result.errors.push_back({repeat_node, ex.what()});
                    }
                }

                // since v1.45 multiple <outline> are allowed and parent tag is <outlines>, not <object>; this supports v1.4 and v1.45+
                const pugi::xml_node outlines_parent_node = object_node.child("outlines") ? object_node.child("outlines") : object_node;
                for (const pugi::xml_node outline_node : outlines_parent_node.children("outline"))
                {
                    RoadObjectOutline road_object_outline(try_get_attribute<int>(outline_node, "id"),
                                                          try_get_enum<RoadObjectOutline::FillType>(outline_node, "fillType"),
                                                          try_get_enum<Lane::Type>(outline_node, "laneType"),
                                                          try_get_attribute<bool>(outline_node, "outer"),
                                                          try_get_attribute<bool>(outline_node, "closed"));
                    road_object_outline.xml_offset = outline_node.offset_debug();

                    for (const pugi::xml_node corner_local_node : outline_node.children("cornerLocal"))
                    {
                        double z = try_get_attribute<double>(corner_local_node, "z").value_or(NAN);
                        if (local_road_object_outlines_use_absolute_z && this->header.offset)
                            z += this->header.offset->z;
                        const Vec3D pt_local{try_get_attribute<double>(corner_local_node, "u").value_or(NAN),
                                             try_get_attribute<double>(corner_local_node, "v").value_or(NAN),
                                             z};
                        try
                        {
                            road_object_outline.outline.emplace_back(pt_local,
                                                                     try_get_attribute<double>(corner_local_node, "height").value_or(NAN),
                                                                     default_local_outline_type,
                                                                     try_get_attribute<int>(corner_local_node, "id"));
                            road_object_outline.outline.back().xml_offset = corner_local_node.offset_debug();
                        }
                        catch (const std::exception& ex)
                        {
                            result.errors.push_back({corner_local_node, ex.what()});
                        }
                    }

                    for (const pugi::xml_node corner_road_node : outline_node.children("cornerRoad"))
                    {
                        const Vec3D pt_road{try_get_attribute<double>(corner_road_node, "s").value_or(NAN),
                                            try_get_attribute<double>(corner_road_node, "t").value_or(NAN),
                                            try_get_attribute<double>(corner_road_node, "dz").value_or(NAN)};
                        try
                        {
                            road_object_outline.outline.emplace_back(pt_road,
                                                                     try_get_attribute<double>(corner_road_node, "height").value_or(NAN),
                                                                     RoadObjectCorner::Type::Road,
                                                                     try_get_attribute<int>(corner_road_node, "id"));
                            road_object_outline.outline.back().xml_offset = corner_road_node.offset_debug();
                        }
                        catch (const std::exception& ex)
                        {
                            result.errors.push_back({corner_road_node, ex.what()});
                        }
                    }

                    road_object->outlines.push_back(std::move(road_object_outline));
                }

                for (const pugi::xml_node material_node : object_node.children("material"))
                {
                    RoadObjectMaterial& material = road_object->materials.emplace_back(try_get_attribute<std::string>(material_node, "surface"),
                                                                                       try_get_attribute<double>(material_node, "friction"),
                                                                                       try_get_attribute<double>(material_node, "roughness"));
                    material.xml_offset = material_node.offset_debug();
                }

                parse_validities(object_node, road_object->validities);
                if (const pugi::xml_node parking_space_node = object_node.child("parkingSpace"))
                    result.errors.push_back({parking_space_node, "<parkingSpace> is not supported"});

                road->id_to_object.emplace(*object_id, std::move(*road_object));
            }

            for (const pugi::xml_node object_ref_node : objects_node.children("objectReference"))
            {
                try
                {
                    ObjectReference& object_reference =
                        road->object_references.emplace_back(object_ref_node.attribute("id").as_string(""),
                                                             try_get_attribute<double>(object_ref_node, "s").value_or(NAN),
                                                             try_get_attribute<double>(object_ref_node, "t").value_or(NAN),
                                                             try_get_orientation(object_ref_node, "orientation"),
                                                             try_get_attribute<double>(object_ref_node, "zOffset"),
                                                             try_get_attribute<double>(object_ref_node, "validLength"));
                    object_reference.xml_offset = object_ref_node.offset_debug();
                    parse_validities(object_ref_node, object_reference.validities);
                }
                catch (const std::exception& ex)
                {
                    result.errors.push_back({object_ref_node, ex.what()});
                }
            }

            for (const pugi::xml_node bridge_node : objects_node.children("bridge"))
            {
                try
                {
                    Bridge& bridge = road->bridges.emplace_back(bridge_node.attribute("id").as_string(""),
                                                                try_get_attribute<double>(bridge_node, "s").value_or(NAN),
                                                                try_get_attribute<double>(bridge_node, "length").value_or(NAN),
                                                                try_get_enum<Bridge::Type>(bridge_node, "type"),
                                                                try_get_attribute<std::string>(bridge_node, "name"));
                    bridge.xml_offset = bridge_node.offset_debug();
                    parse_validities(bridge_node, bridge.validities);
                }
                catch (const std::exception& ex)
                {
                    result.errors.push_back({bridge_node, ex.what()});
                }
            }

            for (const pugi::xml_node tunnel_node : objects_node.children("tunnel"))
            {
                try
                {
                    Tunnel& tunnel = road->tunnels.emplace_back(tunnel_node.attribute("id").as_string(""),
                                                                try_get_attribute<double>(tunnel_node, "s").value_or(NAN),
                                                                try_get_attribute<double>(tunnel_node, "length").value_or(NAN),
                                                                try_get_enum<Tunnel::Type>(tunnel_node, "type"),
                                                                try_get_attribute<std::string>(tunnel_node, "name"),
                                                                try_get_attribute<double>(tunnel_node, "lighting"),
                                                                try_get_attribute<double>(tunnel_node, "daylight"));
                    tunnel.xml_offset = tunnel_node.offset_debug();
                    parse_validities(tunnel_node, tunnel.validities);
                }
                catch (const std::exception& ex)
                {
                    result.errors.push_back({tunnel_node, ex.what()});
                }
            }
        }
        // parse signals
        if (with_road_signals)
        {
            const pugi::xml_node signals_node = road_node.child("signals");
            for (const pugi::xml_node signal_node : signals_node.children("signal"))
            {
                const std::optional<std::string> signal_id = try_get_attribute<std::string>(signal_node, "id");
                if (!signal_id)
                {
                    result.errors.push_back({signal_node, "required attribute 'id' is missing"});
                    continue;
                }
                if (road->id_to_signal.find(*signal_id) != road->id_to_signal.end())
                {
                    result.errors.push_back({signal_node, "attribute 'id' has a duplicate value"});
                    continue;
                }

                std::optional<RoadSignal> road_signal;
                try
                {
                    road_signal.emplace(*signal_id,
                                        try_get_attribute<double>(signal_node, "s").value_or(NAN),
                                        try_get_attribute<double>(signal_node, "t").value_or(NAN),
                                        try_get_attribute<double>(signal_node, "zOffset").value_or(0.0), // default to 0, often treated as optional
                                        try_get_attribute<bool>(signal_node, "dynamic").value_or(false),
                                        try_get_orientation(signal_node, "orientation").value_or(RoadObject::Orientation::None),
                                        try_get_attribute<double>(signal_node, "value"),
                                        try_get_attribute<double>(signal_node, "height", treat_value_zero_as_missing),
                                        try_get_attribute<double>(signal_node, "width", treat_value_zero_as_missing),
                                        try_get_attribute<double>(signal_node, "hOffset"),
                                        try_get_attribute<double>(signal_node, "pitch"),
                                        try_get_attribute<double>(signal_node, "roll"),
                                        try_get_attribute<std::string>(signal_node, "type", false, {"-1", "none"}),
                                        try_get_attribute<std::string>(signal_node, "subtype", false, {"-1", "none"}),
                                        try_get_attribute<std::string>(signal_node, "name"),
                                        try_get_attribute<std::string>(signal_node, "unit"),
                                        try_get_attribute<std::string>(signal_node, "text"),
                                        try_get_attribute<std::string>(signal_node, "country"));
                }
                catch (const std::exception& ex)
                {
                    result.errors.push_back({signal_node, ex.what()});
                    continue;
                }
                road_signal->xml_offset = signal_node.offset_debug();
                parse_validities(signal_node, road_signal->validities);

                for (const pugi::xml_node dependency_node : signal_node.children("dependency"))
                {
                    road_signal->dependencies.emplace_back(dependency_node.attribute("id").as_string(""),
                                                           try_get_attribute<std::string>(dependency_node, "type"));
                    road_signal->dependencies.back().xml_offset = dependency_node.offset_debug();
                }

                for (const pugi::xml_node reference_node : signal_node.children("reference"))
                {
                    try
                    {
                        const auto element_type = try_get_enum<RoadSignalReference::ElementType>(reference_node, "elementType");
                        require_or_throw(
                            element_type.has_value(), "reference elementType '{}' invalid", reference_node.attribute("elementType").value());
                        road_signal->references.emplace_back(reference_node.attribute("elementId").as_string(""),
                                                             *element_type,
                                                             try_get_attribute<std::string>(reference_node, "type"));
                        road_signal->references.back().xml_offset = reference_node.offset_debug();
                    }
                    catch (const std::exception& ex)
                    {
                        result.errors.push_back({reference_node, ex.what()});
                    }
                }

                road->id_to_signal.emplace(*signal_id, std::move(*road_signal));
            }

            for (const pugi::xml_node signal_ref_node : signals_node.children("signalReference"))
            {
                try
                {
                    SignalReference& signal_reference = road->signal_references.emplace_back(
                        signal_ref_node.attribute("id").as_string(""),
                        try_get_attribute<double>(signal_ref_node, "s").value_or(NAN),
                        try_get_attribute<double>(signal_ref_node, "t").value_or(NAN),
                        try_get_orientation(signal_ref_node, "orientation").value_or(RoadObject::Orientation::None));
                    signal_reference.xml_offset = signal_ref_node.offset_debug();
                    parse_validities(signal_ref_node, signal_reference.validities);
                }
                catch (const std::exception& ex)
                {
                    result.errors.push_back({signal_ref_node, ex.what()});
                }
            }
        }

        if (const pugi::xml_node surface_node = road_node.child("surface"))
            result.errors.push_back({surface_node, "<surface> is not supported"});
        if (const pugi::xml_node railroad_node = road_node.child("railroad"))
            result.errors.push_back({railroad_node, "<railroad> is not supported"});

        this->id_to_road.emplace(road->id, std::move(*road));
    }

    if (const pugi::xml_node controller_node = odr_node.child("controller"))
        result.errors.push_back({controller_node, "<controller> is not supported"});

    // Junctions
    for (const pugi::xml_node junction_node : odr_node.children("junction"))
    {
        const std::optional<std::string> junction_id = try_get_attribute<std::string>(junction_node, "id");
        if (!junction_id)
        {
            result.errors.push_back({junction_node, "required attribute 'id' is missing"});
            continue;
        }
        if (this->id_to_junction.find(*junction_id) != this->id_to_junction.end())
        {
            result.errors.push_back({junction_node, "attribute 'id' has a duplicate value"});
            continue;
        }

        std::optional<Junction> junction;
        try
        {
            junction.emplace(
                *junction_id, try_get_attribute<std::string>(junction_node, "name"), try_get_enum<Junction::Type>(junction_node, "type"));
        }
        catch (const std::exception& ex)
        {
            result.errors.push_back({junction_node, ex.what()});
            continue;
        }
        junction->xml_offset = junction_node.offset_debug();

        if (const pugi::xml_node surface_node = junction_node.child("surface"))
            result.errors.push_back({surface_node, "<surface> is not supported"});

        for (const pugi::xml_node connection_node : junction_node.children("connection"))
        {
            if (connection_node.attribute("connectionMaster"))
                result.errors.push_back({connection_node, "attribute 'connectionMaster' is not supported"});

            const std::optional<std::string> conn_id = try_get_attribute<std::string>(connection_node, "id");
            if (!conn_id)
            {
                result.errors.push_back({connection_node, "required attribute 'id' is missing"});
                continue;
            }
            if (junction->id_to_connection.find(*conn_id) != junction->id_to_connection.end())
            {
                result.errors.push_back({connection_node, "attribute 'id' has a duplicate value"});
                continue;
            }

            std::optional<JunctionConnection> connection;
            try
            {
                const auto linked_road = try_get_attribute<std::string>(connection_node, "linkedRoad");
                require_or_throw(linked_road.has_value() == (junction->type == Junction::Type::Direct),
                                 "linkedRoad is required for direct junctions only");
                connection.emplace(*conn_id,
                                   try_get_attribute<std::string>(connection_node, "incomingRoad", false, "-1"),
                                   try_get_attribute<std::string>(connection_node, "connectingRoad"),
                                   try_get_enum<JunctionConnection::ContactPoint>(connection_node, "contactPoint"),
                                   try_get_enum<JunctionConnection::Type>(connection_node, "type"),
                                   linked_road);
            }
            catch (const std::exception& ex)
            {
                result.errors.push_back({connection_node, ex.what()});
                continue;
            }
            connection->xml_offset = connection_node.offset_debug();

            for (const bool is_predecessor : {true, false})
            {
                const pugi::xml_node next_link_node = is_predecessor ? connection_node.child("predecessor") : connection_node.child("successor");
                if (!next_link_node)
                    continue;

                std::optional<RoadLink>& link = is_predecessor ? connection->predecessor : connection->successor;
                try
                {
                    const std::optional<RoadLink::Type> element_type = try_get_enum<RoadLink::Type>(next_link_node, "elementType");
                    require_or_throw((bool)element_type, "link elementType '{}' invalid", next_link_node.attribute("elementType").as_string(""));
                    link.emplace(next_link_node.attribute("elementId").as_string(""),
                                 *element_type,
                                 try_get_enum<RoadLink::ContactPoint>(next_link_node, "contactPoint"),
                                 try_get_attribute<double>(next_link_node, "elementS"),
                                 try_get_element_dir(next_link_node, "elementDir"));
                }
                catch (const std::exception& ex)
                {
                    result.errors.push_back({next_link_node, ex.what()});
                    continue;
                }
                link->xml_offset = next_link_node.offset_debug();
            }

            const JunctionConnection::Type junction_conn_type = connection->type.value_or(JunctionConnection::Type::Default);
            if (junction_conn_type == JunctionConnection::Type::Virtual)
            {
                // v1.5 §5.5.1: predecessor and successor must be defined explicitly as child nodes.
                if (!connection->predecessor || !connection->successor)
                {
                    result.errors.push_back({connection_node, "a virtual connection requires predecessor and successor"});
                    continue;
                }
                // v1.5 §5.5.1.1–2: both links may reference roads only.
                if (connection->predecessor->element_type != RoadLink::Type::Road || connection->successor->element_type != RoadLink::Type::Road)
                {
                    result.errors.push_back({connection_node, "virtual connection predecessor and successor must reference roads"});
                    continue;
                }
            }

            for (const pugi::xml_node lane_link_node : connection_node.children("laneLink"))
            {
                const std::optional<int> from_lane = try_get_attribute<int>(lane_link_node, "from");
                const std::optional<int> to_lane = try_get_attribute<int>(lane_link_node, "to");
                if (!from_lane || !to_lane)
                {
                    result.errors.push_back({lane_link_node, "attributes 'from' and 'to' are required"});
                    continue;
                }
                connection->lane_links.emplace_back(*from_lane, *to_lane);
                connection->lane_links.back().xml_offset = lane_link_node.offset_debug();
            }

            junction->id_to_connection.emplace(*conn_id, std::move(*connection));
        }

        const std::size_t num_conns = junction->id_to_connection.size();
        if (num_conns == 0)
            result.errors.push_back({junction_node, "no connections found"});

        for (const pugi::xml_node priority_node : junction_node.children("priority"))
        {
            const std::optional<std::string> prio_high = try_get_attribute<std::string>(priority_node, "high");
            const std::optional<std::string> prio_low = try_get_attribute<std::string>(priority_node, "low");

            if (!prio_low || !prio_high)
            {
                result.errors.push_back({priority_node, "attributes 'low' and 'high' are required"});
                continue;
            }

            const auto high_prio_iter = id_to_road.find(*prio_high);
            const auto low_prio_iter = id_to_road.find(*prio_low);
            if (high_prio_iter == id_to_road.end() || low_prio_iter == id_to_road.end())
            {
                const auto& missing_id = high_prio_iter == id_to_road.end() ? *prio_high : *prio_low;
                result.errors.push_back({priority_node, fmt::format("road '{}' not found", missing_id)});
                continue;
            }
            junction->priorities.emplace_back(*prio_high, *prio_low);
            junction->priorities.back().xml_offset = priority_node.offset_debug();
        }

        for (const pugi::xml_node controller_node : junction_node.children("controller"))
        {
            const std::optional<std::string> controller_id = try_get_attribute<std::string>(controller_node, "id");
            if (!controller_id)
            {
                result.errors.push_back({controller_node, "required attribute 'id' is missing"});
                continue;
            }
            if (junction->id_to_controller.find(*controller_id) != junction->id_to_controller.end())
            {
                result.errors.push_back({controller_node, "attribute 'id' has a duplicate value"});
                continue;
            }

            std::optional<JunctionController> junction_controller;
            try
            {
                junction_controller.emplace(
                    *controller_id, try_get_attribute<std::string>(controller_node, "type"), try_get_attribute<int64_t>(controller_node, "sequence"));
            }
            catch (const std::exception& ex)
            {
                result.errors.push_back({controller_node, ex.what()});
                continue;
            }
            junction_controller->xml_offset = controller_node.offset_debug();

            junction->id_to_controller.emplace(*controller_id, std::move(*junction_controller));
        }
        this->id_to_junction.emplace(*junction_id, std::move(*junction));
    }

    if (const pugi::xml_node junction_group_node = odr_node.child("junctionGroup"))
        result.errors.push_back({junction_group_node, "<junctionGroup> is not supported"});
    if (const pugi::xml_node station_node = odr_node.child("station"))
        result.errors.push_back({station_node, "<station> is not supported"});

    set_node_parents();
    return result;
}

std::string OpenDriveMap::get_version() const
{
    if (!this->header.rev_major || !this->header.rev_minor)
        return "";
    return fmt::format("{}.{}", *this->header.rev_major, *this->header.rev_minor);
}

void OpenDriveMap::reset()
{
    *this = OpenDriveMap{};
}

void OpenDriveMap::set_node_parents()
{
    set_parent(nullptr);
    header.set_parent(this);
    if (header.offset)
        header.offset->set_parent(&header);
    for (auto& [_, road] : id_to_road)
    {
        road.set_parent(this);
        if (road.predecessor)
            road.predecessor->set_parent(&road);
        if (road.successor)
            road.successor->set_parent(&road);
        for (auto& [_, speed] : road.s_to_speed)
            speed.set_parent(&road);
        for (auto& [_, lane_section] : road.s_to_lane_section)
        {
            lane_section.set_parent(&road);
            for (auto& [_, lane] : lane_section.id_to_lane)
            {
                lane.set_parent(&lane_section);
                for (auto& [_, height] : lane.s_to_height_offset)
                    height.set_parent(&lane);
                for (auto& [_, material] : lane.s_to_material)
                    material.set_parent(&lane);
                for (auto& [_, speed] : lane.s_to_speed)
                    speed.set_parent(&lane);
                for (auto& [_, access] : lane.s_to_access)
                    access.set_parent(&lane);
                for (auto& [_, rule] : lane.s_to_rule)
                    rule.set_parent(&lane);
                for (auto& [_, road_mark] : lane.s_to_road_mark)
                {
                    road_mark.set_parent(&lane);
                    if (road_mark.type_elem)
                    {
                        road_mark.type_elem->set_parent(&road_mark);
                        for (RoadMarkLine& line : road_mark.type_elem->lines)
                            line.set_parent(&*road_mark.type_elem);
                    }
                    if (road_mark.explicit_elem)
                    {
                        road_mark.explicit_elem->set_parent(&road_mark);
                        for (RoadMarkLine& line : road_mark.explicit_elem->lines)
                            line.set_parent(&*road_mark.explicit_elem);
                    }
                }
            }
        }
        const auto set_road_child_parents = [](Road& road, auto& child)
        {
            child.set_parent(&road);
            for (Validity& validity : child.validities)
                validity.set_parent(&child);
        };
        for (auto& [_, object] : road.id_to_object)
        {
            set_road_child_parents(road, object);
            for (RoadObjectRepeat& repeat : object.repeats)
                repeat.set_parent(&object);
            for (RoadObjectOutline& outline : object.outlines)
            {
                outline.set_parent(&object);
                for (RoadObjectCorner& corner : outline.outline)
                    corner.set_parent(&outline);
            }
            for (RoadObjectMaterial& material : object.materials)
                material.set_parent(&object);
        }
        for (ObjectReference& reference : road.object_references)
            set_road_child_parents(road, reference);
        for (Bridge& bridge : road.bridges)
            set_road_child_parents(road, bridge);
        for (Tunnel& tunnel : road.tunnels)
            set_road_child_parents(road, tunnel);
        for (auto& [_, signal] : road.id_to_signal)
        {
            set_road_child_parents(road, signal);
            for (RoadSignalDependency& dependency : signal.dependencies)
                dependency.set_parent(&signal);
            for (RoadSignalReference& reference : signal.references)
                reference.set_parent(&signal);
        }
        for (SignalReference& reference : road.signal_references)
            set_road_child_parents(road, reference);
    }
    for (auto& [_, junction] : id_to_junction)
    {
        junction.set_parent(this);
        for (auto& [_, connection] : junction.id_to_connection)
        {
            connection.set_parent(&junction);
            if (connection.predecessor)
                connection.predecessor->set_parent(&connection);
            if (connection.successor)
                connection.successor->set_parent(&connection);
            for (JunctionLaneLink& lane_link : connection.lane_links)
                lane_link.set_parent(&connection);
        }
        for (JunctionPriority& priority : junction.priorities)
            priority.set_parent(&junction);
        for (auto& [controller_id, controller] : junction.id_to_controller)
            controller.set_parent(&junction);
    }
}

Mesh3D OpenDriveMap::get_mesh(double                    eps,
                              double                    default_object_height,
                              double                    default_object_z_offset,
                              double                    default_object_cube_size,
                              double                    default_signal_width,
                              double                    default_signal_height,
                              double                    default_signal_thickness,
                              bool                      enforce_road_bounds,
                              bool                      extrude_zero_height_lines,
                              std::vector<std::string>* warnings) const
{
    Mesh3D lanes_mesh;
    Mesh3D roadmarks_mesh;
    Mesh3D road_objects_mesh;
    Mesh3D road_signals_mesh;

    for (const auto& [road_id, road] : this->id_to_road)
    {
        for (const auto& [_, lanesec] : road.s_to_lane_section)
        {
            for (const auto& [_, lane] : lanesec.id_to_lane)
            {
                lanes_mesh.add_mesh(lane.get_mesh(eps));

                for (const auto& [_, roadmark] : lane.s_to_road_mark)
                    roadmarks_mesh.add_mesh(roadmark.get_mesh(eps, enforce_road_bounds));
            }
        }

        for (const auto& [_, road_object] : road.id_to_object)
            road_objects_mesh.add_mesh(road_object.get_mesh(eps,
                                                            default_object_height,
                                                            default_object_z_offset,
                                                            default_object_cube_size,
                                                            enforce_road_bounds,
                                                            extrude_zero_height_lines,
                                                            warnings));

        for (const auto& [_, road_signal] : road.id_to_signal)
            road_signals_mesh.add_mesh(
                road_signal.get_mesh(default_signal_width, default_signal_height, default_signal_thickness, enforce_road_bounds, warnings));
    }

    Mesh3D out_mesh;
    out_mesh.add_mesh(lanes_mesh);
    out_mesh.add_mesh(roadmarks_mesh);
    out_mesh.add_mesh(road_objects_mesh);
    out_mesh.add_mesh(road_signals_mesh);
    return out_mesh;
}

RoutingGraph OpenDriveMap::get_routing_graph(RoutingParseResult* result) const
{
    RoutingGraph routing_graph;

    auto add_edge_if_allowed = [&routing_graph](const LaneSection& src_section,
                                                const Lane&        src_lane,
                                                bool               src_want_travel_forward,
                                                double             src_s,
                                                const LaneSection& dst_section,
                                                const Lane&        dst_lane,
                                                bool               dst_want_travel_forward,
                                                double             dst_s) -> void
    {
        if (src_lane.id == 0 || dst_lane.id == 0)
            return;

        if (src_lane.follows_road_direction() != src_want_travel_forward && src_lane.type != Lane::Type::Bidirectional)
            return; // reject edge, would require wrong-way driving
        if (dst_lane.follows_road_direction() != dst_want_travel_forward && dst_lane.type != Lane::Type::Bidirectional)
            return;

        const Road&   src_road = get_parent_or_throw<Road>(src_section);
        const Road&   dst_road = get_parent_or_throw<Road>(dst_section);
        const LaneKey src_key(src_road.id, src_section.s, src_lane.id);
        const LaneKey dst_key(dst_road.id, dst_section.s, dst_lane.id);
        routing_graph.add_edge(RoutingGraphEdge({src_key, src_s, src_want_travel_forward}, {dst_key, dst_s, dst_want_travel_forward}));
    };

    auto get_linked_s = [](const Road& linked_road, const RoadLink& link) -> std::optional<double>
    {
        if (link.contact_point)
            return *link.contact_point == RoadLink::ContactPoint::Start ? 0.0 : linked_road.length;
        if (!link.element_s)
            return std::nullopt;
        const double s = *link.element_s;
        if (!(s >= 0 && s <= linked_road.length)) // s not within road s-range
            return std::nullopt;
        return s;
    };

    // Parse Roads
    for (const auto& [_, road] : id_to_road)
    {
        if (road.junction && id_to_junction.find(*road.junction) == id_to_junction.end() && result)
            result->errors.push_back({&road, fmt::format("junction '{}' not found", *road.junction)});

        for (auto section_iter = road.s_to_lane_section.begin(); section_iter != road.s_to_lane_section.end(); ++section_iter)
        {
            const LaneSection& lane_section = section_iter->second;
            const double       s_section_end = lane_section.get_end();
            const auto         next_section = std::next(section_iter);
            for (const auto& [lane_id, lane] : lane_section.id_to_lane)
                routing_graph.lane_key_to_end_s[{road.id, lane_section.s, lane_id}] = s_section_end;

            for (const bool successor : {false, true})
            {
                double             linked_road_s = 0.0;
                const LaneSection* linked_lane_section = nullptr;
                bool               linked_enter_at_start = successor;

                const bool is_lane_sec_at_road_boundary =
                    successor ? std::next(section_iter) == road.s_to_lane_section.end() : section_iter == road.s_to_lane_section.begin();
                if (is_lane_sec_at_road_boundary)
                {
                    const std::optional<RoadLink>& road_link = successor ? road.successor : road.predecessor;
                    if (!road_link || road_link->element_type != RoadLink::Type::Road)
                        continue;
                    if (road_link->contact_point)
                        linked_enter_at_start = *road_link->contact_point == RoadLink::ContactPoint::Start;
                    else // virtual junction
                    {
                        if (successor)
                            linked_enter_at_start = road_link->element_dir == RoadLink::ElementDir::Positive;
                        else
                            linked_enter_at_start = road_link->element_dir == RoadLink::ElementDir::Negative;
                    }

                    const auto linked_road_iter = id_to_road.find(road_link->element_id);
                    if (linked_road_iter != id_to_road.end())
                    {
                        const Road& linked_road = linked_road_iter->second;
                        const auto  resolved_s = get_linked_s(linked_road, *road_link);
                        if (resolved_s)
                        {
                            linked_road_s = *resolved_s;
                            linked_lane_section = linked_road.get_lane_section(linked_road_s, !linked_enter_at_start);
                        }
                    }
                    if (!linked_lane_section)
                    {
                        if (result)
                            result->errors.push_back({&*road_link, "could not get lane section of linked road"});
                        continue;
                    }
                }
                else
                {
                    linked_lane_section = successor ? &next_section->second : &std::prev(section_iter)->second;
                    linked_road_s = successor ? s_section_end : lane_section.s;
                }

                for (const auto& [_, lane] : lane_section.id_to_lane)
                {
                    for (const int connected_lane_id : successor ? lane.successors : lane.predecessors)
                    {
                        const auto connected_lane_iter = linked_lane_section->id_to_lane.find(connected_lane_id);
                        if (connected_lane_iter == linked_lane_section->id_to_lane.end())
                        {
                            if (result)
                                result->errors.push_back({&lane, fmt::format("linked lane {} not found in linked lane section", connected_lane_id)});
                            continue;
                        }
                        const Lane& linked_lane = connected_lane_iter->second;
                        add_edge_if_allowed(lane_section,
                                            lane,
                                            successor,
                                            successor ? s_section_end : lane_section.s,
                                            *linked_lane_section,
                                            linked_lane,
                                            linked_enter_at_start,
                                            linked_road_s);
                        add_edge_if_allowed(*linked_lane_section,
                                            linked_lane,
                                            !linked_enter_at_start,
                                            linked_road_s,
                                            lane_section,
                                            lane,
                                            !successor,
                                            successor ? s_section_end : lane_section.s);
                    }
                }
            }
        }
    }

    // Parse Junctions
    for (const auto& [junc_id, junction] : id_to_junction)
    {
        for (const auto& [_, junc_conn] : junction.id_to_connection)
        {
            std::optional<RoadLink> src_rlink;
            std::optional<RoadLink> dst_rlink;

            const JunctionConnection::Type junction_conn_type = junc_conn.type.value_or(JunctionConnection::Type::Default);
            if (junction_conn_type == JunctionConnection::Type::Default)
            {
                if (!junc_conn.incoming_road)
                    continue;
                const auto  road_in_iter = id_to_road.find(*junc_conn.incoming_road);
                const auto& target_road = junc_conn.linked_road ? *junc_conn.linked_road : *junc_conn.connecting_road;
                const auto  road_conn_iter = id_to_road.find(target_road);
                if (road_in_iter == id_to_road.end() || road_conn_iter == id_to_road.end())
                {
                    if (result)
                        result->errors.push_back({&junc_conn, "incoming or connecting road not found"});
                    continue;
                }

                const Road& conn_road = road_conn_iter->second;
                dst_rlink.emplace(conn_road.id, RoadLink::Type::Road, junc_conn.contact_point);

                const Road& in_road = road_in_iter->second;
                const auto& rlink = junc_conn.contact_point == JunctionConnection::ContactPoint::Start ? conn_road.predecessor : conn_road.successor;
                if (junc_conn.connecting_road && rlink && rlink->element_type == RoadLink::Type::Road && in_road.id == rlink->element_id)
                {
                    src_rlink = rlink;
                    if (junc_conn.contact_point == JunctionConnection::ContactPoint::End && src_rlink->element_dir) // ctor requires contactPoint
                        src_rlink->element_dir = !*src_rlink->element_dir;
                }
                else // fallback for missing/malformed connectingRoad link (wrong type or incomingRoad id) -> infer from incomingRoad's links
                {
                    const bool junction_is_predecessor = in_road.predecessor && in_road.predecessor->element_type == RoadLink::Type::Junction &&
                                                         in_road.predecessor->element_id == junc_id;
                    const bool junction_is_successor =
                        in_road.successor && in_road.successor->element_type == RoadLink::Type::Junction && in_road.successor->element_id == junc_id;
                    if (junction_is_predecessor != junction_is_successor)
                    {
                        const RoadLink::ContactPoint con_pt = junction_is_predecessor ? RoadLink::ContactPoint::Start : RoadLink::ContactPoint::End;
                        src_rlink.emplace(in_road.id, RoadLink::Type::Road, con_pt);
                    }
                }
                if (!src_rlink)
                {
                    if (result)
                        result->errors.push_back({&junc_conn, fmt::format("could not get contact point for incoming road '{}'", in_road.id)});
                    continue;
                }
            }
            else
            {
                src_rlink = junc_conn.predecessor;
                dst_rlink = junc_conn.successor;
            }

            const bool src_forward = src_rlink->contact_point ? *src_rlink->contact_point == RoadLink::ContactPoint::End
                                                              : src_rlink->element_dir == RoadLink::ElementDir::Positive;
            const bool dst_forward = dst_rlink->contact_point ? *dst_rlink->contact_point == RoadLink::ContactPoint::Start
                                                              : dst_rlink->element_dir == RoadLink::ElementDir::Positive;

            const auto         src_road_iter = id_to_road.find(src_rlink->element_id);
            const auto         dst_road_iter = id_to_road.find(dst_rlink->element_id);
            const auto         src_s = src_road_iter == id_to_road.end() ? std::nullopt : get_linked_s(src_road_iter->second, *src_rlink);
            const auto         dst_s = dst_road_iter == id_to_road.end() ? std::nullopt : get_linked_s(dst_road_iter->second, *dst_rlink);
            const LaneSection* src_lanesec = nullptr;
            const LaneSection* dst_lanesec = nullptr;
            if (src_s)
                src_lanesec = src_road_iter->second.get_lane_section(*src_s, src_forward);
            if (dst_s)
                dst_lanesec = dst_road_iter->second.get_lane_section(*dst_s, !dst_forward);
            if (!src_lanesec || !dst_lanesec)
            {
                if (result)
                    result->errors.push_back({&junc_conn, "incoming or connecting lane section could not be resolved"});
                continue;
            }

            const bool is_direct = junc_conn.linked_road.has_value();
            const auto add_lane_link = [&](const Lane& src_lane, const Lane& dst_lane)
            {
                add_edge_if_allowed(*src_lanesec, src_lane, src_forward, *src_s, *dst_lanesec, dst_lane, dst_forward, *dst_s);
                if (is_direct)
                    add_edge_if_allowed(*dst_lanesec, dst_lane, !dst_forward, *dst_s, *src_lanesec, src_lane, !src_forward, *src_s);
            };

            for (const JunctionLaneLink& lane_link : junc_conn.lane_links)
            {
                auto src_lane_iter = src_lanesec->id_to_lane.find(lane_link.from);
                auto dst_lane_iter = dst_lanesec->id_to_lane.find(lane_link.to);
                if (src_lane_iter == src_lanesec->id_to_lane.end() || dst_lane_iter == dst_lanesec->id_to_lane.end())
                {
                    if (result)
                        result->errors.push_back({&lane_link, "from or to lane not found"});
                    continue;
                }
                add_lane_link(src_lane_iter->second, dst_lane_iter->second);
            }

            // v1.4, §5.5.1.1: if link omitted "all incoming lanes are linked to lanes with identical IDs on the connecting road"
            if (junc_conn.lane_links.empty())
            {
                for (const auto& [lane_id, lane] : src_lanesec->id_to_lane)
                {
                    const auto dst_lane_iter = dst_lanesec->id_to_lane.find(lane_id);
                    if (lane_id == 0 || dst_lane_iter == dst_lanesec->id_to_lane.end())
                        continue;
                    add_lane_link(lane, dst_lane_iter->second);
                }
            }
        }
    }

    return routing_graph;
}

} // namespace odr
