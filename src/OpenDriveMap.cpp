#include "libodr/OpenDriveMap.h"
#include "fmt/format.h"
#include "libodr/Geometries/Arc.h"
#include "libodr/Geometries/CubicSpline.h"
#include "libodr/Geometries/Line.h"
#include "libodr/Geometries/ParamPoly3.h"
#include "libodr/Geometries/RoadGeometry.h"
#include "libodr/Geometries/Spiral.h"
#include "libodr/Junction.h"
#include "libodr/Lane.h"
#include "libodr/LaneSection.h"
#include "libodr/LaneValidity.h"
#include "libodr/Math.hpp"
#include "libodr/RefLine.h"
#include "libodr/Road.h"
#include "libodr/RoadMark.h"
#include "libodr/RoadObject.h"
#include "libodr/RoadSignal.h"
#include "libodr/Utils.hpp"

#include <algorithm>
#include <climits>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <initializer_list>
#include <iterator>
#include <memory>
#include <optional>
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
            this->header.offset.emplace(offset_node.attribute("x").as_double(NAN),
                                        offset_node.attribute("y").as_double(NAN),
                                        offset_node.attribute("z").as_double(NAN),
                                        offset_node.attribute("hdg").as_double(NAN));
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
                         road_node.attribute("length").as_double(NAN),
                         road_node.attribute("junction").as_string("-1"), // -1 for none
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
            if (next_link_node)
            {
                std::optional<RoadLink> link;
                try
                {
                    link.emplace(next_link_node.attribute("elementId").as_string(""),
                                 next_link_node.attribute("elementType").as_string(""),
                                 try_get_enum<RoadLink::ContactPoint>(next_link_node, "contactPoint"));
                }
                catch (const std::exception& ex)
                {
                    result.errors.push_back({next_link_node, ex.what()});
                    continue;
                }
                link->xml_offset = next_link_node.offset_debug();

                std::optional<RoadLink>& road_link = is_predecessor ? road->predecessor : road->successor;
                road_link = link;
            }
        }
        if (const pugi::xml_node neighbor_node = link_node.child("neighbor"))
            result.errors.push_back({neighbor_node, "element <neighbor> is not supported"});

        // parse road type and speed
        for (const pugi::xml_node road_type_node : road_node.children("type"))
        {
            const double      s = road_type_node.attribute("s").as_double(NAN);
            const std::string type = road_type_node.attribute("type").as_string("");
            if (s < 0)
            {
                result.errors.push_back({road_type_node, "s must be greater than or equal to 0"});
                continue;
            }
            road->s_to_type[s] = type;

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
            const double s = geometry_hdr_node.attribute("s").as_double(NAN);
            double       hdg = geometry_hdr_node.attribute("hdg").as_double(NAN);
            const double length = geometry_hdr_node.attribute("length").as_double(NAN);
            double       x = geometry_hdr_node.attribute("x").as_double(NAN);
            double       y = geometry_hdr_node.attribute("y").as_double(NAN);

            if (this->header.offset)
            {
                const double cos_hdg = std::cos(this->header.offset->hdg);
                const double sin_hdg = std::sin(this->header.offset->hdg);
                const double x_world = x * cos_hdg - y * sin_hdg + this->header.offset->x;
                y = x * sin_hdg + y * cos_hdg + this->header.offset->y;
                x = x_world;
                hdg += this->header.offset->hdg;
            }

            const pugi::xml_node geometry_node = geometry_hdr_node.first_child();
            const std::string    geometry_type = geometry_node.name();
            try
            {
                if (geometry_type == "line")
                {
                    road->ref_line.s_to_geometry[s] = std::make_unique<Line>(s, x, y, hdg, length);
                }
                else if (geometry_type == "spiral")
                {
                    const double curv_start = geometry_node.attribute("curvStart").as_double(NAN);
                    const double curv_end = geometry_node.attribute("curvEnd").as_double(NAN);
                    if (!fix_spiral_edge_cases)
                    {
                        road->ref_line.s_to_geometry[s] = std::make_unique<Spiral>(s, x, y, hdg, length, curv_start, curv_end);
                    }
                    else
                    {
                        if (std::abs(curv_start) < 1e-6 && std::abs(curv_end) < 1e-6)
                        {
                            // In effect a line
                            road->ref_line.s_to_geometry[s] = std::make_unique<Line>(s, x, y, hdg, length);
                        }
                        else if (std::abs(curv_end - curv_start) < 1e-6)
                        {
                            // In effect an arc
                            road->ref_line.s_to_geometry[s] = std::make_unique<Arc>(s, x, y, hdg, length, curv_start);
                        }
                        else
                        {
                            // True spiral
                            road->ref_line.s_to_geometry[s] = std::make_unique<Spiral>(s, x, y, hdg, length, curv_start, curv_end);
                        }
                    }
                }
                else if (geometry_type == "arc")
                {
                    const double curvature = geometry_node.attribute("curvature").as_double(NAN);
                    road->ref_line.s_to_geometry[s] = std::make_unique<Arc>(s, x, y, hdg, length, curvature);
                }
                else if (geometry_type == "paramPoly3")
                {
                    const std::optional<ParamPoly3::PRange> p_range_geom = try_get_enum<ParamPoly3::PRange>(geometry_node, "pRange");
                    const std::optional<ParamPoly3::PRange> p_range_hdr = try_get_enum<ParamPoly3::PRange>(geometry_hdr_node, "pRange");

                    // pRange from <paramPoly3> takes precedence over <geometry, default to 'normalized'
                    const ParamPoly3::PRange p_range = p_range_geom ? *p_range_geom : p_range_hdr.value_or(ParamPoly3::PRange::Normalized);
                    road->ref_line.s_to_geometry[s] = std::make_unique<ParamPoly3>(s,
                                                                                   x,
                                                                                   y,
                                                                                   hdg,
                                                                                   length,
                                                                                   geometry_node.attribute("aU").as_double(NAN),
                                                                                   geometry_node.attribute("bU").as_double(NAN),
                                                                                   geometry_node.attribute("cU").as_double(NAN),
                                                                                   geometry_node.attribute("dU").as_double(NAN),
                                                                                   geometry_node.attribute("aV").as_double(NAN),
                                                                                   geometry_node.attribute("bV").as_double(NAN),
                                                                                   geometry_node.attribute("cV").as_double(NAN),
                                                                                   geometry_node.attribute("dV").as_double(NAN),
                                                                                   p_range);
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
        }
        if (road->ref_line.s_to_geometry.empty())
        {
            result.errors.push_back({plan_view_node ? plan_view_node : road_node, "no road geometries found"});
            invalid_geometry = true;
        }
        if (invalid_geometry)
            continue; // discard road

        std::map<std::string /*x path query*/, CubicProfile&> cubic_profile_fields{
            {".//elevationProfile//elevation", road->ref_line.elevation_profile}, {".//lanes//laneOffset", road->lane_offset}};
        if (with_lateral_profile)
            cubic_profile_fields.insert({".//lateralProfile//superelevation", road->superelevation});

        // parse elevation profiles, lane offsets, superelevation
        bool invalid_cubic = false;
        for (auto& [xpath_query_str, cubic_profile] : cubic_profile_fields)
        {
            pugi::xpath_node_set xnodes = road_node.select_nodes(xpath_query_str.c_str());
            for (pugi::xpath_node xnode : xnodes)
            {
                const pugi::xml_node node = xnode.node();
                const double         s = node.attribute("s").as_double(NAN);

                std::optional<CubicPoly> cubic_poly;
                try
                {
                    require_or_throw(s >= 0, "s must be greater than or equal to 0 (got {})", s);
                    cubic_poly.emplace(node.attribute("a").as_double(NAN),
                                       node.attribute("b").as_double(NAN),
                                       node.attribute("c").as_double(NAN),
                                       node.attribute("d").as_double(NAN),
                                       s);
                }
                catch (const std::exception& ex)
                {
                    result.errors.push_back({node, ex.what()});
                    invalid_cubic = true;
                    continue;
                }

                cubic_profile.s_to_poly.emplace(s, *cubic_poly);
            }
        }
        if (invalid_cubic)
            continue; // discard road

        if (this->header.offset && this->header.offset->z != 0)
        {
            CubicProfile z_offset;
            z_offset.s_to_poly.emplace(0.0, CubicPoly(this->header.offset->z, 0, 0, 0));
            road->ref_line.elevation_profile = road->ref_line.elevation_profile.add(z_offset);
        }

        // parse crossfall - has extra attribute side
        const pugi::xml_node lateral_profile_node = road_node.child("lateralProfile");
        if (with_lateral_profile)
        {
            for (const pugi::xml_node crossfall_node : lateral_profile_node.children("crossfall"))
            {
                const double s = crossfall_node.attribute("s").as_double(NAN);

                std::optional<CubicPoly> crossfall_poly;
                try
                {
                    require_or_throw(s >= 0, "s must be greater than or equal to 0 (got {})", s);
                    crossfall_poly.emplace(crossfall_node.attribute("a").as_double(NAN),
                                           crossfall_node.attribute("b").as_double(NAN),
                                           crossfall_node.attribute("c").as_double(NAN),
                                           crossfall_node.attribute("d").as_double(NAN),
                                           s);
                }
                catch (const std::exception& ex)
                {
                    result.errors.push_back({crossfall_node, ex.what()});
                    continue;
                }

                const std::optional<Crossfall::Side> side = try_get_enum<Crossfall::Side>(crossfall_node, "side");
                road->crossfall.records.insert_or_assign(
                    s, Crossfall::Record{*crossfall_poly, side.value_or(Crossfall::Side::Both)}); // default to 'both'
            }

            if (const pugi::xml_node shape_node = lateral_profile_node.child("shape"))
                result.errors.push_back({shape_node, "element <shape> is not supported"});
        }

        // parse road lane sections and lanes
        bool invalid_lane_section = false;
        for (const pugi::xml_node lane_section_node : road_node.child("lanes").children("laneSection"))
        {
            if (lane_section_node.attribute("singleSide").as_bool())
                result.errors.push_back({lane_section_node, "'singleSide' lane sections are not supported"});

            std::optional<LaneSection> lane_section;
            try
            {
                lane_section.emplace(lane_section_node.attribute("s").as_double(NAN));
            }
            catch (const std::exception& ex)
            {
                result.errors.push_back({lane_section_node, ex.what()});
                invalid_lane_section = true;
                continue;
            }
            lane_section->xml_offset = lane_section_node.offset_debug();

            for (const pugi::xpath_node lane_xpath_node : lane_section_node.select_nodes(".//lane"))
            {
                const pugi::xml_node     lane_node = lane_xpath_node.node();
                const std::optional<int> lane_id = try_get_attribute<int>(lane_node, "id");
                if (!lane_id)
                {
                    result.errors.push_back({lane_node, "required attribute 'id' is missing"});
                    continue;
                }
                if (lane_section->id_to_lane.find(*lane_id) != lane_section->id_to_lane.end())
                {
                    result.errors.push_back({lane_node, "attribute 'id' has a duplicate value"});
                    continue;
                }

                if (const pugi::xml_node border_node = lane_node.child("border"))
                    result.errors.push_back({border_node, "element <border> is not supported"});

                Lane& lane =
                    lane_section->id_to_lane
                        .emplace(*lane_id,
                                 Lane(*lane_id, try_get_attribute<std::string>(lane_node, "type"), try_get_attribute<bool>(lane_node, "level")))
                        .first->second;
                lane.xml_offset = lane_node.offset_debug();

                if (const pugi::xml_attribute id_attr = lane_node.child("link").child("predecessor").attribute("id"))
                    lane.predecessor = id_attr.as_int();
                if (const pugi::xml_attribute id_attr = lane_node.child("link").child("successor").attribute("id"))
                    lane.successor = id_attr.as_int();

                for (const pugi::xml_node lane_width_node : lane_node.children("width"))
                {
                    const double s_offset = lane_width_node.attribute("sOffset").as_double(NAN);

                    std::optional<CubicPoly> width_poly;
                    try
                    {
                        require_or_throw(s_offset >= 0, "sOffset must be greater than or equal to 0 (got {})", s_offset);
                        width_poly.emplace(lane_width_node.attribute("a").as_double(NAN),
                                           lane_width_node.attribute("b").as_double(NAN),
                                           lane_width_node.attribute("c").as_double(NAN),
                                           lane_width_node.attribute("d").as_double(NAN),
                                           lane_section->s + s_offset);
                    }
                    catch (const std::exception& ex)
                    {
                        result.errors.push_back({lane_width_node, ex.what()});
                        invalid_lane_section = true;
                        continue;
                    }

                    // OpenDRIVE Format Specification, Rev. 1.4, 3.3.1 General:
                    // "The reference line itself is defined as lane zero and must not have a width entry (i.e. its width must always be 0.0)."
                    if (lane_id == 0 && !width_poly->is_zero())
                    {
                        result.errors.push_back({lane_width_node, "width must be 0 for lane 0"});
                        width_poly->set_zero();
                    }

                    lane.lane_width.s_to_poly.emplace(lane_section->s + s_offset, *width_poly);
                }

                if (with_lane_height)
                {
                    for (const pugi::xml_node lane_height_node : lane_node.children("height"))
                    {
                        std::optional<HeightOffset> height_offset;
                        try
                        {
                            height_offset.emplace(lane_height_node.attribute("sOffset").as_double(NAN),
                                                  lane_height_node.attribute("inner").as_double(NAN),
                                                  lane_height_node.attribute("outer").as_double(NAN)

                            );
                        }
                        catch (const std::exception& ex)
                        {
                            result.errors.push_back({lane_height_node, ex.what()});
                            continue;
                        }
                        height_offset->xml_offset = lane_height_node.offset_debug();
                        lane.s_to_height_offset.emplace(lane_section->s + height_offset->s_offset, *height_offset);
                    }
                }

                for (const pugi::xml_node roadmark_node : lane_node.children("roadMark"))
                {
                    std::optional<RoadMark> roadmark;
                    try
                    {
                        roadmark.emplace(roadmark_node.attribute("sOffset").as_double(NAN),
                                         roadmark_node.attribute("type").as_string(""),
                                         roadmark_node.attribute("color").as_string(""),
                                         try_get_attribute<double>(roadmark_node, "width"),
                                         try_get_attribute<double>(roadmark_node, "height", treat_value_zero_as_missing),
                                         try_get_attribute<std::string>(roadmark_node, "weight"),
                                         try_get_attribute<std::string>(roadmark_node, "material"),
                                         try_get_attribute<std::string>(roadmark_node, "laneChange"));
                    }
                    catch (const std::exception& ex)
                    {
                        result.errors.push_back({roadmark_node, ex.what()});
                        continue;
                    }
                    roadmark->xml_offset = roadmark_node.offset_debug();

                    if (const pugi::xml_node roadmark_type_node = roadmark_node.child("type"))
                    {
                        std::optional<RoadMarkType> roadmark_type;
                        try
                        {
                            roadmark_type.emplace(roadmark_type_node.attribute("name").as_string(""),
                                                  try_get_attribute<double>(roadmark_type_node, "width", treat_value_zero_as_missing));
                        }
                        catch (const std::exception& ex)
                        {
                            result.errors.push_back({roadmark_type_node, ex.what()});
                        }

                        if (roadmark_type)
                        {
                            roadmark_type->xml_offset = roadmark_type_node.offset_debug();
                            for (const pugi::xml_node roadmarks_line_node : roadmark_type_node.children("line"))
                            {
                                std::optional<RoadMarkLine> roadmark_line;
                                try
                                {
                                    roadmark_line.emplace(roadmarks_line_node.attribute("sOffset").as_double(NAN),
                                                          roadmarks_line_node.attribute("tOffset").as_double(NAN),
                                                          roadmarks_line_node.attribute("length").as_double(NAN),
                                                          try_get_attribute<double>(roadmarks_line_node, "width", treat_value_zero_as_missing),
                                                          try_get_attribute<double>(roadmarks_line_node, "space"),
                                                          try_get_attribute<std::string>(roadmarks_line_node, "color"),
                                                          try_get_attribute<std::string>(roadmarks_line_node, "rule"));
                                }
                                catch (const std::exception& ex)
                                {
                                    result.errors.push_back({roadmarks_line_node, ex.what()});
                                    continue;
                                }
                                roadmark_line->xml_offset = roadmarks_line_node.offset_debug();

                                roadmark_type->lines.emplace_back(std::move(*roadmark_line));
                            }
                            roadmark->type_elem = roadmark_type;
                        }
                    }

                    lane.s_to_road_mark.emplace(lane_section->s + roadmark->s_offset, std::move(*roadmark));
                }
            }

            if (const std::optional<int> missing_lane_id = find_first_gap_in_keys(lane_section->id_to_lane))
            {
                result.errors.push_back({lane_section_node, fmt::format("lane {} is missing", *missing_lane_id)});
                invalid_lane_section = true;
                continue;
            }

            // derive lane borders from lane widths
            const auto id_lane_iter0 = lane_section->id_to_lane.find(0);
            if (id_lane_iter0 == lane_section->id_to_lane.end())
            {
                result.errors.push_back({lane_section_node, "lane 0 is missing"});
                invalid_lane_section = true;
                continue;
            }

            // iterate from lane #1 towards +inf
            const auto id_lane_iter1 = std::next(id_lane_iter0);
            for (auto iter = id_lane_iter1; iter != lane_section->id_to_lane.end(); iter++)
            {
                if (iter == id_lane_iter1)
                    iter->second.outer_border = iter->second.lane_width;
                else
                    iter->second.outer_border = std::prev(iter)->second.outer_border.add(iter->second.lane_width);
            }

            // iterate from lane #-1 towards -inf
            // "For a reverse iterator r constructed from an iterator i, the relationship &*r == &*(i - 1) is always true"
            // The reverse iterator points to the element that is one before the element referred by the id_lane_iter0!
            const std::map<int, Lane>::reverse_iterator r_id_lane_iter1(id_lane_iter0);
            for (auto r_iter = r_id_lane_iter1; r_iter != lane_section->id_to_lane.rend(); r_iter++)
            {
                if (r_iter == r_id_lane_iter1)
                    r_iter->second.outer_border = r_iter->second.lane_width.negate();
                else
                    r_iter->second.outer_border = std::prev(r_iter)->second.outer_border.add(r_iter->second.lane_width.negate());
            }

            // OpenDRIVE Format Specification, Rev. 1.4, 3.3.2 Lane Offset:
            // "... lane 0 may be offset using a cubic polynom"
            for (auto& id_lane : lane_section->id_to_lane)
                id_lane.second.outer_border = id_lane.second.outer_border.add(road->lane_offset);

            road->s_to_lane_section.emplace(lane_section->s, std::move(*lane_section));
        }
        if (invalid_lane_section)
            continue; // discard road

        // parse road objects
        if (with_road_objects)
        {
            const RoadObjectCorner::Type default_local_outline_type =
                local_road_object_outlines_use_absolute_z ? RoadObjectCorner::Type::Local_AbsZ : RoadObjectCorner::Type::Local_RelZ;

            for (const pugi::xml_node object_node : road_node.child("objects").children("object"))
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
                        road_object->repeats.emplace_back(repeat_node.attribute("s").as_double(NAN),
                                                          repeat_node.attribute("length").as_double(NAN),
                                                          repeat_node.attribute("distance").as_double(NAN),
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
                                                          try_get_attribute<std::string>(outline_node, "laneType"),
                                                          try_get_attribute<bool>(outline_node, "outer"),
                                                          try_get_attribute<bool>(outline_node, "closed"));
                    road_object_outline.xml_offset = outline_node.offset_debug();

                    for (const pugi::xml_node corner_local_node : outline_node.children("cornerLocal"))
                    {
                        double z = corner_local_node.attribute("z").as_double(NAN);
                        if (local_road_object_outlines_use_absolute_z && this->header.offset)
                            z += this->header.offset->z;
                        const Vec3D pt_local{corner_local_node.attribute("u").as_double(NAN), corner_local_node.attribute("v").as_double(NAN), z};
                        try
                        {
                            road_object_outline.outline.emplace_back(pt_local,
                                                                     corner_local_node.attribute("height").as_double(NAN),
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
                        const Vec3D pt_road{corner_road_node.attribute("s").as_double(NAN),
                                            corner_road_node.attribute("t").as_double(NAN),
                                            corner_road_node.attribute("dz").as_double(NAN)};
                        try
                        {
                            road_object_outline.outline.emplace_back(pt_road,
                                                                     corner_road_node.attribute("height").as_double(NAN),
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

                for (const pugi::xml_node validity_node : object_node.children("validity"))
                {
                    const std::optional<int> from_lane = try_get_attribute<int>(validity_node, "fromLane");
                    const std::optional<int> to_lane = try_get_attribute<int>(validity_node, "toLane");

                    if (!from_lane || !to_lane)
                    {
                        result.errors.push_back({validity_node, "attributes 'fromLane' and 'toLane' are required"});
                        continue;
                    }
                    road_object->lane_validities.emplace_back(*from_lane, *to_lane);
                    road_object->lane_validities.back().xml_offset = validity_node.offset_debug();
                }

                road->id_to_object.emplace(*object_id, std::move(*road_object));
            }
        }
        // parse signals
        if (with_road_signals)
        {
            for (const pugi::xml_node signal_node : road_node.child("signals").children("signal"))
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
                                        *road_id,
                                        signal_node.attribute("s").as_double(NAN),
                                        signal_node.attribute("t").as_double(NAN),
                                        signal_node.attribute("zOffset").as_double(0.0), // default to 0, often treated as optional
                                        signal_node.attribute("dynamic").as_bool(),
                                        signal_node.attribute("type").as_string("none"),
                                        signal_node.attribute("subtype").as_string("none"),
                                        try_get_orientation(signal_node, "orientation").value_or(RoadObject::Orientation::None),
                                        try_get_attribute<double>(signal_node, "value"),
                                        try_get_attribute<double>(signal_node, "height"),
                                        try_get_attribute<double>(signal_node, "width"),
                                        try_get_attribute<double>(signal_node, "hOffset"),
                                        try_get_attribute<double>(signal_node, "pitch"),
                                        try_get_attribute<double>(signal_node, "roll"),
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

                for (const pugi::xml_node validity_node : signal_node.children("validity"))
                {
                    if (!(validity_node.attribute("fromLane") && validity_node.attribute("toLane")))
                    {
                        result.errors.push_back({validity_node, "attributes 'fromLane' and 'toLane' are required"});
                        continue;
                    }
                    const int from_lane = validity_node.attribute("fromLane").as_int(INT_MIN);
                    const int to_lane = validity_node.attribute("toLane").as_int(INT_MAX);
                    road_signal->lane_validities.emplace_back(from_lane, to_lane);
                    road_signal->lane_validities.back().xml_offset = validity_node.offset_debug();
                }

                road->id_to_signal.emplace(*signal_id, std::move(*road_signal));
            }
        }

        this->id_to_road.emplace(road->id, std::move(*road));
    }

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

        Junction& junction =
            this->id_to_junction.emplace(*junction_id, Junction(*junction_id, try_get_attribute<std::string>(junction_node, "name"))).first->second;
        junction.xml_offset = junction_node.offset_debug();

        for (const pugi::xml_node connection_node : junction_node.children("connection"))
        {
            const std::optional<std::string> conn_id = try_get_attribute<std::string>(connection_node, "id");
            if (!conn_id)
            {
                result.errors.push_back({junction_node, "required attribute 'id' is missing"});
                continue;
            }
            if (junction.id_to_connection.find(*conn_id) != junction.id_to_connection.end())
            {
                result.errors.push_back({connection_node, "attribute 'id' has a duplicate value"});
                continue;
            }

            JunctionConnection& connection = junction.id_to_connection
                                                 .emplace(*conn_id,
                                                          JunctionConnection(*conn_id,
                                                                             connection_node.attribute("incomingRoad").as_string(""),
                                                                             connection_node.attribute("connectingRoad").as_string(""),
                                                                             connection_node.attribute("contactPoint").as_string("")))
                                                 .first->second;
            connection.xml_offset = connection_node.offset_debug();

            for (const pugi::xml_node lane_link_node : connection_node.children("laneLink"))
            {
                const std::optional<int> from_lane = try_get_attribute<int>(lane_link_node, "from");
                const std::optional<int> to_lane = try_get_attribute<int>(lane_link_node, "to");
                if (!from_lane || !to_lane)
                {
                    result.errors.push_back({lane_link_node, "attributes 'from' and 'to' are required"});
                    continue;
                }
                connection.lane_links.emplace_back(*from_lane, *to_lane);
                connection.lane_links.back().xml_offset = lane_link_node.offset_debug();
            }
        }

        const std::size_t num_conns = junction.id_to_connection.size();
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
            junction.priorities.emplace_back(*prio_high, *prio_low);
            junction.priorities.back().xml_offset = priority_node.offset_debug();
        }

        for (const pugi::xml_node controller_node : junction_node.children("controller"))
        {
            const std::optional<std::string> controller_id = try_get_attribute<std::string>(controller_node, "id");
            if (!controller_id)
            {
                result.errors.push_back({controller_node, "required attribute 'id' is missing"});
                continue;
            }
            if (junction.id_to_controller.find(*controller_id) != junction.id_to_controller.end())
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

            junction.id_to_controller.emplace(*controller_id, std::move(*junction_controller));
        }
    }

    set_node_parents();
    return result;
}

void OpenDriveMap::reset()
{
    *this = OpenDriveMap{};
}

void OpenDriveMap::set_node_parents()
{
    if (header.offset)
        header.offset->set_parent(&header);
    for (auto& [_, road] : id_to_road)
    {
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
                for (auto& [_, road_mark] : lane.s_to_road_mark)
                {
                    road_mark.set_parent(&lane);
                    if (!road_mark.type_elem)
                        continue;
                    RoadMarkType& road_mark_type = *road_mark.type_elem;
                    road_mark_type.set_parent(&road_mark);
                    for (RoadMarkLine& line : road_mark_type.lines)
                        line.set_parent(&road_mark_type);
                }
            }
        }
        for (auto& [_, object] : road.id_to_object)
        {
            object.set_parent(&road);
            for (RoadObjectRepeat& repeat : object.repeats)
                repeat.set_parent(&object);
            for (RoadObjectOutline& outline : object.outlines)
            {
                outline.set_parent(&object);
                for (RoadObjectCorner& corner : outline.outline)
                    corner.set_parent(&outline);
            }
            for (LaneValidity& validity : object.lane_validities)
                validity.set_parent(&object);
        }
        for (auto& [_, signal] : road.id_to_signal)
        {
            signal.set_parent(&road);
            for (LaneValidity& validity : signal.lane_validities)
                validity.set_parent(&signal);
        }
    }
    for (auto& [_, junction] : id_to_junction)
    {
        for (auto& [_, connection] : junction.id_to_connection)
        {
            connection.set_parent(&junction);
            for (JunctionLaneLink& lane_link : connection.lane_links)
                lane_link.set_parent(&connection);
        }
        for (JunctionPriority& priority : junction.priorities)
            priority.set_parent(&junction);
        for (auto& [controller_id, controller] : junction.id_to_controller)
            controller.set_parent(&junction);
    }
}

Mesh3D OpenDriveMap::get_mesh(double eps, bool enforce_road_bounds, bool extrude_zero_height_lines, std::vector<std::string>* warnings) const
{
    Mesh3D lanes_mesh;
    Mesh3D roadmarks_mesh;
    Mesh3D road_objects_mesh;
    Mesh3D road_signals_mesh;

    for (const auto& [road_id, road] : this->id_to_road)
    {
        for (const auto& [_, lanesec] : road.s_to_lane_section)
        {
            const double s_lanesec_end = lanesec.get_end();
            for (const auto& [_, lane] : lanesec.id_to_lane)
            {
                lanes_mesh.add_mesh(lane.get_mesh(eps));

                const std::vector<SingleRoadMark> roadmarks = lane.get_roadmarks(lanesec.s, s_lanesec_end);
                for (const SingleRoadMark& roadmark : roadmarks)
                    roadmarks_mesh.add_mesh(lane.get_roadmark_mesh(roadmark, eps, enforce_road_bounds));
            }
        }

        for (const auto& [_, road_object] : road.id_to_object)
            road_objects_mesh.add_mesh(road_object.get_mesh(eps, 0, 0, enforce_road_bounds, extrude_zero_height_lines, warnings));

        for (const auto& [_, road_signal] : road.id_to_signal)
            road_signals_mesh.add_mesh(road_signal.get_mesh(enforce_road_bounds, warnings));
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

    // helper function, uses only road successor/predecessor links, no junction links
    auto get_connected_lane = [this](const LaneKey& lane, int connected_lane_id, bool predecessor) -> std::optional<LaneKey>
    {
        const auto id_road_iter = this->id_to_road.find(lane.road_id);
        if (id_road_iter == this->id_to_road.end())
            return std::nullopt;

        const Road& road = id_road_iter->second;
        const auto  lane_section_iter = road.s_to_lane_section.find(lane.lane_section_s);
        if (lane_section_iter == road.s_to_lane_section.end()) // also catches empty road
            return std::nullopt;

        // next lane section NOT in the same road
        const bool at_road_boundary =
            predecessor ? lane_section_iter == road.s_to_lane_section.begin() : std::next(lane_section_iter) == road.s_to_lane_section.end();
        if (at_road_boundary)
        {
            const std::optional<RoadLink>& road_link = predecessor ? road.predecessor : road.successor;
            if (!road_link || road_link->type != RoadLink::Type::Road)
                return std::nullopt;
            const auto next_road_iter = this->id_to_road.find(road_link->id);
            if (next_road_iter == this->id_to_road.end())
                return std::nullopt;
            const Road& next_road = next_road_iter->second;
            if (next_road.s_to_lane_section.empty())
                return std::nullopt;
            const LaneSection& next_lane_section = (*(road_link->contact_point) == RoadLink::ContactPoint::Start) // Road always has ContactPoint
                                                       ? next_road.s_to_lane_section.begin()->second
                                                       : next_road.s_to_lane_section.rbegin()->second;
            if (next_lane_section.id_to_lane.find(connected_lane_id) != next_lane_section.id_to_lane.end())
                return LaneKey(next_road.id, next_lane_section.s, connected_lane_id);
            return std::nullopt;
        }

        // next lane section in the same road
        const LaneSection& connected_lane_section = predecessor ? std::prev(lane_section_iter)->second : std::next(lane_section_iter)->second;
        if (connected_lane_section.id_to_lane.find(connected_lane_id) != connected_lane_section.id_to_lane.end())
            return LaneKey(lane.road_id, connected_lane_section.s, connected_lane_id);
        return std::nullopt;
    };

    auto add_lane_edge = [this, &routing_graph](const LaneKey& src, const LaneKey& dst, bool src_exits_at_start, bool dst_enters_at_start)
    {
        const Road&        src_road = this->id_to_road.at(src.road_id);
        const LaneSection& src_lane_section = src_road.s_to_lane_section.at(src.lane_section_s);
        const Lane&        src_lane = src_lane_section.id_to_lane.at(src.lane_id);
        const Road&        dst_road = this->id_to_road.at(dst.road_id);
        const Lane&        dst_lane = dst_road.s_to_lane_section.at(dst.lane_section_s).id_to_lane.at(dst.lane_id);

        const bool src_is_rht = src_road.rule.value_or(Road::TrafficRule::RHT) == Road::TrafficRule::RHT;
        const bool dst_is_rht = dst_road.rule.value_or(Road::TrafficRule::RHT) == Road::TrafficRule::RHT;
        const bool src_follows_road_dir = src_is_rht ? src.lane_id < 0 : src.lane_id > 0;
        const bool dst_follows_road_dir = dst_is_rht ? dst.lane_id < 0 : dst.lane_id > 0;

        if (src_follows_road_dir == src_exits_at_start && src_lane.type != "bidirectional")
            return; // reject edge, would require wrong-way driving
        if (dst_follows_road_dir != dst_enters_at_start && dst_lane.type != "bidirectional")
            return;

        const double lane_length = src_lane_section.get_length();
        routing_graph.add_edge(RoutingGraphEdge(src, dst, lane_length));
    };

    // Parse Roads
    for (const auto& [road_id, road] : id_to_road)
    {
        if (road.junction != "-1" && id_to_junction.find(road.junction) == id_to_junction.end() && result)
            result->errors.push_back({&road, fmt::format("junction '{}' not found", road.junction)});

        for (const auto& [s_lane_section, lane_section] : road.s_to_lane_section)
        {
            for (const auto& [lane_id, lane] : lane_section.id_to_lane)
            {
                const LaneKey lane_key(road_id, s_lane_section, lane_id);

                if (lane.predecessor)
                {
                    const std::optional<LaneKey> predecessor_lane = get_connected_lane(lane_key, *(lane.predecessor), true);
                    if (predecessor_lane)
                    {
                        const bool is_prev_section = predecessor_lane->road_id == road_id && predecessor_lane->lane_section_s < s_lane_section;
                        const bool contact_at_start = is_prev_section ? false : *road.predecessor->contact_point == RoadLink::ContactPoint::Start;
                        add_lane_edge(*predecessor_lane, lane_key, contact_at_start, true);
                        add_lane_edge(lane_key, *predecessor_lane, true, contact_at_start);
                    }
                }

                if (lane.successor)
                {
                    const std::optional<LaneKey> successor_lane = get_connected_lane(lane_key, *(lane.successor), false);
                    if (successor_lane)
                    {
                        const bool is_next_section = successor_lane->road_id == road_id && successor_lane->lane_section_s > s_lane_section;
                        const bool contact_at_start = is_next_section ? true : *road.successor->contact_point == RoadLink::ContactPoint::Start;
                        add_lane_edge(lane_key, *successor_lane, false, contact_at_start);
                        add_lane_edge(*successor_lane, lane_key, contact_at_start, false);
                    }
                }
            }
        }
    }

    // Parse Junctions
    for (const auto& [junc_id, junction] : id_to_junction)
    {
        for (const auto& [_, conn] : junction.id_to_connection)
        {
            auto road_in_iter = id_to_road.find(conn.incoming_road);
            if (road_in_iter == id_to_road.end())
            {
                if (result)
                    result->errors.push_back({&conn, fmt::format("incoming road '{}' not found", conn.incoming_road)});
                continue;
            }
            auto road_conn_iter = id_to_road.find(conn.connecting_road);
            if (road_conn_iter == id_to_road.end())
            {
                if (result)
                    result->errors.push_back({&conn, fmt::format("connecting road '{}' not found", conn.connecting_road)});
                continue;
            }

            const Road& in_road = road_in_iter->second;
            const Road& conn_road = road_conn_iter->second;
            if (in_road.s_to_lane_section.empty())
            {
                if (result)
                    result->errors.push_back({&conn, fmt::format("incoming road '{}' has no lane sections", in_road.id)});
                continue;
            }
            if (conn_road.s_to_lane_section.empty())
            {
                if (result)
                    result->errors.push_back({&conn, fmt::format("connecting road '{}' has no lane sections", conn_road.id)});
                continue;
            }
            const bool conn_road_contact_at_start = conn.contact_point == JunctionConnection::ContactPoint::Start;

            // infer contact point of incoming road by checking connecting road's predecessor/successor
            std::optional<RoadLink::ContactPoint> in_road_contact_point;
            const std::optional<RoadLink>& conn_road_link_to_in_road = conn_road_contact_at_start ? conn_road.predecessor : conn_road.successor;
            if (conn_road_link_to_in_road && conn_road_link_to_in_road->type == RoadLink::Type::Road && conn_road_link_to_in_road->id == in_road.id)
            {
                in_road_contact_point = conn_road_link_to_in_road->contact_point;
            }
            else // fallback: infer contact point from incoming road's predecessor/successor
            {
                const bool junction_is_predecessor =
                    in_road.predecessor && in_road.predecessor->type == RoadLink::Type::Junction && in_road.predecessor->id == junc_id;
                const bool junction_is_successor =
                    in_road.successor && in_road.successor->type == RoadLink::Type::Junction && in_road.successor->id == junc_id;
                if (junction_is_predecessor != junction_is_successor)
                    in_road_contact_point = junction_is_predecessor ? RoadLink::ContactPoint::Start : RoadLink::ContactPoint::End;
            }
            if (!in_road_contact_point)
            {
                if (result)
                    result->errors.push_back({&conn, fmt::format("contact point of incoming road '{}' could not be determined", in_road.id)});
                continue;
            }

            const bool         in_road_contact_at_start = *in_road_contact_point == RoadLink::ContactPoint::Start;
            const LaneSection& incoming_lanesec =
                in_road_contact_at_start ? in_road.s_to_lane_section.begin()->second : in_road.s_to_lane_section.rbegin()->second;
            const LaneSection& connecting_lanesec =
                conn_road_contact_at_start ? conn_road.s_to_lane_section.begin()->second : conn_road.s_to_lane_section.rbegin()->second;

            for (const JunctionLaneLink& lane_link : conn.lane_links)
            {
                auto src_lane_iter = incoming_lanesec.id_to_lane.find(lane_link.from);
                auto dst_lane_iter = connecting_lanesec.id_to_lane.find(lane_link.to);

                if (src_lane_iter == incoming_lanesec.id_to_lane.end() || dst_lane_iter == connecting_lanesec.id_to_lane.end())
                    continue;

                const LaneKey src(in_road.id, incoming_lanesec.s, src_lane_iter->second.id);
                const LaneKey dst(conn_road.id, connecting_lanesec.s, dst_lane_iter->second.id);
                add_lane_edge(src, dst, in_road_contact_at_start, conn_road_contact_at_start);
            }

            // v1.4, §5.5.1.1: if link omitted "all incoming lanes are linked to lanes with identical IDs on the connecting road"
            if (conn.lane_links.empty())
            {
                for (const auto& [lane_id, _] : incoming_lanesec.id_to_lane)
                {
                    if (lane_id == 0 || connecting_lanesec.id_to_lane.find(lane_id) == connecting_lanesec.id_to_lane.end())
                        continue;
                    const LaneKey src(in_road.id, incoming_lanesec.s, lane_id);
                    const LaneKey dst(conn_road.id, connecting_lanesec.s, lane_id);
                    add_lane_edge(src, dst, in_road_contact_at_start, conn_road_contact_at_start);
                }
            }
        }
    }

    return routing_graph;
}

} // namespace odr
