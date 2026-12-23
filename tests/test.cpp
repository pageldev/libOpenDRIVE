#include "libodr/Geometries/Arc.h"
#include "libodr/Geometries/CubicSpline.h"
#include "libodr/Geometries/Line.h"
#include "libodr/Geometries/RoadGeometry.h"
#include "libodr/Junction.h"
#include "libodr/Lane.h"
#include "libodr/LaneSection.h"
#include "libodr/Math.hpp"
#include "libodr/Mesh.h"
#include "libodr/OpenDriveMap.h"
#include "libodr/RefLine.h"
#include "libodr/Road.h"
#include "libodr/RoadMark.h"
#include "libodr/RoadObject.h"
#include "libodr/RoadSignal.h"
#include "libodr/RoutingGraph.h"
#include "libodr/Validity.h"

#include "catch2/catch_message.hpp"
#include "catch2/catch_test_macros.hpp"
#include "pugixml.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <map>
#include <memory>
#include <type_traits>
#include <utility>
#include <vector>

struct OpenDriveFixture
{
    OpenDriveFixture()
    {
        pugi::xml_parse_result result = this->xml_doc.load_file("test.xodr");
        REQUIRE(result);

        this->odr_map = std::make_unique<odr::OpenDriveMap>();
        const odr::XodrParseResult parse_result = this->odr_map->load(xml_doc);
        REQUIRE(parse_result.errors.empty());
        REQUIRE(!(this->odr_map->id_to_road.empty()));
    }

    pugi::xml_document                 xml_doc;
    std::unique_ptr<odr::OpenDriveMap> odr_map;
};

TEST_CASE("odr types support expected move operations", "[types]")
{
#ifdef _WIN32
    // MSVC's std::map move ctor isn't nothrow -> vector resize might invalidate parent pointers
    STATIC_REQUIRE(std::is_move_constructible_v<odr::OpenDriveMap>);
    STATIC_REQUIRE(std::is_move_constructible_v<odr::Road>);
    STATIC_REQUIRE(std::is_move_constructible_v<odr::LaneSection>);
    STATIC_REQUIRE(std::is_move_constructible_v<odr::Lane>);
    STATIC_REQUIRE(std::is_move_constructible_v<odr::Junction>);
#else
    STATIC_REQUIRE(std::is_nothrow_move_constructible_v<odr::OpenDriveMap>);
    STATIC_REQUIRE(std::is_nothrow_move_constructible_v<odr::Road>);
    STATIC_REQUIRE(std::is_nothrow_move_constructible_v<odr::LaneSection>);
    STATIC_REQUIRE(std::is_nothrow_move_constructible_v<odr::Lane>);
    STATIC_REQUIRE(std::is_nothrow_move_constructible_v<odr::Junction>);
#endif
    STATIC_REQUIRE(std::is_nothrow_move_assignable_v<odr::OpenDriveMap>);
    STATIC_REQUIRE(std::is_nothrow_move_constructible_v<odr::OpenDriveMapHeader>);
    STATIC_REQUIRE(std::is_nothrow_move_assignable_v<odr::OpenDriveMapHeader>);
    STATIC_REQUIRE(std::is_nothrow_move_assignable_v<odr::Road>);
    STATIC_REQUIRE(std::is_nothrow_move_constructible_v<odr::RoadLink>);
    STATIC_REQUIRE(std::is_nothrow_move_assignable_v<odr::RoadLink>);
    STATIC_REQUIRE(std::is_nothrow_move_constructible_v<odr::Speed>);
    STATIC_REQUIRE(std::is_nothrow_move_assignable_v<odr::Speed>);
    STATIC_REQUIRE(std::is_nothrow_move_constructible_v<odr::RoadObject>);
    STATIC_REQUIRE(std::is_nothrow_move_assignable_v<odr::RoadObject>);
    STATIC_REQUIRE(std::is_nothrow_move_constructible_v<odr::RoadObjectRepeat>);
    STATIC_REQUIRE(std::is_nothrow_move_assignable_v<odr::RoadObjectRepeat>);
    STATIC_REQUIRE(std::is_nothrow_move_constructible_v<odr::RoadObjectOutline>);
    STATIC_REQUIRE(std::is_nothrow_move_assignable_v<odr::RoadObjectOutline>);
    STATIC_REQUIRE(std::is_nothrow_move_constructible_v<odr::RoadObjectCorner>);
    STATIC_REQUIRE(std::is_nothrow_move_assignable_v<odr::RoadObjectCorner>);
    STATIC_REQUIRE(std::is_nothrow_move_constructible_v<odr::RoadSignal>);
    STATIC_REQUIRE(std::is_nothrow_move_assignable_v<odr::RoadSignal>);
    STATIC_REQUIRE(std::is_nothrow_move_assignable_v<odr::LaneSection>);
    STATIC_REQUIRE(std::is_nothrow_move_assignable_v<odr::Lane>);
    STATIC_REQUIRE(std::is_nothrow_move_constructible_v<odr::HeightOffset>);
    STATIC_REQUIRE(std::is_nothrow_move_assignable_v<odr::HeightOffset>);
    STATIC_REQUIRE(std::is_nothrow_move_constructible_v<odr::Validity>);
    STATIC_REQUIRE(std::is_nothrow_move_assignable_v<odr::Validity>);
    STATIC_REQUIRE(std::is_nothrow_move_constructible_v<odr::RoadMark>);
    STATIC_REQUIRE(std::is_nothrow_move_assignable_v<odr::RoadMark>);
    STATIC_REQUIRE(std::is_nothrow_move_constructible_v<odr::RoadMarkType>);
    STATIC_REQUIRE(std::is_nothrow_move_assignable_v<odr::RoadMarkType>);
    STATIC_REQUIRE(std::is_nothrow_move_constructible_v<odr::RoadMarkLine>);
    STATIC_REQUIRE(std::is_nothrow_move_assignable_v<odr::RoadMarkLine>);
    STATIC_REQUIRE(std::is_nothrow_move_assignable_v<odr::Junction>);
    STATIC_REQUIRE(std::is_nothrow_move_constructible_v<odr::JunctionConnection>);
    STATIC_REQUIRE(std::is_nothrow_move_assignable_v<odr::JunctionConnection>);
    STATIC_REQUIRE(std::is_nothrow_move_constructible_v<odr::JunctionLaneLink>);
    STATIC_REQUIRE(std::is_nothrow_move_assignable_v<odr::JunctionLaneLink>);
    STATIC_REQUIRE(std::is_nothrow_move_constructible_v<odr::JunctionPriority>);
    STATIC_REQUIRE(std::is_nothrow_move_assignable_v<odr::JunctionPriority>);
    STATIC_REQUIRE(std::is_nothrow_move_constructible_v<odr::JunctionController>);
    STATIC_REQUIRE(std::is_nothrow_move_assignable_v<odr::JunctionController>);
}

TEST_CASE("RefLine match on a long straight line", "[match]")
{
    struct CountingLine : odr::Line
    {
        using odr::Line::Line;
        mutable std::size_t evaluations = 0;

        odr::Vec2D get_xy(double s) const override
        {
            ++evaluations;
            return odr::Line::get_xy(s);
        }
    };

    odr::RefLine ref_line(10000.0);
    auto         line = std::make_unique<CountingLine>(0.0, 0.0, 0.0, 0.0, ref_line.length);
    const auto*  counted_line = line.get();
    ref_line.s_to_geometry[0.0] = std::move(line);

    REQUIRE(std::abs(ref_line.match(5000.37, 4.0) - 5000.37) < 1e-2);
    REQUIRE(counted_line->evaluations < 100);
    REQUIRE(std::abs(ref_line.match(-5.0, 0.0)) < 1e-2);
    REQUIRE(std::abs(ref_line.match(10005.0, 0.0) - ref_line.length) < 1e-2);
}

TEST_CASE("RefLine match across line and arc", "[match]")
{
    const double arc_length = 2.0 * std::acos(-1.0) * 30.0;
    odr::RefLine ref_line(100.0 + arc_length);
    ref_line.s_to_geometry[0.0] = std::make_unique<odr::Line>(0.0, 0.0, 0.0, 0.0, 100.0);
    ref_line.s_to_geometry[100.0] = std::make_unique<odr::Arc>(100.0, 100.0, 0.0, 0.0, arc_length, -1.0 / 30.0);

    const odr::Vec3D point = ref_line.get_xyz(250.0);
    REQUIRE(std::abs(ref_line.match(point[0], point[1]) - 250.0) < 1e-2);
}

TEST_CASE("Lane mesh twist error", "[lane][sampler]")
{
    // use straight borders to test just the twist
    odr::Road road("1", 1.0);
    road.ref_line.s_to_geometry[0] = std::make_unique<odr::Line>(0, 0, 0, 0, road.length);
    odr::LaneSection& section = road.s_to_lane_section.try_emplace(0, 0).first->second;
    section.set_parent(&road);
    section.id_to_lane.try_emplace(0, 0).first->second.set_parent(&section);

    struct SpanPair
    {
        double t0, t1, h0, h1;
    };
    const SpanPair cases[] = {
        {3, 7, 0, 0},        // widens but stays flat
        {-12, -2, 1.2, 0.2}, // narrows with the same cross slope
        {3, 3, 0, 0.8},      // same width, outer edge rises
        {-0.1, -10, 1, 0},   // widens as the outer edge drops
        {6, 0, 1.5, 0},      // narrows to a point
        {0, 0, 0, 0},        // zero width throughout
        {1e-10, 10, 0, 1.5}, // starts with almost zero width
        {0, 6, 0.8, 0},      // starts at zero width with the outer edge raised
        {0.01, 0.01, 1, -1}, // 1 cm wide, slope reverses
    };
    
    for (const auto& [t0, t1, h0, h1] : cases)
    {
        CAPTURE(t0, t1, h0, h1);
        odr::Lane lane(t1 < 0 ? -1 : 1);
        lane.set_parent(&section);
        lane.border.s_to_poly.emplace(0, odr::CubicPoly(t0, t1 - t0, 0, 0));
        lane.s_to_height_offset.try_emplace(0, 0, 0, h0);
        lane.s_to_height_offset.try_emplace(1, 1, 0, h1);

        constexpr double  eps = 0.01;
        const odr::Mesh3D mesh = lane.get_mesh(eps);
        REQUIRE_FALSE(mesh.indices.empty());
        if (h0 == 0 && h1 == 0)
            CHECK(mesh.vertices.size() == 4); // two vertices at each end are enough

        for (std::size_t idx = 0; idx < mesh.indices.size(); idx++)
        {
            const odr::Vec3D& a = mesh.vertices.at(mesh.indices[idx]);
            const odr::Vec3D& b = mesh.vertices.at(mesh.indices[idx % 3 == 2 ? idx - 2 : idx + 1]);
            if (a[0] == b[0])
                continue;
            // check 15 points along the edge
            for (int k = 1; k < 16; k++)
            {
                const odr::Vec3D p = odr::add(a, odr::mut(k / 16.0, odr::sub(b, a)));
                // find the closest point on the lane at the same x (x = s, road is straight)
                const double t = t0 + p[0] * (t1 - t0);
                const double h = h0 + p[0] * (h1 - h0);
                const double length_squared = t * t + h * h;
                const double u = length_squared == 0 ? 0 : std::clamp((p[1] * t + p[2] * h) / length_squared, 0.0, 1.0);
                REQUIRE(std::hypot(p[1] - u * t, p[2] - u * h) < eps);
            }
        }
    }
}

TEST_CASE_METHOD(OpenDriveFixture, "Basic OpenDriveMap check", "[xodr]")
{
    // basic routing test
    auto graph = odr_map->get_routing_graph();
    auto path = graph.shortest_path(odr::LaneKey("1", 0.0, -2), odr::LaneKey("3", 0.0, 1));
    REQUIRE(path.size() == 12);

    // road sanity
    for (const auto& [_, road] : odr_map->id_to_road)
    {
        INFO("road: " << road.id << ", length: " << road.length);
        REQUIRE(road.length >= 0.0);
        REQUIRE(!road.s_to_lane_section.empty());
        for (const auto& [_, ls] : road.s_to_lane_section)
        {
            const double s_start = ls.s;
            const double s_end = ls.get_end();
            REQUIRE(s_start >= 0.0);
            REQUIRE(s_end > s_start);
            for (const auto& [_, lane] : ls.id_to_lane)
            {
                for (const auto& [_, roadmark] : lane.s_to_road_mark)
                    REQUIRE_NOTHROW(roadmark.get_mesh(0.1));
            }
        }
    }
}

TEST_CASE_METHOD(OpenDriveFixture, "Routing check", "[xodr]")
{
    const std::vector<odr::RoutingPath> expected_paths = {
        // Fischertal to Saarbrücker Straße via the virtual junction.
        {{"1", 0, -1}, {"9", 0, -1}, {"7", 0, 1}},
        // Zeughausstraße to Dickmannstraße via the right turn.
        {{"2", 0, -1}, {"2", 34.2, -1}, {"11", 0, -1}, {"5", 0, -1}},
        // Gewerbeschulstraße to Fischertal via the bypass and direct junctions.
        {{"8", 105.52533917091316, -2},
         {"8", 116.65827078711965, -3},
         {"8", 118.8, -3},
         {"8", 124.4587196455842, -3},
         {"21", 0, -1},
         {"21", 6.35, -1},
         {"35", 0, 1},
         {"41", 0, 1},
         {"1", 45.79890772357714, 1},
         {"1", 36.28902184399516, 1},
         {"1", 0, 1}},
    };

    const odr::RoutingGraph graph = odr_map->get_routing_graph();
    for (const odr::RoutingPath& expected_path : expected_paths)
    {
        const odr::RoutingPath path = graph.shortest_path(expected_path.front(), expected_path.back());
        REQUIRE(path == expected_path);
    }
}
