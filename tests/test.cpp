#include "libodr/Geometries/Arc.h"
#include "libodr/Geometries/Line.h"
#include "libodr/Geometries/RoadGeometry.h"
#include "libodr/Junction.h"
#include "libodr/Lane.h"
#include "libodr/LaneSection.h"
#include "libodr/LaneValidity.h"
#include "libodr/Math.hpp"
#include "libodr/OpenDriveMap.h"
#include "libodr/RefLine.h"
#include "libodr/Road.h"
#include "libodr/RoadMark.h"
#include "libodr/RoadObject.h"
#include "libodr/RoadSignal.h"
#include "libodr/RoutingGraph.h"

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
    STATIC_REQUIRE(std::is_nothrow_move_constructible_v<odr::LaneValidity>);
    STATIC_REQUIRE(std::is_nothrow_move_assignable_v<odr::LaneValidity>);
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
