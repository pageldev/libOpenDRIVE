# libOpenDRIVE

[![DOI](https://zenodo.org/badge/DOI/10.5281/zenodo.7771707.svg)](https://doi.org/10.5281/zenodo.7771707)

libOpenDRIVE is a **lightweight, fast C++17 library** for parsing OpenDRIVE files, finding routes, and generating 3D meshes.

## Example
This example uses the demo map in [tests/test.xodr](tests/test.xodr). See [tests/test.cpp](tests/test.cpp) for more examples.

```c++
// load xodr xml
pugi::xml_document xml_doc;
xml_doc.load_file("tests/test.xodr");

// load OpenDRIVE map
odr::OpenDriveMap odr_map;
odr::XodrParseResult result = odr_map.load(xml_doc);
for (const odr::XodrParseError& error : result.errors)
    std::cerr << error.node.path() << ": " << error.description << std::endl;

// iterate roads
for (const auto& [id, road] : odr_map.id_to_road)
    std::cout << "road: " << id << " length: " << road.length << std::endl;

// get xyz point for road coordinates
const odr::Road& road = odr_map.id_to_road.at("1");
odr::Vec3D pt_xyz = road.get_xyz(2.1 /*s*/, 1.0 /*t*/, 0.0 /*h*/);

// get the lane type and a point on its centerline
const odr::Lane& lane = road.s_to_lane_section.at(0.0).id_to_lane.at(-1);
std::optional<odr::Lane::Type> lane_type = lane.type;
odr::Vec3D centerline_pt = lane.get_centerline_pt(2.1 /*s*/);

// get route
odr::RoutingGraph routing_graph = odr_map.get_routing_graph();
odr::LaneKey from(road.id, 0.0 /*lane section s*/, lane.id);
odr::LaneKey to("7", 0.0, 1);
odr::RoutingPath path = routing_graph.shortest_path(from, to);

// get single lane mesh
odr::Mesh3D lane_mesh = lane.get_mesh(0.1 /*eps*/);

// get road object mesh
const odr::RoadObject& road_object = road.id_to_object.at("wp-post-nw-bridge-limit");
odr::Mesh3D road_object_mesh = road_object.get_mesh(0.1 /*eps*/);

// get road network mesh
odr::Mesh3D road_network_mesh = odr_map.get_mesh(0.1 /*eps*/);
std::cout << road_network_mesh.get_obj() << std::endl;
```

## Build
To build a static library by default, simply run:
```bash
mkdir build
cd build
cmake ..
make
```

If requiring a shared library, use:
```bash
cmake -DBUILD_SHARED_LIBS=ON ..
```

## Viewer
Check out the viewer at [odrviewer.io](https://odrviewer.io) which uses this library. Use the [odrviewer project](https://github.com/pageldev/odrviewer) to post issues and feature requests for odrviewer.io.

<sub>Info: The Viewer and WebAssembly bindings are no longer part of this project. This is to focus on the library functionality and avoid having to keep the bindings up-to-date. Use [v0.3.0](https://github.com/pageldev/libOpenDRIVE/releases/tag/0.3.0) to get the last version that still includes Viewer and WebAssembly bindings. </sub>

## Licensing
libOpenDRIVE is available under the [GNU GPLv3](LICENSE). Commercial licenses are available for organizations wishing to integrate libOpenDRIVE into proprietary products without GPL copyleft obligations. [Contact](https://github.com/pageldev) for pricing.