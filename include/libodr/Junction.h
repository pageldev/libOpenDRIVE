#pragma once
#include "libodr/OdrNode.h"
#include "libodr/Road.h"

#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace odr
{

struct JunctionLaneLink : public OdrNode
{
    JunctionLaneLink(int from, int to);

    int from;
    int to;
};

struct JunctionConnection : public OdrNode
{
    enum class Type
    {
        Default,
        Virtual
    };

    using ContactPoint = RoadLink::ContactPoint;

    JunctionConnection(const std::string&          id,
                       std::optional<std::string>  incoming_road = std::nullopt,
                       std::optional<std::string>  connecting_road = std::nullopt,
                       std::optional<ContactPoint> contact_point = std::nullopt,
                       std::optional<Type>         type = std::nullopt,
                       std::optional<std::string>  linked_road = std::nullopt);

    std::string id;

    std::optional<std::string>  incoming_road;
    std::optional<std::string>  connecting_road;
    std::optional<std::string>  linked_road;
    std::optional<ContactPoint> contact_point; // contact point on the connecting or linked road
    std::optional<Type>         type;
    std::optional<RoadLink>     predecessor;
    std::optional<RoadLink>     successor;

    std::vector<JunctionLaneLink> lane_links;
};

struct JunctionPriority : public OdrNode
{
    JunctionPriority(std::optional<std::string> high = std::nullopt, std::optional<std::string> low = std::nullopt);

    std::optional<std::string> high;
    std::optional<std::string> low;
};

struct JunctionController : public OdrNode
{
    JunctionController(const std::string& id, std::optional<std::string> type = std::nullopt, std::optional<int64_t> sequence = std::nullopt);

    std::string id;

    std::optional<std::string> type;
    std::optional<uint32_t>    sequence;
};

class Junction : public OdrNode
{
public:
    enum class Type
    {
        Default,
        Virtual,
        Direct
    };

    Junction(const std::string& id, std::optional<std::string> name = std::nullopt, std::optional<Type> type = std::nullopt);

    std::string id;

    std::optional<std::string> name;
    std::optional<Type>        type;

    std::map<std::string, JunctionConnection> id_to_connection;
    std::map<std::string, JunctionController> id_to_controller;
    std::vector<JunctionPriority>             priorities;
};

} // namespace odr
