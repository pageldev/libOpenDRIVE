#include "libodr/Junction.h"
#include "libodr/Utils.hpp"

#include <string>

namespace odr
{

JunctionLaneLink::JunctionLaneLink(int from, int to) : from(from), to(to) {}

JunctionConnection::JunctionConnection(const std::string&          id,
                                       std::optional<std::string>  incoming_road,
                                       std::optional<std::string>  connecting_road,
                                       std::optional<ContactPoint> contact_point,
                                       std::optional<Type>         type,
                                       std::optional<std::string>  linked_road) :
    id(id), incoming_road(incoming_road), connecting_road(connecting_road), linked_road(linked_road), contact_point(contact_point), type(type)
{
    require_or_throw(!id.empty(), "id must not be empty");
    if (linked_road)
    {
        require_or_throw(type.value_or(Type::Default) == Type::Default, "linkedRoad requires a default connection type");
        require_or_throw(!linked_road->empty(), "linkedRoad must not be empty");
        require_or_throw(!connecting_road, "linkedRoad and connectingRoad are mutually exclusive");
        require_or_throw(incoming_road && !incoming_road->empty(), "incomingRoad is required for a direct connection");
        require_or_throw(contact_point.has_value(), "contactPoint is required for a direct connection");
    }
    else if (type.value_or(Type::Default) == Type::Default)
    {
        require_or_throw(!incoming_road || !incoming_road->empty(), "incomingRoad must not be empty");
        require_or_throw(connecting_road && !connecting_road->empty(), "connectingRoad is required for a default connection");
        require_or_throw(contact_point.has_value(), "contactPoint is required for a default connection");
    }
}

JunctionPriority::JunctionPriority(std::optional<std::string> high, std::optional<std::string> low) : high(high), low(low) {}

JunctionController::JunctionController(const std::string& id, std::optional<std::string> type, std::optional<int64_t> sequence) :
    id(id), type(type), sequence(sequence)
{
    require_or_throw(!sequence || sequence >= 0, "sequence must be greater than or equal to 0");
}

Junction::Junction(const std::string& id, std::optional<std::string> name, std::optional<Type> type) : id(id), name(name), type(type)
{
    require_or_throw(!id.empty(), "id must not be empty");
}

} // namespace odr
