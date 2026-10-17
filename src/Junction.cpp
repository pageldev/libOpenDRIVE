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
                                       std::optional<Type>         type) :
    id(id), incoming_road(incoming_road), connecting_road(connecting_road), contact_point(contact_point), type(type)
{
    require_or_throw(!id.empty(), "id must not be empty");
    if (type.value_or(Type::Default) == Type::Default)
    {
        require_or_throw(incoming_road && !incoming_road->empty(), "incomingRoad is required for a default connection");
        require_or_throw(connecting_road && !connecting_road->empty(), "connectingRoad is required for a default connection");
        require_or_throw(contact_point.has_value(), "contactPoint is required for a default connection");
    }
}

JunctionPriority::JunctionPriority(const std::string& high, const std::string& low) : high(high), low(low) {}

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
