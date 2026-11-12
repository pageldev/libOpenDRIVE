#include "libodr/Mesh.h"
#include "libodr/Utils.hpp"

#include <algorithm>
#include <cstddef>
#include <limits>
#include <sstream>
#include <string>
#include <utility>

namespace odr
{

Mesh3D::Mesh3D(std::vector<Vec3D> vertices, std::vector<uint32_t> indices, std::vector<Vec2D> st_coordinates, std::vector<Vec2D> uv_coordinates) :
    vertices(std::move(vertices)), indices(std::move((indices))), st_coordinates(std::move(st_coordinates)), uv_coordinates(std::move(uv_coordinates))
{
    require_or_throw(this->vertices.size() == this->st_coordinates.size(), "vertices and st_coordinates size mismatch");
    require_or_throw(this->vertices.size() == this->uv_coordinates.size(), "vertices and uv_coordinates size mismatch");
}

void Mesh3D::add_mesh(const Mesh3D& other)
{
    const std::size_t idx_offset = this->vertices.size();

    this->vertices.insert(this->vertices.end(), other.vertices.begin(), other.vertices.end());
    this->st_coordinates.insert(this->st_coordinates.end(), other.st_coordinates.begin(), other.st_coordinates.end());
    this->uv_coordinates.insert(this->uv_coordinates.end(), other.uv_coordinates.begin(), other.uv_coordinates.end());

    for (const uint32_t idx : other.indices)
        this->indices.push_back(idx + idx_offset);
}

std::string Mesh3D::get_obj() const
{
    std::stringstream ss_obj;
    ss_obj.precision(std::numeric_limits<double>::max_digits10);
    for (const Vec3D& vt : this->vertices)
        ss_obj << "v " << vt[0] << ' ' << vt[1] << ' ' << vt[2] << std::endl;

    for (std::size_t idx = 0; idx < this->indices.size(); idx += 3)
    {
        const std::size_t i1 = indices.at(idx) + 1;
        const std::size_t i2 = indices.at(idx + 1) + 1;
        const std::size_t i3 = indices.at(idx + 2) + 1;
        ss_obj << "f " << i1 << ' ' << i2 << ' ' << i3 << std::endl;
    }

    return ss_obj.str();
}

} // namespace odr
