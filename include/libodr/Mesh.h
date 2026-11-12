#pragma once
#include "libodr/Math.hpp"

#include <cstdint>
#include <string>
#include <vector>

namespace odr
{

struct Mesh3D
{
    Mesh3D() = default;
    Mesh3D(std::vector<Vec3D> vertices, std::vector<uint32_t> indices, std::vector<Vec2D> st_coordinates, std::vector<Vec2D> uv_coordinates);

    void        add_mesh(const Mesh3D& other);
    std::string get_obj() const;

    std::vector<Vec3D>    vertices;
    std::vector<uint32_t> indices;
    std::vector<Vec2D>    st_coordinates;
    std::vector<Vec2D>    uv_coordinates;
};

} // namespace odr
