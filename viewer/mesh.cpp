#include "viewer/mesh.hpp"

#include <array>
#include <cmath>
#include <cstddef>

namespace rsim::viewer {

Mesh::~Mesh() {
    if (vbo_ != 0) {
        glDeleteBuffers(1, &vbo_);
    }
    if (vao_ != 0) {
        glDeleteVertexArrays(1, &vao_);
    }
}

Mesh::Mesh(Mesh&& other) noexcept
    : vao_(other.vao_),
      vbo_(other.vbo_),
      vertex_count_(other.vertex_count_),
      primitive_(other.primitive_) {
    other.vao_ = 0;
    other.vbo_ = 0;
    other.vertex_count_ = 0;
}

Mesh& Mesh::operator=(Mesh&& other) noexcept {
    if (this != &other) {
        if (vbo_ != 0) {
            glDeleteBuffers(1, &vbo_);
        }
        if (vao_ != 0) {
            glDeleteVertexArrays(1, &vao_);
        }
        vao_ = other.vao_;
        vbo_ = other.vbo_;
        vertex_count_ = other.vertex_count_;
        primitive_ = other.primitive_;
        other.vao_ = 0;
        other.vbo_ = 0;
        other.vertex_count_ = 0;
    }
    return *this;
}

Mesh Mesh::createUnitCube() {
    // 36 vertices: position (xyz) + normal (nx, ny, nz), CCW winding.
    static constexpr std::array<float, 36 * 6> kVertices = {
        // +X face
         0.5f, -0.5f, -0.5f,  1.0f,  0.0f,  0.0f,
         0.5f,  0.5f, -0.5f,  1.0f,  0.0f,  0.0f,
         0.5f,  0.5f,  0.5f,  1.0f,  0.0f,  0.0f,
         0.5f, -0.5f, -0.5f,  1.0f,  0.0f,  0.0f,
         0.5f,  0.5f,  0.5f,  1.0f,  0.0f,  0.0f,
         0.5f, -0.5f,  0.5f,  1.0f,  0.0f,  0.0f,
        // -X face
        -0.5f, -0.5f,  0.5f, -1.0f,  0.0f,  0.0f,
        -0.5f,  0.5f,  0.5f, -1.0f,  0.0f,  0.0f,
        -0.5f,  0.5f, -0.5f, -1.0f,  0.0f,  0.0f,
        -0.5f, -0.5f,  0.5f, -1.0f,  0.0f,  0.0f,
        -0.5f,  0.5f, -0.5f, -1.0f,  0.0f,  0.0f,
        -0.5f, -0.5f, -0.5f, -1.0f,  0.0f,  0.0f,
        // +Y face
        -0.5f,  0.5f, -0.5f,  0.0f,  1.0f,  0.0f,
        -0.5f,  0.5f,  0.5f,  0.0f,  1.0f,  0.0f,
         0.5f,  0.5f,  0.5f,  0.0f,  1.0f,  0.0f,
        -0.5f,  0.5f, -0.5f,  0.0f,  1.0f,  0.0f,
         0.5f,  0.5f,  0.5f,  0.0f,  1.0f,  0.0f,
         0.5f,  0.5f, -0.5f,  0.0f,  1.0f,  0.0f,
        // -Y face
        -0.5f, -0.5f,  0.5f,  0.0f, -1.0f,  0.0f,
        -0.5f, -0.5f, -0.5f,  0.0f, -1.0f,  0.0f,
         0.5f, -0.5f, -0.5f,  0.0f, -1.0f,  0.0f,
        -0.5f, -0.5f,  0.5f,  0.0f, -1.0f,  0.0f,
         0.5f, -0.5f, -0.5f,  0.0f, -1.0f,  0.0f,
         0.5f, -0.5f,  0.5f,  0.0f, -1.0f,  0.0f,
        // +Z face
        -0.5f, -0.5f,  0.5f,  0.0f,  0.0f,  1.0f,
         0.5f, -0.5f,  0.5f,  0.0f,  0.0f,  1.0f,
         0.5f,  0.5f,  0.5f,  0.0f,  0.0f,  1.0f,
        -0.5f, -0.5f,  0.5f,  0.0f,  0.0f,  1.0f,
         0.5f,  0.5f,  0.5f,  0.0f,  0.0f,  1.0f,
        -0.5f,  0.5f,  0.5f,  0.0f,  0.0f,  1.0f,
        // -Z face
        -0.5f,  0.5f, -0.5f,  0.0f,  0.0f, -1.0f,
         0.5f,  0.5f, -0.5f,  0.0f,  0.0f, -1.0f,
         0.5f, -0.5f, -0.5f,  0.0f,  0.0f, -1.0f,
        -0.5f,  0.5f, -0.5f,  0.0f,  0.0f, -1.0f,
         0.5f, -0.5f, -0.5f,  0.0f,  0.0f, -1.0f,
        -0.5f, -0.5f, -0.5f,  0.0f,  0.0f, -1.0f
    };

    GLuint vao = 0;
    GLuint vbo = 0;
    glGenVertexArrays(1, &vao);
    glGenBuffers(1, &vbo);

    glBindVertexArray(vao);
    glBindBuffer(GL_ARRAY_BUFFER, vbo);
    glBufferData(GL_ARRAY_BUFFER, sizeof(kVertices), kVertices.data(), GL_STATIC_DRAW);

    constexpr GLsizei stride = 6 * sizeof(float);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, stride, nullptr);
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(
        1, 3, GL_FLOAT, GL_FALSE, stride, reinterpret_cast<const void*>(3 * sizeof(float)));

    glBindVertexArray(0);
    return Mesh(vao, vbo, 36, GL_TRIANGLES);
}

Mesh Mesh::createLines(const std::vector<LineVertex>& vertices) {
    GLuint vao = 0;
    GLuint vbo = 0;
    glGenVertexArrays(1, &vao);
    glGenBuffers(1, &vbo);

    glBindVertexArray(vao);
    glBindBuffer(GL_ARRAY_BUFFER, vbo);
    glBufferData(
        GL_ARRAY_BUFFER,
        static_cast<GLsizeiptr>(vertices.size() * sizeof(LineVertex)),
        vertices.data(),
        GL_STATIC_DRAW);

    constexpr GLsizei stride = sizeof(LineVertex);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, stride, nullptr);
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(
        1, 3, GL_FLOAT, GL_FALSE, stride, reinterpret_cast<const void*>(offsetof(LineVertex, r)));

    glBindVertexArray(0);
    return Mesh(vao, vbo, static_cast<GLsizei>(vertices.size()), GL_LINES);
}

void Mesh::draw() const {
    if (vao_ == 0 || vertex_count_ == 0) {
        return;
    }
    glBindVertexArray(vao_);
    glDrawArrays(primitive_, 0, vertex_count_);
    glBindVertexArray(0);
}

std::vector<LineVertex> buildGridLines(float extent, float minor_step, float major_step) {
    std::vector<LineVertex> verts;
    const int steps = static_cast<int>(std::round(extent / minor_step));
    const int major_ratio = std::max(1, static_cast<int>(std::round(major_step / minor_step)));

    for (int i = -steps; i <= steps; ++i) {
        const float coord = static_cast<float>(i) * minor_step;
        const bool is_major = (i % major_ratio) == 0;
        const float c = is_major ? 0.45f : 0.24f;

        verts.push_back(LineVertex{-extent, coord, 0.0f, c, c, c});
        verts.push_back(LineVertex{ extent, coord, 0.0f, c, c, c});

        verts.push_back(LineVertex{coord, -extent, 0.0f, c, c, c});
        verts.push_back(LineVertex{coord,  extent, 0.0f, c, c, c});
    }
    return verts;
}

std::vector<LineVertex> buildAxesLines(float length) {
    return {
        {0.0f, 0.0f, 0.0f, 1.0f, 0.15f, 0.15f}, {length, 0.0f, 0.0f, 1.0f, 0.15f, 0.15f},
        {0.0f, 0.0f, 0.0f, 0.15f, 1.0f, 0.15f}, {0.0f, length, 0.0f, 0.15f, 1.0f, 0.15f},
        {0.0f, 0.0f, 0.0f, 0.20f, 0.45f, 1.0f}, {0.0f, 0.0f, length, 0.20f, 0.45f, 1.0f}
    };
}

}  // namespace rsim::viewer
