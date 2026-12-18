#pragma once

#include <vector>

#include <GL/glew.h>

namespace rsim::viewer {

struct LineVertex {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
    float r = 1.0f;
    float g = 1.0f;
    float b = 1.0f;
};

class Mesh {
public:
    Mesh() = default;
    ~Mesh();

    Mesh(const Mesh&) = delete;
    Mesh& operator=(const Mesh&) = delete;

    Mesh(Mesh&& other) noexcept;
    Mesh& operator=(Mesh&& other) noexcept;

    static Mesh createUnitCube();
    static Mesh createLines(const std::vector<LineVertex>& vertices);

    void draw() const;

private:
    Mesh(GLuint vao, GLuint vbo, GLsizei vertex_count, GLenum primitive)
        : vao_(vao), vbo_(vbo), vertex_count_(vertex_count), primitive_(primitive) {}

    GLuint vao_ = 0;
    GLuint vbo_ = 0;
    GLsizei vertex_count_ = 0;
    GLenum primitive_ = GL_TRIANGLES;
};

std::vector<LineVertex> buildGridLines(float extent = 2.0f,
                                       float minor_step = 0.1f,
                                       float major_step = 1.0f);
std::vector<LineVertex> buildAxesLines(float length);

}  // namespace rsim::viewer
