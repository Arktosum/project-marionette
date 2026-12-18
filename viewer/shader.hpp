#pragma once

#include <GL/glew.h>

#include "viewer/mat4f.hpp"

namespace rsim::viewer {

class ShaderProgram {
public:
    ShaderProgram() = default;
    ~ShaderProgram();

    ShaderProgram(const ShaderProgram&) = delete;
    ShaderProgram& operator=(const ShaderProgram&) = delete;

    ShaderProgram(ShaderProgram&& other) noexcept;
    ShaderProgram& operator=(ShaderProgram&& other) noexcept;

    static ShaderProgram create(const char* vertex_src, const char* fragment_src);

    void use() const;
    void setMat4(const char* name, const Mat4f& m) const;
    void setVec3(const char* name, float x, float y, float z) const;

private:
    explicit ShaderProgram(GLuint id) : id_(id) {}
    GLuint id_ = 0;
};

}  // namespace rsim::viewer
