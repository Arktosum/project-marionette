#include "viewer/shader.hpp"

#include <stdexcept>
#include <string>
#include <vector>

namespace rsim::viewer {

namespace {

GLuint compileStage(GLenum type, const char* src, const char* label) {
    const GLuint shader = glCreateShader(type);
    glShaderSource(shader, 1, &src, nullptr);
    glCompileShader(shader);

    GLint ok = 0;
    glGetShaderiv(shader, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        GLint len = 0;
        glGetShaderiv(shader, GL_INFO_LOG_LENGTH, &len);
        std::string log(static_cast<std::size_t>(len > 0 ? len : 1), '\0');
        if (len > 0) {
            glGetShaderInfoLog(shader, len, nullptr, log.data());
        }
        glDeleteShader(shader);
        throw std::runtime_error(std::string(label) + " shader compile failed: " + log);
    }
    return shader;
}

}  // namespace

ShaderProgram::~ShaderProgram() {
    if (id_ != 0) {
        glDeleteProgram(id_);
    }
}

ShaderProgram::ShaderProgram(ShaderProgram&& other) noexcept : id_(other.id_) {
    other.id_ = 0;
}

ShaderProgram& ShaderProgram::operator=(ShaderProgram&& other) noexcept {
    if (this != &other) {
        if (id_ != 0) {
            glDeleteProgram(id_);
        }
        id_ = other.id_;
        other.id_ = 0;
    }
    return *this;
}

ShaderProgram ShaderProgram::create(const char* vertex_src, const char* fragment_src) {
    const GLuint vs = compileStage(GL_VERTEX_SHADER, vertex_src, "Vertex");
    GLuint fs = 0;
    try {
        fs = compileStage(GL_FRAGMENT_SHADER, fragment_src, "Fragment");
    } catch (...) {
        glDeleteShader(vs);
        throw;
    }

    const GLuint prog = glCreateProgram();
    glAttachShader(prog, vs);
    glAttachShader(prog, fs);
    glLinkProgram(prog);
    glDeleteShader(vs);
    glDeleteShader(fs);

    GLint ok = 0;
    glGetProgramiv(prog, GL_LINK_STATUS, &ok);
    if (!ok) {
        GLint len = 0;
        glGetProgramiv(prog, GL_INFO_LOG_LENGTH, &len);
        std::string log(static_cast<std::size_t>(len > 0 ? len : 1), '\0');
        if (len > 0) {
            glGetProgramInfoLog(prog, len, nullptr, log.data());
        }
        glDeleteProgram(prog);
        throw std::runtime_error("Shader program link failed: " + log);
    }

    return ShaderProgram(prog);
}

void ShaderProgram::use() const {
    glUseProgram(id_);
}

void ShaderProgram::setMat4(const char* name, const Mat4f& m) const {
    const GLint loc = glGetUniformLocation(id_, name);
    glUniformMatrix4fv(loc, 1, GL_FALSE, m.data());
}

void ShaderProgram::setVec3(const char* name, float x, float y, float z) const {
    const GLint loc = glGetUniformLocation(id_, name);
    glUniform3f(loc, x, y, z);
}

}  // namespace rsim::viewer
