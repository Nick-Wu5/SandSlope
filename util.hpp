#ifndef _COMMON_HPP
#define _COMMON_HPP

#include <glad/gl.h>
#include <string>

// Compile a vertex + fragment shader pair from files and link them into a program.
// Throws with the compile or link log on failure.
GLuint buildProgram(const std::string &vertFile, const std::string &fragFile);

#endif
