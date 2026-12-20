#pragma once
// Files on the computer itself. The program's fopen is replaced to reach the SD card folder, so fire_sim's own files
// have to be opened here.
#include <cstdio>
#include <string>

namespace fire_sim {

FILE *openHostFile(const std::string &path, const char *mode);

// Returns false if the file can't be read
bool readHostFile(const std::string &path, std::string &out);

} // namespace fire_sim
