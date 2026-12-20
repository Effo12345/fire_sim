#include "sim/host_file.hpp"

#include <cstring>

#include <fcntl.h>
#ifdef _WIN32
#include <io.h>
#include <sys/stat.h>
#else
#include <unistd.h>
#endif

namespace fire_sim {

FILE *openHostFile(const std::string &path, const char *mode) {
    const bool update = std::strchr(mode, '+') != nullptr;
    int flags = update ? O_RDWR : (mode[0] == 'r' ? O_RDONLY : O_WRONLY);

    if (mode[0] == 'w') {
        flags |= O_CREAT | O_TRUNC;
    } else if (mode[0] == 'a') {
        flags |= O_CREAT | O_APPEND;
    } else if (mode[0] != 'r') {
        return nullptr;
    }

    if (std::strchr(mode, 'x')) {
        flags |= O_EXCL;
    }

    const std::string stream_mode = std::string(1, mode[0]) + "b" + (update ? "+" : "");

#ifdef _WIN32
    // Always binary: the brain doesn't translate line endings
    const int fd = _open(path.c_str(), flags | _O_BINARY, _S_IREAD | _S_IWRITE);

    return fd < 0 ? nullptr : _fdopen(fd, stream_mode.c_str());
#else
    const int fd = open(path.c_str(), flags, 0644);

    return fd < 0 ? nullptr : fdopen(fd, stream_mode.c_str());
#endif
}

bool readHostFile(const std::string &path, std::string &out) {
    FILE *file = openHostFile(path, "r");
    if (!file) {
        return false;
    }

    char buffer[4096];
    out.clear();

    for (std::size_t n; (n = std::fread(buffer, 1, sizeof buffer, file)) > 0;) {
        out.append(buffer, n);
    }

    std::fclose(file);

    return true;
}

} // namespace fire_sim
