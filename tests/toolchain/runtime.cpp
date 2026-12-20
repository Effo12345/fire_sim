// Stands in for the PROS layer: maps SD card paths, owns main, and provides what the user code leaves out.
#define TOOLCHAIN_RUNTIME
#include "shared.hpp"

#include <cstdio>
#include <cstring>
#include <string>

#include <fcntl.h>
#ifdef _WIN32
#include <io.h>
#include <sys/stat.h>
#include <windows.h>
#else
#include <unistd.h>
#endif

namespace {
// Plain data, because constructors with priority 102 run before any C++ global
int kernel_ready = 0;

__attribute__((constructor(102))) void initKernel() {
    kernel_ready = 1;
}

std::string sdPath(const char *path) {
    if (std::strncmp(path, "/usd/", 5) == 0) {
        path += 5;
    }

    return std::string("sdcard/") + path;
}
}

extern "C" int kernelReady() {
    return kernel_ready;
}

// Replaces the C library's fopen for the whole program, including the statically linked libc++
extern "C" FILE *fopen(const char *path, const char *mode) {
    const std::string real = sdPath(path);
    const bool update = std::strchr(mode, '+') != nullptr;

    int flags = update ? O_RDWR : (mode[0] == 'r' ? O_RDONLY : O_WRONLY);
    if (mode[0] == 'w') {
        flags |= O_CREAT | O_TRUNC;
    } else if (mode[0] == 'a') {
        flags |= O_CREAT | O_APPEND;
    }

#ifdef _WIN32
    flags |= std::strchr(mode, 'b') ? _O_BINARY : _O_TEXT;
    const int fd = _open(real.c_str(), flags, _S_IREAD | _S_IWRITE);

    return fd < 0 ? nullptr : _fdopen(fd, mode);
#else
    const int fd = open(real.c_str(), flags, 0644);

    return fd < 0 ? nullptr : fdopen(fd, mode);
#endif
}

namespace lcd {
bool initialize() {
    return true;
}
}

extern "C" bool weakBody() {
    return true;
}

int main() {
    return runChecks();
}
