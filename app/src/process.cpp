#include "process.hpp"

#include <cstdio>
#include <cstdlib>
#include <stdexcept>

#ifdef _WIN32
#include <windows.h>
#else
#include <cerrno>
#include <csignal>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

extern char **environ;
#endif

namespace fire_sim::app {
namespace {
#ifdef _WIN32
std::wstring wide(const std::string &text) {
    const int size = MultiByteToWideChar(CP_UTF8, 0, text.c_str(), -1, nullptr, 0);
    std::wstring out(static_cast<std::size_t>(size), L'\0');
    MultiByteToWideChar(CP_UTF8, 0, text.c_str(), -1, out.data(), size);
    out.pop_back();

    return out;
}

// Quotes one argument the way the C runtime splits them again
std::string quoted(const std::string &argument) {
    std::string out = "\"";
    std::size_t backslashes = 0;

    for (const char c : argument) {
        if (c == '\\') {
            ++backslashes;
            continue;
        }

        out.append(c == '"' ? backslashes * 2 + 1 : backslashes, '\\');
        backslashes = 0;
        out += c;
    }

    out.append(backslashes * 2, '\\');

    return out + "\"";
}

std::wstring commandLine(const std::vector<std::string> &command) {
    std::string line;
    for (const std::string &argument : command) {
        line += (line.empty() ? "" : " ") + quoted(argument);
    }

    return wide(line);
}

int run(const std::vector<std::string> &command, std::string *output) {

    HANDLE read_end = nullptr, write_end = nullptr;
    STARTUPINFOW startup{};
    startup.cb = sizeof startup;

    if (output) {
        SECURITY_ATTRIBUTES inherit{sizeof inherit, nullptr, TRUE};
        if (!CreatePipe(&read_end, &write_end, &inherit, 0)) {
            return -1;
        }

        SetHandleInformation(read_end, HANDLE_FLAG_INHERIT, 0);
        startup.dwFlags = STARTF_USESTDHANDLES;
        startup.hStdInput = GetStdHandle(STD_INPUT_HANDLE);
        startup.hStdOutput = write_end;
        startup.hStdError = write_end;
    }

    std::wstring text = commandLine(command);
    PROCESS_INFORMATION process{};
    const bool started =
        CreateProcessW(nullptr, text.data(), nullptr, nullptr, TRUE, 0, nullptr, nullptr, &startup, &process);

    if (output) {
        CloseHandle(write_end);
        char buffer[4096];

        for (DWORD n = 0; started && ReadFile(read_end, buffer, sizeof buffer, &n, nullptr) && n > 0;) {
            output->append(buffer, n);
        }

        CloseHandle(read_end);
    }

    if (!started) {
        return -1;
    }

    DWORD code = 0;
    WaitForSingleObject(process.hProcess, INFINITE);
    GetExitCodeProcess(process.hProcess, &code);
    CloseHandle(process.hThread);
    CloseHandle(process.hProcess);

    return static_cast<int>(code);
}
#else
int run(const std::vector<std::string> &command, std::string *output) {
    std::vector<char *> arguments;
    for (const std::string &argument : command) {
        arguments.push_back(const_cast<char *>(argument.c_str()));
    }
    arguments.push_back(nullptr);

    int ends[2] = {-1, -1};
    posix_spawn_file_actions_t actions;
    posix_spawn_file_actions_init(&actions);

    if (output) {
        if (pipe(ends) != 0) {
            return -1;
        }

        posix_spawn_file_actions_adddup2(&actions, ends[1], STDOUT_FILENO);
        posix_spawn_file_actions_adddup2(&actions, ends[1], STDERR_FILENO);
        posix_spawn_file_actions_addclose(&actions, ends[0]);
        posix_spawn_file_actions_addclose(&actions, ends[1]);
    }

    pid_t child = 0;
    const bool started = posix_spawnp(&child, arguments[0], &actions, nullptr, arguments.data(), environ) == 0;
    posix_spawn_file_actions_destroy(&actions);

    if (output) {
        close(ends[1]);
        char buffer[4096];

        for (ssize_t n; started && (n = read(ends[0], buffer, sizeof buffer)) > 0;) {
            output->append(buffer, static_cast<std::size_t>(n));
        }

        close(ends[0]);
    }

    if (!started) {
        return -1;
    }

    int status = 0;
    while (waitpid(child, &status, 0) < 0 && errno == EINTR) {
    }

    return WIFEXITED(status) ? WEXITSTATUS(status) : 128 + WTERMSIG(status);
}
#endif
} // namespace

#ifdef _WIN32
Child::Child(const std::vector<std::string> &command) {
    std::fflush(nullptr);

    STARTUPINFOW startup{};
    startup.cb = sizeof startup;
    std::wstring text = commandLine(command);
    PROCESS_INFORMATION process{};
    if (!CreateProcessW(nullptr, text.data(), nullptr, nullptr, FALSE, 0, nullptr, nullptr, &startup, &process)) {
        throw std::runtime_error("could not start " + command.front());
    }

    CloseHandle(process.hThread);
    process_ = reinterpret_cast<std::intptr_t>(process.hProcess);
}

bool Child::running() {
    return WaitForSingleObject(reinterpret_cast<HANDLE>(process_), 0) == WAIT_TIMEOUT;
}

Child::~Child() {
    const HANDLE process = reinterpret_cast<HANDLE>(process_);
    TerminateProcess(process, 1);
    WaitForSingleObject(process, INFINITE);
    CloseHandle(process);
}
#else
Child::Child(const std::vector<std::string> &command) {
    std::fflush(nullptr);

    std::vector<char *> arguments;
    for (const std::string &argument : command) {
        arguments.push_back(const_cast<char *>(argument.c_str()));
    }
    arguments.push_back(nullptr);

    pid_t child = 0;
    if (posix_spawnp(&child, arguments[0], nullptr, nullptr, arguments.data(), environ) != 0) {
        throw std::runtime_error("could not start " + command.front());
    }

    process_ = child;
}

bool Child::running() {
    if (process_ != 0 && waitpid(static_cast<pid_t>(process_), nullptr, WNOHANG) != 0) {
        process_ = 0;
    }

    return process_ != 0;
}

Child::~Child() {
    if (running()) {
        kill(static_cast<pid_t>(process_), SIGKILL);
        waitpid(static_cast<pid_t>(process_), nullptr, 0);
    }
}
#endif

int runProcess(const std::vector<std::string> &command) {
    std::fflush(nullptr);

    return run(command, nullptr);
}

int runProcess(const std::vector<std::string> &command, std::string &output) {
    return run(command, &output);
}

} // namespace fire_sim::app
