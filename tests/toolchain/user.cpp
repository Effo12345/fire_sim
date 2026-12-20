// Stands in for a team's code. Everything fire_sim needs from the compiler and C library is checked here.
#include "shared.hpp"

#include <condition_variable>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace {
int failures = 0;

void check(bool ok, const char *name) {
    std::printf("%s  %s\n", ok ? "pass" : "FAIL", name);
    failures += ok ? 0 : 1;
}

struct Global {
    int kernel = kernelReady();
};

Global global;
thread_local int local_value = 0;

// Two threads hand one token back and forth, which is how the scheduler will run tasks
std::string handoff() {
    std::mutex mutex;
    std::condition_variable changed;
    std::string order;
    int turn = 0;

    auto run = [&](int id) {
        local_value = id;

        for (int i = 0; i < 1000; ++i) {
            std::unique_lock lock(mutex);
            changed.wait(lock, [&] { return turn == id; });

            order += static_cast<char>('a' + local_value);
            turn = 1 - id;
            changed.notify_all();
        }
    };

    std::thread first(run, 0);
    std::thread second(run, 1);
    first.join();
    second.join();

    return order;
}

bool catchesInThread() {
    bool caught = false;

    std::thread thread([&] {
        try {
            throw std::runtime_error("expected");
        } catch (const std::exception &) {
            caught = true;
        }
    });
    thread.join();

    return caught;
}
}

// Overrides the library default. autonomous is left out on purpose
extern "C" void opcontrol(void) {}

int runChecks() {
    check(global.kernel == 1, "constructor priority 102 runs before C++ globals");
    check(static_cast<char>(0xff) == 255, "char is unsigned");

    std::string expected;
    for (int i = 0; i < 1000; ++i) {
        expected += "ab";
    }

    check(handoff() == expected, "threads hand off in order");
    check(catchesInThread(), "exceptions work in threads");

    {
        FILE *file = std::fopen("/usd/c.txt", "w");
        check(file != nullptr, "fopen writes to the SD folder");
        if (file) {
            std::fprintf(file, "from c %d", 42);
            std::fclose(file);
        }
    }

    std::string line;
    std::ifstream input("/usd/c.txt");
    std::getline(input, line);
    check(line == "from c 42", "ifstream reads what fopen wrote");

    {
        std::ofstream output("/usd/stream.txt");
        output << "from stream " << 1.5;
    }

    char text[32] = {};
    if (FILE *file = std::fopen("stream.txt", "r")) {
        std::fgets(text, sizeof text, file);
        std::fclose(file);
    }
    check(std::string(text) == "from stream 1.5", "ofstream writes there too, and /usd is optional");
    check(!std::ifstream("/usd/missing.txt"), "a missing file fails to open");

    check(lcd::initialize && lcd::initialize(), "weak declarations resolve to the runtime");
    check(lcd::weakBody(), "the runtime's function replaces a weak body in a header");

    autonomous();
    opcontrol();
    check(callbackCount() == 1, "library default fills in only the missing callback");

    std::printf("%d failed\n", failures);
    std::cout.flush();

    return failures ? 1 : 0;
}
