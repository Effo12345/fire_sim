// FIRE_SIM, fire_sim.hpp, the SD card folder, and how the compiler is set up.
#include "check.hpp"

#include <fstream>
#include <string>

#if FIRE_SIM < 100
#error "FIRE_SIM should be the version as an integer"
#endif

extern "C" int versionInC();

void opcontrol() {
    CHECK(versionInC() == FIRE_SIM);
    CHECK(static_cast<char>(-1) == 255); // Unsigned, as on the brain

    // 24 in forward, turned 90 degrees clockwise: facing +x
    fire_sim::reportPose(0, 24, 90);
    fire_sim::reportPose(1, 2, 0.5, {.meters_per_unit = 1, .degrees = false, .zero_heading = 0, .clockwise = false});
    fire_sim::plot("error", 1.5);

    CHECK(pros::usd::is_installed());
    {
        std::ofstream file("/usd/log.txt");
        file << "heading," << 12.5 << "\n";
    }

    std::ifstream file("/usd/log.txt");
    std::string line;
    std::getline(file, line);
    CHECK(line == "heading,12.5");

    if (FILE *appended = std::fopen("/usd/log.txt", "a")) {
        std::fputs("more\n", appended);
        std::fclose(appended);
    }

    std::ifstream again("/usd/log.txt");
    int lines = 0;
    while (std::getline(again, line)) {
        ++lines;
    }
    CHECK(lines == 2);
    CHECK(std::fopen("/usd/missing.txt", "r") == nullptr);

    finishTest();
}
