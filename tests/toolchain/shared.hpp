#pragma once

extern "C" int kernelReady();
extern "C" void autonomous(void);
extern "C" void opcontrol(void);
extern "C" int callbackCount(void);

// Same shape as pros/llemu.hpp: declared weak, defined elsewhere
namespace lcd {
extern __attribute__((weak)) bool initialize();
}

int runChecks();
