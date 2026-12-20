#pragma once

extern "C" int kernelReady();
extern "C" void autonomous(void);
extern "C" void opcontrol(void);
extern "C" int callbackCount(void);

// Same shape as pros/llemu.hpp: declared weak, defined elsewhere
namespace lcd {
extern __attribute__((weak)) bool initialize();

// Same shape as lcd_print in pros/llemu.h: every file gets an empty weak body, and the runtime has the real one
#ifndef TOOLCHAIN_RUNTIME
extern "C" bool __attribute__((weak)) weakBody() {
    return false;
}
#endif
}

int runChecks();
