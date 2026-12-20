#pragma once
// Stands in for the kernel's private header, which the vendored wrappers in third_party/pros include.
#include "api.h"
#include "pros/apix.h"

// Only one task runs at a time and only PROS calls switch tasks, so these sections are already safe
#define portENTER_CRITICAL()
#define portEXIT_CRITICAL()
