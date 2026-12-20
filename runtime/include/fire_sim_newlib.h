#pragma once
// Names the V5's C library has and a computer's may not. Included ahead of every file of the team's code.
#ifndef __linux__
#include <math.h>

#ifndef isnanf
#define isnanf(x) __builtin_isnan((float)(x))
#endif

#ifndef isinff
#define isinff(x) __builtin_isinf((float)(x))
#endif

#ifndef finitef
#define finitef(x) __builtin_isfinite((float)(x))
#endif
#endif
