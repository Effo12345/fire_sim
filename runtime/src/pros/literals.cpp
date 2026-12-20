// vdml_motors.cpp defines these in pros::literals, while the header declares them in pros::v5::literals. GCC treats the
// two as one namespace because v5 is inline. Clang doesn't, so the declared ones would be missing.
#include "pros/motors.hpp"

namespace pros::inline v5::literals {

const pros::Motor operator""_mtr(const unsigned long long int port) {
    return pros::Motor(static_cast<std::int8_t>(port));
}

const pros::Motor operator""_rmtr(const unsigned long long int port) {
    return pros::Motor(static_cast<std::int8_t>(-static_cast<int>(port)));
}

} // namespace pros::inline v5::literals
