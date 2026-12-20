#include "build.hpp"

#include <doctest/doctest.h>

using namespace fire_sim::app;

TEST_CASE("dependency files") {
    using Names = std::vector<std::string>;

    CHECK(parseDependencies("out/a.o: src/a.cpp \\\n  include/b.h \\\n  include/c.h\n") ==
          Names{"src/a.cpp", "include/b.h", "include/c.h"});
    CHECK(parseDependencies("a.o: My\\ Robot/a.cpp cost$$.h\n") == Names{"My Robot/a.cpp", "cost$.h"});
    CHECK(parseDependencies("C:/out/a.o: C:/src/a.cpp \\\r\n C:/b.h\r\n") == Names{"C:/src/a.cpp", "C:/b.h"});
    CHECK(parseDependencies("C:/a.o: C:\\src\\a.cpp\n") == Names{"C:\\src\\a.cpp"});
    CHECK(parseDependencies("").empty());
}

TEST_CASE("Makefile variables") {
    const std::string makefile = "# CXX_STANDARD=gnu++17\nCXX_STANDARD:=gnu++20   # ours\nEXTRA_CXXFLAGS=\nA ?= x y\n";

    CHECK(makeVariable(makefile, "CXX_STANDARD", "gnu++26") == "gnu++20");
    CHECK(makeVariable(makefile, "C_STANDARD", "gnu23") == "gnu23");
    CHECK(makeVariable(makefile, "EXTRA_CXXFLAGS", "none") == "");
    CHECK(makeVariable(makefile, "A", "") == "x y");
}
