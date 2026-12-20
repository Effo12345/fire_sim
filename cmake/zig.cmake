# Toolchain file: builds everything with Zig, the compiler users get
set(CMAKE_C_COMPILER zig cc)
set(CMAKE_CXX_COMPILER zig c++)

# Zig's archiver is a subcommand, which CMAKE_AR can't express
foreach(language C CXX)
  set(CMAKE_${language}_ARCHIVE_CREATE "zig ar qc <TARGET> <OBJECTS>")
  set(CMAKE_${language}_ARCHIVE_APPEND "zig ar q <TARGET> <OBJECTS>")
  set(CMAKE_${language}_ARCHIVE_FINISH "zig ranlib <TARGET>")
endforeach()
