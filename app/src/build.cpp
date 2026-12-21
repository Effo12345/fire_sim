#include "build.hpp"

#include "process.hpp"

#include <algorithm>
#include <atomic>
#include <cstdio>
#include <fstream>
#include <iterator>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <thread>

namespace fs = std::filesystem;

namespace fire_sim::app {
namespace {
constexpr const char *kCallbacks[] = {"initialize", "disabled", "competition_initialize", "autonomous", "opcontrol"};

struct Job {
    std::string label;
    fs::path object;
    std::vector<std::string> command;
};

std::string readFile(const fs::path &path) {
    std::ifstream file(path, std::ios::binary);

    return {std::istreambuf_iterator<char>(file), {}};
}

void writeFile(const fs::path &path, const std::string &text) {
    std::ofstream(path, std::ios::binary) << text;
}

// UTF-8 with forward slashes, which every compiler here accepts
std::string text(const fs::path &path) {
    const std::u8string name = path.generic_u8string();

    return {name.begin(), name.end()};
}

fs::path pathFrom(const std::string &name) {
    return fs::path(std::u8string(name.begin(), name.end()));
}

std::string joined(const std::vector<std::string> &command) {
    std::string line;
    for (const std::string &argument : command) {
        line += argument + '\n';
    }

    return line;
}

bool isCpp(const fs::path &path) {
    const std::string extension = path.extension().string();

    return extension == ".cpp" || extension == ".cc" || extension == ".cxx" || extension == ".c++";
}

std::vector<fs::path> sourcesIn(const fs::path &folder) {
    std::vector<fs::path> sources;

    for (const auto &entry : fs::recursive_directory_iterator(folder)) {
        if (entry.is_regular_file() && (isCpp(entry.path()) || entry.path().extension() == ".c")) {
            sources.push_back(entry.path());
        }
    }

    // Link order decides the order of global constructors, so it must not depend on the file system
    std::sort(sources.begin(), sources.end());

    return sources;
}

// The team's code sees the template's headers and fire_sysid gets built from fire_sim's, so they must agree
void checkSysidHeaders(const fs::path &project, const fs::path &home) {
    const std::pair<fs::path, fs::path> headers[] = {
        {project / "include" / "fire_sysid.hpp", home / "sysid" / "include" / "fire_sysid.hpp"},
        {project / "include" / "fire" / "robot_config.hpp", home / "model" / "include" / "fire" / "robot_config.hpp"}};

    for (const auto &[theirs, ours] : headers) {
        if (!fs::exists(theirs) || readFile(theirs) != readFile(ours)) {
            throw std::runtime_error(text(theirs) + " doesn't match this fire_sim's fire_sysid, which builds in place "
                                                    "of firmware/fire_sysid.a. Apply the fire_sysid template that "
                                                    "comes with this fire_sim");
        }
    }
}

fs::path beside(const fs::path &object, const char *extension) {
    fs::path path = object;
    path += extension;

    return path;
}

bool upToDate(const Job &job) {
    std::error_code error;
    const auto built = fs::last_write_time(job.object, error);
    if (error || readFile(beside(job.object, ".cmd")) != joined(job.command)) {
        return false;
    }

    const std::vector<std::string> dependencies = parseDependencies(readFile(beside(job.object, ".d")));

    return !dependencies.empty() && std::all_of(dependencies.begin(), dependencies.end(), [&](const std::string &name) {
        const auto changed = fs::last_write_time(pathFrom(name), error);

        return !error && changed <= built;
    });
}

// Compiles what changed, several files at a time
void compile(const std::vector<Job> &jobs, bool verbose) {
    std::vector<const Job *> stale;
    for (const Job &job : jobs) {
        if (!upToDate(job)) {
            stale.push_back(&job);
        }
    }

    std::atomic<std::size_t> next{0};
    std::atomic<int> failures{0};
    std::mutex printing;

    const auto work = [&] {
        for (std::size_t i; (i = next++) < stale.size();) {
            const Job &job = *stale[i];
            std::error_code ignored;
            fs::create_directories(job.object.parent_path(), ignored);
            fs::remove(beside(job.object, ".cmd"), ignored);

            std::string output;
            const int code = runProcess(job.command, output);
            if (code == 0) {
                writeFile(beside(job.object, ".cmd"), joined(job.command));
            } else {
                ++failures;
            }

            const std::lock_guard lock(printing);
            if (verbose || code != 0 || !output.empty()) {
                std::fprintf(stderr, "%s\n%s", job.label.c_str(), output.c_str());
            }

            if (code == -1) {
                std::fprintf(stderr, "could not start %s\n", job.command.front().c_str());
            }
        }
    };

    const std::size_t count = std::min<std::size_t>(stale.size(), std::max(1u, std::thread::hardware_concurrency()));
    std::vector<std::thread> workers;
    for (std::size_t i = 0; i < count; ++i) {
        workers.emplace_back(work);
    }

    for (std::thread &worker : workers) {
        worker.join();
    }

    if (failures > 0) {
        throw std::runtime_error(std::to_string(failures) + (failures == 1 ? " file" : " files") + " did not compile");
    }
}

// Runs a command whose arguments may be too long for a Windows command line
void runWithArgumentFile(std::vector<std::string> command, const std::vector<std::string> &arguments,
                         const fs::path &file, const std::string &failure) {
    std::string lines;
    for (const std::string &argument : arguments) {
        lines += '"' + argument + "\"\n";
    }

    writeFile(file, lines);
    command.push_back("@" + text(file));

    std::string output;
    const int code = runProcess(command, output);
    if (code != 0) {
        throw std::runtime_error(failure + "\n" + output);
    }
}
} // namespace

std::vector<std::string> parseDependencies(const std::string &contents) {
    std::vector<std::string> names;

    // The first colon followed by a space ends the target. A Windows drive letter's colon isn't
    std::size_t i = contents.find(": ");
    if (i == std::string::npos) {
        return names;
    }

    std::string name;
    const auto finish = [&] {
        if (!name.empty()) {
            names.push_back(name);
            name.clear();
        }
    };

    for (i += 2; i < contents.size(); ++i) {
        const char c = contents[i];
        const char following = i + 1 < contents.size() ? contents[i + 1] : '\0';

        if (c == '\\' && (following == '\n' || following == '\r')) {
            finish();
            i = contents.find('\n', i);
        } else if ((c == '\\' && (following == ' ' || following == '#')) || (c == '$' && following == '$')) {
            name += following;
            ++i;
        } else if (c == '\n') {
            break;
        } else if (c == ' ' || c == '\r') {
            finish();
        } else {
            name += c;
        }
    }

    finish();

    return names;
}

std::string makeVariable(const std::string &makefile, const std::string &name, const std::string &fallback) {
    std::istringstream lines(makefile);
    std::string value = fallback;

    for (std::string line; std::getline(lines, line);) {
        line = line.substr(0, line.find('#'));
        const std::size_t equals = line.find('=');
        if (equals == std::string::npos) {
            continue;
        }

        std::string key = line.substr(0, equals);
        key.erase(std::remove_if(key.begin(), key.end(), [](char c) { return c == ' ' || c == ':' || c == '?'; }),
                  key.end());
        if (key != name) {
            continue;
        }

        const std::size_t first = line.find_first_not_of(" \t", equals + 1);
        const std::size_t last = line.find_last_not_of(" \t\r");
        value = first == std::string::npos ? "" : line.substr(first, last - first + 1);
    }

    return value;
}

fs::path buildProject(const BuildSettings &settings) {
    const fs::path project = fs::absolute(settings.project).lexically_normal();
    const fs::path runtime = settings.home / "runtime";

    if (!fs::exists(project / "include" / "api.h") || !fs::is_directory(project / "src")) {
        throw std::runtime_error(text(project) + " is not a PROS project: it needs src/ and include/api.h");
    }

    if (!fs::exists(runtime / "include" / "fire_sim.hpp")) {
        throw std::runtime_error("fire_sim's own files are missing from " + text(settings.home));
    }

    const fs::path out = project / ".fire_sim" / (settings.target.empty() ? "native" : settings.target);
    fs::create_directories(out);
    writeFile(project / ".fire_sim" / ".gitignore", "*\n");

    const std::string makefile = readFile(project / "Makefile");
    const std::string cpp_standard = makeVariable(makefile, "CXX_STANDARD", "gnu++26");
    const std::string c_standard = makeVariable(makefile, "C_STANDARD", "gnu23");

    std::vector<std::string> target;
    if (!settings.target.empty()) {
        target = {"-target", settings.target};
    }

    const auto command = [&](const fs::path &source, const fs::path &object, const std::string &standard,
                             const std::vector<std::string> &flags) {
        std::vector<std::string> line{settings.zig, isCpp(source) ? "c++" : "cc"};
        line.insert(line.end(), target.begin(), target.end());
        line.insert(line.end(), {"-std=" + standard, "-g", "-O2", "-ffp-contract=off", "-funsigned-char",
                                 "-DFIRE_SIM=" FIRE_SIM_VERSION_TEXT, "-I" + text(runtime / "include"),
                                 // pros/screen.h defines _GNU_SOURCE, which Linux builds already have
                                 "-Wno-macro-redefined"});
        line.insert(line.end(), flags.begin(), flags.end());
        line.insert(line.end(), {"-MD", "-MF", text(beside(object, ".d")), "-c", text(source), "-o", text(object)});

        return line;
    };

    const std::string project_headers = "-I" + text(project / "include");
    std::vector<Job> jobs;
    std::vector<fs::path> user_objects, runtime_objects, default_objects;

    const auto add = [&](std::vector<fs::path> &group, const fs::path &source, const fs::path &name,
                         const std::string &standard, const std::vector<std::string> &flags) {
        const fs::path object = beside(out / name, ".o");
        group.push_back(object);
        jobs.push_back({text(source.filename()), object, command(source, object, standard, flags)});
    };

    //=== The team's code ===//
    std::vector<std::string> user_flags{project_headers, "-I" + text(project / "src"), "-include",
                                        text(runtime / "include" / "fire_sim_newlib.h"),
                                        // Locals the code forgot to set read as zero, so that runs repeat
                                        "-ftrivial-auto-var-init=zero", "-Wuninitialized", "-Wsometimes-uninitialized",
                                        // Without LVGL the headers call pros::lcd deprecated, but here it works
                                        "-Wno-deprecated-declarations"};
    if (settings.checked) {
        user_flags.insert(user_flags.end(), {"-fsanitize=undefined", "-fsanitize-trap=undefined"});
    } else {
        user_flags.push_back("-fno-sanitize=undefined");
    }

    for (const fs::path &source : sourcesIn(project / "src")) {
        std::vector<std::string> flags = user_flags;
        std::istringstream extra(makeVariable(makefile, isCpp(source) ? "EXTRA_CXXFLAGS" : "EXTRA_CFLAGS", ""));
        flags.insert(flags.end(), std::istream_iterator<std::string>(extra), {});

        add(user_objects, source, fs::path("user") / source.lexically_relative(project / "src"),
            isCpp(source) ? cpp_standard : c_standard, flags);
    }

    //=== The runtime, against this project's PROS headers ===//
    const std::vector<std::string> runtime_flags{project_headers,
                                                 "-I" + text(runtime / "src"),
                                                 "-I" + text(runtime / "shim"),
                                                 "-I" + text(settings.home / "model" / "include"),
                                                 "-I" + text(settings.home / "config" / "include"),
                                                 "-I" + text(settings.home / "world" / "include"),
                                                 "-fno-sanitize=undefined"};
    std::vector<std::string> own_flags = runtime_flags;
    own_flags.insert(own_flags.end(), {"-Wall", "-Wextra"});

    for (const char *folder : {"kernel", "pros", "sim"}) {
        for (const fs::path &source : sourcesIn(runtime / "src" / folder)) {
            add(runtime_objects, source, fs::path("runtime") / folder / source.filename(), "gnu++26", own_flags);
        }
    }

    std::vector<std::string> shared_flags = own_flags;
    shared_flags.insert(shared_flags.end(), {"-isystem", text(settings.toml / "include")});

    for (const char *folder : {"model", "config", "world"}) {
        for (const fs::path &source : sourcesIn(settings.home / folder / "src")) {
            add(runtime_objects, source, fs::path("runtime") / folder / source.filename(), "gnu++26", shared_flags);
        }
    }

    //=== fire_sysid, from fire_sim's own source in place of the brain's library ===//
    if (fs::exists(project / "firmware" / "fire_sysid.a")) {
        checkSysidHeaders(project, settings.home);

        std::vector<std::string> sysid_flags = shared_flags;
        sysid_flags.insert(sysid_flags.end(), {"-I" + text(settings.home / "log" / "include"),
                                               "-I" + text(settings.home / "sysid" / "include")});

        for (const char *folder : {"log/src", "sysid/src", "sysid/pros"}) {
            const fs::path from = settings.home / fs::path(folder);
            const std::string name = from.parent_path().filename().string() + "_" + from.filename().string();
            const fs::path to = fs::path("runtime") / name;
            for (const fs::path &source : sourcesIn(from)) {
                add(runtime_objects, source, to / source.filename(), "gnu++26", sysid_flags);
            }
        }
    }

    // The kernel gets these two from headers the shims don't include
    std::vector<std::string> wrapper_flags = runtime_flags;
    wrapper_flags.insert(wrapper_flags.end(),
                         {"-include", "vector", "-include", "string", "-Wno-deprecated-declarations"});

    for (const fs::path &source : sourcesIn(runtime / "third_party" / "pros")) {
        add(runtime_objects, source, fs::path("runtime") / "wrappers" / source.filename(), "gnu++26", wrapper_flags);
    }

    for (const std::string callback : kCallbacks) {
        for (const char *file : {"c_default.c", "cpp_bridge.cpp", "cpp_default.cpp"}) {
            const fs::path source = runtime / "src" / "callbacks" / file;
            add(default_objects, source, fs::path("callbacks") / (callback + "_" + file),
                isCpp(source) ? "gnu++26" : "gnu23", {"-DCALLBACK=" + callback});
        }
    }

    const auto newest = [](const fs::path &path) {
        std::error_code error;
        const auto time = fs::last_write_time(path, error);

        return error ? fs::file_time_type::min() : time;
    };

    compile(jobs, settings.verbose);

    //=== Linking ===//
    const bool windows = settings.target.find("windows") != std::string::npos ||
#ifdef _WIN32
                         settings.target.empty();
#else
                         false;
#endif
    const fs::path program = out / (windows ? "robot.exe" : "robot");
    const fs::path library = out / "libcallbacks.a";

    std::vector<std::string> arguments;
    for (const auto *group : {&user_objects, &runtime_objects}) {
        for (const fs::path &object : *group) {
            arguments.push_back(text(object));
        }
    }

    const std::string link_record = joined(arguments);
    const bool fresh =
        readFile(beside(program, ".link")) == link_record &&
        std::all_of(jobs.begin(), jobs.end(), [&](const Job &job) { return newest(job.object) <= newest(program); });
    if (fresh && fs::exists(program)) {
        return program;
    }

    std::vector<std::string> defaults{text(library)};
    for (const fs::path &object : default_objects) {
        defaults.push_back(text(object));
    }

    // An archive keeps members that are no longer listed, and a program may still be running under the old name
    std::error_code ignored;
    fs::remove(library, ignored);
    fs::remove(program, ignored);

    runWithArgumentFile({settings.zig, "ar", "rcs"}, defaults, out / "archive.args", "could not build the defaults");

    arguments.push_back(text(library));
    arguments.insert(arguments.end(), {"-o", text(program)});
    if (windows) {
        arguments.insert(arguments.end(), {"-lshell32", "-lws2_32"});
    }

    std::vector<std::string> link{settings.zig, "c++"};
    link.insert(link.end(), target.begin(), target.end());
    runWithArgumentFile(link, arguments, out / "link.args", "the program did not link");
    writeFile(beside(program, ".link"), link_record);

    return program;
}

} // namespace fire_sim::app
