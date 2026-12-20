#pragma once
#include <cstdint>
#include <string>
#include <vector>

namespace fire_sim::app {

// Runs a program and waits for it. Output goes to ours. Returns its exit code, or -1 if it couldn't start
int runProcess(const std::vector<std::string> &command);

// Same, but collects stdout and stderr instead of showing them
int runProcess(const std::vector<std::string> &command, std::string &output);

// A program running beside ours. It ends with this object
class Child {
  public:
    explicit Child(const std::vector<std::string> &command); // Throws std::runtime_error if it can't start
    ~Child();
    Child(const Child &) = delete;
    Child &operator=(const Child &) = delete;

    bool running();

  private:
    std::intptr_t process_ = 0;
};

} // namespace fire_sim::app
