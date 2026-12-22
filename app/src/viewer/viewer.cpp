#include "viewer/viewer.hpp"

#include "session.hpp"
#include "viewer/input.hpp"
#include "viewer/scene.hpp"

#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>
#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>
#include <implot.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <future>
#include <numbers>
#include <stdexcept>

namespace fire_sim::app {
namespace {
constexpr float kSide = 330, kPlots = 230; // Panel sizes, points
constexpr double kPlotTime = 10;           // s shown
// Least height of a plot's y axis, in its units, so auto-fit doesn't zoom in on a speed decaying to 1e-300.
// 1 is what ImPlot shows for a flat line. Teams' own plots may be in any unit, so theirs only skips the noise
constexpr double kMinSpan = 1, kMinUserSpan = 1e-6;
constexpr double kInch = 0.0254;
constexpr double kDegrees = 180 / std::numbers::pi;
constexpr std::uint32_t kStep = 10; // ms

constexpr ImVec4 kTrueColor{0.43f, 0.69f, 0.96f, 1}, kCodeColor{0.96f, 0.65f, 0.27f, 1};
constexpr ImVec4 kBad{0.95f, 0.42f, 0.42f, 1}, kGood{0.45f, 0.82f, 0.52f, 1};

// The only OpenGL the viewer calls itself
constexpr unsigned kColorBit = 0x4000, kRgba = 0x1908, kBytes = 0x1401;

template <class Function> Function *gl(const char *name) {
    return reinterpret_cast<Function *>(glfwGetProcAddress(name));
}

void put(std::ofstream &file, std::uint32_t value, int bytes) {
    for (int i = 0; i < bytes; ++i) {
        file.put(static_cast<char>(value >> (8 * i)));
    }
}

void saveBmp(const std::string &path, int width, int height, const std::vector<unsigned char> &rgba) {
    std::ofstream file(path, std::ios::binary);
    const auto size = static_cast<std::uint32_t>(rgba.size());
    file << "BM";
    put(file, 54 + size, 4);
    put(file, 0, 4);
    put(file, 54, 4);
    put(file, 40, 4);
    put(file, static_cast<std::uint32_t>(width), 4);
    put(file, static_cast<std::uint32_t>(height), 4);
    put(file, 1, 2);
    put(file, 32, 2);
    put(file, 0, 4);
    put(file, size, 4);
    for (int i = 0; i < 4; ++i) {
        put(file, 0, 4);
    }

    std::vector<unsigned char> bgra = rgba;
    for (std::size_t i = 0; i < bgra.size(); i += 4) {
        std::swap(bgra[i], bgra[i + 2]);
        bgra[i + 3] = 255;
    }
    file.write(reinterpret_cast<const char *>(bgra.data()), static_cast<std::streamsize>(bgra.size()));

    if (!file.flush()) {
        throw std::runtime_error("can't write " + path);
    }
}

const char *modeName(std::uint32_t status) {
    return status & 1 ? "Disabled" : (status & 2 ? "Autonomous" : "Driver control");
}

// GLFW, OpenGL and ImGui, set up and taken down together
class Window {
  public:
    explicit Window(bool visible) {
        glfwSetErrorCallback([](int, const char *text) { std::fprintf(stderr, "fire_sim: window: %s\n", text); });
        if (!glfwInit()) {
            throw std::runtime_error("can't open a window. Use --headless on a computer without a screen");
        }

        glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
        glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
        glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
        glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GLFW_TRUE);
        glfwWindowHint(GLFW_VISIBLE, visible);
        glfwWindowHint(GLFW_SCALE_TO_MONITOR, GLFW_TRUE);
        handle = glfwCreateWindow(1400, 900, "fire_sim", nullptr, nullptr);
        if (!handle) {
            glfwTerminate();
            throw std::runtime_error("can't open a window with OpenGL 3.3");
        }

        glfwMakeContextCurrent(handle);
        glfwSwapInterval(visible ? 1 : 0);
        ImGui::CreateContext();
        ImPlot::CreateContext();
        ImGui_ImplGlfw_InitForOpenGL(handle, true);
        ImGui_ImplOpenGL3_Init("#version 330");
        style();
    }

    ~Window() {
        ImGui_ImplOpenGL3_Shutdown();
        ImGui_ImplGlfw_Shutdown();
        ImPlot::DestroyContext();
        ImGui::DestroyContext();
        glfwDestroyWindow(handle);
        glfwTerminate();
    }

    GLFWwindow *handle = nullptr;
    float scale = 1; // Points per layout unit

  private:
    void style() {
        ImGuiIO &io = ImGui::GetIO();
        io.IniFilename = nullptr; // The layout is fixed

        // On a Mac one point is already several pixels. Elsewhere the points have to grow with the screen
        int width = 0, pixels = 0, unused = 0;
        float content = 1;
        glfwGetWindowSize(handle, &width, &unused);
        glfwGetFramebufferSize(handle, &pixels, &unused);
        glfwGetWindowContentScale(handle, &content, nullptr);
        const float density = width > 0 ? float(pixels) / float(width) : 1;
        scale = std::max(1.0f, content / density);

        const std::string font = std::string(FIRE_SIM_IMGUI_DIR) + "/misc/fonts/Roboto-Medium.ttf";
        if (std::ifstream(font).good()) {
            io.Fonts->AddFontFromFileTTF(font.c_str(), 15 * scale * density);
            io.FontGlobalScale = 1 / density;
        }

        ImGui::StyleColorsDark();
        ImGuiStyle &look = ImGui::GetStyle();
        look.WindowRounding = 0;
        look.FrameRounding = 3;
        look.WindowBorderSize = 1;
        look.Colors[ImGuiCol_WindowBg] = {0.11f, 0.12f, 0.13f, 1};
        look.Colors[ImGuiCol_ChildBg] = {0.11f, 0.12f, 0.13f, 1};
        look.ScaleAllSizes(scale);
        ImPlot::GetStyle().Colors[ImPlotCol_FrameBg] = {0, 0, 0, 0};
    }
};

class Viewer {
  public:
    explicit Viewer(const ViewerSettings &settings)
        : settings_(settings), window_(settings.snapshot.empty()), session_(settings.command), scene_(flatScene()) {
        session_.run(settings.sim.speed, false);
    }

    int run() {
        using Clock = std::chrono::steady_clock;
        constexpr auto kPatience = std::chrono::seconds(120);
        const auto start = Clock::now();

        while (!glfwWindowShouldClose(window_.handle)) {
            glfwPollEvents();
            session_.poll();
            finishBuild();
            drawFrame();

            if (!settings_.snapshot.empty()) {
                const bool over = !session_.ended.empty() || Clock::now() - start > kPatience;
                if (over || double(session_.now.ms) / 1000 >= settings_.snapshot_at) {
                    saveSnapshot();
                    return over ? 1 : 0;
                }
            }

            glfwSwapBuffers(window_.handle);
        }

        return 0;
    }

  private:
    void saveSnapshot() {
        int width = 0, height = 0;
        glfwGetFramebufferSize(window_.handle, &width, &height);
        std::vector<unsigned char> pixels(std::size_t(width) * std::size_t(height) * 4);
        gl<void(int, int, int, int, unsigned, unsigned, void *)>("glReadPixels")(0, 0, width, height, kRgba, kBytes,
                                                                                 pixels.data());
        saveBmp(settings_.snapshot, width, height, pixels);
    }

    //=== Building again ===//
    void rebuild() {
        session_.stop("Building");
        build_error_.clear();
        build_ = std::async(std::launch::async, [this] {
            try {
                settings_.rebuild();
                return std::string();
            } catch (const std::exception &error) {
                return std::string(error.what());
            }
        });
    }

    void finishBuild() {
        if (!build_.valid() || build_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
            return;
        }

        build_error_ = build_.get();
        if (build_error_.empty()) {
            session_.restart();
        } else {
            std::fprintf(stderr, "fire_sim: %s\n", build_error_.c_str());
            session_.stop("The code didn't compile. The terminal shows why");
        }
    }

    //=== Frame ===//
    void drawFrame() {
        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();

        driver_ = readDriver(settings_.sim);
        session_.control(driver_.controller);

        const ImVec2 size = ImGui::GetIO().DisplaySize;
        const float side = kSide * window_.scale, plots = kPlots * window_.scale;
        const float middle = std::max(100.0f, size.x - 2 * side);

        panel("left", {0, 0}, {side, size.y}, [&] {
            drawRun();
            drawMatch();
            drawPose();
            drawMotors();
        });
        panel("field", {side, 0}, {middle, size.y - plots}, [&] {
            const SceneInput input{settings_.robot.config, settings_.sim, session_, show_true_, show_code_};
            if (const auto held = scene_->draw(input)) {
                session_.place(*held);
            }
        });
        panel("plots", {side, size.y - plots}, {middle, plots}, [&] { drawPlots(); });
        panel("right", {side + middle, 0}, {side, size.y}, [&] {
            drawLcd();
            drawController();
            drawEvents();
        });

        ImGui::Render();
        int width = 0, height = 0;
        glfwGetFramebufferSize(window_.handle, &width, &height);
        gl<void(int, int, int, int)>("glViewport")(0, 0, width, height);
        gl<void(unsigned)>("glClear")(kColorBit);
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
    }

    template <class Content> void panel(const char *name, ImVec2 at, ImVec2 size, Content content) {
        ImGui::SetNextWindowPos(at);
        ImGui::SetNextWindowSize(size);
        ImGui::Begin(name, nullptr,
                     ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings |
                         ImGuiWindowFlags_NoNav | ImGuiWindowFlags_NoBringToFrontOnFocus |
                         ImGuiWindowFlags_NoScrollWithMouse);
        content();
        ImGui::End();
    }

    //=== Left side ===//
    void drawRun() {
        ImGui::SeparatorText(settings_.robot.name.c_str());

        const bool building = build_.valid();
        const bool typing = ImGui::GetIO().WantTextInput;
        bool paused = session_.paused();
        const float width = (ImGui::GetContentRegionAvail().x - 3 * ImGui::GetStyle().ItemSpacing.x) / 4;

        if (ImGui::Button(paused ? "Run" : "Pause", {width, 0}) || (!typing && ImGui::IsKeyPressed(ImGuiKey_Space, false))) {
            paused = !paused;
            session_.run(session_.speed(), paused);
        }
        ImGui::SetItemTooltip("Space");

        ImGui::SameLine();
        ImGui::BeginDisabled(!paused);
        if (ImGui::Button("Step", {width, 0}) || (!typing && ImGui::IsKeyPressed(ImGuiKey_Period))) {
            session_.step(kStep);
        }
        ImGui::SetItemTooltip("10 ms. Period key");
        ImGui::EndDisabled();

        ImGui::SameLine();
        ImGui::BeginDisabled(building);
        if (ImGui::Button("Restart", {width, 0})) {
            session_.restart();
        }
        ImGui::SetItemTooltip("Start the program again from its beginning");

        ImGui::SameLine();
        if (ImGui::Button("Rebuild", {width, 0})) {
            rebuild();
        }
        ImGui::SetItemTooltip("Compile the project again, then restart");
        ImGui::EndDisabled();

        auto speed = float(session_.speed());
        ImGui::SetNextItemWidth(-ImGui::CalcTextSize("Speed  ").x);
        if (ImGui::SliderFloat("Speed", &speed, 0.1f, 20, "%.2gx", ImGuiSliderFlags_Logarithmic)) {
            session_.run(speed, paused);
        }

        if (!session_.ended.empty()) {
            ImGui::PushStyleColor(ImGuiCol_Text, building ? kCodeColor : kBad);
            ImGui::TextWrapped("%s", session_.ended.c_str());
            ImGui::PopStyleColor();
        }
    }

    void drawMatch() {
        ImGui::SeparatorText("Match");
        const link::State &now = session_.now;
        const float width = (ImGui::GetContentRegionAvail().x - ImGui::GetStyle().ItemSpacing.x) / 2;

        const auto button = [&](const char *name, link::Mode mode, const char *tip) {
            if (ImGui::Button(name, {width, 0})) {
                session_.setMode(mode);
            }
            ImGui::SetItemTooltip("%s", tip);
        };
        button("Full match", link::Mode::Match, "Autonomous, then driver control, on a field controller");
        ImGui::SameLine();
        button("Autonomous", link::Mode::Autonomous, "Autonomous alone");
        button("Driver", link::Mode::Driver, "No field controller, as when practicing");
        ImGui::SameLine();
        button("Disable", link::Mode::Disabled, "The motors stop");

        const double time = now.phase_length > 0 ? std::max(0.0, now.phase_length - now.phase_time) : now.phase_time;
        const int tenths = int(std::lround(time * 10));
        ImGui::TextColored(now.status & 1 ? kBad : kGood, "%s", now.initialized ? modeName(now.status) : "initialize()");
        ImGui::SameLine(width + ImGui::GetStyle().ItemSpacing.x);
        ImGui::Text("%d:%02d.%d%s", tenths / 600, tenths / 10 % 60, tenths % 10, now.phase_length > 0 ? " left" : "");
        ImGui::TextDisabled("Program time %.2f s", double(now.ms) / 1000);
    }

    void drawPose() {
        ImGui::SeparatorText("Pose (in, heading clockwise from +y)");
        const link::State &now = session_.now;

        if (ImGui::BeginTable("pose", 4)) {
            // The name is the checkbox that shows or hides this pose on the field
            const auto row = [](const char *name, const link::Pose &pose, ImVec4 color, bool &shown) {
                const double heading = std::fmod(std::fmod(90 - pose.yaw * kDegrees, 360) + 360, 360);
                ImGui::TableNextColumn();
                ImGui::PushStyleColor(ImGuiCol_Text, color);
                ImGui::PushStyleColor(ImGuiCol_CheckMark, color);
                ImGui::Checkbox(name, &shown);
                ImGui::PopStyleColor(2);
                ImGui::SetItemTooltip("Show it on the field");
                for (const double value : {pose.x / kInch, pose.y / kInch, heading}) {
                    ImGui::TableNextColumn();
                    ImGui::Text("%.2f", value);
                }
            };
            row("True", now.pose, kTrueColor, show_true_);
            if (now.has_code_pose) {
                row("Code", now.code_pose, kCodeColor, show_code_);
            }
            ImGui::EndTable();
        }

        if (!now.has_code_pose) {
            ImGui::TextDisabled("fire_sim::reportPose() shows your code's pose");
        }
    }

    void drawMotors() {
        ImGui::SeparatorText("Motors");
        if (!ImGui::BeginTable("motors", 5, ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY)) {
            return;
        }

        for (const char *name : {"Port", "Volts", "rpm", "Amps", "C"}) {
            ImGui::TableSetupColumn(name);
        }
        ImGui::TableSetupScrollFreeze(0, 1);
        ImGui::TableHeadersRow();

        for (std::size_t port = 1; port < link::kPorts; ++port) {
            const link::Motor &motor = session_.now.motors[port];
            if (!motor.used) {
                continue;
            }

            ImGui::TableNextColumn();
            ImGui::Text("%d", int(port));
            for (const double value : {motor.voltage / 1000.0, motor.velocity, motor.current / 1000.0}) {
                ImGui::TableNextColumn();
                ImGui::Text(std::abs(value) >= 100 ? "%.0f" : "%.2f", value);
            }
            ImGui::TableNextColumn();
            ImGui::TextColored(motor.temperature >= 55 ? kBad : ImGui::GetStyle().Colors[ImGuiCol_Text], "%.0f",
                               double(motor.temperature));
        }
        ImGui::EndTable();
    }

    //=== Plots ===//
    void line(const char *name, const Series &series, double scale = 1) {
        if (series.time.empty()) {
            return;
        }

        const double from = series.time.back() - kPlotTime - 1;
        const auto first = std::lower_bound(series.time.begin(), series.time.end(), from) - series.time.begin();
        scaled_.assign(series.value.begin() + first, series.value.end());
        for (double &value : scaled_) {
            value *= scale;
        }
        ImPlot::PlotLine(name, series.time.data() + first, scaled_.data(), int(scaled_.size()));
    }

    template <class Lines> void plot(const char *tab, const char *unit, double min_span, Lines lines) {
        if (!ImGui::BeginTabItem(tab)) {
            return;
        }

        if (ImPlot::BeginPlot(tab, {-1, -1}, ImPlotFlags_NoTitle)) {
            const double now = double(session_.now.ms) / 1000;
            ImPlot::SetupAxes("s", unit, 0, ImPlotAxisFlags_AutoFit);
            ImPlot::SetupAxisLimits(ImAxis_X1, now - kPlotTime, now, ImPlotCond_Always);
            ImPlot::SetupAxisZoomConstraints(ImAxis_Y1, min_span, INFINITY);
            ImPlot::SetupLegend(ImPlotLocation_NorthWest);
            lines();
            ImPlot::EndPlot();
        }
        ImGui::EndTabItem();
    }

    void drawPlots() {
        if (!ImGui::BeginTabBar("plots")) {
            return;
        }

        plot("Motion", nullptr, kMinSpan, [&] {
            line("Forward, in/s", session_.forward, 1 / kInch);
            line("Turn, deg/s", session_.yaw_rate, kDegrees);
        });
        plot("Power", nullptr, kMinSpan, [&] {
            line("Battery, V", session_.battery);
            line("Motor current, A", session_.current);
        });
        if (session_.now.has_code_pose) {
            plot("Pose error", nullptr, kMinSpan, [&] {
                line("Position, in", session_.position_error, 1 / kInch);
                line("Heading, deg", session_.heading_error);
            });
        }
        if (!session_.plots.empty()) {
            plot("Your plots", nullptr, kMinUserSpan, [&] {
                for (const auto &[name, series] : session_.plots) {
                    line(name.c_str(), series);
                }
            });
        }
        ImGui::EndTabBar();
    }

    //=== Right side ===//
    void drawLcd() {
        ImGui::SeparatorText("Brain screen");
        const float width = ImGui::GetContentRegionAvail().x, row = width / 17;
        const ImVec2 at = ImGui::GetCursorScreenPos();
        ImDrawList *list = ImGui::GetWindowDrawList();

        if (session_.shows_screen) {
            drawScreen(at, width);
        } else {
            list->AddRectFilled(at, {at.x + width, at.y + row * 8 + 8}, IM_COL32(90, 130, 25, 255), 3);
            list->PushClipRect(at, {at.x + width, at.y + row * 8 + 8}, true);
            for (std::size_t i = 0; i < session_.lcd.size(); ++i) {
                list->AddText({at.x + 6, at.y + 4 + row * float(i)}, IM_COL32(10, 15, 5, 255),
                              session_.lcd[i].c_str());
            }
            list->PopClipRect();
            ImGui::Dummy({width, row * 8 + 8});
        }

        constexpr std::uint8_t kBits[] = {4, 2, 1};
        constexpr const char *kNames[] = {"Left", "Center", "Right"};
        std::uint8_t pressed = 0;
        for (int i = 0; i < 3; ++i) {
            if (i > 0) {
                ImGui::SameLine();
            }
            ImGui::Button(kNames[i], {(width - 2 * ImGui::GetStyle().ItemSpacing.x) / 3, 0});
            pressed |= ImGui::IsItemActive() ? kBits[i] : 0;
        }

        if (pressed != lcd_pressed_) {
            lcd_pressed_ = pressed;
            session_.pressLcd(pressed);
        }
    }

    // pros::screen text, on the brain's 480 by 240 screen
    void drawScreen(const ImVec2 &at, float width) {
        const float height = width / 2, row = height / float(link::kScreenLines);
        ImDrawList *list = ImGui::GetWindowDrawList();

        list->AddRectFilled(at, {at.x + width, at.y + height}, IM_COL32(0, 0, 0, 255), 3);
        list->PushClipRect(at, {at.x + width, at.y + height}, true);
        for (std::size_t i = 0; i < session_.screen.size(); ++i) {
            const ScreenLine &line = session_.screen[i];
            const float size = std::min(row, ImGui::GetFontSize()) * (line.large ? 1.6f : 1);
            list->AddText(ImGui::GetFont(), size, {at.x + 4, at.y + row * float(i)}, IM_COL32(255, 255, 255, 255),
                          line.text.c_str());
        }
        list->PopClipRect();
        ImGui::Dummy({width, height});
    }

    // The controller's own screen: three lines, and a moment's notice of each rumble
    void drawControllerText() {
        constexpr double kRumbleShown = 1.5; // s

        const float width = ImGui::GetContentRegionAvail().x, row = ImGui::GetTextLineHeightWithSpacing();
        const ImVec2 at = ImGui::GetCursorScreenPos();
        ImDrawList *list = ImGui::GetWindowDrawList();

        list->AddRectFilled(at, {at.x + width, at.y + row * 3 + 8}, IM_COL32(25, 30, 40, 255), 3);
        for (std::size_t i = 0; i < session_.controller_lines.size(); ++i) {
            list->AddText({at.x + 6, at.y + 4 + row * float(i)}, IM_COL32(220, 230, 255, 255),
                          session_.controller_lines[i].c_str());
        }

        const double since = double(session_.now.ms) / 1000 - session_.rumble_time;
        if (!session_.rumble.empty() && since >= 0 && since < kRumbleShown) {
            const std::string text = "rumble " + session_.rumble;
            const float size = ImGui::CalcTextSize(text.c_str()).x;
            list->AddText({at.x + width - size - 6, at.y + 4}, IM_COL32(255, 190, 60, 255), text.c_str());
        }
        ImGui::Dummy({width, row * 3 + 8});
    }

    void drawController() {
        ImGui::SeparatorText(("Controller: " + driver_.source).c_str());
        drawControllerText();
        const link::Controller &c = driver_.controller;
        const float size = 64 * window_.scale, gap = ImGui::GetStyle().ItemSpacing.x;
        ImDrawList *list = ImGui::GetWindowDrawList();

        const ImVec2 at = ImGui::GetCursorScreenPos();
        for (int side = 0; side < 2; ++side) {
            const ImVec2 middle{at.x + float(side) * (size + gap) + size / 2, at.y + size / 2};
            list->AddCircle(middle, size / 2, ImGui::GetColorU32(ImGuiCol_TextDisabled));
            const float reach = size / 2 - 8;
            list->AddCircleFilled({middle.x + float(c.analog[std::size_t(2 * side)]) / 127 * reach,
                                   middle.y - float(c.analog[std::size_t(2 * side + 1)]) / 127 * reach},
                                  7, ImGui::ColorConvertFloat4ToU32(kTrueColor));
        }
        ImGui::Dummy({2 * size + gap, size});

        ImGui::SameLine();
        ImGui::BeginGroup();
        constexpr const char *kNames[] = {"L1", "L2", "R1", "R2", "Up", "Dn", "Lt", "Rt", "X", "B", "Y", "A"};
        for (std::size_t i = 0; i < std::size(kNames); ++i) {
            if (i % 4 != 0) {
                ImGui::SameLine(float(i % 4) * 30 * window_.scale);
            }
            ImGui::TextColored(c.buttons[i] ? kGood : ImGui::GetStyle().Colors[ImGuiCol_TextDisabled], "%s", kNames[i]);
        }
        ImGui::EndGroup();
    }

    void drawEvents() {
        ImGui::SeparatorText("Events");
        ImGui::BeginChild("events");
        for (const EventLine &event : session_.events) {
            const bool warning = event.text.starts_with("warning: ");
            ImGui::TextDisabled("%7.2f", event.time);
            ImGui::SameLine();
            ImGui::PushStyleColor(ImGuiCol_Text, warning ? kCodeColor : ImGui::GetStyle().Colors[ImGuiCol_Text]);
            ImGui::TextWrapped("%s", event.text.c_str());
            ImGui::PopStyleColor();
        }

        if (session_.events.size() != events_seen_) {
            events_seen_ = session_.events.size();
            ImGui::SetScrollHereY(1);
        }
        ImGui::EndChild();
    }

    ViewerSettings settings_;
    Window window_;
    Session session_;
    std::unique_ptr<Scene> scene_;
    std::future<std::string> build_;
    std::string build_error_;

    Driver driver_;
    std::uint8_t lcd_pressed_ = 0;
    bool show_true_ = true, show_code_ = true;
    std::size_t events_seen_ = 0;
    std::vector<double> scaled_;
};
} // namespace

int runViewer(const ViewerSettings &settings) {
    return Viewer(settings).run();
}

} // namespace fire_sim::app
