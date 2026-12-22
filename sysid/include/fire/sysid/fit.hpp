#pragma once
// Fits a robot's parameters to a recording: direct values from tape and wall, starting values by least squares, then a
// joint fit that simulates short windows and compares them with what was logged (docs/handoff/sysid.md).
//
// The same code fits the prediction model (what the brain runs) and the plant (a PC only).
#include "fire/robot_config.hpp"
#include "fire/sysid/dataset.hpp"

#include <array>
#include <functional>
#include <string>
#include <vector>

namespace fire::sysid {

// Skid: the prediction model with shaft speeds (fire/skid.hpp), experimental and easy to remove
enum class Engine : std::uint8_t { Prediction, Plant, Skid };

// Sensor noise (one sigma) behind the residual weights. Assumed: none of it is published.
struct Noise {
    double tracking = 8.0e-4; // rad at the wheel
    double gyro = 5.0e-4;     // rad
    double shaft = 4.0e-3;    // rad at the shaft, mostly encoder steps
    double current = 0.03;    // A
    double battery = 0.02;    // V
    double tape = 1.0e-3;     // m
    double square = 3.5e-3;   // rad, squaring to a wall twice
};

struct FitOptions {
    Engine engine = Engine::Prediction;
    Noise noise;
    double window = 0.6; // s
    double robust = 3;   // Sigmas past which a residual counts linearly
    double keep = 0.5;   // A parameter must cut its prior's uncertainty to this share, or it returns to the prior
    int max_iterations = 25;

    // For the brain: gets close with far fewer replays, from one-sided slopes and from reusing each window's own
    // slopes, then finishes with the full method
    bool quick = false;

    // Called between steps with a rough share of the work done, 0 to 1. Returning false ends the fit with the best
    // values so far. Null never stops it
    std::function<bool(double done)> progress;

    // Runs job(0) to job(n - 1), in any order or at once. Null runs them in turn
    std::function<void(int n, const std::function<void(int)> &job)> parallel;
};

struct ParameterResult {
    std::string name;
    Parameter result;
    double prior = 0;
    std::string reason; // Why it kept its prior; empty if identified
};

struct Holdout {
    int windows = 0;
    double position = 0; // RMS over 1 s windows, as a fraction of distance driven
    double heading = 0;  // RMS, rad
};

// V = kS sign(speed) + kV speed + kA acceleration, for the voltage on both sides (turning: opposite sides)
struct Feedforward {
    double s = 0, v = 0, a = 0;
};

// Read off the prediction model, so friction, scrub and gearing are all in it
Feedforward linearFeedforward(const RobotConfig &config);  // m/s
Feedforward angularFeedforward(const RobotConfig &config); // rad/s

struct FitResult {
    std::string error;
    RobotConfig config; // With the fitted parameters
    std::vector<ParameterResult> parameters;
    double temperature = 0;     // C, T0 of the fitted motor constants
    double battery_voltage = 0; // No-load mean, V
    double residual = 0;        // RMS in sigmas: about 1 when the model and the noise explain the data
    int iterations = 0;
    int windows = 0;
    bool complete = true;         // False if it was stopped early
    std::array<double, 2> area{}; // m, from the recording
    Holdout holdout;
};

FitResult fit(const Dataset &data, const RobotConfig &prior, const FitOptions &options = {});

// Scores a model on the Holdout stage, which fit() never uses otherwise.
Holdout scoreHoldout(const Dataset &data, const RobotConfig &config, const FitOptions &options);

// The block to paste into robot.toml (docs/contract/robot_toml.md).
std::string identifiedToml(const FitResult &result, const FitOptions &options, const std::string &run);

} // namespace fire::sysid
