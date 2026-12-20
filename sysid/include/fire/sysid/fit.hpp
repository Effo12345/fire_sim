#pragma once
// Fits a robot's parameters to a recording: direct values from tape and wall, starting values by least squares, then a
// joint fit that simulates short windows and compares them with what was logged (docs/handoff/sysid.md).
//
// The same code fits the prediction model (what the brain runs) and the plant (a PC only).
#include <fire/robot_config.hpp>
#include <fire/sysid/dataset.hpp>

#include <functional>
#include <string>
#include <vector>

namespace fire::sysid {

enum class Engine : std::uint8_t { Prediction, Plant };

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

struct FitResult {
    std::string error;
    RobotConfig config; // With the fitted parameters
    std::vector<ParameterResult> parameters;
    double temperature = 0;     // C, T0 of the fitted motor constants
    double battery_voltage = 0; // No-load mean, V
    double residual = 0;        // RMS in sigmas: about 1 when the model and the noise explain the data
    int iterations = 0;
    int windows = 0;
    Holdout holdout;
};

FitResult fit(const Dataset &data, const RobotConfig &prior, const FitOptions &options = {});

// Scores a model on the Holdout stage, which fit() never uses otherwise.
Holdout scoreHoldout(const Dataset &data, const RobotConfig &config, const FitOptions &options);

// The block to paste into robot.toml (docs/contract/robot_toml.md).
std::string identifiedToml(const FitResult &result, const FitOptions &options, const std::string &run);

} // namespace fire::sysid
