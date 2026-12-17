// Delay-compensation example (offline, hardware-free): shape one
// point-to-point joint move through the installed C++ ShaperInterface with
// delay_compensation=true, passing joint limits.
//
// Running needs a valid Shaper license, like every Shaper entry point. No
// robot is contacted.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <string>

#include <reforge_core/control/shaper_interface.hpp>

namespace {

constexpr double kSampleTimeS = 0.004;
constexpr int kNumJoints = 6;
constexpr double kMoveDurationS = 1.0;
constexpr double kVelocityLimitRadS = 2.0;
constexpr double kAccelerationLimitRadS2 = 10.0;
// Tolerances of this example's own checks.
constexpr double kLimitSlack = 1e-9;
constexpr double kMotionThresholdRad = 1e-10;
constexpr double kGoalToleranceRad = 1e-8;
constexpr double kGoalRad[kNumJoints] = {0.35, -0.30, 0.25, -0.20, 0.15, -0.10};

/** Minimum-jerk move from zero to the goal, one row per controller period. */
Eigen::MatrixXd MakeMinimumJerkMove() {
    const int samples = static_cast<int>(std::lround(kMoveDurationS / kSampleTimeS)) + 1;
    Eigen::MatrixXd positions(samples, kNumJoints);
    for (int row = 0; row < samples; ++row) {
        const double phase = static_cast<double>(row) / (samples - 1);
        const double blend = 10 * std::pow(phase, 3) - 15 * std::pow(phase, 4) +
                             6 * std::pow(phase, 5);
        for (int joint = 0; joint < kNumJoints; ++joint) {
            positions(row, joint) = blend * kGoalRad[joint];
        }
    }
    return positions;
}

}  // namespace

int main(int argc, char** argv) {
    // Default: the model folder copied beside this executable at build time.
    const std::string model_directory =
        argc > 1 ? std::string(argv[1])
                 : (std::filesystem::absolute(argv[0]).parent_path() /
                    "designed_model")
                       .string();
    try {
        const Eigen::MatrixXd desired = MakeMinimumJerkMove();
        shaper_interface_core::ShaperInterface shaper(
            kSampleTimeS, model_directory, /*urdf_filepath=*/"", 0.125, 0.29,
            0, 0, shaper_interface_core::defaultProbThresh,
            shaper_interface_core::ResidualPathScope::ShapedAxes, 0.0, {},
            /*delay_compensation=*/true);
        shaper_interface_core::JointTrajectoryLimits limits{
            Eigen::VectorXd::Constant(kNumJoints, kVelocityLimitRadS),
            Eigen::VectorXd::Constant(kNumJoints, kAccelerationLimitRadS2)};
        const auto shaped = shaper.shapeTrajectory(
            desired, {}, std::nullopt, std::nullopt, std::nullopt, limits);

        int end_row = 0;
        for (int row = 0; row + 1 < shaped.positions.rows(); ++row) {
            if ((shaped.positions.row(row + 1) - shaped.positions.row(row))
                    .cwiseAbs()
                    .maxCoeff() > kMotionThresholdRad) {
                end_row = row + 1;
            }
        }
        const double peak_velocity = shaped.velocities.cwiseAbs().maxCoeff();
        const double peak_acceleration =
            shaped.accelerations.cwiseAbs().maxCoeff();
        double goal_error = 0.0;
        for (int joint = 0; joint < kNumJoints; ++joint) {
            goal_error = std::max(
                goal_error,
                std::abs(shaped.positions(shaped.positions.rows() - 1, joint) -
                         kGoalRad[joint]));
        }
        std::printf("desired move end: %.3f s\n", kMoveDurationS);
        std::printf("shaped samples: %d, joints: %d\n",
                    static_cast<int>(shaped.positions.rows()),
                    static_cast<int>(shaped.positions.cols()));
        std::printf("shaped motion end: %.3f s\n", end_row * kSampleTimeS);
        std::printf("peak velocity / limit: %.3f\n",
                    peak_velocity / kVelocityLimitRadS);
        std::printf("peak acceleration / limit: %.3f\n",
                    peak_acceleration / kAccelerationLimitRadS2);
        const bool ok = peak_velocity <= kVelocityLimitRadS + kLimitSlack &&
                        peak_acceleration <=
                            kAccelerationLimitRadS2 + kLimitSlack &&
                        goal_error <= kGoalToleranceRad;
        std::printf("Validation: %s\n", ok ? "PASS" : "FAIL");
        return ok ? 0 : 1;
    } catch (const std::exception& error) {
        std::fprintf(stderr, "error: %s\n", error.what());
        return 2;
    }
}
