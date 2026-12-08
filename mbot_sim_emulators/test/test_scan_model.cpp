#include <gtest/gtest.h>

#include <cmath>
#include <optional>
#include <random>

#include "mbot_sim_emulators/geometry.hpp"
#include "mbot_sim_emulators/scan_model.hpp"

using namespace mbot_sim_emulators;

namespace
{
constexpr int kBeams = 1080;
constexpr double kScanTime = 0.0975;
}  // namespace

TEST(BeamTiming, ReverseOrderMeasuresLastIndexFirst)
{
  EXPECT_DOUBLE_EQ(beamTimeOffset(kBeams - 1, kBeams, kScanTime, BeamTimeOrder::kReverse), 0.0);
  EXPECT_NEAR(beamTimeOffset(0, kBeams, kScanTime, BeamTimeOrder::kReverse), kScanTime, 1e-15);
  EXPECT_NEAR(
    beamTimeOffset(kBeams - 2, kBeams, kScanTime, BeamTimeOrder::kReverse),
    kScanTime / (kBeams - 1), 1e-15);
  // Time decreases with the index.
  for (int i = 1; i < kBeams; ++i) {
    EXPECT_LT(
      beamTimeOffset(i, kBeams, kScanTime, BeamTimeOrder::kReverse),
      beamTimeOffset(i - 1, kBeams, kScanTime, BeamTimeOrder::kReverse));
  }
}

TEST(BeamTiming, ForwardOrderMeasuresFirstIndexFirst)
{
  EXPECT_DOUBLE_EQ(beamTimeOffset(0, kBeams, kScanTime, BeamTimeOrder::kForward), 0.0);
  EXPECT_NEAR(
    beamTimeOffset(kBeams - 1, kBeams, kScanTime, BeamTimeOrder::kForward), kScanTime, 1e-15);
  EXPECT_NEAR(
    beamTimeOffset(540, kBeams, kScanTime, BeamTimeOrder::kForward),
    540 * kScanTime / (kBeams - 1), 1e-15);
  for (int i = 0; i < kBeams; ++i) {
    EXPECT_NEAR(
      beamTimeOffset(i, kBeams, kScanTime, BeamTimeOrder::kForward) +
      beamTimeOffset(i, kBeams, kScanTime, BeamTimeOrder::kReverse), kScanTime, 1e-15);
  }
}

TEST(BeamTiming, NoDistortionUsesScanStart)
{
  for (const int i : {0, 17, kBeams - 1}) {
    EXPECT_DOUBLE_EQ(beamTimeOffset(i, kBeams, 0.0, BeamTimeOrder::kReverse), 0.0);
    EXPECT_DOUBLE_EQ(beamTimeOffset(i, kBeams, 0.0, BeamTimeOrder::kForward), 0.0);
  }
}

TEST(BeamTiming, ParseOrder)
{
  EXPECT_EQ(parseBeamTimeOrder("reverse"), BeamTimeOrder::kReverse);
  EXPECT_EQ(parseBeamTimeOrder("forward"), BeamTimeOrder::kForward);
  EXPECT_FALSE(parseBeamTimeOrder("backward").has_value());
}

TEST(BeamAngles, FullTurnWithMatchingEnds)
{
  EXPECT_DOUBLE_EQ(beamAngle(0, kBeams), -kPi);
  EXPECT_NEAR(beamAngle(kBeams - 1, kBeams), kPi, 1e-12);
  EXPECT_NEAR(beamAngle(1, kBeams) - beamAngle(0, kBeams), kTwoPi / 1079, 1e-15);
}

TEST(RangeModel, ValidityRules)
{
  RangeModel ideal;
  ideal.noise_std = 0.0;
  ideal.noise_rel = 0.0;
  ideal.dropout_prob = 0.0;
  std::mt19937_64 rng(0);

  EXPECT_TRUE(std::isinf(ideal.measure(std::nullopt, rng)));
  EXPECT_DOUBLE_EQ(ideal.measure(RayHit{1.234, 1.0}, rng), 1.234);
  EXPECT_TRUE(std::isinf(ideal.measure(RayHit{0.10, 1.0}, rng)));   // below min_valid_range
  EXPECT_TRUE(std::isinf(ideal.measure(RayHit{6.5, 1.0}, rng)));    // above max_valid_range
  EXPECT_TRUE(std::isinf(ideal.measure(RayHit{1.0, 0.1}, rng)));    // 84 deg incidence
  EXPECT_DOUBLE_EQ(ideal.measure(RayHit{1.0, 0.2}, rng), 1.0);       // 78 deg incidence

  RangeModel always_drop = ideal;
  always_drop.dropout_prob = 1.0;
  EXPECT_TRUE(std::isinf(always_drop.measure(RayHit{1.0, 1.0}, rng)));
}

TEST(RangeModel, NoiseStatistics)
{
  RangeModel model;
  model.dropout_prob = 0.0;
  std::mt19937_64 rng(42);
  const double truth = 2.0;
  const double expected_std = model.noise_std + model.noise_rel * truth;
  const int n = 20000;
  double sum = 0.0;
  double sum_sq = 0.0;
  for (int i = 0; i < n; ++i) {
    const double r = model.measure(RayHit{truth, 1.0}, rng);
    ASSERT_TRUE(std::isfinite(r));
    sum += r - truth;
    sum_sq += (r - truth) * (r - truth);
  }
  const double mean = sum / n;
  EXPECT_NEAR(mean, 0.0, 5.0 * expected_std / std::sqrt(n));
  EXPECT_NEAR(std::sqrt(sum_sq / n - mean * mean), expected_std, 0.05 * expected_std);
}

TEST(RangeModel, DropoutRate)
{
  RangeModel model;
  model.noise_std = 0.0;
  model.noise_rel = 0.0;
  model.dropout_prob = 0.1;
  std::mt19937_64 rng(7);
  int dropped = 0;
  const int n = 20000;
  for (int i = 0; i < n; ++i) {
    dropped += std::isinf(model.measure(RayHit{1.0, 1.0}, rng)) ? 1 : 0;
  }
  EXPECT_NEAR(static_cast<double>(dropped) / n, 0.1, 0.01);
}
