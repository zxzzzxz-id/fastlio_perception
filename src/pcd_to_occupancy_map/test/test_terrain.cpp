#include "terrain.hpp"
#include <gtest/gtest.h>
#include <algorithm>
#include <cmath>

namespace
{
terrain::Grid flight(int lower, bool blocked = false, bool disable = false)
{
  terrain::Grid g(120, 80, .05, {-3., -2.});
  terrain::Config cfg;
  cfg.competition = true;
  std::vector<std::vector<float>> samples(g.surface.size());
  double low = cfg.heights[lower], high = cfg.heights[lower + 1];
  double length = lower ? .3 : .9;
  for (size_t i = 0; i < samples.size(); ++i) {
    auto p = g.center(i);
    double z = p.x < 0 ? low : high;
    if (std::abs(p.y) < .5 && p.x >= 0 && p.x < length) {
      z = low + .15 * (1 + std::floor(p.x / .3));
    }
    samples[i] = {float(z), float(z + .004), float(z - .002), float(z - .18)};
    if (blocked && p.x > 0 && p.x < .1 && std::abs(p.y) < .5) {
      samples[i].insert(samples[i].end(), {1.15f, 1.16f});
    }
  }
  if (disable) {cfg.overrides = {0., 0., length, 0., 1., 3., 0., double(lower), double(lower + 1)};}
  g.build(cfg, samples, -.3, 1.2);
  return g;
}

TEST(Terrain, FlatByDefaultPreservesTiltedGroundAndPhysicalObstacles)
{
  terrain::Grid g(400, 100, .03, {-6., -1.5});
  std::vector<std::vector<float>> samples(g.surface.size());
  for (size_t i = 0; i < samples.size(); ++i) {
    float z = .10 + g.center(i).x * std::tan(CV_PI / 180.);
    samples[i] = {z - .002f, z, z + .002f};
  }
  const int box = g.index({-5., 0.}), wall = g.index({5., 0.});
  samples[box].insert(samples[box].end(), {.20f, .21f});
  samples[wall] = {.42f, .43f};
  g.build({}, samples, -.3, 1.2);
  EXPECT_EQ(std::count(g.occupancy.begin(), g.occupancy.end(), 0), 39998);
  EXPECT_EQ(g.occupancy[box], 100);
  EXPECT_EQ(g.occupancy[wall], 100);
  EXPECT_EQ(std::count(g.fences.begin(), g.fences.end(), 100), 0);
  EXPECT_TRUE(g.topology.passages.empty());
}

TEST(Terrain, StairPolicyAndCliff)
{
  for (int l : {0, 1}) {
    auto g = flight(l);
    ASSERT_EQ(g.topology.passages.size(), 1u);
    const auto & p = g.topology.passages.front();
    EXPECT_EQ(p.type, 3);
    EXPECT_EQ(p.allow_up, l == 1);
    EXPECT_TRUE(p.allow_down);
    EXPECT_EQ(g.topology.region_level[p.lower_region], l);
    EXPECT_EQ(g.topology.region_level[p.upper_region], l + 1);
    EXPECT_EQ(g.fences[g.index({.025, 1.4})], 100);
    EXPECT_EQ(g.occupancy[g.index({.15, 0.})], 0);
    EXPECT_NEAR(g.surface[g.index({.15, 0.})], g.topology.level_heights[l] + .15, .01);
  }
}

TEST(Terrain, ObstacleAndManualClosure)
{
  auto g = flight(1, true);
  EXPECT_EQ(g.occupancy[g.index({.025, 0.})], 100);
  EXPECT_EQ(g.topology.passage[g.index({.025, 0.})], 0u);
  auto disabled = flight(1, false, true);
  EXPECT_TRUE(disabled.topology.passages.empty());
  EXPECT_EQ(disabled.occupancy[disabled.index({.15, 0.})], 100);
}

TEST(Terrain, FineGridFillsSmallInteriorGapsButPreservesEdgesAndObstacles)
{
  terrain::Grid g(120, 100, .03, {-1.8, -1.5});
  std::vector<std::vector<float>> samples(g.surface.size());
  for (size_t i = 0; i < samples.size(); ++i) {
    auto p = g.center(i);
    if (p.y > .8 || (std::abs(p.y - .015) < .04 && std::abs(p.x - .015) < .04)) {continue;}
    samples[i].assign(4, 0.f);
  }
  samples[g.index({.41, .21})] = {0.f, 0.f, 0.f, .4f, .41f};
  g.build({}, samples, -.3, 1.2);
  EXPECT_EQ(g.occupancy[g.index({.01, .01})], 0);
  EXPECT_EQ(g.occupancy[g.index({.01, .83})], -1);
  EXPECT_EQ(g.occupancy[g.index({.41, .21})], 100);
}

TEST(Terrain, RampAndUnknown)
{
  terrain::Grid g(160, 100, .05, {-4., -2.5});
  std::vector<std::vector<float>> samples(g.surface.size());
  for (size_t i = 0; i < samples.size(); ++i) {
    auto p = g.center(i);
    if (p.y > 2.) {continue;}
    double z = p.x < 0 ? 0. : .6;
    if (std::abs(p.y) < .5) {z = std::clamp(.3 + .2 * p.x, 0., .6);}
    samples[i].assign(4, z);
  }
  terrain::Config cfg;
  cfg.competition = true;
  g.build(cfg, samples, -.3, 1.2);
  ASSERT_EQ(g.topology.passages.size(), 1u);
  EXPECT_EQ(g.topology.passages[0].type, 2);
  EXPECT_TRUE(g.topology.passages[0].allow_up);
  EXPECT_FALSE(g.topology.passages[0].allow_down);
  EXPECT_EQ(g.occupancy[g.index({0., 2.4})], -1);
}
}  // namespace
