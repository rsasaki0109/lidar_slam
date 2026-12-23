// Copyright 2026 Sasaki
// All rights reserved.
//
// Software License Agreement (BSD 2-Clause Simplified License)
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions
// are met:
//
//  * Redistributions of source code must retain the above copyright
//    notice, this list of conditions and the following disclaimer.
//  * Redistributions in binary form must reproduce the above
//    copyright notice, this list of conditions and the following disclaimer
//    in the documentation and/or other materials provided with the
//    distribution.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
// "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
// LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
// FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
// COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
// INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
// BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
// LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
// CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
// LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
// ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.


#include <gtest/gtest.h>

#include <Eigen/Core>

#include "graph_based_slam/loop_edge_set.hpp"
#include "graph_based_slam/submap_coverage.hpp"

namespace coverage = graphslam::submap_coverage;

namespace
{

// A 10 x 3 m wall, moved by offset along its normal, and a box of the given width before it.
coverage::CellSet wall(const coverage::Config & config, double offset, double box = 0.0)
{
  coverage::CellSet cells(config.cell_size);
  for (double x = -5.0; x < 5.0; x += 0.1) {
    for (double z = 0.0; z < 3.0; z += 0.1) {
      cells.add({x, 4.0 + offset, z});
    }
  }
  for (double x = 0.0; x < box; x += 0.1) {
    for (double z = 0.0; z < 2.0 * box; z += 0.1) {
      cells.add({x, 2.0, z});
    }
  }
  return cells;
}

}  // namespace

TEST(SubmapCoverage, SamePlaceIsCoveredWithinACell)
{
  const coverage::Config config;
  const coverage::CellSet kept = wall(config, 0.0);
  EXPECT_TRUE(coverage::evaluate(wall(config, 0.0), kept, config).covered);
  EXPECT_TRUE(coverage::evaluate(wall(config, 0.2), kept, config).covered);
  const coverage::Coverage moved = coverage::evaluate(wall(config, 1.0), kept, config);
  EXPECT_FALSE(moved.covered);
  EXPECT_EQ(moved.uncovered, moved.cells);
}

TEST(SubmapCoverage, ANewObjectIsNotCoveredHoweverLargeTheRest)
{
  coverage::Config config;
  config.min_ratio = 0.5;  // the object alone decides
  const coverage::CellSet kept = wall(config, 0.0);
  const coverage::Coverage object = coverage::evaluate(wall(config, 0.0, 0.8), kept, config);
  EXPECT_GE(object.largest_uncovered, 8U);
  EXPECT_FALSE(object.covered);
  // What was there and is gone leaves nothing new to show.
  EXPECT_TRUE(coverage::evaluate(kept, wall(config, 0.0, 0.8), config).covered);
}

TEST(SubmapCoverage, NothingCoversNothing)
{
  const coverage::Config config;
  const coverage::CellSet empty(config.cell_size);
  EXPECT_FALSE(coverage::evaluate(empty, wall(config, 0.0), config).covered);
  EXPECT_FALSE(coverage::evaluate(wall(config, 0.0), empty, config).covered);
}

TEST(LoopEdgeSet, ACarriedEdgeNeitherBlocksNorIsReplaced)
{
  graphslam::backend_core::LoopEdgeSet edges;
  graphslam::backend_core::LoopEdgeSet::Edge carried;
  carried.pair_id = {3, 50};
  carried.fitness_score = 0.01;
  carried.carried = true;
  edges.assign({carried});
  graphslam::backend_core::LoopEdgeSet::Edge found;
  found.pair_id = {4, 51};
  found.fitness_score = 0.5;
  EXPECT_TRUE(edges.upsert(found));
  ASSERT_EQ(edges.edges().size(), 2U);
  EXPECT_TRUE(edges.edges()[0].carried);
  found.fitness_score = 0.6;
  EXPECT_FALSE(edges.upsert(found));
}
