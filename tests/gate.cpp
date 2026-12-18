#include "bev_scene/loop_detection.h"
#include <cmath>
#include <iostream>
using namespace bev_scene;
using namespace bev_scene::loop;

int main() {
  LoopClosureConfig c;
  if (c.fusion_mode != 3) return 1;
  LoopDetector::SimilarityDistribution d;
  d.candidate_ids = {17, 42};
  d.lidar_scores = {0.8, 0.6};
  d.visual_scores = {0.5, 0.5};
  d.compact_e_pos = {0.35, 0.55};
  d.compact_headroom = {1.0, 1.0};
  d.compact_e_neg = {0.3, 0.0};
  auto result = LoopDetector(c).uncertaintyAwareFusion(d, 1.0);
  const double expected = 1.0 / (1.0 + std::exp(-std::log(1.5) - 1.0));
  if (result.best_candidate_id != 42 || std::abs(result.fused_score - expected) > 1e-12) return 2;
  d.compact_e_neg[1] = 1.0;
  result = LoopDetector(c).uncertaintyAwareFusion(d, 1.0);
  if (result.best_candidate_id != 17 || !(result.fused_score < 0.2)) return 3;
  for (int mode : {0, 1, 2}) {
    c.fusion_mode = mode;
    result = LoopDetector(c).uncertaintyAwareFusion(d, 1.0);
    if (result.best_candidate_id != 17 || result.fused_score != 0.8) return 4;
  }
  return 0;
}
