#pragma once
#include <algorithm>
#include <memory>
#include <map>
#include <set>
#include <nlohmann/json.hpp>
#include <opencv2/core.hpp>
#include "vio/map/local_mapping.h"
#include "vio/map/loop_closure.h"

namespace insight {
using Json = nlohmann::json;
class Engine {
 public:
  Json Initialize(const Json& config);
  Json ConfigureCamera(const Json& config);
  Json Map(const Json& request, const std::vector<cv::Mat>& images);
  Json Localize(const Json& request, const std::vector<cv::Mat>& arrays);
  Json Accept(const Json& request);
  Json Stats() const;
  std::vector<cv::Mat> Geometry() const;
  void Reset();
 private:
  std::unique_ptr<dm::vio::lm::LocalMapping> mapping_;
  std::unique_ptr<dm::vio::lm::LoopClosure> loops_;
  std::set<int> configured_cameras_;
  uint64_t last_map_stamp_ = 0;
  uint64_t map_revision_ = 0;
  bool localization_ready_ = false;
  struct Query {
    Json request;
    dm::vio::lm::KeyFrame* anchor;
    dm::math::Rigid3d anchor_pose;
    std::unique_ptr<dm::vio::lm::KeyFrame> frame;
    std::vector<std::pair<size_t, dm::vio::FeatureId>> observations;
    uint64_t reference_ns;
    bool aligned = true;
    uint64_t TrackUntil() const {
      return std::min(frame->timestamp() + 1'000'000'000, reference_ns + 2'000'000'000);
    }
  };
  std::map<int, Query> queries_;
  std::map<int, Query> pending_queries_;
};
}
