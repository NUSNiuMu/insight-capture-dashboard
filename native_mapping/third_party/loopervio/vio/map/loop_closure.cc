// Copyright 2020 DeepMirror Inc. All rights reserved.
#include "vio/map/loop_closure.h"
#include <chrono>
#include <memory>
#include <numeric>
#include <random>
#include <vector>
#include <Eigen/Eigenvalues>
#include "math/pnp.h"
#include "ransac/loransac.h"
#include "vio/cost_functions/projection_factor.h"
#include "vio/cost_functions/relative_pose_factor.h"
#include "vio/map/ba_optimizer.h"
#include "vio/map/local_mapping.h"
#include "vio/pose_local_parameterization.h"
#include "vio/triangulation/triangulation.h"

namespace dm::vio::lm {

LoopClosure::LoopClosure(Map* map, LocalMapping* local_mapping)
    : map_(map), local_mapping_(local_mapping) {
}

void LoopClosure::Run() {
  while (true) {
    if (CheckResetRequest()) {
      Reset();
    }
    if (CheckStopRequest()) {
      Stop();
      break;
    }
    if (CheckPauseRequest()) {
      Pause();
    }
    // todo: maybe need to sleep several ms to wait lba

    KeyFrame* cur_kf = PopLoopBuffer();
    if (!cur_kf) continue;
    Process(cur_kf);
  }  // end while()
}  // end Run()

bool LoopClosure::Process(KeyFrame* cur_kf) {
    VLOG(2) << "LoopClosure cur kf id: " << cur_kf->frame_id();
    std::string loop_info =
        "LoopClosure: current keyframe [id " + std::to_string(cur_kf->frame_id()) + "], ";

    static common::Timer timer0("Loop FindSimilarFrames");
    timer0.Tic();

    // only use bow
    float bow_threshold = ComputeBowMatchThreshold(cur_kf);

    // only use bow
    auto candidates = map_->FindSimilarFrames(cur_kf, 1, 20);
    timer0.Toc();
    VLOG(2) << timer0;

    if (candidates.empty() || candidates[0].score < bow_threshold) {
      loop_info += "can not find a similar keyframe.\n";
      std::lock_guard<std::mutex> lg(loop_info_mutex_);
      loop_info_ = loop_info;
      return false;
    }
    VLOG(2) << "LoopClosure cur kf id ==> score cmp: " << cur_kf->frame_id() << " "
            << candidates[0].kf->frame_id() << " | " << candidates[0].score << " " << bow_threshold
            << " || " << TimestampFormat(cur_kf->timestamp() - candidates[0].kf->timestamp());
    loop_info +=
        "find a similar keyframe [id " + std::to_string(candidates[0].kf->frame_id()) + "], ";

    auto loop_frm0 = candidates[0].kf;
    static common::Timer timer1("Loop SolveLoopPose");
    timer1.Tic();

    // use map points and feat descriptor in loop kf
    auto Twc0 = SolveLoopPose(cur_kf, loop_frm0, 10);  // return T_cur_query
    timer1.Toc();
    VLOG(2) << timer1;

    if (!Twc0.has_value()) {
      map_->set_enable_erase_flag(true);
      loop_info += "but solve loop pose failed.\n";
      std::lock_guard<std::mutex> lg(loop_info_mutex_);
      loop_info_ = loop_info;
      return false;
    }
    auto loop_neibours = loop_frm0->GetBestCovisibilityKeyFrames(1);
    if (loop_neibours.empty()) return false;
    auto loop_frm2 = loop_neibours[0];
    auto Twc2 = SolveLoopPose(cur_kf, loop_frm2, 10);  // return T_cur_query
    if (!Twc2.has_value()) {
      map_->set_enable_erase_flag(true);
      loop_info += "but solve loop pose with covisibility keyframes failed.\n";
      std::lock_guard<std::mutex> lg(loop_info_mutex_);
      loop_info_ = loop_info;
      return false;
    }

    const double translation_agreement=(Twc0->translation()-Twc2->translation()).norm();
    const double rotation_agreement=Twc0->rotation().angularDistance(Twc2->rotation());
    if (translation_agreement>.05 || rotation_agreement>3.*M_PI/180.) {
      loop_info += "but solve loop pose with inconsistency.\n";
      std::lock_guard<std::mutex> lg(loop_info_mutex_);
      loop_info_ = loop_info;
      map_->set_enable_erase_flag(true);
      return false;
    }

    VLOG(2) << "pnp pose agreement: " << translation_agreement << " / " << rotation_agreement;
    static common::Timer timer2("Loop OptimizeLoopPose");
    timer2.Tic();
    // use map points in local frames
    auto opt_loop_pose = OptimizeLoopPose(cur_kf, loop_frm0, Twc0.value(), 40);
    timer2.Toc();
    VLOG(2) << timer2;
    if (!opt_loop_pose.has_value()) {
      map_->set_enable_erase_flag(true);
      loop_info += "but optimize loop pose failed.\n";
      std::lock_guard<std::mutex> lg(loop_info_mutex_);
      loop_info_ = loop_info;
      return false;
    }
    VLOG(2) << "to output loop info";
    auto
        opt_Tlc = RigidFromVector(loop_frm0->stable_pose()).Inverse() * opt_loop_pose.value();
    auto
        delta_pose = RigidFromVector(loop_frm0->stable_pose()).Inverse()
        * RigidFromVector(cur_kf->stable_pose());
//    dm::math::Rigid3d gt_pose0, gt_pose1;
//    bool s0 = pose_server_->GetPose(candidates[0].kf->raw_timestamp(), &gt_pose0);
//    bool s1 = pose_server_->GetPose(cur_kf->raw_timestamp(), &gt_pose1);
//    auto gt_delta_pose = gt_pose0.Inverse() * gt_pose1;
//    auto stereo_delta_test = SolveLoopPose2(cur_kf, candidates[0].kf);
    auto diff_rigid = opt_Tlc * delta_pose.Inverse();
    VLOG(2) << "pose diff: " << diff_rigid.translation().norm() << " | " << diff_rigid;
//    auto diff2 = opt_Tlc * gt_delta_pose.Inverse();
//    auto diff3 = delta_pose * gt_delta_pose.Inverse();
//
//    VLOG(2)<<"pose diff: "<<diff_rigid.translation().norm()<<" | "<<diff_rigid <<"\n | gt "
//    <<diff2.translation().norm()<<" "<<diff2
//    <<"\n"<<diff3.translation().norm()<<" "<<diff3;

    // do 4dof optimization
    cur_kf->AddLoopInfo(LoopInfo(cur_kf->frame_id(), loop_frm0->frame_id(), opt_Tlc));

    // pause lba and build pose graph problem,
    // todo: dont real erase keyframes in lba
    RunPoseGraph();

    VLOG(2) << "to update keyframe pose";
    UpdateKeyFramePoses();
    // Bind the two map regions after correction instead of retaining duplicates.
    std::vector<MapPoint*> loop_points;
    for(auto point:loop_frm0->map_points(loop_frm0->master_cam_id()))
      if(point && point->UsableForLocalization())
        loop_points.push_back(point);
    ORBMatcher fusion(60,100,.8);
    fusion.Fuse(cur_kf,loop_points,3.,"loop fusion");
    cur_kf->UpdateConnections();
    loop_frm0->UpdateConnections();
    VLOG(2) << "end update keyframe pose";
    loop_info += "and optimize loop pose graph successfully.\n";
    std::lock_guard<std::mutex> lg(loop_info_mutex_);
    loop_info_ = loop_info;
    map_->set_enable_erase_flag(true);
  return true;
}

namespace {
std::optional<cv::Point2f> LocatePatch(const cv::Mat& from, const cv::Mat& to,
                                      cv::Point2f pixel, cv::Point2f seed,
                                      const cv::Matx22f& inverse, double usable_height) {
  constexpr int radius = 10;
  cv::Mat patch, area, scores;
  cv::Matx23f warp;
  for (int row = 0; row < 2; ++row) {
    const float center = row ? pixel.y : pixel.x;
    const float extent = 7 * (std::abs(inverse(row, 0)) + std::abs(inverse(row, 1)));
    if (center < extent || center >= (row ? usable_height : from.cols) - extent) return {};
    warp(row, 0) = inverse(row, 0);
    warp(row, 1) = inverse(row, 1);
    warp(row, 2) = center - 7 * (warp(row, 0) + warp(row, 1));
  }
  cv::warpAffine(from, patch, warp, {15, 15}, cv::INTER_LINEAR | cv::WARP_INVERSE_MAP);
  cv::Scalar mean, sigma;
  cv::meanStdDev(patch, mean, sigma);
  if (sigma[0] < 4.) return std::nullopt;
  cv::getRectSubPix(to, {35, 35}, seed, area);
  cv::matchTemplate(area, patch, scores, cv::TM_CCOEFF_NORMED);
  cv::Point peak;
  double score;
  cv::minMaxLoc(scores, nullptr, &score, nullptr, &peak);
  if (score < .8 || peak.x < 1 || peak.y < 1 ||
      peak.x + 1 >= scores.cols || peak.y + 1 >= scores.rows) return std::nullopt;
  const auto offset = [&](int dx, int dy) {
    const double a = scores.at<float>(peak.y - dy, peak.x - dx);
    const double c = scores.at<float>(peak.y + dy, peak.x + dx);
    const double curvature = a - 2 * score + c;
    return curvature < -1.e-5 ? .5 * (a - c) / curvature : 0.;
  };
  return seed + cv::Point2f(peak.x - radius + offset(1, 0), peak.y - radius + offset(0, 1));
}
}  // namespace

std::unique_ptr<KeyFrame> LoopClosure::TrackLandmarks(
    const FrameMeta::Ptr& frame, KeyFrame* previous,
    const std::vector<std::pair<size_t, FeatureId>>& observations, double mask_ratio) {
  const auto cam = previous->master_cam_id();
  const auto& from = previous->frame_meta()->images.at(cam);
  const auto& to = frame->images.at(cam);
  if (from.size() != to.size() || from.type() != CV_8UC1 || to.type() != CV_8UC1) return {};
  const auto prediction = previous->pose() * previous->odo_pose().Inverse() * frame->odo_pose;
  const auto camera_from_map = (prediction * KeyFrame::Extrinsic(cam)).Inverse();
  const auto last_from_map = previous->camera_pose(cam).Inverse();
  const auto rotation = (camera_from_map * last_from_map.Inverse()).rotation().toRotationMatrix();
  const auto intrinsic = KeyFrame::Intrinsic(cam);
  const Eigen::Vector2d focal(intrinsic.fx(), intrinsic.fy());
  const double usable_height = to.rows * (1. - mask_ratio);
  const auto inside = [&](const cv::Point2f& p) {
    return p.x >= 7 && p.x < to.cols - 7 && p.y >= 7 && p.y < usable_height - 7;
  };
  std::set<FeatureId> used;
  std::set<std::pair<int, int>> occupied;
  std::vector<cv::Point2f> pixels;
  std::vector<MapPoint*> matched;
  for (const auto& [index, id] : observations) {
    auto* point = map_->ResolveMapPoint(id);
    if (!point || !point->UsableForLocalization() || !used.insert(point->point_id()).second)
      continue;
    const auto xyz = camera_from_map * point->WorldPoint3d();
    if (xyz.z() <= 0.) continue;
    const auto uv = intrinsic.ProjectRayToPoint(xyz.head(2) / xyz.z());
    const cv::Point2f seed(uv.x(), uv.y());
    const auto pixel = previous->key_points(cam)[index].pt;
    if (!inside(pixel) || !inside(seed)) continue;
    // Linearize the projection of a patch at the landmark's previous
    // depth. This compensates wrist rotation and scale before matching.
    const auto old = last_from_map * point->WorldPoint3d();
    if (old.z() <= 0.) continue;
    cv::Matx22f affine;
    for (int r = 0; r < 2; ++r)
      for (int c = 0; c < 2; ++c)
        affine(r,c) = old.z() / xyz.z() * focal[r] / focal[c] *
                      (rotation(r,c) - xyz[r] / xyz.z() * rotation(2,c));
    if (cv::determinant(affine) <= 0.) continue;
    auto p = LocatePatch(from, to, pixel, seed, affine.inv(), usable_height);
    if (!p || !inside(*p) || cv::norm(*p - seed) > 10.) continue;
    auto back = LocatePatch(to, from, *p, pixel, affine, usable_height);
    if (!back || cv::norm(*back - pixel) > .75 ||
        !occupied.emplace(cvRound(p->x), cvRound(p->y)).second) continue;
    pixels.push_back(*p);
    matched.push_back(point);
  }
  if (matched.size() < kLocalizationMinInliers) return {};

  // VIO only guides the patch searches. Solve again from measured pixels
  // and the current 3D landmarks, without an odometry residual in the fit.
  frame->feature_pixels[cam] = cv::Mat(pixels, true).reshape(1);
  frame->feature_descriptors[cam] = cv::Mat();
  auto query = std::make_unique<KeyFrame>(frame, std::numeric_limits<FrameId>::max(), cv::Mat());
  auto initial = EstimatePose(query.get(), matched, kLocalizationMinInliers);
  if (!initial) return {};
  auto pose = RefinePose(query.get(), matched, *initial, kLocalizationMinInliers, .8);
  if (!pose || evidence_.inliers < .8 * pixels.size() ||
      (pose->translation() - prediction.translation()).norm() > .05 ||
      pose->rotation().angularDistance(prediction.rotation()) > 3. * M_PI / 180.)
    return {};
  query->set_pose(*pose);
  return query;
}

std::optional<dm::math::Rigid3d> LoopClosure::Localize(
    KeyFrame* query, const MatchReference& match, ReferenceSearch& search) {
  evidence_={};
  if (query->FeatureSize(query->master_cam_id()) < kLocalizationMinInliers) return std::nullopt;
  const auto started = std::chrono::steady_clock::now();
  // Rank first, then fill all five slots with references that could pass PnP.
  // A high appearance score alone says nothing about multi-view support.
  std::vector<KeyFrame*> references;
  for (const auto& candidate : map_->RetrieveSimilarFrames(
           query->bow_vecs(query->master_cam_id()), map_->KeyFramesSize())) {
    auto* frame = candidate.kf;
    std::set<FeatureId> support;
    for (auto* point : frame->map_points(frame->master_cam_id())) {
      if (point && point->UsableForLocalization()) support.insert(point->point_id());
      if (support.size() >= kLocalizationMinInliers) break;
    }
    if (support.size() >= kLocalizationMinInliers) references.push_back(frame);
    if (references.size() == 5) break;
  }
  std::vector<std::pair<dm::math::Rigid3d,Evidence>> hypotheses;
  // Check a pose on the other reference's actual image observations. The
  // hypotheses are solved independently, without pooling inliers or poses.
  const auto supports = [&](const math::Rigid3d& camera_pose, const Evidence& other) {
    const auto from_map = camera_pose.Inverse();
    const auto cam = query->master_cam_id();
    const auto& intrinsic = KeyFrame::Intrinsic(cam);
    size_t count = 0;
    for (const auto& [index, id] : other.observations) {
      auto* point = map_->ResolveMapPoint(id);
      if (!point || !point->UsableForLocalization()) continue;
      const auto xyz = from_map * point->WorldPoint3d();
      if (xyz.z() <= 0.) continue;
      const auto& ray = query->key_points_undistorted(cam)[index];
      if ((xyz.head(2) / xyz.z() - ray).norm() * intrinsic.f() <= 3.) ++count;
    }
    return count >= .8 * other.inliers;
  };
  size_t verify_at = references.size();
  for (size_t i = 0; i < references.size(); ++i) {
    const size_t rank = (search.offset + i) % references.size();
    // Avoid launching another expensive inference just before the live
    // slot expires. A first solution still gets a second reference on this
    // exposure. Offline queries have no budget and retain all five ranks.
    // Before the first anchor, changing exposures can lose a brief overlap.
    // Reserve just one more rank if the first reference had ample matches
    // but none survived pose verification. All geometry checks remain in force.
    const bool retry = i == 1 && search.initial_wrist && search.best_support >= 2 * kLocalizationMinInliers;
    if (i && search.budget_ms && i != verify_at && !retry) {
      const auto elapsed = std::chrono::steady_clock::now() - started;
      // A visual-only wrist cannot use a single reference. After the first
      // solution it can spend the remaining lifetime of this exposure.
      const auto limit = !hypotheses.empty() && search.verification_budget_ms
          ? search.verification_budget_ms : search.budget_ms;
      if (elapsed + elapsed / static_cast<int>(i) >= std::chrono::milliseconds(limit)) {
        search.next_offset = rank;
        break;
      }
    }
    auto* reference = references[rank];
    auto matched = match(reference);
    ++search.attempts;
    const size_t support = std::count_if(matched.begin(), matched.end(), [](auto p) { return p; });
    search.best_support = std::max(search.best_support, support);
    auto initial = EstimatePose(query, matched, kLocalizationMinInliers);
    if (!initial) continue;
    const size_t pnp = std::count_if(matched.begin(), matched.end(), [](auto p) { return p; });
    auto refined = OptimizeLoopPose(query, reference, *initial, kLocalizationMinInliers,
                                    std::move(matched));
    if (pnp > search.pnp_inliers) {
      search.pnp_inliers = pnp;
      search.rejection = evidence_.reason;
    }
    if (!refined) continue;
    if (hypotheses.empty()) verify_at = i + 1;
    evidence_.reference=reference;
    evidence_.verified_references=1;
    const auto camera_pose=*refined*KeyFrame::Extrinsic(query->master_cam_id());
    for(auto& previous:hypotheses) {
      const auto other=previous.first*KeyFrame::Extrinsic(query->master_cam_id());
      const double distance = (camera_pose.translation()-other.translation()).norm();
      const double angle = camera_pose.rotation().angularDistance(other.rotation());
      if (!(angle <= M_PI / 180.)) continue;
      auto& prior = previous.second;
      if (distance > .01) {
        // Far features can constrain rays well but leave depth noisy. Only
        // VIO wrists opt in to this bounded, two-way image-space check.
        const double sigma = std::hypot(evidence_.translation_sigma_m, prior.translation_sigma_m);
        if (!search.verify_reprojection || distance > .03 || distance > 1.5 * sigma ||
            std::min(evidence_.inliers, prior.inliers) < 2 * kLocalizationMinInliers ||
            std::max(evidence_.rms_px, prior.rms_px) > 2. ||
            !supports(camera_pose, prior) || !supports(other, evidence_)) continue;
        for (auto* solution : {&evidence_, &prior}) {
          solution->mutual_reprojection = true;
          solution->translation_sigma_m = std::max(solution->translation_sigma_m, .5 * distance);
          solution->rotation_sigma_rad = std::max(solution->rotation_sigma_rad, .5 * angle);
        }
      }
      ++evidence_.verified_references;
      ++prior.verified_references;
      break;
    }
    hypotheses.emplace_back(*refined,evidence_);
    if(evidence_.verified_references>=2) break;
  }
  if(hypotheses.empty()) return std::nullopt;
  auto best=std::max_element(hypotheses.begin(),hypotheses.end(),[](const auto& a,const auto& b) {
    if((a.second.verified_references>=2)!=(b.second.verified_references>=2))
      return a.second.verified_references<b.second.verified_references;
    return a.second.inliers<b.second.inliers ||
      (a.second.inliers==b.second.inliers && a.second.rms_px>b.second.rms_px);
  });
  evidence_=best->second;
  return best->first;
}

std::optional<dm::math::Rigid3d> LoopClosure::SolveLoopPose(KeyFrame* query_kf,
                                                            KeyFrame* loop_kf,
                                                            int min_inlier) {
  CHECK_NE(query_kf, nullptr);
  CHECK_NE(loop_kf, nullptr);

  std::vector<MapPoint*> matched_mpts;
  ORBMatcher matcher(50, 150, 0.85, true);
  map_->AcquireMptMutex();
  auto matches = matcher.SearchByBfForLoop(query_kf, loop_kf, &matched_mpts);
  for (auto mpt : matched_mpts) {
    if (mpt) mpt->set_forced_retention(true);
  }
  map_->ReleaseMptMutex();

  return EstimatePose(query_kf, matched_mpts, min_inlier);
}

namespace {
// Each PnP problem owns its sequence. Searches on another wrist or a
// failed prior query must not change which triples this image tests.
class PoseSampler final : public Sampler {
 public:
  explicit PoseSampler(size_t count) : count_(count) {}
  void Initialize(size_t total) override {
    indices_.resize(total);
    std::iota(indices_.begin(), indices_.end(), 0);
  }
  size_t MaxNumSamples() override { return std::numeric_limits<size_t>::max(); }
  std::vector<size_t> Sample() override {
    for (size_t i = 0; i < count_; ++i) {
      const size_t j = std::uniform_int_distribution<size_t>(i, indices_.size() - 1)(rng_);
      std::swap(indices_[i], indices_[j]);
    }
    return {indices_.begin(), indices_.begin() + count_};
  }
 private:
  const size_t count_;
  std::vector<size_t> indices_;
  std::mt19937 rng_;
};
}  // namespace

std::optional<dm::math::Rigid3d> LoopClosure::EstimatePose(KeyFrame* query_kf,
    std::vector<MapPoint*>& matched_mpts, size_t min_inlier) {
  // Solve against the same correspondences that will be geometrically refined.
  std::vector<Eigen::Vector3d> pt3ds;
  std::vector<Eigen::Vector2d> pt2ds;
  std::vector<size_t> mpt_indices;
  auto query_master_cam = query_kf->master_cam_id();
  for (size_t i = 0; i < matched_mpts.size(); i++) {
    if (!matched_mpts[i] || matched_mpts[i]->IsBad()) continue;
    pt3ds.push_back(matched_mpts[i]->WorldPoint3d());
    pt2ds.push_back(query_kf->key_points_undistorted(query_master_cam)[i]);
    mpt_indices.push_back(i);
  }

  if (pt3ds.size() < min_inlier) return std::nullopt;
  RANSACOptions options;
  options.max_error = 3.0 / KeyFrame::Intrinsic(query_kf->master_cam_id()).f();
  Eigen::Matrix4d Tcw_mat = Eigen::Matrix4d::Identity();
  std::vector<char> inlier_mask;
  auto estimate = [&](auto solver) {
    auto report = solver.Estimate(pt2ds, pt3ds);
    if (!report.success || report.support.num_inliers < min_inlier) return false;
    inlier_mask = std::move(report.inlier_mask);
    Tcw_mat.block<3, 4>(0, 0) = report.model;
    return true;
  };
  if (query_master_cam >= 2) {
    // Even an all-inlier first triple can give a weak depth estimate.
    // Keep the existing adaptive stop after a small independent sample.
    options.min_num_trials = 32;
    using PoseRansac = LORANSAC<P3PEstimator, EPNPEstimator, InlierSupportMeasurer, PoseSampler>;
    if (!estimate(PoseRansac(options))) return std::nullopt;
  } else if (!estimate(LORANSAC<P3PEstimator, EPNPEstimator>(options))) {
    return std::nullopt;
  }
  dm::math::Rigid3d Tcw = dm::math::Rigid3d::FromMatrix(Tcw_mat);
  for (size_t j = 0; j < pt3ds.size(); ++j) {
    if (!inlier_mask[j]) matched_mpts[mpt_indices[j]] = nullptr;
  }
  dm::math::Rigid3d Twi = Tcw.Inverse() * KeyFrame::Extrinsic(query_kf->master_cam_id()).Inverse();
  return Twi;
}

std::optional<dm::math::Rigid3d> LoopClosure::SolveLoopPose2(KeyFrame* query_kf,
                                                             KeyFrame* loop_kf) {
  auto loop_kf2 = new KeyFrame(*loop_kf);
  loop_kf2->map_points(0) = std::vector<MapPoint*>(loop_kf2->FeatureSize(0), nullptr);
  loop_kf2->map_points(1) = std::vector<MapPoint*>(loop_kf2->FeatureSize(1), nullptr);
  size_t s_loop_cam = loop_kf2->slave_cam_id();
  size_t m_loop_cam = loop_kf2->master_cam_id();
  // todo: try triangulate loop kf
  Triangulation triangulation;
  auto s2m_matches = loop_kf->Slave2MasterMatches(s_loop_cam);
  auto& slave_kpts = loop_kf2->key_points_undistorted(s_loop_cam);
  auto& master_kpts = loop_kf2->key_points_undistorted(m_loop_cam);
  dm::math::Rigid3d slave_pose = loop_kf2->camera_pose(s_loop_cam);
  dm::math::Rigid3d master_pose = loop_kf2->camera_pose(m_loop_cam);
  size_t tri_cnt = 0;
  for (int i = 0; i < s2m_matches.s2m_matches.size(); i++) {
    int j = s2m_matches.s2m_matches[i];
    std::vector<Eigen::Vector2d> pt2ds;
    pt2ds.emplace_back(slave_kpts[i]);
    pt2ds.emplace_back(master_kpts[j]);

    auto wpt3d = triangulation.triangulate(pt2ds, {slave_pose, master_pose});
    if (!wpt3d.has_value()) continue;
    MapPoint* mpt = new MapPoint(wpt3d.value(), nullptr);
    loop_kf2->map_points(m_loop_cam)[j] = mpt;
    tri_cnt++;
  }
  return SolveLoopPose(query_kf, loop_kf2);
}

std::optional<dm::math::Rigid3d> LoopClosure::OptimizeLoopPose(
    KeyFrame* query_kf, KeyFrame* loop_kf, const math::Rigid3d& query_Twi,
    size_t minimum_inliers, std::vector<MapPoint*> matched_mpts) {
  MapPointSet local_mpts;
  KeyFrameSet loop_kfs = {loop_kf};
  auto kfs = loop_kf->GetBestCovisibilityKeyFrames(5);
  if (!kfs.empty()) loop_kfs.insert(kfs.begin(), kfs.end());
  map_->AcquireMptMutex();
  for (auto& kf : loop_kfs) {
    for (auto* mpt : kf->map_points(kf->master_cam_id())) {
      if (!mpt || mpt->IsBad()) continue;
      mpt->set_forced_retention(true);
      local_mpts.insert(mpt);
    }
  }
  map_->ReleaseMptMutex();

  ORBMatcher matcher(100, 150, 0.85);
  if (matched_mpts.empty()) {
    matcher.SearchByProjectionForLoop(query_kf, query_Twi, local_mpts, &matched_mpts, 20.f);
    return RefinePose(query_kf, matched_mpts, query_Twi, minimum_inliers, .5);
  }

  // Extend the RANSAC inliers with unused landmarks, then reassociate in
  // the tighter final reprojection window around that refined camera.
  auto extended = matched_mpts;
  auto unused = local_mpts;
  for (auto* point : matched_mpts) {
    if (point) unused.erase(point);
  }
  matcher.SearchByProjectionForLoop(query_kf, query_Twi, unused, &extended, 5.f);
  auto first = RefinePose(query_kf, extended, query_Twi, minimum_inliers, .5);
  auto initial_evidence = std::move(evidence_);
  const auto& seed = first ? *first : query_Twi;
  std::vector<MapPoint*> projected;
  matcher.SearchByProjectionForLoop(query_kf, seed, local_mpts, &projected, 3.f);
  // Cross-camera appearance changes can defeat descriptor-only matches.
  // Keep the original verified pairs where neither endpoint was reused.
  std::set<MapPoint*> used(projected.begin(), projected.end());
  for (size_t i = 0; i < projected.size(); ++i) {
    if (!projected[i] && matched_mpts[i] && used.insert(matched_mpts[i]).second)
      projected[i] = matched_mpts[i];
  }
  if (projected == extended) {
    evidence_ = std::move(initial_evidence);
    return first;
  }
  auto refined = RefinePose(query_kf, projected, seed, minimum_inliers, .5);
  if (refined && (!first || evidence_.inliers >= .6 * initial_evidence.inliers)) return refined;
  evidence_ = std::move(initial_evidence);
  return first;
}

std::optional<dm::math::Rigid3d> LoopClosure::RefinePose(KeyFrame* query_kf,
    const std::vector<MapPoint*>& matched_mpts, const math::Rigid3d& query_Twi,
    size_t minimum_inliers, double minimum_ratio) {
  evidence_={};
  size_t matched_cnt=0;
  for(auto point:matched_mpts)
    matched_cnt+=point && point->UsableForLocalization();
  if(matched_cnt<minimum_inliers) return std::nullopt;

  ceres::Problem problem;
  auto query_cam = query_kf->master_cam_id();
  const auto& xys = query_kf->key_points_undistorted(query_cam);
  Eigen::Vector6d opt_pose = RigidToVector(query_Twi);
  ceres::Manifold* local_parameterization = new dm::vio::PoseManifold();
  problem.AddParameterBlock(opt_pose.data(), 6, local_parameterization);
  auto focus_len = KeyFrame::Intrinsic(query_cam).f();
  ceres::LossFunction* loss = new ceres::HuberLoss(1.0 / focus_len);

  auto extrinsic = KeyFrame::Extrinsic(query_cam);

  std::vector<Eigen::Vector3d> pt3ds(matched_mpts.size());
  std::vector<ceres::ResidualBlockId> residuals(matched_mpts.size(), nullptr);

  for (size_t i = 0; i < matched_mpts.size(); i++) {
    if (!matched_mpts[i] || !matched_mpts[i]->UsableForLocalization()) continue;
    pt3ds[i] = matched_mpts[i]->WorldPoint3d();
    ceres::CostFunction* projection_cost_function = new dm::vio::CameraProjectionFactor(
        extrinsic, xys[i], Eigen::Vector2d(1.0, 1.0));
    residuals[i] = problem.AddResidualBlock(projection_cost_function, loss, opt_pose.data(),
                             pt3ds[i].data());
    problem.SetParameterBlockConstant(pt3ds[i].data());
  }

  ceres::Solver::Options options_pnp;
  options_pnp.linear_solver_type = ceres::DENSE_SCHUR;
  options_pnp.max_solver_time_in_seconds = 1.0;
  options_pnp.max_num_iterations = 20;

  ceres::Solver::Summary summary;
  ceres::Solve(options_pnp, &problem, &summary);
  evidence_.reason="unusable_pose_solution";
  if(!summary.IsSolutionUsable()) return std::nullopt;

  // Refit only geometrically supported correspondences after the robust solve.
  auto first_camera_from_map = (RigidFromVector(opt_pose) * extrinsic).Inverse();
  size_t retained=0;
  for (size_t i=0; i<residuals.size(); ++i) {
    if(!residuals[i]) continue;
    Eigen::Vector3d c = first_camera_from_map * pt3ds[i];
    double error=(c.head(2)/c[2]-xys[i]).norm()*focus_len;
    if(c[2]<=0 || !std::isfinite(error) || error>3.0) {
      problem.RemoveResidualBlock(residuals[i]); residuals[i]=nullptr;
    } else ++retained;
  }
  evidence_.reason="insufficient_retained_landmarks";
  if(retained<minimum_inliers) return std::nullopt;
  ceres::Solve(options_pnp, &problem, &summary);
  evidence_.reason="unusable_pose_solution";
  if(!summary.IsSolutionUsable()) return std::nullopt;

  math::Rigid3d opt_cam_pose = RigidFromVector(opt_pose) * extrinsic;
  math::Rigid3d opt_Tcw = opt_cam_pose.Inverse();
  size_t good_cnt = 0;
  double squared_error=0; std::set<int> cells;
  std::vector<std::pair<size_t, FeatureId>> observations;
  std::vector<Eigen::Vector3d> camera_points;
  for (size_t i = 0; i < matched_mpts.size(); i++) {
    if (!residuals[i]) continue;
    Eigen::Vector3d cpt = opt_Tcw * matched_mpts[i]->WorldPoint3d();
    float err = (cpt.head(2)/cpt[2] - xys[i]).norm() * focus_len;
    if (cpt[2] <= 0 || !std::isfinite(err) || err > 3.0) continue;
    good_cnt++;
    observations.emplace_back(i,matched_mpts[i]->point_id());
    camera_points.push_back(cpt);
    squared_error+=err*err;
    const auto pixel=query_kf->key_points(query_cam)[i].pt;
    const auto& intrinsic=KeyFrame::Intrinsic(query_cam);
    cells.insert(int(pixel.y*4/intrinsic.height())*4+int(pixel.x*4/intrinsic.width()));
  }
  evidence_={matched_cnt,good_cnt,cells.size(),good_cnt?std::sqrt(squared_error/good_cnt):0.,nullptr,std::move(observations)};
  evidence_.reason="insufficient_image_support";
  if(good_cnt<minimum_inliers || good_cnt<matched_cnt*minimum_ratio || cells.size()<4) return std::nullopt;
  double depth=0.;
  for(const auto& p:camera_points) depth+=p[2]/good_cnt;
  Eigen::Matrix6d information=Eigen::Matrix6d::Zero();
  for(const auto& p:camera_points) {
    Eigen::Matrix<double,2,3> projection;
    projection<<1./p[2],0.,-p[0]/(p[2]*p[2]),0.,1./p[2],-p[1]/(p[2]*p[2]);
    Eigen::Matrix3d cross;
    cross<<0.,-p[2],p[1],p[2],0.,-p[0],-p[1],p[0],0.;
    Eigen::Matrix<double,2,6> jacobian;
    jacobian.leftCols<3>()=projection*depth;
    jacobian.rightCols<3>()=projection*cross;
    information+=jacobian.transpose()*jacobian;
  }
  // Balance translation by scene depth and evaluate at the camera, not the world origin.
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix6d> spectrum(information);
  evidence_.reason="degenerate_pose_geometry";
  if(spectrum.info()!=Eigen::Success) return std::nullopt;
  evidence_.condition_ratio=spectrum.eigenvalues()[0]/spectrum.eigenvalues()[5];
  if(!std::isfinite(evidence_.condition_ratio) || evidence_.condition_ratio<1e-6) return std::nullopt;
  // First-order uncertainty of a camera-centred pose with fixed map points.
  // Undo the depth scaling of the translation columns. A pixel of noise
  // per axis is a lower bound even on an exceptionally clean observation.
  const double sigma = std::max(1., evidence_.rms_px / std::sqrt(2.)) / focus_len;
  const Eigen::Matrix6d covariance = spectrum.eigenvectors() *
      spectrum.eigenvalues().cwiseInverse().asDiagonal() * spectrum.eigenvectors().transpose();
  evidence_.translation_sigma_m = sigma * depth * std::sqrt(covariance.topLeftCorner<3,3>().trace() / 3.);
  evidence_.rotation_sigma_rad = sigma * std::sqrt(covariance.bottomRightCorner<3,3>().trace() / 3.);
  evidence_.reason="accepted";
  return RigidFromVector(opt_pose);
}

void LoopClosure::UpdateKeyFramePoses() {
  // Serialized with local mapping by the request owner.
  static common::Timer timer3("Loop UpdateKeyFramePoses");
  VLOG(2) << "LoopClosure update poses: " << optimizer_.key_frames().size();
  timer3.Tic();
  map_->UpdateKeyFramePoses(optimizer_.key_frames());
  timer3.Toc();
  VLOG(2) << timer3;
  // todo: delete map points and keyframes which are to deleted
}

void LoopClosure::RunPoseGraph() {
  // Serialized with local mapping by the request owner.
  static common::Timer timer4("Loop RunPoseGraph build");
  timer4.Tic();
  optimizer_.Reset();
  auto loss_function = new ceres::HuberLoss(0.05);
  size_t loop_edge_cnt = 0;
  Eigen::Matrix6d info = Eigen::Matrix6d::Identity();
  info.block<3, 3>(0, 0) *= 100;

  for (auto& id2kf : map_->key_frames()) {
    auto kf = id2kf.second;
    auto parent = kf->GetParent().kf;
    if (!parent) {
      LOG(WARNING) << "LoopClosure kf dosnt have parent! " << id2kf.first;
      continue;
    }
    auto sp0 = parent->stable_pose();
    auto sp1 = kf->stable_pose();
    dm::math::Rigid3d T01 = RigidFromVector(sp0).Inverse() * RigidFromVector(sp1);
    optimizer_.AddRelativePose(parent, kf, T01, {info, nullptr});

    // auto neibours
    auto weighted_neibours = kf->GetPreBestCovisibilityKeyFramesWithWeight(10);
    for (auto w2kf : weighted_neibours) {
      if (w2kf.kf == parent) continue;
      auto spp0 = w2kf.kf->stable_pose();
      dm::math::Rigid3d TT01 = RigidFromVector(spp0).Inverse() * RigidFromVector(sp1);
      optimizer_.AddRelativePose(w2kf.kf, kf, TT01, {info, nullptr});
    }

    // add loops
    auto loop_infos = kf->loop_infos();
    for (const auto& loop : loop_infos) {
      auto loop_kf = map_->GetKeyFrame(loop.loop_frm);
      if (!loop_kf) continue;
      VLOG(2) << "loop edge: " << loop_kf->frame_id() << "-->" << kf->frame_id() << " "
                << loop.Tlq;
      optimizer_.AddRelativePose(loop_kf, kf, loop.Tlq, {info, nullptr});
      loop_edge_cnt++;
    }
  }
  timer4.Toc();
  VLOG(2) << timer4;


  TIMER_DECORATOR(optimizer_.Solve(), Loop_RunPoseGraph_solve, 2);

  VLOG(2) << "loop edge count is: " << loop_edge_cnt;
  VLOG(2) << " ======================= loop pose graph ================\n"
            << optimizer_.summary().FullReport();
}

std::string LoopClosure::GetLoopInfo() {
  std::lock_guard<std::mutex> lg(loop_info_mutex_);
  return loop_info_;
}

cv::Mat LoopClosure::DrawMatches(KeyFrame* query_kf,
                                 KeyFrame* loop_kf,
                                 const std::vector<cv::DMatch>& matches) {
  auto query_cam = query_kf->master_cam_id();
  auto loop_cam = loop_kf->master_cam_id();
  auto query_img = query_kf->frame_meta()->images[query_cam].clone();
  auto loop_img = loop_kf->frame_meta()->images[loop_cam].clone();
  cv::cvtColor(query_img, query_img, cv::COLOR_GRAY2BGR);
  cv::cvtColor(loop_img, loop_img, cv::COLOR_GRAY2BGR);

  std::vector<cv::Point2f> loop_pts, m_loop_pts;
  auto loop_kpts = loop_kf->key_points(loop_cam);
  for (auto i = 0; i < loop_kpts.size(); i++) {
    loop_pts.emplace_back(loop_kpts[i].pt.x, loop_kpts[i].pt.y);
    auto mpt = loop_kf->GetMapPoint(loop_cam, i);
    if (mpt && !mpt->IsBad()) {
      m_loop_pts.emplace_back(loop_kpts[i].pt.x, loop_kpts[i].pt.y);
    }
  }
  for (auto pt : loop_pts) {
    cv::circle(loop_img, pt, 2, cv::Vec3b(255, 0, 0));
  }
  for (auto pt : m_loop_pts) {
    cv::circle(loop_img, pt, 2, cv::Vec3b(255, 255, 0), 2);
  }

  std::vector<cv::Point2f> query_pts, m_query_pts;
  auto query_kpts = query_kf->key_points(query_cam);
  for (auto i = 0; i < query_kpts.size(); i++) {
    query_pts.emplace_back(query_kpts[i].pt.x, query_kpts[i].pt.y);
    auto mpt = query_kf->GetMapPoint(query_cam, i);
    if (mpt && !mpt->IsBad()) {
      m_query_pts.emplace_back(query_kpts[i].pt.x, query_kpts[i].pt.y);
    }
  }
  for (auto pt : query_pts) {
    cv::circle(query_img, pt, 2, cv::Vec3b(255, 0, 0));
  }
  for (auto pt : m_query_pts) {
    cv::circle(query_img, pt, 2, cv::Vec3b(255, 255, 0), 2);
  }

  cv::Mat out_img;
  cv::hconcat(loop_img, query_img, out_img);
  int width = loop_img.cols;
  for (auto& match : matches) {
    auto pt0 = loop_pts[match.trainIdx];
    auto pt1 = query_pts[match.queryIdx];
    pt1.x += width;
    cv::line(out_img, pt0, pt1, cv::Vec3b(0, 255, 255), 1);
  }
  return out_img;
}

cv::Mat LoopClosure::DrawMapPoints(KeyFrame* kf) {
  auto loop_cam = kf->master_cam_id();
  auto loop_img = kf->frame_meta()->images[loop_cam].clone();
  cv::cvtColor(loop_img, loop_img, cv::COLOR_GRAY2BGR);

  std::vector<cv::Point2f> loop_pts, m_loop_pts;
  auto loop_kpts = kf->key_points(loop_cam);
  for (auto i = 0; i < loop_kpts.size(); i++) {
    loop_pts.emplace_back(loop_kpts[i].pt.x, loop_kpts[i].pt.y);
    auto mpt = kf->GetMapPoint(loop_cam, i);
    if (mpt && !mpt->IsBad()) {
      m_loop_pts.emplace_back(loop_kpts[i].pt.x, loop_kpts[i].pt.y);
    }
  }
  for (auto pt : loop_pts) {
    cv::circle(loop_img, pt, 2, cv::Vec3b(255, 0, 0));
  }
  for (auto pt : m_loop_pts) {
    cv::circle(loop_img, pt, 2, cv::Vec3b(255, 255, 0), 2);
  }
  return loop_img;
}

}  // namespace dm::vio::lm
