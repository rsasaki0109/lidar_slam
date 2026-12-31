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
//    copyright notice, this list of conditions and the following
//    disclaimer in the documentation and/or other materials provided
//    with the distribution.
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

#ifndef GRAPH_BASED_SLAM__REGISTRATION_FACTORY_HPP_
#define GRAPH_BASED_SLAM__REGISTRATION_FACTORY_HPP_

// The loop-closure registration construction shared by the ROS component
// and the offline deterministic runner, so both verify candidates with
// byte-identical registration settings (docs/roadmap/v0.6.md, Phase 2).

#include <pcl/common/transforms.h>  // NOLINT(build/include_order)
#include <pcl/memory.h>  // NOLINT(build/include_order)
#include <pcl/registration/registration.h>  // NOLINT(build/include_order)
#include <pclomp/gicp_omp.h>  // NOLINT(build/include_order)
#include <pclomp/ndt_omp.h>  // NOLINT(build/include_order)

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <list>
#include <memory>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#include <pcl/search/kdtree.h>  // NOLINT(build/include_order)
#include <pclomp/gicp_omp_impl.hpp>
#include <pclomp/ndt_omp_impl.hpp>
#include <pclomp/voxel_grid_covariance_omp_impl.hpp>

#ifdef GRAPH_BASED_SLAM_HAVE_SMALL_GICP
#include <small_gicp/pcl/pcl_registration.hpp>  // NOLINT(build/include_order)
#include <small_gicp/pcl/pcl_registration_impl.hpp>  // NOLINT(build/include_order)
#endif

namespace graphslam
{
namespace backend_core
{

#ifdef GRAPH_BASED_SLAM_HAVE_SMALL_GICP
// Nearest neighbours of a small_gicp KD tree within the registration's correspondence distance.
//
// small_gicp looks for the nearest point however far it is and drops the pair afterwards when it
// is too far. A point tens of metres from the cloud has no near one to prune with, so its search
// walks most of the tree: a loop candidate that starts that far off took up to 35 s to be refused
// (bench_report/data/long_session_2026-12). Here the search starts with that distance as the best
// so far. It visits the nodes in the same order and finds the same point, or none where
// small_gicp would drop the pair: the alignment is the same to the bit.
template<typename Tree>
struct BoundedKdTree
{
  const Tree & tree;  // a small_gicp::UnsafeKdTree
  double max_sq_distance;

  std::size_t nearest(
    const Eigen::Vector4d & query, std::size_t * index, double * sq_distance) const
  {
    // small_gicp keeps a pair at exactly the distance.
    *sq_distance = std::nextafter(max_sq_distance, std::numeric_limits<double>::infinity());
    bool found = false;
    search(query, tree.root, index, sq_distance, &found);
    return found ? 1U : 0U;
  }

private:
  template<typename NodeIndex>
  void search(
    const Eigen::Vector4d & query, NodeIndex node_index, std::size_t * index,
    double * best, bool * found) const
  {
    const auto & node = tree.nodes[node_index];
    if (node.left == small_gicp::INVALID_NODE) {
      for (std::size_t i = node.node_type.lr.first; i < node.node_type.lr.last; ++i) {
        const double sq_distance =
          (small_gicp::traits::point(tree.points, tree.indices[i]) - query).squaredNorm();
        if (sq_distance < *best) {
          *best = sq_distance;
          *index = tree.indices[i];
          *found = true;
        }
      }
      return;
    }
    const double diff = node.node_type.sub.proj(query) - node.node_type.sub.thresh;
    search(query, diff < 0.0 ? node.left : node.right, index, best, found);
    if (*best > diff * diff) {
      search(query, diff < 0.0 ? node.right : node.left, index, best, found);
    }
  }
};

}  // namespace backend_core
}  // namespace graphslam

namespace small_gicp
{
namespace traits
{
template<typename Tree>
struct Traits<graphslam::backend_core::BoundedKdTree<Tree>>
{
  static std::size_t nearest_neighbor_search(
    const graphslam::backend_core::BoundedKdTree<Tree> & tree, const Eigen::Vector4d & point,
    std::size_t * index, double * sq_distance)
  {
    return tree.nearest(point, index, sq_distance);
  }
};
}  // namespace traits
}  // namespace small_gicp

namespace graphslam
{
namespace backend_core
{

// small_gicp's PCL registration that keeps the target state of its last few targets.
//
// Loop search registers the queries of consecutive submaps against the same few target
// aggregates: TargetCloudCache hands out the same cloud object while the target's submaps keep
// their poses. small_gicp rebuilds its KD tree and target covariances, and PCL the KD tree of
// getFitnessScore(), whenever the target changes, so alternating between candidates paid for
// them on almost every registration. This keeps them for the last kTargetCapacity targets, keyed
// by the cloud object. An entry owns its cloud, so the address cannot be reused while the entry
// lives, and the kept trees and covariances are the ones a rebuild gives: results do not change.
// As small_gicp and PCL already assume for a repeated target pointer, a target cloud must not
// change in place after it is set.
template<typename PointT>
class TargetCachingSmallGicp : public small_gicp::RegistrationPCL<PointT, PointT>
{
public:
  using Base = small_gicp::RegistrationPCL<PointT, PointT>;
  using PclRegistration = pcl::Registration<PointT, PointT, float>;
  using PointCloudTargetConstPtr = typename Base::PointCloudTargetConstPtr;
  // Four targets hold nearly every repeat; a query tries up to three candidates (REPORT ch. 51).
  static constexpr std::size_t kTargetCapacity = 4U;

  void setInputTarget(const PointCloudTargetConstPtr & cloud) override
  {
    if (this->target_ == cloud) {
      return;
    }
    keepCurrentTarget();
    for (auto it = kept_.begin(); it != kept_.end(); ++it) {
      if (it->cloud == cloud) {
        PclRegistration::setInputTarget(cloud);
        this->target_tree_ = it->target_tree;
        this->target_covs_ = it->target_covs;
        this->target_voxelmap_.reset();
        this->tree_ = it->fitness_tree;
        this->target_cloud_updated_ = false;
        kept_.splice(kept_.begin(), kept_, it);
        return;
      }
    }
    Base::setInputTarget(cloud);
    // A new tree object: initCompute() builds it for this target and a kept tree stays as it is.
    this->tree_.reset(new pcl::search::KdTree<PointT>);
  }

  std::size_t keptTargetCount() const {return kept_.size();}

protected:
  // RegistrationPCL::computeTransformation for GICP, with the bounded search.
  void computeTransformation(
    pcl::PointCloud<PointT> & output, const typename PclRegistration::Matrix4 & guess) override
  {
    if (this->registration_type_ != "GICP" ||
      output.points.data() == this->input_->points.data() ||
      output.points.data() == this->target_->points.data())
    {
      Base::computeTransformation(output, guess);
      return;
    }
    small_gicp::PointCloudProxy<PointT> source(*this->input_, this->source_covs_);
    small_gicp::PointCloudProxy<PointT> target(*this->target_, this->target_covs_);
    if (this->source_covs_.size() != this->input_->size()) {
      small_gicp::estimate_covariances_omp(
        source, *this->source_tree_, this->k_correspondences_, this->num_threads_);
    }
    if (this->target_covs_.size() != this->target_->size()) {
      small_gicp::estimate_covariances_omp(
        target, *this->target_tree_, this->k_correspondences_, this->num_threads_);
    }
    small_gicp::Registration<small_gicp::GICPFactor, small_gicp::ParallelReductionOMP> registration;
    registration.criteria.rotation_eps = this->rotation_epsilon_;
    registration.criteria.translation_eps = this->transformation_epsilon_;
    registration.reduction.num_threads = this->num_threads_;
    registration.rejector.max_dist_sq = this->corr_dist_threshold_ * this->corr_dist_threshold_;
    registration.optimizer.verbose = this->verbose_;
    registration.optimizer.max_iterations = this->max_iterations_;
    const BoundedKdTree<std::decay_t<decltype(this->target_tree_->kdtree)>> tree{
      this->target_tree_->kdtree, registration.rejector.max_dist_sq};
    this->result_ = registration.align(
      target, source, tree, Eigen::Isometry3d(guess.template cast<double>()));
    this->converged_ = this->result_.converged;
    this->final_transformation_ =
      this->result_.T_target_source.matrix().template cast<float>();
    pcl::transformPointCloud(*this->input_, output, this->final_transformation_);
  }

private:
  struct KeptTarget
  {
    PointCloudTargetConstPtr cloud;
    std::shared_ptr<small_gicp::KdTree<pcl::PointCloud<PointT>>> target_tree;
    std::vector<Eigen::Matrix4d> target_covs;
    typename PclRegistration::KdTreePtr fitness_tree;
  };

  // Keeps the current target once an alignment has built all of its state.
  void keepCurrentTarget()
  {
    if (!this->target_ || this->target_cloud_updated_ || !this->target_tree_ ||
      this->target_covs_.size() != this->target_->size())
    {
      return;
    }
    for (auto it = kept_.begin(); it != kept_.end(); ++it) {
      if (it->cloud == this->target_) {
        kept_.splice(kept_.begin(), kept_, it);
        return;
      }
    }
    kept_.push_front(
      KeptTarget{this->target_, this->target_tree_, std::move(this->target_covs_), this->tree_});
    this->target_covs_.clear();
    if (kept_.size() > kTargetCapacity) {
      kept_.pop_back();
    }
  }

  std::list<KeptTarget> kept_;
};

// NDT, then small_gicp's GICP from where NDT ended.
//
// Coarse NDT cells pull in a poor initial guess (odometry drift, a wrong descriptor yaw) but place
// the clouds only to within several centimetres, which is worse than a good odometry over the
// same loop, and the fitness does not show it. GICP is accurate to about a centimetre but finds
// only the pose nearest its guess.
//
// The alignment converged only if GICP did, and either stayed within its correspondence distance
// of the NDT pose (at the source's centre) or fits better than it: anything else has left the
// place NDT found. A loop that GICP cannot settle on is not worth its NDT pose.
template<typename PointT>
class NdtThenSmallGicp : public TargetCachingSmallGicp<PointT>
{
public:
  using Base = TargetCachingSmallGicp<PointT>;
  using Ndt = pclomp::NormalDistributionsTransform<PointT, PointT>;
  using NdtPtr = pcl::shared_ptr<Ndt>;
  using Matrix4 = typename Base::PclRegistration::Matrix4;
  using PointCloudSource = pcl::PointCloud<PointT>;

  explicit NdtThenSmallGicp(const NdtPtr & ndt)
  : ndt_(ndt) {}

  // GICP settles from a right NDT pose in under 10 iterations; from a wrong one it wanders.
  static constexpr int kMaximumRefinementIterations = 20;

protected:
  void computeTransformation(PointCloudSource & output, const Matrix4 & guess) override
  {
    if (ndt_->getInputTarget() != this->target_) {
      ndt_->setInputTarget(this->target_);
    }
    ndt_->setInputSource(this->input_);
    ndt_->align(output, guess);
    const Matrix4 coarse = ndt_->getFinalTransformation();
    if (!ndt_->hasConverged() || !coarse.allFinite()) {
      this->converged_ = false;
      this->final_transformation_ = coarse;
      return;
    }

    Base::computeTransformation(output, coarse);
    if (this->result_.num_inliers == 0) {
      // No correspondence at all: small_gicp stops at once and calls it converged.
      this->converged_ = false;
      return;
    }
    Eigen::Vector4f center = Eigen::Vector4f::Zero();
    for (const PointT & point : this->input_->points) {
      center.template head<3>() += point.getVector3fMap();
    }
    center /= static_cast<float>(std::max<std::size_t>(this->input_->size(), 1U));
    center.w() = 1.0F;
    const Matrix4 fine = this->final_transformation_;
    const float shift = ((fine - coarse) * center).template head<3>().norm();
    // Written so that a non-finite GICP result is not accepted.
    if (this->converged_ && !(shift <= static_cast<float>(this->corr_dist_threshold_))) {
      const double fine_fitness = this->getFitnessScore();
      this->final_transformation_ = coarse;
      this->converged_ = fine_fitness < this->getFitnessScore();
      this->final_transformation_ = fine;
    }
  }

private:
  NdtPtr ndt_;
};
#endif

// Returns nullptr for an unknown method; the caller decides how to fail.
// ndt_step_size is NDT's largest step per iteration (the More-Thuente line search's bound, m):
// at the default 0.1, a loop correction of a few metres takes 50 iterations or more, and
// coarse cells (ndt_resolution of several metres) often stop only at the 100-iteration cap.
inline pcl::Registration<pcl::PointXYZI, pcl::PointXYZI>::Ptr
makeLoopRegistration(
  const std::string & method, double ndt_resolution, int ndt_num_threads,
  double gicp_max_correspondence_distance = 30.0, double gicp_transformation_epsilon = 1e-8,
  double ndt_step_size = 0.1)
{
  const auto make_ndt = [&]() {
      auto ndt = pcl::make_shared<
        pclomp::NormalDistributionsTransform<pcl::PointXYZI, pcl::PointXYZI>>();
      ndt->setMaximumIterations(100);
      ndt->setResolution(ndt_resolution);
      ndt->setTransformationEpsilon(0.01);
      ndt->setStepSize(ndt_step_size);
      ndt->setNeighborhoodSearchMethod(pclomp::DIRECT7);
      if (ndt_num_threads > 0) {ndt->setNumThreads(ndt_num_threads);}
      return ndt;
    };
  if (method == "NDT") {
    return make_ndt();
  }
  if (method == "GICP") {
    auto gicp = pcl::make_shared<
      pclomp::GeneralizedIterativeClosestPoint<pcl::PointXYZI, pcl::PointXYZI>>();
    gicp->setMaxCorrespondenceDistance(gicp_max_correspondence_distance);
    gicp->setMaximumIterations(100);
    gicp->setTransformationEpsilon(gicp_transformation_epsilon);
    gicp->setEuclideanFitnessEpsilon(1e-6);
    gicp->setRANSACIterations(0);
    return gicp;
  }
#ifdef GRAPH_BASED_SLAM_HAVE_SMALL_GICP
  // small_gicp's GICP (Gauss-Newton). Its epsilon is a step size: it stops when an update moves
  // less than gicp_transformation_epsilon in translation (m) and in rotation (rad); an
  // alignment that has not stopped within 100 iterations is reported as not converged.
  // ndt_num_threads is its thread count as for NDT (one thread: a fixed reduction order).
  // NDT_SMALL_GICP starts it from an NDT alignment with the ndt_* parameters.
  if (method == "SMALL_GICP" || method == "NDT_SMALL_GICP") {
    pcl::shared_ptr<TargetCachingSmallGicp<pcl::PointXYZI>> gicp;
    if (method == "SMALL_GICP") {
      gicp = pcl::make_shared<TargetCachingSmallGicp<pcl::PointXYZI>>();
    } else {
      gicp = pcl::make_shared<NdtThenSmallGicp<pcl::PointXYZI>>(make_ndt());
    }
    gicp->setRegistrationType("GICP");
    gicp->setMaxCorrespondenceDistance(gicp_max_correspondence_distance);
    gicp->setMaximumIterations(
      method == "SMALL_GICP" ? 100 :
      NdtThenSmallGicp<pcl::PointXYZI>::kMaximumRefinementIterations);
    gicp->setTransformationEpsilon(gicp_transformation_epsilon);
    gicp->setRotationEpsilon(gicp_transformation_epsilon);
    if (ndt_num_threads > 0) {gicp->setNumThreads(ndt_num_threads);}
    return gicp;
  }
#endif
  return nullptr;
}

// Legacy host-built GICP used by the offline runner's compatibility bridge.
// Kept separate so the numeric defaults exactly match the historical PCL
// construction that the plugin API documents.
inline pcl::Registration<pcl::PointXYZI, pcl::PointXYZI>::Ptr
makeLegacyGicpRegistration(
  double max_correspondence_distance = 30.0, double transformation_epsilon = 1e-8)
{
  auto gicp = pcl::make_shared<
    pclomp::GeneralizedIterativeClosestPoint<pcl::PointXYZI, pcl::PointXYZI>>();
  gicp->setMaxCorrespondenceDistance(max_correspondence_distance);
  gicp->setMaximumIterations(100);
  gicp->setTransformationEpsilon(transformation_epsilon);
  gicp->setEuclideanFitnessEpsilon(1e-6);
  gicp->setRANSACIterations(0);
  return gicp;
}

}  // namespace backend_core
}  // namespace graphslam

#endif  // GRAPH_BASED_SLAM__REGISTRATION_FACTORY_HPP_
