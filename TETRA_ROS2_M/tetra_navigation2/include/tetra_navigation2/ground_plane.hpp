#pragma once

#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <random>
#include <vector>

namespace tetra_navigation2
{
struct GroundPlane
{
  Eigen::Vector3d normal = Eigen::Vector3d::UnitZ();
  double offset = 0.0;
  bool valid = false;
  double height(const Eigen::Vector3d & point) const {return normal.dot(point) + offset;}
};

// Fit a near-horizontal, locally observed floor. This is not a terrain map.
inline GroundPlane fitGroundPlane(
  const std::vector<Eigen::Vector3d> & points, double tolerance = 0.008,
  double max_tilt = 0.2617993878, double min_fraction = 0.3)
{
  GroundPlane best;
  if (points.size() < 100) {return best;}
  std::mt19937 rng(435);
  std::uniform_int_distribution<size_t> index(0, points.size() - 1);
  size_t best_count = 0;
  const double min_normal_z = std::cos(max_tilt);
  for (int iteration = 0; iteration < 96; ++iteration) {
    const auto & a = points[index(rng)];
    Eigen::Vector3d normal = (points[index(rng)] - a).cross(points[index(rng)] - a);
    if (normal.norm() < 1e-8) {continue;}
    normal.normalize();
    if (normal.z() < 0) {normal = -normal;}
    if (normal.z() < min_normal_z) {continue;}
    const double offset = -normal.dot(a);
    if (std::abs(offset / normal.z()) > 0.12) {continue;}
    size_t count = 0;
    for (const auto & point : points) {
      if (std::abs(normal.dot(point) + offset) <= tolerance) {++count;}
    }
    if (count > best_count) {
      best_count = count;
      best.normal = normal;
      best.offset = offset;
    }
  }
  if (best_count < 100 || best_count < min_fraction * points.size()) {return GroundPlane{};}

  Eigen::Vector3d mean = Eigen::Vector3d::Zero();
  Eigen::Vector3d lower = Eigen::Vector3d::Constant(1e9);
  Eigen::Vector3d upper = Eigen::Vector3d::Constant(-1e9);
  std::vector<Eigen::Vector3d> inliers;
  for (const auto & point : points) {
    if (std::abs(best.height(point)) <= tolerance) {
      inliers.push_back(point);
      mean += point;
      lower = lower.cwiseMin(point);
      upper = upper.cwiseMax(point);
    }
  }
  // A tiny patch cannot establish a floor reference for the field of view.
  if (upper.x() - lower.x() < 0.35 || upper.y() - lower.y() < 0.20) {
    return GroundPlane{};
  }
  mean /= static_cast<double>(inliers.size());
  Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
  for (const auto & point : inliers) {
    const Eigen::Vector3d delta = point - mean;
    covariance += delta * delta.transpose();
  }
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(covariance);
  if (solver.info() != Eigen::Success) {return GroundPlane{};}
  best.normal = solver.eigenvectors().col(0);
  if (best.normal.z() < 0) {best.normal = -best.normal;}
  best.offset = -best.normal.dot(mean);
  best.valid = best.normal.z() >= min_normal_z &&
    std::abs(best.offset / best.normal.z()) <= 0.12;
  return best;
}
}  // namespace tetra_navigation2
