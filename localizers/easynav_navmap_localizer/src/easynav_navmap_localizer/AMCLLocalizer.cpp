// Copyright 2025 Intelligent Robotics Lab
//
// This file is part of the project Easy Navigation (EasyNav in short)
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

/// \file
/// \brief AMCLLocalizer implementation (Bonxai + probabilistic inflation + ray casting).

#include <algorithm>
#include <chrono>
#include <functional>
#include <random>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <vector>
#include <string>
#include <cmath>
#include <iostream>

#include "pcl/point_cloud.h"
#include "pcl/point_types.h"
#include "bonxai/bonxai.hpp"
#include "bonxai/probabilistic_map.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2/LinearMath/Vector3.hpp"
#include "tf2/utils.hpp"
#include "easynav_common/Parameters.hpp"
#include "easynav_common/RTTFBuffer.hpp"
#include "easynav_sensors/types/PointPerception.hpp"
#include "easynav_sensors/types/IMUPerception.hpp"
#include "navmap_core/NavMap.hpp"
#include "easynav_navmap_localizer/AMCLLocalizer.hpp"
#include "easynav_localizer/LocalizerNode.hpp"

namespace easynav
{
namespace navmap
{

static constexpr unsigned char NO_INFORMATION = 255;
static constexpr unsigned char LETHAL_OBSTACLE = 254;
static constexpr unsigned char INSCRIBED_INFLATED_OBSTACLE = 253;
static constexpr unsigned char MAX_NON_OBSTACLE = 252;
static constexpr unsigned char FREE_SPACE = 0;

// ---------- stats over particles ----------
tf2::Vector3 computeMean(
  const std::vector<Particle> & particles, std::size_t start,
  std::size_t count)
{
  tf2::Vector3 weighted_sum(0.0, 0.0, 0.0);
  double total_weight = 0.0;
  if (start >= particles.size() || count == 0) {return weighted_sum;}
  std::size_t end = std::min(start + count, particles.size());

  for (std::size_t i = start; i < end; ++i) {
    const Particle & p = particles[i];
    const tf2::Vector3 & origin = p.pose.getOrigin();
    if (!std::isfinite(origin.x()) || !std::isfinite(origin.y()) || !std::isfinite(origin.z())) {
      continue;
    }
    weighted_sum += origin * p.weight;
    total_weight += p.weight;
  }
  return (total_weight > 0.0) ? (weighted_sum / total_weight) : tf2::Vector3(0.0, 0.0, 0.0);
}

tf2::Matrix3x3 computeCovariance(
  const std::vector<Particle> & particles,
  std::size_t start, std::size_t count,
  const tf2::Vector3 & mean)
{
  double total_weight = 0.0;
  double cov[3][3] = {{0.0}};
  if (start >= particles.size() || count == 0) {return tf2::Matrix3x3();}
  std::size_t end = std::min(start + count, particles.size());

  for (std::size_t i = start; i < end; ++i) {
    const Particle & p = particles[i];
    tf2::Vector3 d = p.pose.getOrigin() - mean;
    double w = p.weight; total_weight += w;
    cov[0][0] += w * d.x() * d.x();
    cov[0][1] += w * d.x() * d.y();
    cov[0][2] += w * d.x() * d.z();
    cov[1][1] += w * d.y() * d.y();
    cov[1][2] += w * d.y() * d.z();
    cov[2][2] += w * d.z() * d.z();
  }
  if (total_weight > 0.0) {
    cov[0][0] /= total_weight; cov[0][1] /= total_weight; cov[0][2] /= total_weight;
    cov[1][1] /= total_weight; cov[1][2] /= total_weight; cov[2][2] /= total_weight;
    cov[1][0] = cov[0][1]; cov[2][0] = cov[0][2]; cov[2][1] = cov[1][2];
  }
  return tf2::Matrix3x3(
    cov[0][0], cov[0][1], cov[0][2],
    cov[1][0], cov[1][1], cov[1][2],
    cov[2][0], cov[2][1], cov[2][2]);
}

double extractYaw(const tf2::Transform & T)
{
  double r, p, y; tf2::Matrix3x3(T.getRotation()).getRPY(r, p, y); return y;
}

double computeYawVariance(
  const std::vector<Particle> & particles, std::size_t start,
  std::size_t count)
{
  double sum_cos = 0.0, sum_sin = 0.0, total_weight = 0.0;
  if (start >= particles.size() || count == 0) {return 0.0;}
  std::size_t end = std::min(start + count, particles.size());
  for (std::size_t i = start; i < end; ++i) {
    const Particle & p = particles[i];
    double yaw = extractYaw(p.pose), w = p.weight;
    sum_cos += w * std::cos(yaw);
    sum_sin += w * std::sin(yaw);
    total_weight += w;
  }
  if (total_weight == 0.0) {return 0.0;}
  double mc = sum_cos / total_weight, ms = sum_sin / total_weight;
  double R = std::sqrt(mc * mc + ms * ms); R = std::clamp(R, 1e-12, 1.0);
  double var = -2.0 * std::log(R); if (!std::isfinite(var) || var < 0.0) {var = 0.0;}
  return var;
}

// ---------- utils ----------
static inline tf2::Vector3 project_onto_plane(const tf2::Vector3 & v, const tf2::Vector3 & n_unit)
{
  return v - n_unit * v.dot(n_unit);
}

static inline tf2::Quaternion frame_from_normal_and_yaw(
  const tf2::Vector3 & n_world_unit,
  double yaw_world)
{
  tf2::Vector3 x_tgt(std::cos(yaw_world), std::sin(yaw_world), 0.0);
  tf2::Vector3 x_tan = project_onto_plane(x_tgt, n_world_unit);
  double xn = x_tan.length(); if (xn < 1e-9) {
    tf2::Quaternion q; q.setRPY(0, 0, yaw_world); return q;
  }
  x_tan /= xn;
  tf2::Vector3 z_axis = n_world_unit;
  tf2::Vector3 y_axis = z_axis.cross(x_tan); double yn = y_axis.length();
  if (yn < 1e-9) {tf2::Quaternion q; q.setRPY(0, 0, yaw_world); return q;}
  y_axis /= yn;
  tf2::Matrix3x3 R(x_tan.x(), y_axis.x(), z_axis.x(),
    x_tan.y(), y_axis.y(), z_axis.y(),
    x_tan.z(), y_axis.z(), z_axis.z());
  tf2::Quaternion q; R.getRotation(q); return q;
}

static inline tf2::Vector3 to_tf(const Eigen::Vector3f & v)
{
  return {static_cast<double>(v.x()), static_cast<double>(v.y()), static_cast<double>(v.z())};
}

// ===================== probabilistic inflate (brushfire) =====================
using ProgressCallback = std::function<void (float)>;

/// Expect the fixed comma value returned by logods()
[[nodiscard]] static constexpr float prob(int32_t logods_fixed)
{
  float logods = static_cast<float>(logods_fixed) * 1e-6;
  return 1.0 - 1.0 / (1.0 + std::exp(logods));
}

std::shared_ptr<Bonxai::ProbabilisticMap>
inflate_map(
  const std::shared_ptr<Bonxai::ProbabilisticMap> & src,
  double sigma, double p_min, ProgressCallback progress = nullptr)
{
  using Bonxai::CoordT;
  using Bonxai::ProbabilisticMap;
  if (!src || sigma <= 0.0) {return nullptr;}

  const double res = src->grid().voxelSize();
  auto dst = std::make_shared<ProbabilisticMap>(res);
  dst->setOptions(src->options());

  std::vector<CoordT> seeds;
  src->getOccupiedVoxels(seeds);
  if (seeds.empty()) {return dst;}

  const int R = static_cast<int>(std::ceil(3.0 * sigma / res));
  if (R <= 0) {
    auto acc = dst->grid().createAccessor();
    for (const auto & c : seeds) {
      auto * cell = acc.value(c, true);
      cell->probability_log = dst->options().clamp_max_log;
      cell->update_id = 0;
    }
    return dst;
  }

  const double inv_2sig2 = 1.0 / (2.0 * sigma * sigma);
  std::vector<int32_t> lut_logod(R + 1);
  lut_logod[0] = dst->options().clamp_max_log;
  for (int d = 1; d <= R; ++d) {
    const double dist_m = d * res;
    const double p = std::exp(-(dist_m * dist_m) * inv_2sig2);
    lut_logod[d] = (p >= p_min) ? ProbabilisticMap::logods(static_cast<float>(p)) :
      std::numeric_limits<int32_t>::min();
  }

  std::vector<std::vector<CoordT>> buckets(R + 1);
  buckets[0] = seeds;

  struct KeyHash { size_t operator()(const CoordT & c) const noexcept
    {
      return static_cast<size_t>(c.x) * 73856093u ^ static_cast<size_t>(c.y) * 19349663u ^
             static_cast<size_t>(c.z) * 83492791u;
    }
  };
  struct KeyEq { bool operator()(const CoordT & a, const CoordT & b) const noexcept
    {
      return a.x == b.x && a.y == b.y && a.z == b.z;
    }
  };

  std::unordered_set<CoordT, KeyHash, KeyEq> vis; vis.reserve(seeds.size() * 4);
  for (const auto & c : seeds) {
    vis.insert(c);
  }

  auto acc = dst->grid().createAccessor();
  const auto clamp_min = dst->options().clamp_min_log;
  const auto clamp_max = dst->options().clamp_max_log;

  auto write_max = [&](const CoordT & c, int32_t v) {
      if (v == std::numeric_limits<int32_t>::min()) {return;}
      auto * cell = acc.value(c, true);
      int32_t prop = std::max(cell->probability_log, v);
      cell->probability_log = std::clamp(prop, clamp_min, clamp_max);
      cell->update_id = 0;
    };

  for (const auto & c : seeds) {
    write_max(c, lut_logod[0]);
  }

  static const CoordT N6[6] = {{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}};
  for (int d = 0; d < R; ++d) {
    if (progress) {progress(static_cast<float>(d) / static_cast<float>(R));}
    const int nd = d + 1;
    for (const CoordT & c0 : buckets[d]) {
      for (const CoordT & dn : N6) {
        CoordT c{c0.x + dn.x, c0.y + dn.y, c0.z + dn.z};
        if (vis.find(c) != vis.end()) {continue;}
        vis.insert(c);
        buckets[nd].push_back(c);
        write_max(c, lut_logod[nd]);
      }
    }
  }
  if (progress) {progress(1.0f);}
  return dst;
}

// ===================== ray cast (DDA, no-alloc) =====================
namespace
{

/// Velocity (frame of \p from) that moves \p from to \p to in \p dt seconds.
geometry_msgs::msg::Twist twist_between(
  const tf2::Transform & from, const tf2::Transform & to, double dt)
{
  const tf2::Transform delta = from.inverseTimes(to);
  geometry_msgs::msg::Twist twist;
  twist.linear.x = delta.getOrigin().x() / dt;
  twist.linear.y = delta.getOrigin().y() / dt;
  twist.angular.z = tf2::getYaw(delta.getRotation()) / dt;
  return twist;
}

inline bool ray_occluded_dda(
  const Bonxai::ProbabilisticMap & occ_map,
  const Bonxai::VoxelGrid<Bonxai::ProbabilisticMap::CellT>::ConstAccessor & acc,
  const Bonxai::CoordT & a, const Bonxai::CoordT & b,
  int tail_skip_voxels)
{
  using Bonxai::CoordT;
  using CellT = Bonxai::ProbabilisticMap::CellT;

  int x = a.x, y = a.y, z = a.z;
  const int xe = b.x, ye = b.y, ze = b.z;

  const int dx = std::abs(xe - x);
  const int dy = std::abs(ye - y);
  const int dz = std::abs(ze - z);

  const int sx = (xe >= x) ? 1 : -1;
  const int sy = (ye >= y) ? 1 : -1;
  const int sz = (ze >= z) ? 1 : -1;

  int nsteps = std::max({dx, dy, dz});
  if (nsteps <= 0) {return false;}

  int ex = (dx >= dy && dx >= dz) ? dx / 2 : (dy >= dz ? dy / 2 : dz / 2);
  int ey = ex, ez = ex;

  for (int step = 0; step < nsteps; ++step) {
    // Not the sensor's own voxel (a sensor is not inside an obstacle: a wall or slab within a
    // voxel of it would block every ray), nor the last ones (the endpoint's inflation)
    if (step > 0 && step < nsteps - std::max(0, tail_skip_voxels) - 1) {
      const CellT * cell = acc.value(CoordT{x, y, z});
      if (cell && cell->probability_log > occ_map.options().occupancy_threshold_log) {
        return true;
      }
    }
    if (dx >= dy && dx >= dz) {
      x += sx; ey += dy; ez += dz;
      if (ey >= dx) {y += sy; ey -= dx;}
      if (ez >= dx) {z += sz; ez -= dx;}
    } else if (dy >= dx && dy >= dz) {
      y += sy; ex += dx; ez += dz;
      if (ex >= dy) {x += sx; ex -= dy;}
      if (ez >= dy) {z += sz; ez -= dy;}
    } else {
      z += sz; ex += dx; ey += dy;
      if (ex >= dz) {x += sx; ex -= dz;}
      if (ey >= dz) {y += sy; ey -= dz;}
    }
  }
  return false;
}

inline int compute_tail_skip(const Bonxai::ProbabilisticMap & map, double sigma, double p_min)
{
  const double res = map.grid().voxelSize();
  p_min = std::clamp(p_min, 1e-6, 0.999999);
  const double r_allow = sigma * std::sqrt(-2.0 * std::log(p_min));
  return std::max(1, static_cast<int>(std::ceil(r_allow / res)));
}

struct CoordHash
{
  size_t operator()(const Bonxai::CoordT & c) const noexcept
  {
    return static_cast<size_t>(c.x) * 73856093u ^ static_cast<size_t>(c.y) * 19349663u ^
           static_cast<size_t>(c.z) * 83492791u;
  }
};
struct CoordEq
{
  bool operator()(const Bonxai::CoordT & a, const Bonxai::CoordT & b) const noexcept
  {
    return a.x == b.x && a.y == b.y && a.z == b.z;
  }
};

}  // namespace

// ---------- AMCLLocalizer ----------
AMCLLocalizer::AMCLLocalizer()
: rng_(std::random_device{}()), rng_rt_(std::random_device{}())
{
  NavState::register_printer<nav_msgs::msg::Odometry>(
    [](const nav_msgs::msg::Odometry & odom) {
      std::ostringstream ret;
      tf2::Quaternion q(
        odom.pose.pose.orientation.x, odom.pose.pose.orientation.y,
        odom.pose.pose.orientation.z, odom.pose.pose.orientation.w);
      double r, p, y; tf2::Matrix3x3(q).getRPY(r, p, y);
      ret << "{" << rclcpp::Time(odom.header.stamp).seconds() << "} Odometry with pose: (x: " <<
        odom.pose.pose.position.x
          << ", y: " << odom.pose.pose.position.y << ", yaw: " << y << ")";
      return ret.str();
    });
}

AMCLLocalizer::~AMCLLocalizer() = default;

void AMCLLocalizer::on_initialize()
{
  auto node = get_node();
  const auto & plugin_name = get_plugin_name();

  int num_particles = 100;
  double x_init = 0.0, y_init = 0.0, yaw_init = 0.0, std_dev_xy = 0.5, std_dev_yaw = 0.5;
  std::string perception_model;

  easynav::declare_parameter_if_absent<int>(*node, plugin_name + ".num_particles", 100);
  easynav::declare_parameter_if_absent<double>(*node, plugin_name + ".initial_pose.x", 0.0);
  easynav::declare_parameter_if_absent<double>(*node, plugin_name + ".initial_pose.y", 0.0);
  easynav::declare_parameter_if_absent<double>(*node, plugin_name + ".initial_pose.yaw", 0.0);
  easynav::declare_parameter_if_absent<double>(
    *node, plugin_name + ".initial_pose.std_dev_xy",
    0.5);
  easynav::declare_parameter_if_absent<double>(
    *node, plugin_name + ".initial_pose.std_dev_yaw",
    0.5);
  easynav::declare_parameter_if_absent<double>(*node, plugin_name + ".reseed_freq", 1.0);
  easynav::declare_parameter_if_absent<double>(*node, plugin_name + ".noise_translation", 0.01);
  easynav::declare_parameter_if_absent<double>(*node, plugin_name + ".noise_rotation", 0.01);
  easynav::declare_parameter_if_absent<double>(
    *node,
    plugin_name + ".noise_translation_to_rotation", 0.01);
  easynav::declare_parameter_if_absent<double>(*node, plugin_name + ".min_noise_xy", 0.05);
  easynav::declare_parameter_if_absent<double>(*node, plugin_name + ".min_noise_yaw", 0.05);
  easynav::declare_parameter_if_absent<bool>(*node, plugin_name + ".compute_odom_from_tf", false);
  easynav::declare_parameter_if_absent<double>(*node, plugin_name + ".inflation_stddev", 0.05);
  easynav::declare_parameter_if_absent<double>(*node, plugin_name + ".inflation_prob_min", 0.01);
  easynav::declare_parameter_if_absent<int>(*node, plugin_name + ".correct_max_points", 1500);
  easynav::declare_parameter_if_absent<double>(*node, plugin_name + ".weights_tau", 0.7);
  easynav::declare_parameter_if_absent<double>(*node, plugin_name + ".top_keep_fraction", 0.2);
  easynav::declare_parameter_if_absent<double>(
    *node, plugin_name + ".downsampled_cloud_size",
    0.05);
  easynav::declare_parameter_if_absent<double>(
    *node, plugin_name + ".recovery_alpha_slow", recovery_alpha_slow_);
  easynav::declare_parameter_if_absent<double>(
    *node, plugin_name + ".recovery_alpha_fast", recovery_alpha_fast_);
  easynav::declare_parameter_if_absent<double>(
    *node, plugin_name + ".recovery_spread_xy", recovery_spread_xy_);
  easynav::declare_parameter_if_absent<double>(
    *node, plugin_name + ".recovery_spread_yaw", recovery_spread_yaw_);

  node->get_parameter<int>(plugin_name + ".num_particles", num_particles);
  node->get_parameter<double>(plugin_name + ".initial_pose.x", x_init);
  node->get_parameter<double>(plugin_name + ".initial_pose.y", y_init);
  node->get_parameter<double>(plugin_name + ".initial_pose.yaw", yaw_init);
  node->get_parameter<double>(plugin_name + ".initial_pose.std_dev_xy", std_dev_xy);
  node->get_parameter<double>(plugin_name + ".initial_pose.std_dev_yaw", std_dev_yaw);
  easynav::declare_parameter_if_absent<bool>(
    *node, plugin_name + ".initial_pose.use_last_known",
    use_last_known_pose_);
  node->get_parameter(plugin_name + ".initial_pose.use_last_known", use_last_known_pose_);
  node->get_parameter<double>(plugin_name + ".noise_translation", noise_translation_);
  node->get_parameter<double>(plugin_name + ".noise_rotation", noise_rotation_);
  node->get_parameter<double>(
    plugin_name + ".noise_translation_to_rotation",
    noise_translation_to_rotation_);
  node->get_parameter<double>(plugin_name + ".min_noise_xy", min_noise_xy_);
  node->get_parameter<double>(plugin_name + ".min_noise_yaw", min_noise_yaw_);
  node->get_parameter<bool>(plugin_name + ".compute_odom_from_tf", compute_odom_from_tf_);
  node->get_parameter<std::string>(plugin_name + ".perception_model", perception_model);

  node->get_parameter<double>(plugin_name + ".inflation_stddev", inflation_stddev_);
  node->get_parameter<double>(plugin_name + ".inflation_prob_min", inflation_prob_min_);
  int tmp_max_pts = 0;
  node->get_parameter<int>(plugin_name + ".correct_max_points", tmp_max_pts);
  correct_max_points_ = tmp_max_pts > 0 ? static_cast<std::size_t>(tmp_max_pts) : std::size_t{1500};
  node->get_parameter<double>(plugin_name + ".weights_tau", weights_tau_);
  node->get_parameter<double>(plugin_name + ".top_keep_fraction", top_keep_fraction_);
  node->get_parameter<double>(plugin_name + ".downsampled_cloud_size", downsampled_cloud_size_);
  easynav::declare_parameter_if_absent<double>(
    *node, plugin_name + ".min_point_height", min_point_height_);
  node->get_parameter<double>(plugin_name + ".min_point_height", min_point_height_);
  easynav::declare_parameter_if_absent<double>(
    *node, plugin_name + ".max_point_height", max_point_height_);
  easynav::declare_parameter_if_absent<bool>(*node, plugin_name + ".ray_occlusion", ray_occlusion_);
  easynav::declare_parameter_if_absent<double>(*node, plugin_name + ".reseed_min_d", reseed_min_d_);
  easynav::declare_parameter_if_absent<double>(
    *node, plugin_name + ".odom_slip_fraction", odom_slip_fraction_);
  node->get_parameter<double>(plugin_name + ".odom_slip_fraction", odom_slip_fraction_);
  easynav::declare_parameter_if_absent<double>(
    *node, plugin_name + ".odom_scale_noise", odom_scale_noise_);
  node->get_parameter<double>(plugin_name + ".odom_scale_noise", odom_scale_noise_);
  if (!std::isfinite(odom_scale_noise_) || odom_scale_noise_ < 0.0) {odom_scale_noise_ = 0.0;}
  odom_slip_fraction_ = std::clamp(
    std::isfinite(odom_slip_fraction_) ? odom_slip_fraction_ : 0.0, 0.0, 1.0);
  easynav::declare_parameter_if_absent<double>(*node, plugin_name + ".reseed_min_a", reseed_min_a_);
  node->get_parameter<double>(plugin_name + ".reseed_min_d", reseed_min_d_);
  node->get_parameter<double>(plugin_name + ".reseed_min_a", reseed_min_a_);
  node->get_parameter<bool>(plugin_name + ".ray_occlusion", ray_occlusion_);
  node->get_parameter<double>(plugin_name + ".max_point_height", max_point_height_);
  node->get_parameter<double>(plugin_name + ".recovery_alpha_slow", recovery_alpha_slow_);
  node->get_parameter<double>(plugin_name + ".recovery_alpha_fast", recovery_alpha_fast_);
  node->get_parameter<double>(plugin_name + ".recovery_spread_xy", recovery_spread_xy_);
  node->get_parameter<double>(plugin_name + ".recovery_spread_yaw", recovery_spread_yaw_);


  // Check if any of the standard deviations are non-positive
  // This is undefined behavior in std::normal_distribution and may result in a runtime assertion
  if (
    std_dev_xy <= 0.0 ||
    std_dev_yaw <= 0.0 ||
    noise_translation_ <= 0.0 ||
    noise_rotation_ <= 0.0 ||
    noise_translation_to_rotation_ <= 0.0 ||
    min_noise_xy_ <= 0.0 ||
    min_noise_yaw_ <= 0.0)
  {
    throw std::runtime_error("AMCLLocalizer: standard deviations must be positive");
  }


  if (!std::isfinite(inflation_stddev_) || inflation_stddev_ <= 0.0) {inflation_stddev_ = 1.5;}
  if (!std::isfinite(inflation_prob_min_) || inflation_prob_min_ <= 0.0) {
    inflation_prob_min_ = 0.01;
  }
  if (!std::isfinite(weights_tau_) || weights_tau_ <= 0.0) {weights_tau_ = 0.7;}
  if (!std::isfinite(top_keep_fraction_) || top_keep_fraction_ <= 0.0) {top_keep_fraction_ = 0.2;}
  if (top_keep_fraction_ > 1.0) {top_keep_fraction_ = 1.0;}
  // Recovery off unless 0 <= slow < fast <= 1
  if (!(recovery_alpha_slow_ >= 0.0 && recovery_alpha_slow_ < recovery_alpha_fast_ &&
    recovery_alpha_fast_ <= 1.0))
  {
    if (recovery_alpha_slow_ != 0.0 || recovery_alpha_fast_ != 0.0) {
      RCLCPP_WARN(
        node->get_logger(), "recovery_alpha_slow (%.4f) must be below recovery_alpha_fast "
        "(%.4f), both in [0, 1]: recovery off", recovery_alpha_slow_, recovery_alpha_fast_);
    }
    recovery_alpha_slow_ = recovery_alpha_fast_ = 0.0;
  }
  if (!std::isfinite(recovery_spread_xy_) || recovery_spread_xy_ <= 0.0) {
    recovery_spread_xy_ = 1.0;
  }
  if (!std::isfinite(recovery_spread_yaw_) || recovery_spread_yaw_ <= 0.0) {
    recovery_spread_yaw_ = 0.5;
  }

  double reseed_freq;
  node->get_parameter<double>(plugin_name + ".reseed_freq", reseed_freq);
  reseed_time_ = 1.0 / reseed_freq;

  RCLCPP_INFO(node->get_logger(), "Initialized AMCL with %d particles", num_particles);
  RCLCPP_INFO(
    node->get_logger(), "init pose (%.3f, %.3f, %.3f) std_dev [%.3f, %.3f]",
    x_init, y_init, yaw_init, std_dev_xy, std_dev_yaw);
  RCLCPP_INFO(
    node->get_logger(), "inflation_stddev=%.3f, inflation_prob_min=%.3f, "
    "correct_max_points=%zu, weights_tau=%.3f, top_keep_fraction=%.3f",
    inflation_stddev_, inflation_prob_min_, correct_max_points_, weights_tau_, top_keep_fraction_);

  std::normal_distribution<double> noise_x(x_init, std_dev_xy);
  std::normal_distribution<double> noise_y(y_init, std_dev_xy);
  std::normal_distribution<double> noise_yaw(yaw_init, std_dev_yaw);

  particles_.resize(num_particles);
  pending_poses_.reserve(num_particles);
  pending_scales_.reserve(num_particles);
  for (auto & p : particles_) {
    tf2::Quaternion q; q.setRPY(0.0, 0.0, noise_yaw(rng_));
    p.pose.setRotation(q);
    p.pose.setOrigin(tf2::Vector3(noise_x(rng_), noise_y(rng_), 0.0));
    p.hits = 0; p.possible_hits = 0; p.weight = 1.0 / num_particles;
  }

  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*get_node());

  auto node_typed = std::dynamic_pointer_cast<LocalizerNode>(get_node());
  auto rt_cbg = node_typed ? node_typed->get_real_time_cbg() :
    get_node()->get_node_base_interface()->get_default_callback_group();
  rclcpp::SubscriptionOptions options; options.callback_group = rt_cbg;

  if (!compute_odom_from_tf_) {
    odom_sub_ = get_node()->create_subscription<nav_msgs::msg::Odometry>(
      "odom", rclcpp::SensorDataQoS().reliable(),
      std::bind(&AMCLLocalizer::odom_callback, this, std::placeholders::_1), options);
  }

  particles_pub_ = get_node()->create_publisher<geometry_msgs::msg::PoseArray>(
    node->get_node_base_interface()->get_fully_qualified_name() + std::string("/") + plugin_name +
    "/particles", 10);
  estimate_pub_ = get_node()->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
    node->get_node_base_interface()->get_fully_qualified_name() + std::string("/") + plugin_name +
    "/pose", 10);

  init_pose_sub_ = get_node()->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
    "initialpose", 10,
    std::bind(&AMCLLocalizer::init_pose_callback, this, std::placeholders::_1));

  last_reseed_ = get_node()->now();
}

void AMCLLocalizer::odom_callback(nav_msgs::msg::Odometry::UniquePtr msg)
{
  if (compute_odom_from_tf_) {return;}
  tf2::fromMsg(msg->pose.pose, odom_);
  odom_twist_ = msg->twist.twist;
  last_input_time_ = msg->header.stamp;
  if (!initialized_odom_) {last_odom_ = odom_; initialized_odom_ = true;}
}

void
AMCLLocalizer::on_last_known_pose(const geometry_msgs::msg::PoseWithCovarianceStamped & pose)
{
  if (!use_last_known_pose_) {
    return;
  }
  RCLCPP_INFO(
    get_node()->get_logger(), "AMCLLocalizer: starting from the last known pose (%.3f, %.3f)",
    pose.pose.pose.position.x, pose.pose.pose.position.y);
  // Called inside the base's call_once, which both threads go through before update() and
  // update_rt(): neither is touching the particles, so they are written right here
  reinitialize_(pose, false);
}

void
AMCLLocalizer::init_pose_callback(
  geometry_msgs::msg::PoseWithCovarianceStamped::UniquePtr msg)
{
  reinitialize_(*msg, true);
}

void
AMCLLocalizer::reinitialize_(
  const geometry_msgs::msg::PoseWithCovarianceStamped & in, bool handover)
{
  if (particles_.empty()) {
    return;
  }
  const auto * msg = &in;

  auto logger = get_node()->get_logger();
  const auto & tf_info = RTTFBuffer::getInstance()->get_tf_info();

  // Check expected frame (map)
  const std::string expected_frame = tf_info.map_frame;
  if (!msg->header.frame_id.empty() && msg->header.frame_id != expected_frame) {
    RCLCPP_WARN(
      logger,
      "AMCLLocalizer::init_pose_callback: received initial pose in frame '%s' but expected '%s'. "
      "Ignoring message.",
      msg->header.frame_id.c_str(), expected_frame.c_str());
    return;
  }

  last_input_time_ = msg->header.stamp;
  w_slow_ = w_fast_ = 0.0;  // a new belief: the likelihood averages start again

  // Extract pose mean (x, y, yaw) expressed in map frame
  const auto & pose = msg->pose.pose;
  const double mean_x = pose.position.x;
  const double mean_y = pose.position.y;

  tf2::Quaternion q(
    pose.orientation.x,
    pose.orientation.y,
    pose.orientation.z,
    pose.orientation.w);
  double roll, pitch, yaw;
  tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
  const double mean_yaw = yaw;

  // Extract 6x6 covariance (ROS order: x, y, z, roll, pitch, yaw)
  const auto & cov = msg->pose.covariance;

  // Positional covariance terms
  double var_x = cov[0];
  double cov_xy = cov[1];
  double var_y = cov[7];

  // Yaw variance
  double var_yaw = cov[35];

  // Ensure non-negative variances
  var_x = std::max(var_x, 0.0);
  var_y = std::max(var_y, 0.0);
  var_yaw = std::max(var_yaw, 0.0);

  // 2D Cholesky decomposition of covariance(x,y):
  // [ var_x   cov_xy ]
  // [ cov_xy  var_y  ]
  double l00 = std::sqrt(var_x);
  double l10 = 0.0;
  double l11 = 0.0;

  if (l00 > 0.0) {
    l10 = cov_xy / l00;
    double tmp = var_y - l10 * l10;
    if (tmp < 0.0) {
      tmp = 0.0;
    }
    l11 = std::sqrt(tmp);
  } else {
    // Degenerate case: fallback to diagonal stddevs
    l00 = std::sqrt(var_x);
    l10 = 0.0;
    l11 = std::sqrt(var_y);
  }

  // Enforce minimum translational noise if covariance is too small
  const double std_xy = std::sqrt(0.5 * std::max(0.0, var_x + var_y));
  if (std_xy < min_noise_xy_) {
    const double safe_std_xy = (std_xy > 1e-6) ? std_xy : 1.0;
    const double scale = min_noise_xy_ / safe_std_xy;
    l00 *= scale;
    l10 *= scale;
    l11 *= scale;
  }

  // Yaw noise with minimum enforced
  double yaw_stddev = std::sqrt(var_yaw);
  yaw_stddev = std::max(yaw_stddev, min_noise_yaw_);

  std::normal_distribution<double> standard_normal(0.0, 1.0);
  std::normal_distribution<double> yaw_noise(0.0, yaw_stddev);

  const std::size_t N = particles_.size();
  std::vector<std::pair<std::size_t, tf2::Transform>> poses;
  poses.reserve(N);
  for (std::size_t i = 0; i < N; ++i) {
    const double z0 = standard_normal(rng_);
    const double z1 = standard_normal(rng_);

    const double dx = l00 * z0;
    const double dy = l10 * z0 + l11 * z1;

    const double new_x = mean_x + dx;
    const double new_y = mean_y + dy;
    const double new_yaw = mean_yaw + yaw_noise(rng_);

    tf2::Quaternion q_particle;
    q_particle.setRPY(0.0, 0.0, new_yaw);

    poses.emplace_back(i, tf2::Transform(q_particle, tf2::Vector3(new_x, new_y, 0.0)));

    particles_[i].hits = 0;
    particles_[i].possible_hits = 0;
    particles_[i].weight = 1.0 / static_cast<double>(N);
  }

  // Normalize particle weights (safety)
  double total_weight = 0.0;
  for (const auto & p : particles_) {
    total_weight += p.weight;
  }
  if (total_weight > 0.0) {
    for (auto & p : particles_) {
      p.weight /= total_weight;
    }
  }

  if (handover) {
    // The RT thread applies the poses in its next cycle (it empties the slot within a cycle)
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    while (!post_poses_(poses) && std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  } else {
    for (const auto & [i, pose] : poses) {
      particles_[i].pose = pose;
      particles_[i].odom_scale = 1.0;
      particles_[i].last_cid = std::numeric_limits<uint32_t>::max();
    }
  }

  // Prevent immediate reseed after initialization
  last_reseed_ = get_node()->now();

  // map->basefootprint: the requested pose (the particles take it in the RT thread)
  tf2::Quaternion q_mean;
  q_mean.setRPY(0.0, 0.0, mean_yaw);
  tf2::Transform map2bf(q_mean, tf2::Vector3(mean_x, mean_y, 0.0));

  // Publish TF if odom transform is already known
  if (initialized_odom_) {
    tf2::Transform map2odom = map2bf * odom_.inverse();
    publishTF(map2odom);
  }

  publishEstimatedPose(map2bf);
  publishParticles();

  RCLCPP_INFO(
    logger,
    "AMCLLocalizer::init_pose_callback: reinitialized %zu particles around (%.3f, %.3f, %.3f)",
    N, mean_x, mean_y, mean_yaw);
}

void AMCLLocalizer::update_odom_from_tf()
{
  const auto & tf_info = RTTFBuffer::getInstance()->get_tf_info();

  geometry_msgs::msg::TransformStamped tf_msg;
  try {
    tf_msg = RTTFBuffer::getInstance()->lookupTransform(
      tf_info.odom_frame, tf_info.robot_footprint_frame, tf2::TimePointZero,
      tf2::durationFromSec(0.0));
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN(get_node()->get_logger(), "TF failed: %s", ex.what());
    return;
  }
  tf2::Transform tf_odom;
  tf2::fromMsg(tf_msg.transform, tf_odom);
  // TF has no velocity: from the motion since the previous sample (the same one: kept).
  const rclcpp::Time stamp(tf_msg.header.stamp, RCL_ROS_TIME);
  if (initialized_odom_ && stamp > odom_tf_stamp_) {
    odom_twist_ = twist_between(odom_, tf_odom, (stamp - odom_tf_stamp_).seconds());
  }
  odom_tf_stamp_ = stamp;
  odom_ = tf_odom;
  last_input_time_ = tf_msg.header.stamp;
  // As in odom_callback(): the first sample is the reference, or the first prediction would apply
  // all the odometry since the robot started (a switch to this localizer mid-mission)
  if (!initialized_odom_) {last_odom_ = odom_;}
  initialized_odom_ = true;
}

std::optional<tf2::Quaternion> get_latest_imu_quat(const NavState & nav_state)
{
  if (!nav_state.has("imu")) {return std::nullopt;}
  const auto & imu = nav_state.get<IMUPerception>("imu");
  const auto & imu_msg = imu.data;
  tf2::Quaternion q(imu_msg.orientation.x, imu_msg.orientation.y,
    imu_msg.orientation.z, imu_msg.orientation.w);
  if (q.length2() < 1e-12) {return std::nullopt;}
  q.normalize();
  return q;
}

void AMCLLocalizer::update_rt(NavState & nav_state)
{
  predict(nav_state);
  nav_state.set("robot_pose", get_pose());
}

void AMCLLocalizer::update(NavState & nav_state)
{
  correct(nav_state);
  if ((get_node()->now() - last_reseed_).seconds() > reseed_time_) {
    reseed(); last_reseed_ = get_node()->now();
  }
  nav_state.set("robot_pose", get_pose());
  publishParticles();
}

void AMCLLocalizer::predict(NavState & nav_state)
{
  apply_pending_poses_();
  if (!initialized_odom_) {if (compute_odom_from_tf_) {update_odom_from_tf();} return;}
  if (compute_odom_from_tf_) {update_odom_from_tf();}

  tf2::Transform delta = last_odom_.inverseTimes(odom_);
  const bool have_navmap = nav_state.has("map.navmap");

  if (!have_navmap) {return;}
  const auto & navmap = nav_state.get<::navmap::NavMap>("map.navmap");

  const auto imu_q_opt = get_latest_imu_quat(nav_state);

  tf2::Vector3 t = delta.getOrigin();
  double dx = t.x(), dy = t.y(), dz = t.z();
  double trans_len = std::sqrt(dx * dx + dy * dy + dz * dz);

  double r, p, yaw; tf2::Matrix3x3(delta.getRotation()).getRPY(r, p, yaw);
  // The IMU: roll and pitch (gravity) are absolute; of its yaw only the change is used (a gyro
  // turns far better than skid-steer odometry, and without a magnetometer its absolute yaw is
  // arbitrary and drifts)
  double imu_roll = 0.0, imu_pitch = 0.0;
  if (imu_q_opt.has_value()) {
    double imu_yaw;
    tf2::Matrix3x3(*imu_q_opt).getRPY(imu_roll, imu_pitch, imu_yaw);
    if (last_imu_yaw_.has_value()) {
      yaw = std::remainder(imu_yaw - *last_imu_yaw_, 2.0 * M_PI);
    }
    last_imu_yaw_ = imu_yaw;
  }
  double rot_len = std::abs(yaw);
  // How far the robot has gone, for reseed() (single writer: this thread)
  travelled_.store(
    travelled_.load(std::memory_order_relaxed) + trans_len,
    std::memory_order_relaxed);
  turned_.store(turned_.load(std::memory_order_relaxed) + rot_len, std::memory_order_relaxed);

  // Zero-mean noise; a zero deviation (e.g. the robot still) is no noise: std::normal_distribution
  // is undefined for it.
  auto noise = [this](double stddev) {
      return stddev > 0.0 ? std::normal_distribution<double>(0.0, stddev)(rng_rt_) : 0.0;
    };
  const double sd_dx = std::abs(dx) * noise_translation_;
  const double sd_dy = std::abs(dy) * noise_translation_;
  const double sd_dz = std::abs(dz) * noise_translation_;
  const double sd_yaw = rot_len * noise_rotation_ + trans_len * noise_translation_to_rotation_;

  for (auto & p : particles_) {
    // Each particle its own noise: they must spread in heading too for the correction to fix it
    double pr, pp, py; tf2::Matrix3x3(p.pose.getRotation()).getRPY(pr, pp, py);
    // Its own odometry scale: on a slipping robot the particles that hardly move survive
    const double k = p.odom_scale;
    const tf2::Vector3 noisy_t(
      k * dx + noise(sd_dx), k * dy + noise(sd_dy), k * dz + noise(sd_dz));
    tf2::Vector3 Pw = p.pose * noisy_t;  // along the robot's current (tilted) heading
    const double new_yaw = py + yaw + noise(sd_yaw);
    tf2::Quaternion flat_q; flat_q.setRPY(0.0, 0.0, new_yaw);
    p.pose.setOrigin(Pw);
    p.pose.setRotation(flat_q);

    if (have_navmap) {
      ::navmap::NavMap::LocateOpts opts;
      if (p.last_cid != std::numeric_limits<uint32_t>::max()) {
        opts.hint_cid = p.last_cid; opts.hint_surface = p.last_surface;
      }
      opts.planar_eps = 1e-4f; opts.height_eps = 0.50f; opts.use_downward_ray = true;

      std::size_t sidx = 0; ::navmap::NavCelId cid = std::numeric_limits<uint32_t>::max();
      Eigen::Vector3f bary, hit_eig;

      const bool ok = navmap.locate_navcel(
        Eigen::Vector3f(
          static_cast<float>(Pw.x()), static_cast<float>(Pw.y()),
          static_cast<float>(Pw.z())),
        sidx, cid, bary, &hit_eig, opts);

      if (ok) {
        tf2::Vector3 hit = to_tf(hit_eig);
        p.pose.setOrigin(tf2::Vector3(Pw.x(), Pw.y(), hit.z()));
        if (imu_q_opt.has_value()) {
          tf2::Quaternion q; q.setRPY(imu_roll, imu_pitch, new_yaw);
          p.pose.setRotation(q);
        } else {
          const auto & cel = navmap.navcels[cid];
          tf2::Vector3 n_world = to_tf(cel.normal);
          double nlen = n_world.length();
          if (nlen > 1e-9) {
            n_world /= nlen;
            if (n_world.z() < 0.0) {n_world = -n_world;}
            p.pose.setRotation(frame_from_normal_and_yaw(n_world, new_yaw));
          }
        }
        p.last_cid = cid; p.last_surface = sidx;
      } else if (imu_q_opt.has_value()) {
        tf2::Quaternion q; q.setRPY(imu_roll, imu_pitch, new_yaw);
        p.pose.setRotation(q);
      }
    }
  }

  last_odom_ = odom_;
  pose_ = getEstimatedPose();
  tf2::Transform map2bf = pose_;
  tf2::Transform map2odom = map2bf * odom_.inverse();
  publishTF(map2odom);
  publishEstimatedPose(map2bf);
}

// ---------- perception scoring helpers ----------
struct SensorBundle
{
  std::string frame_id;
  rclcpp::Time stamp;
  tf2::Transform T_bf_sensor;            // the sensor when it saw the cloud, in today's footprint
  pcl::PointCloud<pcl::PointXYZ> cloud;  // in sensor frame
};

static inline std::string get_frame_id_from(const PointPerception & pp)
{
  // Prefer pcl header frame_id; fallback to pp.frame_id if available
  if (!pp.data.header.frame_id.empty()) {return pp.data.header.frame_id;}
  // If your PointPerception has a member 'frame_id', use it (else this stays empty)
  return std::string();
}


struct ScoreAgg { float hits = 0.0f; float possible = 0.0f; };

static ScoreAgg score_particle_sensor_cloud(
  const tf2::Transform & particle_pose,
  const pcl::PointCloud<pcl::PointXYZ> & cloud_sensor,
  const tf2::Transform & T_bf_sensor,
  const Bonxai::ProbabilisticMap & occ_map,
  const Bonxai::ProbabilisticMap & inf_map,
  int tail_skip,
  [[maybe_unused]] bool debug = false)
{
  using Bonxai::CoordT;
  ScoreAgg s;
  const auto n = cloud_sensor.points.size();
  if (n == 0) {return s;}

  s.possible = static_cast<float>(n);

  // World transform once
  tf2::Transform world_T_sensor = particle_pose * T_bf_sensor;
  const tf2::Vector3 O = world_T_sensor.getOrigin();
  const tf2::Matrix3x3 R = world_T_sensor.getBasis();

  // Precompute origin voxel & accessors once
  const auto key_origin = occ_map.grid().posToCoord({O.x(), O.y(), O.z()});
  auto acc_occ = occ_map.grid().createConstAccessor();
  auto acc_inf = inf_map.grid().createConstAccessor();   // directo, evita queryProbability()

  for (const auto & pt : cloud_sensor.points) {
    // pw = R * pt + O  (sin tf2::Vector3 temporales)
    const double xw = R[0].x() * pt.x + R[0].y() * pt.y + R[0].z() * pt.z + O.x();
    const double yw = R[1].x() * pt.x + R[1].y() * pt.y + R[1].z() * pt.z + O.y();
    const double zw = R[2].x() * pt.x + R[2].y() * pt.y + R[2].z() * pt.z + O.z();

    if (!std::isfinite(xw)) {continue;}

    // Una sola conversión a voxel, y réusala para ambos mapas (misma rejilla)
    const CoordT key_end = inf_map.grid().posToCoord({xw, yw, zw});

    // p_end: evita queryProbability; lee probability_log y conviértelo
    float p_end = 0.0f;
    if (const auto * cell_end = acc_inf.value(key_end)) {
      // ProbabilisticMap::prob(int32) ya lo tienes; si no, usa tu helper 'prob()'
      p_end = Bonxai::ProbabilisticMap::prob(cell_end->probability_log);
    }

    const float p_ray_min = 0.4f;
    if (p_end < p_ray_min) {s.hits += p_end; continue;}

    if (tail_skip < 0) {s.hits += p_end; continue;}  // no occlusion check
    const bool blocked = ray_occluded_dda(occ_map, acc_occ, key_origin, key_end, tail_skip);
    s.hits += blocked ? 0.0f : p_end;
  }

  return s;
}

// ---------- correct() ----------
void AMCLLocalizer::correct(NavState & nav_state)
{
  const auto & perceptions = nav_state.get_no_group<PointPerception>();
  if (perceptions.empty()) {
    RCLCPP_WARN(get_node()->get_logger(), "There are no points perceptions");
    return;
  }

  if (!nav_state.has("map.bonxai")) {
    RCLCPP_WARN(get_node()->get_logger(), "No Bonxai map yet");
    return;
  }

  // Build inflated map once and cache in NavState
  if (!nav_state.has("map.bonxai.inflated")) {
    const auto & original_map = nav_state.get_ptr<Bonxai::ProbabilisticMap>("map.bonxai");
    auto logger = get_node()->get_logger();
    auto clock = get_node()->get_clock();
    auto progress_cb = [logger, clock](float f) {
        RCLCPP_INFO_THROTTLE(
          logger, *clock, 2000, "Inflating... %.1f%%",
          static_cast<double>(f) * 100.0);
      };
    std::shared_ptr<Bonxai::ProbabilisticMap> inflated_map =
      inflate_map(original_map, inflation_stddev_, inflation_prob_min_, progress_cb);
    if (!inflated_map) {
      RCLCPP_ERROR(get_node()->get_logger(), "Inflated map creation failed");
      return;
    }
    nav_state.set("map.bonxai.inflated", inflated_map);
  }

  const auto & original_map = nav_state.get_ptr<Bonxai::ProbabilisticMap>("map.bonxai");
  const auto & inflated_map = nav_state.get_ptr<Bonxai::ProbabilisticMap>("map.bonxai.inflated");

  // Compute tail-skip coherent with inflation kernel
  const int TAIL_SKIP = ray_occlusion_ ?
    compute_tail_skip(*original_map, inflation_stddev_, inflation_prob_min_) : -1;

  // Prepare per-sensor bundles (downsample/cap per sensor)
  std::vector<SensorBundle> bundles; bundles.reserve(perceptions.size());
  for (const auto & h : perceptions) {
    if (!h || !h->valid) {continue;}  // an old cloud (forget_time) is not scored
    SensorBundle sb;
    sb.frame_id = h->frame_id;
    sb.stamp = h->stamp;
    sb.cloud = PointPerceptionsOpsView(*h)
      .downsample(downsampled_cloud_size_)
      .as_points();

    bundles.emplace_back(sb);
  }

  // Each cloud where the sensor was when it took it, in the footprint the particles have now
  // (the odometry in between): a cloud a few hundred ms old, with the robot turning, would
  // otherwise be scored rotated
  // (RTTFBuffer extrapolates a cloud slightly newer than the odometry). Without that TF the
  // cloud is not scored: a wrong sensor pose would score the particles wrongly.
  const auto tf_info = RTTFBuffer::getInstance()->get_tf_info();
  bundles.erase(
    std::remove_if(
      bundles.begin(), bundles.end(), [&](SensorBundle & b) {
        try {
          const auto msg = RTTFBuffer::getInstance()->lookupTransform(
            tf_info.robot_footprint_frame, tf2::TimePointZero, b.frame_id,
            tf2_ros::fromRclcpp(b.stamp), tf_info.odom_frame);
          tf2::fromMsg(msg.transform, b.T_bf_sensor);
          return false;
        } catch (const tf2::TransformException & ex) {
          RCLCPP_WARN_THROTTLE(
            get_node()->get_logger(), *get_node()->get_clock(), 2000,
            "TF bf->%s failed, cloud not scored: %s", b.frame_id.c_str(), ex.what());
          return true;
        }
      }), bundles.end());
  if (bundles.empty()) {
    return;
  }

  // Only points between min_point_height and max_point_height over the robot's footprint: the
  // floor and the ceiling a 3D sensor sees fit any particle under them (and their grazing rays
  // look occluded), they only dilute the walls. Then at most correct_max_points per sensor,
  // evenly spread. The points stay in the sensor frame: the rays start there.
  for (auto & b : bundles) {
    const tf2::Transform & T = b.T_bf_sensor;
    const tf2::Matrix3x3 R = T.getBasis();
    const tf2::Vector3 O = T.getOrigin();
    {
      auto & pts = b.cloud.points;
      pts.erase(
        std::remove_if(
          pts.begin(), pts.end(), [&](const pcl::PointXYZ & p) {
            if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {return true;}
            const double z = R[2].x() * p.x + R[2].y() * p.y + R[2].z() * p.z + O.z();
            return !(z >= min_point_height_ && z <= max_point_height_);
          }), pts.end());
    }
    if (b.cloud.points.size() > correct_max_points_) {
      const double step = static_cast<double>(b.cloud.points.size()) /
        static_cast<double>(correct_max_points_);
      pcl::PointCloud<pcl::PointXYZ> kept;
      kept.points.reserve(correct_max_points_);
      for (std::size_t k = 0; k < correct_max_points_; ++k) {
        kept.points.push_back(b.cloud.points[static_cast<std::size_t>(k * step)]);
      }
      b.cloud.points.swap(kept.points);
    }
    b.cloud.width = static_cast<uint32_t>(b.cloud.points.size());
    b.cloud.height = 1;
  }

  // Score all particles against all sensors
  bool debug = false;
  std::vector<double> likelihood;
  likelihood.reserve(particles_.size());
  for (auto & particle : particles_) {
    float hits = 0.0f, possible = 0.0f;
    for (const auto & b : bundles) {
      if (b.cloud.empty()) {continue;}
      const tf2::Transform & T_bf_sensor = b.T_bf_sensor;
      ScoreAgg s = score_particle_sensor_cloud(
        particle.pose, b.cloud, T_bf_sensor,
        *original_map, *inflated_map, TAIL_SKIP, debug);
      debug = false;
      hits += s.hits; possible += s.possible;
    }

    particle.hits += hits;
    particle.possible_hits += possible;
    if (possible > 0.0f) {likelihood.push_back(hits / possible);}
  }
  if (!likelihood.empty()) {update_recovery_(best_mean_(likelihood));}

  // Weights update with power tau
  for (auto & particle : particles_) {
    if (particle.possible_hits > 0) {
      double mean_p = static_cast<double>(particle.hits) /
        static_cast<double>(particle.possible_hits);
      mean_p = std::clamp(mean_p, 1e-6, 1.0);
      particle.weight = std::pow(mean_p, weights_tau_);
    } else {
      particle.weight = 1e-6;
    }
  }
  double total_w = 0.0;
  for (const auto & p : particles_) {
    total_w += p.weight;
  }
  if (total_w > 0.0) {
    for (auto & p : particles_) {
      p.weight /= total_w;
    }
  }
}

// ------------------- reseed -------------------
void
AMCLLocalizer::reseed()
{
  if (particles_.empty()) {return;}
  if (particles_[0].possible_hits == 0) {return;}
  // The RT thread has not taken the last ones yet: next time
  if (pending_.load(std::memory_order_acquire)) {return;}
  // Only after the robot has moved: standing still, each reseed would move the particles at
  // random around the best ones, and over time they would wander off
  const double travelled = travelled_.load(std::memory_order_relaxed);
  const double turned = turned_.load(std::memory_order_relaxed);
  if (travelled - travelled_at_reseed_ < reseed_min_d_ &&
    turned - turned_at_reseed_ < reseed_min_a_)
  {
    return;
  }
  travelled_at_reseed_ = travelled;
  turned_at_reseed_ = turned;

  const std::size_t N = particles_.size();
  auto top_count = [&](std::size_t n) -> std::size_t {
      const double f = std::clamp(top_keep_fraction_, 0.0, 1.0);
      std::size_t k = static_cast<std::size_t>(std::floor(static_cast<double>(n) * f));
      return std::max<std::size_t>(1, std::min<std::size_t>(k, n));
    };
  const std::size_t N_top = top_count(N);

  // By weight on indices, not by moving the particles: the RT thread is moving their poses
  const auto order = by_weight_(N, true);
  std::vector<Particle> top(N_top);
  for (std::size_t k = 0; k < N_top; ++k) {
    top[k] = particles_[order[k]];
  }

  tf2::Vector3 mean = computeMean(top, 0, N_top);
  tf2::Matrix3x3 cov = computeCovariance(top, 0, N_top, mean);

  double a = cov[0][0], b = cov[0][1], c = cov[1][1];

  auto safe_cov_2x2 = [](double a_in, double b_in, double c_in) {
      const double eps = 1e-9;
      double a2 = std::isfinite(a_in) ? a_in : 0.0;
      double b2 = std::isfinite(b_in) ? b_in : 0.0;
      double c2 = std::isfinite(c_in) ? c_in : 0.0;
      if (a2 < eps) {a2 = eps;}
      if (c2 < eps) {c2 = eps;}
      double det = a2 * c2 - b2 * b2;
      if (det < 0.0) {
        double max_b = std::sqrt(a2 * c2) - eps;
        max_b = std::max(0.0, max_b);
        if (b2 > max_b) {b2 = max_b;}
        if (b2 < -max_b) {b2 = -max_b;}
      }
      return std::tuple<double, double, double>(a2, b2, c2);
    };

  auto [a2, b2, c2] = safe_cov_2x2(a, b, c);
  double l00 = std::sqrt(std::max(a2, 0.0));
  double l10 = (l00 > 0.0) ? (b2 / l00) : 0.0;
  double t = c2 - l10 * l10; if (t < 0.0) {t = 0.0;}
  double l11 = std::sqrt(t);

  double yaw_variance = computeYawVariance(top, 0, N_top);
  if (!std::isfinite(yaw_variance) || yaw_variance < 0.0) {yaw_variance = 0.0;}
  double yaw_stddev = std::sqrt(yaw_variance);
  if (!std::isfinite(yaw_stddev) || yaw_stddev < min_noise_yaw_) {yaw_stddev = min_noise_yaw_;}
  std::normal_distribution<double> yaw_noise(0.0, yaw_stddev);

  std::normal_distribution<double> n01(0.0, 1.0);
  std::normal_distribution<double> index_dist(0.0, std::max(1.0, 0.05 * static_cast<double>(N)));

  auto sample_xy_offset = [&]() -> std::pair<double, double> {
      double z0 = n01(rng_), z1 = n01(rng_);
      double dx = l00 * z0;
      double dy = l10 * z0 + l11 * z1;

      if (!std::isfinite(dx) || !std::isfinite(dy)) {
        std::normal_distribution<double> nIso(0.0, min_noise_xy_);
        return {nIso(rng_), nIso(rng_)};
      }

      double r = std::hypot(dx, dy);
      if (!(r >= min_noise_xy_)) {
        if (r < 1e-12) {
          std::normal_distribution<double> nIso(0.0, min_noise_xy_);
          dx = nIso(rng_); dy = nIso(rng_);
        } else {
          double s = (min_noise_xy_ / r);
          dx *= s; dy *= s;
        }
      }
      return {dx, dy};
    };

  // Likelihood dropping: the worst ones spread widely around the estimate
  const std::size_t n_spread = static_cast<std::size_t>(
    std::round(recovery_probability_() * static_cast<double>(N - N_top)));
  std::normal_distribution<double> wide_xy(0.0, recovery_spread_xy_);
  std::normal_distribution<double> wide_yaw(0.0, recovery_spread_yaw_);
  double best_r, best_p, best_yaw;
  tf2::Matrix3x3(top[0].pose.getRotation()).getRPY(best_r, best_p, best_yaw);

  std::vector<std::pair<std::size_t, tf2::Transform>> poses;
  std::vector<double> scales;
  poses.reserve(N - N_top);
  scales.reserve(N - N_top);
  // The odometry scale: the reference's, a little noisy (odom_scale_noise: the population learns
  // the odometry's scale), or (odom_slip_fraction of them) any between 0 and 1, a sudden slip
  std::uniform_real_distribution<double> u01(0.0, 1.0);
  std::normal_distribution<double> scale_noise(0.0, std::max(odom_scale_noise_, 1e-12));
  auto scale_from = [&](double ref) {
      if (u01(rng_) < odom_slip_fraction_) {return u01(rng_);}
      return odom_scale_noise_ > 0.0 ? std::clamp(ref + scale_noise(rng_), 0.0, 1.2) : ref;
    };
  for (std::size_t i = N_top; i < N; ++i) {
    if (i >= N - n_spread) {
      tf2::Quaternion q; q.setRPY(0.0, 0.0, best_yaw + wide_yaw(rng_));
      const tf2::Vector3 o(mean.x() + wide_xy(rng_), mean.y() + wide_xy(rng_),
        top[0].pose.getOrigin().z());
      poses.emplace_back(order[i], tf2::Transform(q, o));
      scales.push_back(scale_from(top[0].odom_scale));
      particles_[order[i]].weight = top[N_top - 1].weight;
      continue;
    }

    int selected_idx;
    int guard = 0;
    do {
      double idx_sample = std::round(index_dist(rng_));
      selected_idx = static_cast<int>(idx_sample);
      if (selected_idx < 0) {selected_idx = -selected_idx;}
      if (selected_idx >= static_cast<int>(N_top)) {selected_idx = static_cast<int>(N_top) - 1;}
      if (selected_idx < 0) {selected_idx = 0;}
      if (++guard > 16) {selected_idx = 0; break;}
    } while (selected_idx < 0 || static_cast<std::size_t>(selected_idx) >= N_top);

    const auto & ref = top[static_cast<std::size_t>(selected_idx)];
    tf2::Vector3 origin = ref.pose.getOrigin();
    auto [dx_off, dy_off] = sample_xy_offset();

    double rr, pp, yy;
    tf2::Matrix3x3(ref.pose.getRotation()).getRPY(rr, pp, yy);
    double noisy_yaw = yy + yaw_noise(rng_);
    if (!std::isfinite(noisy_yaw)) {noisy_yaw = yy;}

    tf2::Quaternion q; q.setRPY(0.0, 0.0, noisy_yaw);
    if (q.length2() < 1e-20 || !std::isfinite(q.x()) || !std::isfinite(q.y()) ||
      !std::isfinite(q.z()) || !std::isfinite(q.w()))
    {
      q.setRPY(0.0, 0.0, yy);
    }

    tf2::Vector3 new_origin(origin.x() + dx_off, origin.y() + dy_off, origin.z());
    if (!std::isfinite(new_origin.x()) || !std::isfinite(new_origin.y()) ||
      !std::isfinite(new_origin.z()))
    {
      new_origin = tf2::Vector3(origin.x(), origin.y(), origin.z());
    }

    poses.emplace_back(order[i], tf2::Transform(q, new_origin));
    scales.push_back(scale_from(ref.odom_scale));
    particles_[order[i]].weight = ref.weight;
  }
  post_poses_(poses, scales);
  if (n_spread > 0) {
    RCLCPP_DEBUG(
      get_node()->get_logger(), "Recovery: %zu particles spread (likelihood %.3f, trend %.3f)",
      n_spread, w_fast_, w_slow_);
  }

  for (auto & p : particles_) {
    p.hits = 0; p.possible_hits = 0;
  }

  double total_weight = 0.0;
  for (const auto & p : particles_) {
    if (std::isfinite(p.weight)) {
      total_weight += p.weight;
    }
  }

  if (total_weight > 0.0 && std::isfinite(total_weight)) {
    for (auto & p : particles_) {
      p.weight /= total_weight;
      if (!std::isfinite(p.weight) || p.weight < 0.0) {p.weight = 0.0;}
    }
  } else {
    double w = 1.0 / static_cast<double>(particles_.size());
    for (auto & p : particles_) {
      p.weight = w;
    }
  }
}

void
AMCLLocalizer::update_recovery_(double mean_likelihood)
{
  if (recovery_alpha_fast_ <= 0.0 || !std::isfinite(mean_likelihood)) {return;}
  w_slow_ = w_slow_ == 0.0 ? mean_likelihood :
    w_slow_ + recovery_alpha_slow_ * (mean_likelihood - w_slow_);
  w_fast_ = w_fast_ == 0.0 ? mean_likelihood :
    w_fast_ + recovery_alpha_fast_ * (mean_likelihood - w_fast_);
}

double
AMCLLocalizer::best_mean_(std::vector<double> & likelihood) const
{
  if (likelihood.empty()) {return 0.0;}
  const auto k = std::clamp<std::size_t>(
    static_cast<std::size_t>(top_keep_fraction_ * static_cast<double>(likelihood.size())),
    1, likelihood.size());
  std::nth_element(
    likelihood.begin(), likelihood.begin() + (k - 1), likelihood.end(), std::greater<>());
  double sum = 0.0;
  for (std::size_t i = 0; i < k; ++i) {
    sum += likelihood[i];
  }
  return sum / static_cast<double>(k);
}

double
AMCLLocalizer::recovery_probability_() const
{
  if (recovery_alpha_fast_ <= 0.0 || w_slow_ <= 0.0) {return 0.0;}
  return std::clamp(1.0 - w_fast_ / w_slow_, 0.0, 1.0);
}

bool
AMCLLocalizer::post_poses_(
  const std::vector<std::pair<std::size_t, tf2::Transform>> & poses,
  const std::vector<double> & scales)
{
  if (pending_.load(std::memory_order_acquire)) {return false;}
  pending_poses_.assign(poses.begin(), poses.end());  // capacity reserved: no allocation
  pending_scales_.assign(scales.begin(), scales.end());
  pending_.store(true, std::memory_order_release);
  return true;
}

void
AMCLLocalizer::apply_pending_poses_()
{
  if (!pending_.load(std::memory_order_acquire)) {return;}
  for (std::size_t k = 0; k < pending_poses_.size(); ++k) {
    const auto & [i, pose] = pending_poses_[k];
    if (i >= particles_.size()) {continue;}
    particles_[i].pose = pose;
    particles_[i].odom_scale = k < pending_scales_.size() ? pending_scales_[k] : 1.0;
    // It jumped: its NavCel hint no longer applies
    particles_[i].last_cid = std::numeric_limits<uint32_t>::max();
  }
  pending_.store(false, std::memory_order_release);
}

std::vector<std::size_t>
AMCLLocalizer::by_weight_(std::size_t n_first, bool sorted) const
{
  // Per thread, reused: no allocation once warm
  thread_local std::vector<double> w;
  thread_local std::vector<std::size_t> idx;
  const std::size_t N = particles_.size();
  w.resize(N);
  idx.resize(N);
  for (std::size_t i = 0; i < N; ++i) {
    w[i] = particles_[i].weight;
    idx[i] = i;
  }
  n_first = std::min(n_first, N);
  auto heavier = [](std::size_t a, std::size_t b) {return w[a] > w[b] || (w[a] == w[b] && a < b);};
  if (sorted) {
    std::sort(idx.begin(), idx.end(), heavier);
  } else if (n_first < N) {
    std::nth_element(idx.begin(), idx.begin() + n_first, idx.end(), heavier);
  }
  return std::vector<std::size_t>(idx.begin(), idx.begin() + (sorted ? N : n_first));
}

static inline bool is_finite_tf(const tf2::Transform & T)
{
  const auto & o = T.getOrigin(); const auto & q = T.getRotation();
  return std::isfinite(o.x()) && std::isfinite(o.y()) && std::isfinite(o.z()) &&
         std::isfinite(q.x()) && std::isfinite(q.y()) && std::isfinite(q.z()) &&
         std::isfinite(q.w());
}

void AMCLLocalizer::publishTF(const tf2::Transform & map2bf)
{
  if (!is_finite_tf(map2bf)) {
    RCLCPP_ERROR(get_node()->get_logger(), "publishTF: invalid transform");
    return;
  }
  geometry_msgs::msg::TransformStamped tf_msg;
  tf_msg.header.stamp = last_input_time_;
  const auto & tf_info = RTTFBuffer::getInstance()->get_tf_info();
  tf_msg.header.frame_id = tf_info.map_frame;
  tf_msg.child_frame_id = tf_info.odom_frame;
  tf_msg.transform = tf2::toMsg(map2bf);
  RTTFBuffer::getInstance()->setTransform(tf_msg, "easynav", false);
  tf_broadcaster_->sendTransform(tf_msg);
}

void AMCLLocalizer::publishParticles()
{
  const auto & tf_info = RTTFBuffer::getInstance()->get_tf_info();

  geometry_msgs::msg::PoseArray array_msg;
  array_msg.header.stamp = last_input_time_;
  array_msg.header.frame_id = tf_info.map_frame;
  array_msg.poses.reserve(particles_.size());
  for (const auto & p : particles_) {
    geometry_msgs::msg::Pose pose_msg;
    pose_msg.position.x = p.pose.getOrigin().x();
    pose_msg.position.y = p.pose.getOrigin().y();
    pose_msg.position.z = p.pose.getOrigin().z();
    pose_msg.orientation = tf2::toMsg(p.pose.getRotation());
    array_msg.poses.push_back(pose_msg);
  }
  particles_pub_->publish(array_msg);
}

tf2::Transform
AMCLLocalizer::getEstimatedPose() const
{
  if (particles_.empty()) {return tf2::Transform::getIdentity();}

  const std::size_t N = particles_.size();
  std::size_t N_top = N / 2;
  if (N_top == 0) {
    N_top = 1;
  }

  const auto idx = by_weight_(N_top, false);

  std::vector<Particle> top_particles;
  top_particles.reserve(N_top);
  for (std::size_t k = 0; k < N_top; ++k) {
    top_particles.push_back(particles_[idx[k]]);
  }

  tf2::Vector3 mean = computeMean(top_particles, 0, top_particles.size());
  if (!std::isfinite(mean.x()) || !std::isfinite(mean.y()) || !std::isfinite(mean.z())) {
    mean = tf2::Vector3(0, 0, 0);
  }

  // The best particle's attitude, roll and pitch included (the IMU's, or the surface's): with a
  // flat estimate, a robot tilted on a ramp places the points it sees off the map
  tf2::Quaternion q = top_particles[0].pose.getRotation();
  if (!std::isfinite(q.length2()) || q.length2() < 1e-12) {
    q = tf2::Quaternion::getIdentity();
  }
  q.normalize();

  tf2::Transform est;
  est.setOrigin(mean);
  est.setRotation(q);
  return est;
}


void
AMCLLocalizer::publishEstimatedPose(const tf2::Transform & est_pose)
{
  if (particles_.empty()) {return;}

  const std::size_t N = particles_.size();
  std::size_t N_top = N / 2;
  if (N_top == 0) {
    N_top = 1;
  }

  const auto idx = by_weight_(N_top, false);

  std::vector<Particle> top_particles;
  top_particles.reserve(N_top);
  for (std::size_t k = 0; k < N_top; ++k) {
    top_particles.push_back(particles_[idx[k]]);
  }

  tf2::Vector3 mean = est_pose.getOrigin();

  tf2::Matrix3x3 cov = computeCovariance(top_particles, 0, top_particles.size(), mean);
  double yaw_var = computeYawVariance(top_particles, 0, top_particles.size());

  const auto & tf_info = RTTFBuffer::getInstance()->get_tf_info();

  geometry_msgs::msg::PoseWithCovarianceStamped msg;
  msg.header.stamp = last_input_time_;
  msg.header.frame_id = tf_info.map_frame;

  msg.pose.pose.position.x = mean.x();
  msg.pose.pose.position.y = mean.y();
  msg.pose.pose.position.z = mean.z();
  msg.pose.pose.orientation = tf2::toMsg(est_pose.getRotation());

  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      msg.pose.covariance[6 * r + c] = cov[r][c];
    }
  }

  msg.pose.covariance[6 * 5 + 5] = yaw_var;

  estimate_pub_->publish(msg);
}

nav_msgs::msg::Odometry
AMCLLocalizer::get_pose()
{
  nav_msgs::msg::Odometry odom_msg;
  odom_msg.header.stamp = last_input_time_;
  const auto & tf_info = RTTFBuffer::getInstance()->get_tf_info();
  odom_msg.header.frame_id = tf_info.map_frame;
  odom_msg.child_frame_id = tf_info.robot_footprint_frame;

  pose_ = getEstimatedPose();
  tf2::Transform est_pose = pose_;

  odom_msg.pose.pose.position.x = est_pose.getOrigin().x();
  odom_msg.pose.pose.position.y = est_pose.getOrigin().y();
  odom_msg.pose.pose.position.z = est_pose.getOrigin().z();
  odom_msg.pose.pose.orientation = tf2::toMsg(est_pose.getRotation());

  if (!particles_.empty()) {
    const std::size_t N = particles_.size();
    std::size_t N_top = N / 2;
    if (N_top == 0) {
      N_top = 1;
    }

    const auto idx = by_weight_(N_top, false);

    std::vector<Particle> top_particles;
    top_particles.reserve(N_top);
    for (std::size_t k = 0; k < N_top; ++k) {
      top_particles.push_back(particles_[idx[k]]);
    }

    tf2::Vector3 mean = computeMean(top_particles, 0, top_particles.size());
    tf2::Matrix3x3 cov = computeCovariance(top_particles, 0, top_particles.size(), mean);
    double yaw_var = computeYawVariance(top_particles, 0, top_particles.size());

    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 3; ++c) {
        odom_msg.pose.covariance[6 * r + c] = cov[r][c];
      }
    }
    odom_msg.pose.covariance[6 * 5 + 5] = yaw_var;
  }

  odom_msg.twist.twist = odom_twist_;

  return odom_msg;
}

}  // namespace navmap
}  // namespace easynav

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(easynav::navmap::AMCLLocalizer, easynav::LocalizerMethodBase)
