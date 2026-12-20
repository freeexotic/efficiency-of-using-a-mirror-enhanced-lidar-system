#pragma once

#include <cmath>
#include <limits>
#include <Eigen/Core>
#include <pcl/filters/voxel_grid.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/registration/icp.h>

struct MirrorPlane
{
  Eigen::Vector3d center;
  double yaw_deg;
  double width = 0.0;
  double height = 0.0;
  double offset_tangent = 0.0;
  bool check_width = false;
  bool check_height = false;
};

// Extracted from the ICP feedback loop in icp_registration_node.cpp.
class MirrorLidarCalibration
{
public:
  using Cloud = pcl::PointCloud<pcl::PointXYZI>;

  explicit MirrorLidarCalibration(const MirrorPlane& initial) : plane(initial) {}

  MirrorPlane plane;
  double voxel_leaf_size = 0.1;
  double max_correspondence_distance = 0.2;
  int max_iterations = 30;
  double transformation_epsilon = 0.0;
  double relative_fitness = 0.0;
  double gain_x = 0.0;
  double gain_y = 0.5;
  double gain_yaw = 0.5;
  double update_threshold = 0.001;
  double stop_rmse = 1.2; // RMSE threshold used in the article's experiments.
  bool feedback = true;
  bool auto_disable = true;

  struct Result
  {
    Eigen::Matrix4f transform = Eigen::Matrix4f::Identity();
    double rmse = std::numeric_limits<double>::infinity();
    bool converged = false;
  };

  // Split the raw scan and reflect the mirror points through the current plane.
  void splitCloud(const Cloud& cloud, Cloud& normal_part, Cloud& mirror_part) const
  {
    normal_part.clear();
    mirror_part.clear();

    const double yaw = plane.yaw_deg * pi / 180.0;
    const Eigen::Vector3d n(std::cos(yaw), std::sin(yaw), 0.0);
    const Eigen::Vector3d t(-std::sin(yaw), std::cos(yaw), 0.0);
    const Eigen::Vector3d center = plane.center + plane.offset_tangent * t;
    const double d = n.dot(plane.center);
    const bool check_w = plane.check_width && plane.width > 0.0;
    const bool check_h = plane.check_height && plane.height > 0.0;

    for (const auto& pt : cloud.points)
    {
      const Eigen::Vector3d p(pt.x, pt.y, pt.z);
      if (!p.allFinite())
        continue;

      const double dot = n.dot(p) - d;
      if (dot > 0.0)
      {
        if (check_w || check_h)
        {
          const Eigen::Vector3d q = (d / n.dot(p)) * p;
          if ((check_w && std::abs(t.dot(q - center)) > plane.width * 0.5) ||
              (check_h && std::abs(q.z() - center.z()) > plane.height * 0.5))
          {
            normal_part.push_back(pt);
            continue;
          }
        }

        pcl::PointXYZI reflected = pt;
        reflected.x = pt.x - 2.0 * dot * n.x();
        reflected.y = pt.y - 2.0 * dot * n.y();
        mirror_part.push_back(reflected);
      }
      else
      {
        normal_part.push_back(pt);
      }
    }
  }

  // One iteration per scan. The updated plane applies to the next scan.
  Result calibrateFrame(const Cloud& raw)
  {
    Result result;
    if (!feedback)
      return result;

    Cloud::Ptr normal(new Cloud);
    Cloud::Ptr mirror(new Cloud);
    splitCloud(raw, *normal, *mirror);
    auto source = downsample(mirror);
    auto target = downsample(normal);
    if (source->size() < 3 || target->size() < 3)
      return result;

    pcl::IterativeClosestPoint<pcl::PointXYZI, pcl::PointXYZI> icp;
    icp.setInputSource(source);
    icp.setInputTarget(target);
    icp.setMaxCorrespondenceDistance(max_correspondence_distance);
    icp.setMaximumIterations(max_iterations);
    icp.setTransformationEpsilon(transformation_epsilon);
    icp.setEuclideanFitnessEpsilon(relative_fitness);

    Cloud aligned;
    icp.align(aligned);
    result.converged = icp.hasConverged();
    result.transform = icp.getFinalTransformation();
    result.rmse = std::sqrt(icp.getFitnessScore());

    updateMirrorParams(result.transform);
    if (auto_disable && result.converged && result.rmse <= stop_rmse)
      feedback = false;

    return result;
  }

private:
  static constexpr double pi = 3.14159265358979323846;

  Cloud::Ptr downsample(const Cloud::Ptr& cloud) const
  {
    if (voxel_leaf_size <= 0.0 || cloud->empty())
      return cloud;

    pcl::VoxelGrid<pcl::PointXYZI> vg;
    vg.setInputCloud(cloud);
    vg.setLeafSize(voxel_leaf_size, voxel_leaf_size, voxel_leaf_size);
    Cloud::Ptr filtered(new Cloud);
    vg.filter(*filtered);
    return filtered;
  }

  void updateMirrorParams(const Eigen::Matrix4f& trans)
  {
    const double dx = trans(0, 3) * gain_x;
    const double dy = trans(1, 3) * gain_y;
    const double dyaw = std::atan2(trans(1, 0), trans(0, 0)) * gain_yaw;

    if (std::abs(dx) < update_threshold &&
        std::abs(dy) < update_threshold &&
        std::abs(dyaw) < update_threshold)
      return;

    plane.center.x() += dx;
    plane.center.y() += dy;
    plane.yaw_deg += dyaw * 180.0 / pi;
  }
};
