// Headless FIESTA evaluation node (replication helper, not upstream code).
// Same node as test/test_fiesta.cpp (PointCloud2 + TransformStamped), but on SIGINT/SIGTERM it
// (1) runs a final ESDF update, (2) prints the FIESTA timing table (UpdateESDF = per ESDF update,
// raycasting = per input frame), and (3) compares the incremental ESDF against a brute-force
// exact EDT (k-d tree nearest occupied voxel, as in ESDFMap::CheckWithGroundTruth) over all
// voxels with a finite distance.
#include <ros/ros.h>
#include <csignal>
#include <cmath>
#include <atomic>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <Eigen/Eigen>
#include <queue>
#include <thread>
#include <list>
#include <unordered_set>
#include <unordered_map>
// Expose FIESTA internals (map buffers, private update method) to this evaluation tool only.
#define private public
#include "Fiesta.h"
#undef private

static std::atomic<bool> g_stop(false);
static void OnSignal(int) { g_stop = true; }

int main(int argc, char **argv) {
  ros::init(argc, argv, "fiesta", ros::init_options::NoSigintHandler);
  signal(SIGINT, OnSignal);
  signal(SIGTERM, OnSignal);
  ros::NodeHandle node("~");
  using F = fiesta::Fiesta<sensor_msgs::PointCloud2::ConstPtr, geometry_msgs::TransformStamped::ConstPtr>;
  F f(node);
  while (ros::ok() && !g_stop) {
    ros::spinOnce();
    ros::WallDuration(0.001).sleep();
  }
  // Final ESDF update with whatever was integrated since the last timer tick.
  f.new_msg_ = true;
  f.UpdateEsdfEvent(ros::TimerEvent());
  std::cout << "[eval] FIESTA timing (seconds):" << std::endl;
  timing::Timing::Print(std::cout);
  std::cout << "[eval] frames raycast: " << timing::Timing::GetNumSamples("raycasting")
            << "  mean raycast ms: " << 1e3 * timing::Timing::GetMeanSeconds("raycasting") << std::endl;
  std::cout << "[eval] ESDF updates: " << timing::Timing::GetNumSamples("UpdateESDF")
            << "  mean UpdateESDF ms: " << 1e3 * timing::Timing::GetMeanSeconds("UpdateESDF") << std::endl;

  // Brute-force exact EDT from the final occupancy grid.
  fiesta::ESDFMap *m = f.esdf_map_;
  pcl::PointCloud<pcl::PointXYZ>::Ptr occ(new pcl::PointCloud<pcl::PointXYZ>);
  const Eigen::Vector3i gs = m->grid_size_;
  for (int x = 0; x < gs(0); ++x)
    for (int y = 0; y < gs(1); ++y)
      for (int z = 0; z < gs(2); ++z)
        if (m->Exist(m->Vox2Idx(Eigen::Vector3i(x, y, z)))) occ->push_back(pcl::PointXYZ(x, y, z));
  std::cout << "[eval] grid " << gs.transpose() << " voxels=" << m->grid_total_size_
            << " occupied=" << occ->size() << " resolution=" << m->resolution_ << std::endl;
  if (occ->empty()) { std::cout << "[eval] ACCURACY: no occupied voxels" << std::endl; return 1; }
  pcl::KdTreeFLANN<pcl::PointXYZ> kd;
  kd.setInputCloud(occ);
  std::vector<int> nn(1);
  std::vector<float> d2(1);
  const double res = m->resolution_;
  const double cap = 2.0;  // also report the error restricted to d_gt <= 2 m (planning-relevant)
  size_t n = 0, nexact = 0, nover = 0, nunder = 0, ncap = 0, nb = 0;
  double sumb = 0, sum2b = 0, mxb = 0;
  double sum = 0, sum2 = 0, mx = 0, sumc = 0, sum2c = 0, mxc = 0;
  for (int x = 0; x < gs(0); ++x)
    for (int y = 0; y < gs(1); ++y)
      for (int z = 0; z < gs(2); ++z) {
        int idx = m->Vox2Idx(Eigen::Vector3i(x, y, z));
        double d = m->distance_buffer_[idx];
        if (d < 0 || d >= m->infinity_) continue;
        kd.nearestKSearch(pcl::PointXYZ(x, y, z), 1, nn, d2);
        double gt = std::sqrt(d2[0]) * res;
        double e = d - gt;
        ++n; sum += std::fabs(e); sum2 += e * e; mx = std::max(mx, std::fabs(e));
        if (std::fabs(e) < 1e-3) ++nexact; else if (e > 0) ++nover; else ++nunder;
        if (gt > 0.25 && gt <= cap) { ++nb; sumb += std::fabs(e); sum2b += e * e; mxb = std::max(mxb, std::fabs(e)); }
        if (gt <= cap) { ++ncap; sumc += std::fabs(e); sum2c += e * e; mxc = std::max(mxc, std::fabs(e)); }
      }
  printf("[eval] ACCURACY FIESTA vs brute-force EDT: voxels=%zu exact=%.2f%% over=%zu under=%zu "
         "mean_abs=%.4f m rms=%.4f m max=%.4f m | d_gt<=2m: voxels=%zu mean_abs=%.4f rms=%.4f max=%.4f\n",
         n, 100.0 * nexact / std::max<size_t>(n, 1), nover, nunder, sum / std::max<size_t>(n, 1),
         std::sqrt(sum2 / std::max<size_t>(n, 1)), mx, ncap, sumc / std::max<size_t>(ncap, 1),
         std::sqrt(sum2c / std::max<size_t>(ncap, 1)), mxc);
  printf("[eval] FIESTA 0.25m < d_gt <= 2m: voxels=%zu mean_abs=%.4f m rms=%.4f m max=%.4f m\n",
         nb, sumb / std::max<size_t>(nb, 1), std::sqrt(sum2b / std::max<size_t>(nb, 1)), mxb);
  fflush(stdout);
  return 0;
}
