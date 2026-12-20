// Voxblox ESDF accuracy vs a brute-force exact EDT (replication helper).
// Loads the TSDF and ESDF layers of a .vxblx saved by esdf_server (save_map), defines the
// occupied (surface) voxels as observed TSDF voxels with |d| <= voxel_size, computes the exact
// Euclidean distance from every observed free ESDF voxel (d > 0) to the nearest surface voxel
// centre with a k-d tree, and reports the error stats. Voxblox clamps the ESDF at
// max_distance_m (2 m by default), so voxels with d_gt > 2 m (or d_esdf >= 2 m) are excluded.
#include <cmath>
#include <cstdio>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/point_types.h>
#include <voxblox/core/layer.h>
#include <voxblox/core/voxel.h>
#include <voxblox/io/layer_io.h>

using namespace voxblox;

int main(int argc, char** argv) {
  if (argc < 2) { fprintf(stderr, "usage: %s map.vxblx [max_dist=2.0]\n", argv[0]); return 1; }
  const double cap = argc > 2 ? atof(argv[2]) : 2.0;
  Layer<TsdfVoxel>::Ptr tsdf; Layer<EsdfVoxel>::Ptr esdf;
  if (!io::LoadLayer<TsdfVoxel>(argv[1], true, &tsdf) || !io::LoadLayer<EsdfVoxel>(argv[1], true, &esdf)) {
    fprintf(stderr, "failed to load layers\n"); return 1;
  }
  const double vs = tsdf->voxel_size();
  const int vps = tsdf->voxels_per_side();
  pcl::PointCloud<pcl::PointXYZ>::Ptr occ(new pcl::PointCloud<pcl::PointXYZ>);
  BlockIndexList blocks; tsdf->getAllAllocatedBlocks(&blocks);
  for (const auto& bi : blocks) {
    const auto& b = tsdf->getBlockByIndex(bi);
    for (size_t i = 0; i < b.num_voxels(); ++i) {
      const auto& v = b.getVoxelByLinearIndex(i);
      if (v.weight > 1e-4 && std::fabs(v.distance) <= vs) {
        GlobalIndex g = getGlobalVoxelIndexFromBlockAndVoxelIndex(bi, b.computeVoxelIndexFromLinearIndex(i), vps);
        occ->push_back(pcl::PointXYZ(g.x(), g.y(), g.z()));
      }
    }
  }
  printf("[voxblox-eval] voxel_size=%.3f tsdf_blocks=%zu surface_voxels=%zu\n", vs, blocks.size(), occ->size());
  pcl::KdTreeFLANN<pcl::PointXYZ> kd; kd.setInputCloud(occ);
  std::vector<int> nn(1); std::vector<float> d2(1);
  BlockIndexList eb; esdf->getAllAllocatedBlocks(&eb);
  size_t n = 0, nover = 0, nunder = 0, nexact = 0, nfar = 0;
  double sum = 0, sum2 = 0, mx = 0;
  size_t nb = 0; double sumb = 0, sum2b = 0, mxb = 0;  // beyond the TSDF-copied band (d_gt > 0.25 m)
  for (const auto& bi : eb) {
    const auto& b = esdf->getBlockByIndex(bi);
    for (size_t i = 0; i < b.num_voxels(); ++i) {
      const auto& v = b.getVoxelByLinearIndex(i);
      if (!v.observed || v.distance <= 0) continue;
      GlobalIndex g = getGlobalVoxelIndexFromBlockAndVoxelIndex(bi, b.computeVoxelIndexFromLinearIndex(i), vps);
      kd.nearestKSearch(pcl::PointXYZ(g.x(), g.y(), g.z()), 1, nn, d2);
      double gt = std::sqrt(d2[0]) * vs;
      if (gt > cap || v.distance >= cap - 1e-6) { ++nfar; continue; }
      double e = v.distance - gt;
      ++n; sum += std::fabs(e); sum2 += e * e; mx = std::max(mx, std::fabs(e));
      if (std::fabs(e) < 1e-3) ++nexact; else if (e > 0) ++nover; else ++nunder;
      if (gt > 0.25) { ++nb; sumb += std::fabs(e); sum2b += e * e; mxb = std::max(mxb, std::fabs(e)); }
    }
  }
  printf("[voxblox-eval] ACCURACY Voxblox vs brute-force EDT (d_gt<=%.1fm, free observed voxels): voxels=%zu "
         "exact=%.2f%% over=%zu under=%zu mean_abs=%.4f m rms=%.4f m max=%.4f m (excluded far/clamped=%zu)\n",
         cap, n, 100.0 * nexact / std::max<size_t>(n, 1), nover, nunder, sum / std::max<size_t>(n, 1),
         std::sqrt(sum2 / std::max<size_t>(n, 1)), mx, nfar);
  printf("[voxblox-eval] beyond TSDF band (0.25m < d_gt <= %.1fm): voxels=%zu mean_abs=%.4f m rms=%.4f m max=%.4f m\n",
         cap, nb, sumb / std::max<size_t>(nb, 1), std::sqrt(sum2b / std::max<size_t>(nb, 1)), mxb);
  return 0;
}
