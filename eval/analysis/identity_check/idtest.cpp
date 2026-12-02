// Deterministic identity test: GroundGrid paper-v2 (220a266) vs f82f5d4 (switches off, and flat on), same input.
#include "gg_old.hpp"
#include "gg_new.hpp"
#include <cstdio>
#include <cstring>
#include <fstream>
int main(int argc, char** argv) {
  std::ifstream f(argv[1], std::ios::binary); double radius = atof(argv[2]);
  sins_old::GroundGrid::Params po; po.radius = radius;
  sins::GroundGrid::Params pn; pn.radius = radius;
  sins::GroundGrid::Params pf = pn; pf.flat_cells = true;
  sins_old::GroundGrid go(po); sins::GroundGrid gn(pn), gf(pf);
  long scans = 0, diff_off = 0, diff_flat = 0, cells = 0, probes = 0, pdiff_off = 0, pdiff_flat = 0;
  double t; double M[16]; int64_t n;
  while (f.read((char*)&t, 8)) {
    f.read((char*)M, 128); f.read((char*)&n, 8);
    std::vector<Eigen::Vector3d> P(n); f.read((char*)P.data(), n * 24);
    Eigen::Matrix4d T; for (int r = 0; r < 4; ++r) for (int c = 0; c < 4; ++c) T(r, c) = M[r * 4 + c];
    go.update(P, T, t); gn.update(P, T, t); gf.update(P, T, t);
    auto a = go.cellsForDisplay(), b = gn.cellsForDisplay(), c = gf.cellsForDisplay();
    cells += a.size();
    bool eb = a.size() == b.size() && (a.empty() || !memcmp(a.data(), b.data(), a.size() * 24));
    bool ec = a.size() == c.size() && (a.empty() || !memcmp(a.data(), c.data(), a.size() * 24));
    diff_off += !eb; diff_flat += !ec;
    for (size_t k = 0; k < P.size(); k += 7) {   // heightAbove uses h_ and g_
      double x = go.heightAbove(P[k]), y = gn.heightAbove(P[k]), z = gf.heightAbove(P[k]); ++probes;
      if (memcmp(&x, &y, 8)) ++pdiff_off; if (memcmp(&x, &z, 8)) ++pdiff_flat;
    }
    ++scans;
  }
  printf("{\"radius\": %.0f, \"scans\": %ld, \"mean_valid_cells\": %.0f, \"scans_differing_new_off\": %ld, \"scans_differing_new_flat\": %ld, "
         "\"height_probes\": %ld, \"probes_differing_new_off\": %ld, \"probes_differing_new_flat\": %ld}\n",
         radius, scans, scans ? double(cells) / scans : 0.0, diff_off, diff_flat, probes, pdiff_off, pdiff_flat);
}
