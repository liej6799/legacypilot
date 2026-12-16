// Directly compiles & wraps stock openpilot common/transformations/orientation.cc (Eigen3)
// so our comparison test validates against the ACTUAL stock C++ implementation.
#include <cstdio>
#include <fstream>
#include <vector>

#include "common/transformations/orientation.hpp"

int main(int argc, char** argv) {
  if (argc < 3) return 1;
  std::ifstream ifs(argv[1], std::ios::binary | std::ios::ate);
  if (!ifs.is_open()) return 2;
  const size_t n_doubles = static_cast<size_t>(ifs.tellg()) / sizeof(double);
  std::vector<double> eulers(n_doubles);
  ifs.seekg(0);
  ifs.read(reinterpret_cast<char*>(eulers.data()), static_cast<std::streamsize>(n_doubles * sizeof(double)));

  const size_t n_cases = n_doubles / 3;
  std::vector<double> out_rots;
  std::vector<double> out_rt;
  out_rots.reserve(n_cases * 9);
  out_rt.reserve(n_cases * 3);

  for (size_t i = 0; i < n_cases; ++i) {
    Eigen::Vector3d e(eulers[i * 3 + 0], eulers[i * 3 + 1], eulers[i * 3 + 2]);
    Eigen::Matrix3d R = euler2rot(e);
    for (int r = 0; r < 3; ++r)
      for (int c = 0; c < 3; ++c)
        out_rots.push_back(R(r, c));
    Eigen::Vector3d rt = rot2euler(R);
    out_rt.push_back(rt(0));
    out_rt.push_back(rt(1));
    out_rt.push_back(rt(2));
  }

  std::ofstream ofs(argv[2], std::ios::binary | std::ios::trunc);
  ofs.write(reinterpret_cast<const char*>(out_rots.data()), static_cast<std::streamsize>(out_rots.size() * sizeof(double)));
  ofs.write(reinterpret_cast<const char*>(out_rt.data()), static_cast<std::streamsize>(out_rt.size() * sizeof(double)));
  return ofs.good() ? 0 : 3;
}
