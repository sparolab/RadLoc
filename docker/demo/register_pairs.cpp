// Registers pairs of polar radar scans with RadLoc's phase correlation.
//
//   radloc_register_pairs [range_resolution] [threshold] < pairs.txt
//
// Each input line is "<target.png> <source.png>"; each output line is
// "x y theta response" (metres, metres, radians): the pose of the source scan
// in the target scan's frame, as radloc::registerScans returns it. Detections
// are the polar cells above `threshold` (default 60), as in cpp/tools/test_phase_corr.cpp.
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <string>

#include "radloc/phase_corr.hpp"
#include "radloc/polar_image.hpp"

int main(int argc, char** argv) {
  const double resolution = argc > 1 ? std::atof(argv[1]) : 0.0596;
  const double threshold = argc > 2 ? std::atof(argv[2]) : 60.0;
  const radloc::PhaseCorrParams params;
  std::string target, source;
  while (std::cin >> target >> source) {
    const auto t = radloc::toCartesianPoints(radloc::loadPolarImage(target), resolution, threshold, 11);
    const auto s = radloc::toCartesianPoints(radloc::loadPolarImage(source), resolution, threshold, 11);
    const radloc::Transform2D rel = radloc::registerScans(t, s, params);
    std::printf("%.6f %.6f %.6f %.6f\n", rel.x, rel.y, rel.theta, rel.valid ? rel.response : -1.0);
  }
  return 0;
}
