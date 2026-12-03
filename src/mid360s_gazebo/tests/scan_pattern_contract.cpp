#include "../src/mid360s_scan_pattern.hpp"
#include <array>
#include <cmath>
#include <cstdint>
#include <iostream>

int main() {
  constexpr double kPi = 3.14159265358979323846;
  // This checks ray directions, NOT the Gazebo hit count.
  // 200k attempts/s -> 20k directions per 10Hz frame.
  // Lightweight smoke test -> 2k directions per frame.
  for (const int point_rate : {200000, 20000}) {
    constexpr int kAzimuthBins = 36; // 10 degrees
    constexpr int kElevationBins = 12; // about 5 degrees
    std::array<int, kAzimuthBins * kElevationBins> directions{};
    const int n = point_rate / 10;
    double min_el = 90., max_el = -90.;
    for (int i = 0; i < n; ++i) {
      const auto a = mid360s_gazebo::ScanAnglesForRay(i, n);
      const double az = a.azimuth_rad * 180.0 / kPi;
      const double el = a.elevation_rad * 180.0 / kPi;
      if (!(az >= 0.0 && az < 360.0 &&
            el >= -7.0 - 1e-10 && el <= 52.0 + 1e-10)) {
        std::cerr << "Ray exceeds 360x[-7,+52] FOV\n"; return 1;
      }
      const int x = std::min(35, static_cast<int>(az / 10.0));
      const int y = std::clamp(static_cast<int>((el + 7.0) / 5.0), 0, 11);
      directions[x * kElevationBins + y]++;
      min_el = std::min(min_el, el);
      max_el = std::max(max_el, el);
    }
    int occupied = 0;
    for (const int count : directions) occupied += count > 0;
    std::cout << point_rate << " beam attempts/s: angular bins "
              << occupied << "/432, elevation [" << min_el
              << ", " << max_el << "] degrees\n";
    if (occupied != 432 || std::abs(min_el + 7.0) > 1e-9 ||
        std::abs(max_el - 52.0) > 1e-9) return 2;
    // A simple raster intentionally repeats the same geometry each frame.
    for (int i : {0, 1, 57, 999, n - 1}) {
      const auto first = mid360s_gazebo::ScanAnglesForRay(i, n);
      const auto later = mid360s_gazebo::ScanAnglesForRay(i + n, n);
      if (std::abs(first.azimuth_rad - later.azimuth_rad) > 1e-12 ||
          std::abs(first.elevation_rad - later.elevation_rad) > 1e-12)
        return 3;
    }
  }
  return 0;
}
