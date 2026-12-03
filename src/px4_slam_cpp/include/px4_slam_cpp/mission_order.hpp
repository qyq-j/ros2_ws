#pragma once
#include <cstddef>
#include <string>
#include <vector>

namespace inspection_scene {
constexpr size_t default_mission_order_max_points = 50;
constexpr size_t maximum_mission_order_points = 50;
constexpr size_t dynamic_programming_mission_points = 18;

struct MissionVisitOrder {
    // Original zero-based task indices; home is not a task.
    std::vector<size_t> indices;
    double length_m = 0;
    double recorded_length_m = 0;
    std::string method;
    bool optimal = false; // Only a proof over the supplied point-pair costs.
};

// Closed tour over checked path lengths: exact through 18 tasks, then bounded
// multi-start nearest-neighbour + 2-opt. Vertex 0 is home, 1..N are tasks.
MissionVisitOrder optimizeMissionOrder(const std::vector<std::vector<double>> &costs,
    size_t max_points = default_mission_order_max_points,
    double timeout_s = 2.);
}
