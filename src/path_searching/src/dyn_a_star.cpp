#include "path_searching/dyn_a_star.h"

using namespace std;
using namespace Eigen;

void AStar::initGridMap(GridMap::Ptr occ_map, const Vector3i pool_size)
{
    if (!occ_map || (pool_size.array()<5).any()) throw std::invalid_argument("Invalid A* map/pool");
    POOL_SIZE_ = pool_size;
    CENTER_IDX_ = pool_size / 2;
    nodes_.resize(static_cast<size_t>(pool_size.x())*pool_size.y()*pool_size.z());
    grid_map_ = occ_map;
}

double AStar::getDiagHeu(GridNodePtr node1, GridNodePtr node2)
{
    double dx = abs(node1->index(0) - node2->index(0));
    double dy = abs(node1->index(1) - node2->index(1));
    double dz = abs(node1->index(2) - node2->index(2));

    double h = 0.0;
    int diag = min(min(dx, dy), dz);
    dx -= diag;
    dy -= diag;
    dz -= diag;

    if (dx == 0)
    {
        h = 1.0 * sqrt(3.0) * diag + sqrt(2.0) * min(dy, dz) + 1.0 * abs(dy - dz);
    }
    if (dy == 0)
    {
        h = 1.0 * sqrt(3.0) * diag + sqrt(2.0) * min(dx, dz) + 1.0 * abs(dx - dz);
    }
    if (dz == 0)
    {
        h = 1.0 * sqrt(3.0) * diag + sqrt(2.0) * min(dx, dy) + 1.0 * abs(dx - dy);
    }
    return h;
}

double AStar::getManhHeu(GridNodePtr node1, GridNodePtr node2)
{
    double dx = abs(node1->index(0) - node2->index(0));
    double dy = abs(node1->index(1) - node2->index(1));
    double dz = abs(node1->index(2) - node2->index(2));

    return dx + dy + dz;
}

double AStar::getEuclHeu(GridNodePtr node1, GridNodePtr node2)
{
    return (node2->index - node1->index).norm();
}

vector<GridNodePtr> AStar::retrievePath(GridNodePtr current)
{
    vector<GridNodePtr> path;
    path.push_back(current);

    while (current->cameFrom != nullptr)
    {
        current = current->cameFrom;
        path.push_back(current);
    }

    return path;
}

bool AStar::ConvertToIndexAndAdjustStartEndPoints(Vector3d start_pt, Vector3d end_pt, Vector3i& start_idx,
                                                  Vector3i& end_idx)
{
    if ((start_pt-end_pt).norm()<1e-9) return false;
    if (!Coord2Index(start_pt, start_idx) || !Coord2Index(end_pt, end_idx))
        return false;

    if (checkOccupancy(Index2Coord(start_idx)))
    {
        // RCLCPP_WARN(rclcpp::get_logger("ConvertToIndexAndAdjustStartEndPoints"), "Start point is insdide an obstacle.");
        do
        {
            start_pt = (start_pt - end_pt).normalized() * step_size_ + start_pt;
            if (!Coord2Index(start_pt, start_idx))
                return false;
        }
        while (checkOccupancy(Index2Coord(start_idx)));
    }

    if (checkOccupancy(Index2Coord(end_idx)))
    {
        // RCLCPP_WARN(rclcpp::get_logger("ConvertToIndexAndAdjustStartEndPoints"), "End point is insdide an obstacle.");
        do
        {
            end_pt = (end_pt - start_pt).normalized() * step_size_ + end_pt;
            if (!Coord2Index(end_pt, end_idx))
                return false;
        }
        while (checkOccupancy(Index2Coord(end_idx)));
    }

    return true;
}

bool AStar::AstarSearch(const double step_size, Vector3d start_pt, Vector3d end_pt)
{
    rclcpp::Clock elapsed_clock(RCL_STEADY_TIME);
    rclcpp::Time time_1 = elapsed_clock.now();
    gridPath_.clear();
    if(std::chrono::steady_clock::now()>=deadline_)return false;
    if (!grid_map_ || !std::isfinite(step_size) || step_size<=0 || !start_pt.allFinite() || !end_pt.allFinite()) return false;
    ++rounds_;

    // Do not search a 0.1 m grid inside a coarser occupancy map. Also reserve
    // space for both endpoints instead of letting a long segment exceed the pool.
    step_size_ = std::max({step_size, grid_map_->getResolution(),
        ((end_pt-start_pt).cwiseAbs().array()+4*grid_map_->getResolution()).cwiseQuotient(POOL_SIZE_.cast<double>().array()-4).maxCoeff()});
    inv_step_size_ = 1 / step_size_;
    center_ = (start_pt + end_pt) / 2;

    Vector3i start_idx, end_idx;
    if (!ConvertToIndexAndAdjustStartEndPoints(start_pt, end_pt, start_idx, end_idx))
    {
        RCLCPP_ERROR(rclcpp::get_logger("AstarSearch"), "Unable to handle the initial or end point, force return!");
        return false;
    }

    // if ( start_pt(0) > -1 && start_pt(0) < 0 )
    //     cout << "start_pt=" << start_pt.transpose() << " end_pt=" << end_pt.transpose() << endl;

    GridNodePtr startPtr = nodeAt(start_idx);
    GridNodePtr endPtr = nodeAt(end_idx);

    std::priority_queue<OpenNode, std::vector<OpenNode>, NodeComparator> empty;
    openSet_.swap(empty);

    GridNodePtr neighborPtr = nullptr;
    GridNodePtr current = nullptr;

    endPtr->index = end_idx;
    startPtr->index = start_idx;
    startPtr->rounds = rounds_;
    startPtr->gScore = 0;
    startPtr->fScore = getHeu(startPtr, endPtr);
    startPtr->state = GridNode::OPENSET; //put start node in open set
    startPtr->cameFrom = nullptr;
    openSet_.push({startPtr->fScore,startPtr->gScore,startPtr}); //put start in open set

    endPtr->index = end_idx;

    double tentative_gScore;

    int num_iter = 0;
    while (!openSet_.empty())
    {
        num_iter++;
        const OpenNode entry=openSet_.top();
        openSet_.pop();
        current=entry.node;
        if (current->state==GridNode::CLOSEDSET || entry.g>current->gScore+1e-9) continue;

        // if ( num_iter < 10000 )
        //     cout << "current=" << current->index.transpose() << endl;

        if (current->index(0) == endPtr->index(0) && current->index(1) == endPtr->index(1) && current->index(2) ==
            endPtr->index(2))
        {
            // ros::Time time_2 = ros::Time::now();
            // printf("\033[34mA star iter:%d, time:%.3f\033[0m\n",num_iter, (time_2 - time_1).toSec()*1000);
            // if((time_2 - time_1).toSec() > 0.1)
            //     ROS_WARN("Time consume in A star path finding is %f", (time_2 - time_1).toSec() );
            gridPath_ = retrievePath(current);
            return true;
        }
        current->state = GridNode::CLOSEDSET; //move current node from open set to closed set.

        for (int dx = -1; dx <= 1; dx++)
            for (int dy = -1; dy <= 1; dy++)
                for (int dz = -1; dz <= 1; dz++)
                {
                    if (dx == 0 && dy == 0 && dz == 0)
                        continue;

                    Vector3i neighborIdx;
                    neighborIdx(0) = (current->index)(0) + dx;
                    neighborIdx(1) = (current->index)(1) + dy;
                    neighborIdx(2) = (current->index)(2) + dz;

                    if (neighborIdx(0) < 1 || neighborIdx(0) >= POOL_SIZE_(0) - 1 || neighborIdx(1) < 1 ||
                        neighborIdx(1) >= POOL_SIZE_(1) - 1 || neighborIdx(2) < 1 || neighborIdx(2) >= POOL_SIZE_(2) -
                        1)
                    {
                        continue;
                    }

                    neighborPtr = nodeAt(neighborIdx);
                    neighborPtr->index = neighborIdx;

                    bool flag_explored = neighborPtr->rounds == rounds_;

                    if (flag_explored && neighborPtr->state == GridNode::CLOSEDSET)
                    {
                        continue; //in closed set.
                    }

                    neighborPtr->rounds = rounds_;

                    const Vector3d from=Index2Coord(current->index), to=Index2Coord(neighborIdx);
                    bool blocked=false;
                    const int samples=std::max(1,static_cast<int>(std::ceil((to-from).norm()/(grid_map_->getResolution()*0.5))));
                    for (int sample=1;sample<=samples;++sample)
                        if(checkOccupancy(from+(to-from)*(static_cast<double>(sample)/samples))) {blocked=true;break;}
                    if (blocked)
                    {
                        continue;
                    }

                    double static_cost = sqrt(dx * dx + dy * dy + dz * dz);
                    tentative_gScore = current->gScore + static_cost;

                    if (!flag_explored)
                    {
                        //discover a new node
                        neighborPtr->state = GridNode::OPENSET;
                        neighborPtr->cameFrom = current;
                        neighborPtr->gScore = tentative_gScore;
                        neighborPtr->fScore = tentative_gScore + getHeu(neighborPtr, endPtr);
                        openSet_.push({neighborPtr->fScore,neighborPtr->gScore,neighborPtr}); //put neighbor in open set and record it.
                    }
                    else if (tentative_gScore < neighborPtr->gScore)
                    {
                        //in open set and need update
                        neighborPtr->cameFrom = current;
                        neighborPtr->gScore = tentative_gScore;
                        neighborPtr->fScore = tentative_gScore + getHeu(neighborPtr, endPtr);
                        // Queue entries hold immutable keys; updating a pointed-to
                        // node in place does not restore std::priority_queue order.
                        openSet_.push({neighborPtr->fScore,neighborPtr->gScore,neighborPtr});
                    }
                }
        rclcpp::Time time_2 = elapsed_clock.now();
        if ((time_2 - time_1).seconds() > 0.2 || std::chrono::steady_clock::now()>=deadline_)
        {
            RCLCPP_WARN(rclcpp::get_logger("AstarSearch"),
                        "A star search reached its shared planning deadline.");
            return false;
        }
    }

    rclcpp::Time time_2 = elapsed_clock.now();

    if ((time_2 - time_1).seconds() > 0.1)
        RCLCPP_WARN(rclcpp::get_logger("AstarSearch"),
                "Time consume in A star path finding is %.3fs, iter=%d", (time_2 - time_1).seconds(), num_iter);

    return false;
}

vector<Vector3d> AStar::getPath()
{
    vector<Vector3d> path;

    for (auto ptr : gridPath_)
        path.push_back(Index2Coord(ptr->index));

    reverse(path.begin(), path.end());
    return path;
}
