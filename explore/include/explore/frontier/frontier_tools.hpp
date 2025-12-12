//
// Created by wavem on 25. 3. 18.
//

#pragma once

#include <explore/frontier/frontier_search.hpp>
#include <nav2_costmap_2d/costmap_2d.hpp>
#include <nav2_costmap_2d/cost_values.hpp>

namespace explore {
    inline bool is_free_space(nav2_costmap_2d::Costmap2D *costmap, const geometry_msgs::msg::Point& point) {
        unsigned int mx, my;
        if (!costmap->worldToMap(point.x, point.y, mx, my)) {
            return false;
        }

        unsigned char cost = costmap->getCost(mx, my);
        return (cost == nav2_costmap_2d::NO_INFORMATION || cost <= nav2_costmap_2d::MAX_NON_OBSTACLE);
    }

    void relocate_frontier_centroid(nav2_costmap_2d::Costmap2D *costmap, Frontier &frontier) {
        // if already frontier centroid is free space, do not anything
        if (is_free_space(costmap, frontier.centroid)) {
            return;
        }

        double min_dist = std::numeric_limits<double>::max();
        geometry_msgs::msg::Point best_point = frontier.centroid;

        // find nearest point from centroid and change centroid to it
        for (auto &point: frontier.points) {
            if (is_free_space(costmap, point)) {
                double dist = std::hypot(point.x - frontier.centroid.x, point.y - frontier.centroid.y);

                if (dist < min_dist) {
                    min_dist = dist;
                    best_point = point;
                }
            }
        }

        frontier.centroid = best_point;
    }

    void relocate_frontier_centroids(nav2_costmap_2d::Costmap2D *costmap, std::vector<Frontier> &frontiers) {
        for (Frontier &frontier: frontiers) {
            relocate_frontier_centroid(costmap, frontier);
        }
    }
}
