// SPDX-License-Identifier: LGPL-3.0-or-later
#pragma once

#include "cfg_cgal.hpp"
#include "geometry/location.hpp"
#include "routing_engine.hpp"

#include <set>
#include <variant>

class TacticalDecisionSystem
{
public:
    TacticalDecisionSystem() = default;
    ~TacticalDecisionSystem() = default;
    TacticalDecisionSystem(const TacticalDecisionSystem& other) = delete;
    TacticalDecisionSystem& operator=(const TacticalDecisionSystem& other) = delete;
    TacticalDecisionSystem(TacticalDecisionSystem&& other) = delete;
    TacticalDecisionSystem& operator=(TacticalDecisionSystem&& other) = delete;

    /// Routes all @p agents. Afterwards the routing engine holds the trees of exactly their
    /// steering targets.
    void run(RoutingEngine& routing_engine, auto&& agents) const
    {
        const auto targets = steering_targets(agents);
        routing_engine.evict_trees_except(targets);
        routing_engine.cache_trees_for(targets);
        orient(routing_engine, agents);
    }

    /// Routes the just @p added agents, keeping the trees the others steer by.
    void run_for_added(RoutingEngine& routing_engine, auto&& added) const
    {
        routing_engine.cache_trees_for(steering_targets(added));
        orient(routing_engine, added);
    }

private:
    static std::set<epick::Point3D> steering_targets(auto&& agents)
    {
        std::set<epick::Point3D> targets{};
        for(const auto& agent : agents) {
            if(const auto* steer_to = std::get_if<Location>(&agent.current_target)) {
                targets.insert(steer_to->position_3d());
            }
        }
        return targets;
    }

    static void orient(RoutingEngine& routing_engine, auto&& agents)
    {
        for(auto& agent : agents) {
            agent.route_orientation =
                routing_engine.get_orientation(agent.location, agent.current_target);
        }
    }
};
