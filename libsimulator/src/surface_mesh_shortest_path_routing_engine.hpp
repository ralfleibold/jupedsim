// SPDX-License-Identifier: LGPL-3.0-or-later
#pragma once

#include "cfg_cgal.hpp"
#include "geometry/geometry.hpp"
#include "geometry/location.hpp"
#include "kernel.hpp"

#include <CGAL/Surface_mesh_shortest_path.h>

#include <map>
#include <memory>
#include <set>
#include <vector>

/// Point-to-point shortest paths along the surface.
class SurfaceMeshShortestPathRoutingEngine
{
public:
    /// Borrows @p geometry (non-owning); the caller keeps it alive for the
    /// engine's lifetime. Ownership lives with the world (later: Simulation),
    /// matching the 2D pipeline where engines never own the geometry.
    /// @param wallClearance how far a route is held off the wall corners it turns on.
    explicit SurfaceMeshShortestPathRoutingEngine(
        const Geometry& geometry,
        double wall_clearance = 0.2);
    ~SurfaceMeshShortestPathRoutingEngine() = default;

    SurfaceMeshShortestPathRoutingEngine(const SurfaceMeshShortestPathRoutingEngine&) = delete;
    SurfaceMeshShortestPathRoutingEngine&
    operator=(const SurfaceMeshShortestPathRoutingEngine&) = delete;
    SurfaceMeshShortestPathRoutingEngine(SurfaceMeshShortestPathRoutingEngine&&) = delete;
    SurfaceMeshShortestPathRoutingEngine&
    operator=(SurfaceMeshShortestPathRoutingEngine&&) = delete;

    /// True iff @p loc projects onto the walkable surface.
    bool is_valid_location(const epick::Point3D& loc) const;

    /// Compute the shortest path from @p source to @p target, held off wall corners by the
    /// engine's wall clearance.
    /// @param source where to route from
    /// @param target where to route to
    /// @return the path, including source as first and target as last element
    std::vector<epick::Point3D>
    get_shortest_path(const epick::Point3D& source, const epick::Point3D& target) const;

    /// Unit vector from @p from along the route to @p to, projected to x/y. Zero once @p from
    /// has reached @p to.
    Vector get_orientation(const Location& from, const Location& to) const;

    /// Builds the trees for those of @p targets that have none yet.
    void cache_trees_for(const std::set<epick::Point3D>& targets);

    /// Drops the trees of all targets but @p targets.
    void evict_trees_except(const std::set<epick::Point3D>& targets);

    /// As get_orientation, along the tree cache_trees_for built for @p to. Throws if there is
    /// none.
    Vector cached_orientation(const Location& from, const Location& to) const;

    double wall_clearance() const { return _wall_clearance; }

private:
    using Traits = CGAL::Surface_mesh_shortest_path_traits<epick::Kernel, epick::Mesh>;
    using ShortestPath = CGAL::Surface_mesh_shortest_path<Traits>;

    struct Step {
        epick::Point3D point;
        /// Unit vector off a wall corner, zero where there is no corner.
        Vector into_the_open;
    };
    using Way = std::vector<Step>;

    /// Where @p p sits on the surface. Throws naming @p what if it sits nowhere.
    Geometry::FaceLocation on_surface(const epick::Point3D& p, const char* what) const;

    /// The sequence tree for @p target, over the whole surface.
    std::unique_ptr<ShortestPath> build_tree(const epick::Point3D& target) const;

    /// The way from @p source along @p tree to its target.
    Way trace_way(const epick::Point3D& source, ShortestPath& tree) const;

    std::vector<epick::Point3D> held_off_the_walls(const Way& way) const;

    /// @p corner moved into the open by the wall clearance, put back onto the surface.
    epick::Point3D held_off_the_wall(const epick::Point3D& corner, Vector into_the_open) const;

    /// Unit vector from @p from along @p tree, projected to x/y.
    Vector orientation_along(const Location& from, ShortestPath& tree) const;

    const Geometry& _geometry;
    double _wall_clearance;

    std::map<epick::Point3D, std::unique_ptr<ShortestPath>> _trees{};
};
