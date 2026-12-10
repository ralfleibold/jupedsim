// SPDX-License-Identifier: LGPL-3.0-or-later
#include "surface_mesh_shortest_path_routing_engine.hpp"

#include "cfg_cgal.hpp"
#include "geometry/geometry.hpp"
#include "geometry/location.hpp"
#include "kernel.hpp"
#include "simulation_error.hpp"

#include <algorithm>
#include <memory>
#include <set>
#include <utility>
#include <vector>

////////////////////////////////////////////////////////////////////////////////
// SurfaceMeshShortestPathRoutingEngine
////////////////////////////////////////////////////////////////////////////////
SurfaceMeshShortestPathRoutingEngine::SurfaceMeshShortestPathRoutingEngine(
    const Geometry& geometry,
    double wall_clearance)
    : _geometry(geometry), _wall_clearance(wall_clearance)
{
    if(wall_clearance < 0.0) {
        throw InvalidValueError("Wall clearance cannot be negative, got {}.", wall_clearance);
    }
}

bool SurfaceMeshShortestPathRoutingEngine::is_valid_location(const epick::Point3D& loc) const
{
    return _geometry.face_below(loc).face != epick::Mesh::null_face();
}

Geometry::FaceLocation
SurfaceMeshShortestPathRoutingEngine::on_surface(const epick::Point3D& p, const char* what) const
{
    const auto below = _geometry.face_below(p);
    if(below.face == epick::Mesh::null_face()) {
        throw InvalidValueError(
            "GetShortestPath(): {} does not project onto the walkable surface.", what);
    }
    return below;
}

std::unique_ptr<SurfaceMeshShortestPathRoutingEngine::ShortestPath>
SurfaceMeshShortestPathRoutingEngine::build_tree(const epick::Point3D& target) const
{
    const auto below = on_surface(target, "target");
    auto tree = std::make_unique<ShortestPath>(_geometry.mesh());
    const auto to_loc = tree->locate(below.point, _geometry.aabb_tree());
    tree->add_source_point(to_loc);
    tree->build_sequence_tree();
    return tree;
}

void SurfaceMeshShortestPathRoutingEngine::cache_trees_for(const std::set<epick::Point3D>& targets)
{
    for(const auto& target : targets) {
        if(!_trees.contains(target)) {
            _trees.emplace(target, build_tree(target));
        }
    }
}

void SurfaceMeshShortestPathRoutingEngine::evict_trees_except(
    const std::set<epick::Point3D>& targets)
{
    std::erase_if(_trees, [&](const auto& entry) { return !targets.contains(entry.first); });
}

SurfaceMeshShortestPathRoutingEngine::Way SurfaceMeshShortestPathRoutingEngine::trace_way(
    const epick::Point3D& source,
    ShortestPath& tree) const
{
    const auto from_below = on_surface(source, "source");
    const auto from_loc = tree.locate(from_below.point, _geometry.aabb_tree());

    // The very points `shortest_path_points_to_source_points` gives -- that call is this walk
    // with the kind of simplex thrown away. Keeping it is what tells a corner from a crossing.
    struct Collector {
        ShortestPath& tree;
        const epick::Mesh& mesh;
        double clearance;
        Way& way;

        Point xy(epick::Mesh::Vertex_index v) const
        {
            const auto& p = mesh.point(v);
            return Point{p.x(), p.y()};
        }

        bool on_wall(epick::Mesh::Vertex_index v) const
        {
            return CGAL::is_border(v, mesh).has_value();
        }

        /// Where the open lies at a corner: opposite the two walls that meet there.
        ///
        /// Both walls end at the corner, so a point on their bisector is that far from either.
        /// Which of the two directions is the open one needs no test: a geodesic only turns
        /// around a corner the walkable area bends away from, so the free side is always the
        /// wider one. Judged in plan, like everything a model is told.
        Vector out_of_the_corner(epick::Mesh::Vertex_index v) const
        {
            const auto border = CGAL::is_border(v, mesh);
            if(!border) {
                // An interior vertex: the way bends over a fold, there is no wall to avoid.
                return {0.0, 0.0};
            }
            const Point here = xy(v);
            const Vector along = (xy(mesh.source(*border)) - here).normalized();
            const Vector onwards = (xy(mesh.target(mesh.next(*border))) - here).normalized();
            // A straight wall running through has no corner to step around.
            return (along + onwards).normalized() * -1.0;
        }

        /// The crossing of @p e, held off whichever of its ends is a wall. CGAL weights the
        /// edge's target: the point is `t * target + (1 - t) * source`.
        epick::FT held_off_the_walls(epick::Mesh::Halfedge_index e, epick::FT t) const
        {
            const double length = (xy(mesh.target(e)) - xy(mesh.source(e))).norm();
            const double margin = std::min(clearance / length, 0.5);
            const double low = on_wall(mesh.source(e)) ? margin : 0.0;
            const double high = on_wall(mesh.target(e)) ? 1.0 - margin : 1.0;
            return std::clamp(CGAL::to_double(t), low, high);
        }

        void operator()(epick::Mesh::Halfedge_index e, epick::FT t)
        {
            way.push_back({tree.point(e, held_off_the_walls(e, t)), Vector{0.0, 0.0}});
        }
        void operator()(epick::Mesh::Vertex_index v)
        {
            way.push_back({tree.point(v), out_of_the_corner(v)});
        }
        void operator()(epick::Mesh::Face_index f, const ShortestPath::Barycentric_coordinates& bc)
        {
            way.push_back({tree.point(f, bc), Vector{0.0, 0.0}});
        }
    };

    Way way{};
    Collector collector{tree, _geometry.mesh(), wall_clearance(), way};
    tree.shortest_path_sequence_to_source_points(from_loc.first, from_loc.second, collector);
    return way;
}

epick::Point3D SurfaceMeshShortestPathRoutingEngine::held_off_the_wall(
    const epick::Point3D& corner,
    Vector into_the_open) const
{
    const Point moved = Point{corner.x(), corner.y()} + into_the_open * wall_clearance();
    // Back onto the surface: beside a corner the floor may climb, and the route has to stay on
    // the storey the corner belongs to. Half a metre is far more than the clearance can climb
    // and far less than one storey.
    constexpr double same_storey = 0.5;
    const auto located =
        _geometry.get_location_near_z(moved.x(), moved.y(), corner.z(), same_storey);
    return located ? located->position_3d() : epick::Point3D{moved.x(), moved.y(), corner.z()};
}

std::vector<epick::Point3D>
SurfaceMeshShortestPathRoutingEngine::held_off_the_walls(const Way& way) const
{
    std::vector<epick::Point3D> path{};
    path.reserve(way.size());
    for(const auto& step : way) {
        path.push_back(
            step.into_the_open.is_zero_length() ?
                step.point :
                held_off_the_wall(step.point, step.into_the_open));
    }
    return path;
}

std::vector<epick::Point3D> SurfaceMeshShortestPathRoutingEngine::get_shortest_path(
    const epick::Point3D& source,
    const epick::Point3D& target) const
{
    const auto tree = build_tree(target);
    return held_off_the_walls(trace_way(source, *tree));
}

Vector SurfaceMeshShortestPathRoutingEngine::orientation_along(
    const Location& from,
    ShortestPath& tree) const
{
    const Point here = from.xy();
    // CGAL sets a point wherever the way crosses a triangle edge.
    for(const auto& p : held_off_the_walls(trace_way(from.position_3d(), tree))) {
        const Point xy{p.x(), p.y()};
        if(!(xy - here).is_zero_length()) {
            return (xy - here).normalized();
        }
    }
    // The way heads for where it already is: nowhere left to go.
    return Vector{0.0, 0.0};
}

Vector SurfaceMeshShortestPathRoutingEngine::get_orientation(
    const Location& from,
    const Location& to) const
{
    const auto tree = build_tree(to.position_3d());
    return orientation_along(from, *tree);
}

Vector SurfaceMeshShortestPathRoutingEngine::cached_orientation(
    const Location& from,
    const Location& to) const
{
    const auto cached = _trees.find(to.position_3d());
    if(cached == _trees.end()) {
        throw JupedsimInternalError("No shortest path tree cached for this target.");
    }
    // Querying a built tree changes nothing in it, though CGAL does not declare it const.
    return orientation_along(from, *cached->second);
}
