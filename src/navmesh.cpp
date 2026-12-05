#include "pathlab/pathlab.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <stdexcept>

namespace pathlab {
namespace {
using P = NavigationPoint;
constexpr double epsilon = 1e-9;
constexpr auto no_index = std::numeric_limits<std::size_t>::max();
P minus(P a, P b) { return {a.x - b.x, a.y - b.y}; }
double cross(P a, P b) { return a.x * b.y - a.y * b.x; }
double dot(P a, P b) { return a.x * b.x + a.y * b.y; }
double distance(P a, P b) { return std::hypot(a.x - b.x, a.y - b.y); }
bool same(P a, P b) { return distance(a, b) <= epsilon; }

struct Interval {
    P a, b;
    P at(double t) const { return {a.x + t * (b.x - a.x), a.y + t * (b.y - a.y)}; }
};

// Clip a portal against the angular interval visible from the current root.
std::optional<std::pair<double, double>> visible(P root, Interval source, Interval portal) {
    auto a = minus(source.a, root), b = minus(source.b, root);
    const auto angle = cross(a, b);
    if (std::abs(angle) <= epsilon && dot(a, b) <= epsilon) return {{0, 1}};
    double begin = 0, end = 1;
    const auto clip = [&](P normal) {
        const double left = dot(normal, minus(portal.a, root)), right = dot(normal, minus(portal.b, root));
        if (left < -epsilon && right < -epsilon) return false;
        if (left < -epsilon) begin = std::max(begin, std::clamp(-left / (right - left), 0., 1.));
        if (right < -epsilon) end = std::min(end, std::clamp(-left / (right - left), 0., 1.));
        if (end + epsilon < begin) return false;
        end = std::max(begin, end);
        return true;
    };
    if (angle < 0) std::swap(a, b);
    if (!clip({-a.y, a.x}) || !clip({b.y, -b.x})) return {};
    if (std::abs(angle) <= epsilon && !clip(a)) return {};
    return {{begin, end}};
}

double distance_to(P p, Interval edge) {
    const auto delta = minus(edge.b, edge.a);
    const auto length = dot(delta, delta);
    return distance(p, length == 0 ? edge.a : edge.at(std::clamp(dot(minus(p, edge.a), delta) / length, 0., 1.)));
}
} // namespace

struct NavigationMesh::Implementation {
    struct Region {
        std::vector<P> outline;
        std::vector<std::size_t> portals;
        bool contains(P p) const {
            for (std::size_t i = 0; i < outline.size(); ++i) {
                if (cross(minus(outline[(i + 1) % outline.size()], outline[i]), minus(p, outline[i])) < -epsilon)
                    return false;
            }
            return true;
        }
    };
    struct Portal { Interval edge; std::size_t to; };
    std::vector<Region> regions;
    std::vector<Portal> portals;

    void link(std::size_t a, std::size_t b, Interval edge) {
        regions[a].portals.push_back(portals.size());
        portals.push_back({edge, b});
        regions[b].portals.push_back(portals.size());
        portals.push_back({edge, a});
    }

    ContinuousRoute find(P start, P goal, std::uint64_t budget, const std::function<void(P)>& report) const {
        ContinuousRoute result;
        if (!std::isfinite(start.x) || !std::isfinite(start.y) || !std::isfinite(goal.x) || !std::isfinite(goal.y))
            throw std::invalid_argument("Invalid navigation coordinates");
        struct State { P root; double g; std::size_t portal, parent; double lo, hi; };
        struct Span { double lo, hi, g; };
        using Key = std::tuple<std::size_t, double, double>;
        using Entry = std::pair<double, std::size_t>;
        std::map<Key, std::vector<Span>> seen;
        std::vector<State> states;
        std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> queue;
        std::vector<bool> goals;
        goals.reserve(regions.size());
        for (const auto& region : regions) goals.push_back(region.contains(goal));
        if (std::none_of(goals.begin(), goals.end(), [](bool value) { return value; })) return result;
        double best = std::numeric_limits<double>::infinity();
        std::size_t goal_parent = no_index;
        auto goal_root = start;
        const auto project = [&](std::size_t region, P root, double cost, std::size_t parent,
                                 std::size_t entry, const std::optional<Interval>& incoming) {
            if (goals[region] && (!incoming || visible(root, *incoming, {goal, goal}))) {
                const auto length = cost + distance(root, goal);
                if (length < best) {
                    best = length;
                    goal_parent = parent;
                    goal_root = root;
                }
            }
            for (const auto id : regions[region].portals) {
                if (entry != no_index && id == (entry ^ 1)) continue;
                const auto edge = portals[id].edge;
                const auto hit = incoming ? visible(root, *incoming, edge) : std::optional<std::pair<double, double>>{{0, 1}};
                if (!hit) continue;
                const auto [lo, hi] = *hit;
                const Interval section{edge.at(lo), edge.at(hi)};
                const auto lower = cost + std::max(distance(root, goal), distance_to(root, section) + distance_to(goal, section));
                if (lower >= best) continue;
                auto& spans = seen[{id, root.x, root.y}];
                const auto contains = [](Span outer, Span inner) {
                    return outer.g <= inner.g + epsilon && outer.lo <= inner.lo + epsilon && outer.hi >= inner.hi - epsilon;
                };
                const Span current{lo, hi, cost};
                if (std::any_of(spans.begin(), spans.end(), [&](Span old) { return contains(old, current); })) continue;
                spans.erase(std::remove_if(spans.begin(), spans.end(), [&](Span old) { return contains(current, old); }), spans.end());
                spans.push_back(current);
                queue.emplace(lower, states.size());
                states.push_back({root, cost, id, parent, lo, hi});
            }
        };
        for (std::size_t i = 0; i < regions.size(); ++i) {
            if (regions[i].contains(start)) project(i, start, 0, no_index, no_index, {});
        }
        while (!queue.empty() && queue.top().first < best) {
            if (budget && result.expanded == budget) {
                result.status = SearchStatus::budget_exhausted;
                return result;
            }
            const auto id = queue.top().second;
            queue.pop();
            ++result.expanded;
            const auto state = states[id];
            const auto& portal = portals[state.portal];
            const Interval interval{portal.edge.at(state.lo), portal.edge.at(state.hi)};
            if (report) report(interval.at(.5));
            project(portal.to, state.root, state.g, id, state.portal, interval);
            // Only full portal endpoints can be obstacle vertices. A clipped
            // endpoint instead continues the ray from the existing root.
            if (state.lo <= epsilon && !same(state.root, portal.edge.a)) {
                project(portal.to, portal.edge.a, state.g + distance(state.root, portal.edge.a), id, state.portal, {});
            }
            if (state.hi >= 1 - epsilon && !same(state.root, portal.edge.b)) {
                project(portal.to, portal.edge.b, state.g + distance(state.root, portal.edge.b), id, state.portal, {});
            }
        }
        if (!std::isfinite(best)) return result;
        result.status = SearchStatus::found;
        result.length = best;
        result.path.push_back(goal);
        const auto append = [&](P p) { if (!same(p, result.path.back())) result.path.push_back(p); };
        append(goal_root);
        for (auto at = goal_parent; at != no_index; at = states[at].parent) append(states[at].root);
        append(start);
        std::reverse(result.path.begin(), result.path.end());
        return result;
    }
};

NavigationMesh::NavigationMesh(const std::vector<P>& vertices, const std::vector<std::vector<std::size_t>>& polygons)
    : impl_(std::make_unique<Implementation>()) {
    using Pair = std::pair<std::size_t, std::size_t>;
    std::map<Pair, Pair> boundaries;
    for (auto outline : polygons) {
        if (outline.size() < 3) throw std::invalid_argument("Navigation polygons require at least three vertices");
        double area = 0;
        for (std::size_t i = 0; i < outline.size(); ++i) {
            const auto a = vertices.at(outline[i]), b = vertices.at(outline[(i + 1) % outline.size()]);
            if (!std::isfinite(a.x) || !std::isfinite(a.y) || same(a, b)) throw std::invalid_argument("Invalid polygon vertex");
            area += cross(a, b);
        }
        if (std::abs(area) <= epsilon) throw std::invalid_argument("Degenerate navigation polygon");
        if (area < 0) std::reverse(outline.begin(), outline.end());
        const auto id = impl_->regions.size();
        auto& region = impl_->regions.emplace_back();
        for (const auto vertex : outline) region.outline.push_back(vertices[vertex]);
        for (const auto vertex : region.outline) if (!region.contains(vertex))
            throw std::invalid_argument("Navigation polygons must be convex");
        for (std::size_t i = 0; i < outline.size(); ++i) {
            const auto a = outline[i], b = outline[(i + 1) % outline.size()];
            const auto [it, added] = boundaries.try_emplace(std::minmax(a, b), id, a);
            if (!added) {
                if (it->second.first == no_index || it->second.second == a)
                    throw std::invalid_argument("Navigation polygons have an invalid shared edge");
                impl_->link(it->second.first, id, {vertices[a], vertices[b]});
                it->second.first = no_index;
            }
        }
    }
}

NavigationMesh NavigationMesh::from_grid(const Grid& grid, bool merge_rows) {
    if (grid.depth() != 1) throw std::invalid_argument("Grid navigation mesh needs a 2D raster");
    auto mesh = std::make_unique<Implementation>();
    struct Run { int first, last; std::size_t region; };
    std::vector<Run> previous, current;
    for (int y = 0; y < grid.height(); ++y) {
        current.clear();
        std::size_t prior = 0;
        for (int x = 0; x < grid.width();) {
            if (!grid.open(grid.id({x, y}))) { ++x; continue; }
            const int first = x;
            do { ++x; } while (x < grid.width() && grid.open(grid.id({x, y})));
            while (prior < previous.size() && previous[prior].last <= first) ++prior;
            const double lo = first, hi = x, top = y, bottom = y + 1;
            std::size_t id;
            if (merge_rows && prior < previous.size() && previous[prior].first == first && previous[prior].last == x) {
                id = previous[prior].region;
                auto& outline = mesh->regions[id].outline;
                outline[2].y = outline[3].y = bottom;
            } else {
                id = mesh->regions.size();
                if (id == 524288) throw std::length_error("Navigation mesh region budget exhausted");
                mesh->regions.push_back({{{lo, top}, {hi, top}, {hi, bottom}, {lo, bottom}}, {}});
                for (auto i = prior; i < previous.size() && previous[i].first < x; ++i) {
                    const double a = std::max(previous[i].first, first), b = std::min(previous[i].last, x);
                    mesh->link(previous[i].region, id, {{a, top}, {b, top}});
                }
            }
            current.push_back({first, x, id});
        }
        previous.swap(current);
    }
    return NavigationMesh(std::move(mesh));
}

NavigationMesh::NavigationMesh(std::unique_ptr<Implementation> mesh) : impl_(std::move(mesh)) {}
NavigationMesh::~NavigationMesh() = default;
NavigationMesh::NavigationMesh(NavigationMesh&&) noexcept = default;
NavigationMesh& NavigationMesh::operator=(NavigationMesh&&) noexcept = default;
std::size_t NavigationMesh::polygon_count() const noexcept { return impl_->regions.size(); }
ContinuousRoute NavigationMesh::find(P start, P goal, std::uint64_t budget, const std::function<void(P)>& on_expand) const {
    return impl_->find(start, goal, budget, on_expand);
}

} // namespace pathlab
