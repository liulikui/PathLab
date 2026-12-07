#include "demo.h"
#include "pathlab/pathlab.hpp"
#include "../src/hierarchy_path.hpp"
#include "../src/navigation_query.hpp"

#include <algorithm>
#include <charconv>
#include <chrono>
#include <iostream>
#include <set>
#include <stdexcept>
#include <string>

using namespace pathlab;

namespace {

void json_memory(std::ostream& output) {
    output << ",\"memory\":[";
    bool first = true;
    for (const auto& row : memory_usage()) {
        if (!first) output << ',';
        first = false;
        output << '[' << row.bytes << ',' << row.peak_bytes << ',' << row.blocks << ',' << row.allocations << ']';
    }
    output << ']';
}

template<class Integer>
void append_integer(std::string& json, Integer value) {
    char buffer[24];
    const auto end = std::to_chars(buffer, buffer + sizeof(buffer), value).ptr;
    json.append(buffer, end);
}

void append_milliseconds(std::string& json, std::uint64_t ns) {
    char buffer[32];
    const auto end = std::to_chars(buffer, buffer + sizeof(buffer), ns / 1000000.0,
                                   std::chars_format::general, 6).ptr;
    json.append(buffer, end);
}

void append_point(std::string& json, Point point) {
    json += "{\"x\":";
    append_integer(json, point.x);
    json += ",\"y\":";
    append_integer(json, point.y);
    json += ",\"z\":";
    append_integer(json, point.z);
    json += '}';
}

void json_navigation(std::ostream& output, const Squad& squad) {
    output << ",\"navigation\":{";
    bool first = true;
    std::set<std::pair<Layer, int>> profiles;
    for (const auto& state : squad.units()) {
        const auto& unit = state.unit;
        const int side = unit.footprint_side ? unit.footprint_side : 2 * unit.radius + 1;
        if (!profiles.emplace(unit.layer, side).second) continue;
        const auto markers = squad.navigation_markers(unit.layer, side);
        if (markers.nodes.empty()) continue;
        if (!first) output << ',';
        first = false;
        output << '"' << (unit.layer == Layer::air ? "air" : "ground") << side << "\":{\"nodes\":[";
        for (std::size_t i = 0; i < markers.nodes.size(); ++i) output << (i ? "," : "") << markers.nodes[i];
        output << "],\"crossings\":[";
        for (std::size_t i = 0; i < markers.crossings.size(); ++i) output << (i ? "," : "") << markers.crossings[i];
        output << "]}";
    }
    output << '}';
}

class Demo {
public:
    Demo(std::istream& input, std::ostream& output) : input_(input), output_(output) {}
    void run();
    struct Edit { int tick, key; bool active; };
    struct RtsSetup {
        std::unique_ptr<RtsMap> map;
        Point goal;
        std::vector<Unit> units;
        RtsOptions options;
        int replay_limit = 100000;
    };
    RtsSetup read_rts_setup(int width, int height, bool interactive, bool large, bool extended, bool live = false);
    static bool change_rts_tile(RtsMap& map, const Squad& squad, Cell id, int bits);
    int read(int min, int max);
    Point read_point(const Grid& grid);
    static void edit_building(RtsMap& map, const Edit& edit);
    using MotionSample = std::pair<unsigned, std::vector<Point>>;
    void json_frame(const Squad& squad, const std::vector<std::int32_t>& relocated = {},
                    const std::vector<MotionSample>& motion = {});
    void json_performance(const Squad& squad);

private:
    std::istream& input_;
    std::ostream& output_;
    std::string json_buffer_;
    void json_point(Point point);
    template<class Range, class Write> void json_array(const Range& values, Write write);
    void grid_demo(int width, int height);
    void grid_2d_demo(int width, int height, bool binary, bool clearance, bool composed);
    void read_grid_bitmap(Grid& grid, bool binary);
    void multi_agent_demo(int width, int height);
    void avoidance_demo(int width, int height);
    void grid_search(const Grid& grid, int algorithm, Point start, Point goal, const HierarchyOptions& settings,
                     int budget, std::size_t trace_limit, int side = 1, RtsSpace space = RtsSpace::automatic);
    void rts_demo(int width, int height, bool interactive, bool large = false, bool extended = false);
};

int Demo::read(int min, int max) {
    int value = 0;
    if (!(input_ >> value) || value < min || value > max) throw std::invalid_argument("Invalid demo input");
    return value;
}

Point Demo::read_point(const Grid& grid) {
    return {read(0, grid.width() - 1), read(0, grid.height() - 1), read(0, grid.depth() - 1)};
}

void Demo::json_point(Point point) {
    output_ << "{\"x\":" << point.x << ",\"y\":" << point.y << ",\"z\":" << point.z << '}';
}

template<class Range, class Write>
void Demo::json_array(const Range& values, Write write) {
    output_ << '[';
    auto separator = "";
    for (const auto& value : values) {
        output_ << separator;
        write(value);
        separator = ",";
    }
    output_ << ']';
}

void Demo::grid_demo(int width, int height) {
    const int depth = read(1, 16);
    Grid grid(width, height, depth);
    const auto algorithm = read(0, 5);
    const auto start = read_point(grid), goal = read_point(grid);
    const int count = read(0, grid.size());
    for (int i = 0; i < count; ++i) grid.set_blocked(grid.point(read(0, grid.size() - 1)));
    grid_search(grid, algorithm, start, goal, HierarchyOptions{8}, 0, 25000);
}

void Demo::grid_2d_demo(int width, int height, bool binary, bool clearance, bool composed) {
    if ((width & (width - 1)) || (height & (height - 1))) {
        throw std::invalid_argument("2D dimensions must be powers of two");
    }
    Grid grid(width, height);
    const int algorithm = read(0, 15);
    const auto start = read_point(grid), goal = read_point(grid);
    const HierarchyOptions settings{read(4, 64), static_cast<HpaPortals>(read(0, 2)),
        read(2, 64), read(2, 64), static_cast<MmaRepresentative>(read(0, 1)), static_cast<MmaCrossing>(read(0, 1))};
    const int budget = read(0, 67108864);
    const int trace = read(0, 100000);
    const int side = clearance ? read(1, 7) : 1;
    const auto space = composed ? static_cast<RtsSpace>(read(0, 3)) : RtsSpace::automatic;
    read_grid_bitmap(grid, binary);
    if (space != RtsSpace::automatic) {
        grid_search(grid, algorithm, start, goal, settings, budget, trace, side, space);
        return;
    }
    if (algorithm == 13) grid_search(grid, algorithm, start, goal, settings, budget, trace, side);
    else if (side > 1) grid_search(grid.with_footprint(side), algorithm, start, goal, settings, budget, trace);
    else grid_search(grid, algorithm, start, goal, settings, budget, trace);
}

void Demo::read_grid_bitmap(Grid& grid, bool binary) {
    // Four consecutive cells are encoded in each hex digit, with cell zero in its low bit.
    auto nibble = [](char c) -> int {
        if (c >= '0' && c <= '9') return c - '0';
        if (c >= 'a' && c <= 'f') return c - 'a' + 10;
        throw std::invalid_argument("Invalid obstacle bitmap");
    };
    if (input_.get() != ' ') throw std::invalid_argument("Missing obstacle bitmap");
    std::array<char, 4096> chunk;
    const int cells_per_byte = binary ? 8 : 4;
    const int digits = (grid.size() + cells_per_byte - 1) / cells_per_byte;
    for (int first = 0; first < digits; first += static_cast<int>(chunk.size())) {
        const auto count = std::min(digits - first, static_cast<int>(chunk.size()));
        if (!input_.read(chunk.data(), count)) throw std::invalid_argument("Incomplete obstacle bitmap");
        for (int i = 0; i < count; ++i) {
            const int value = binary ? static_cast<unsigned char>(chunk[i]) : nibble(chunk[i]);
            if (!value) continue;
            const auto offset = (first + i) * cells_per_byte;
            for (int bit = 0; bit < cells_per_byte && offset + bit < grid.size(); ++bit) {
                if (value & (1 << bit)) grid.set_blocked(grid.point(offset + bit));
            }
        }
    }
}

void Demo::grid_search(const Grid& grid, int algorithm, Point start, Point goal, const HierarchyOptions& settings,
                       int budget, std::size_t trace_limit, int side, RtsSpace space) {
    using Clock = std::chrono::steady_clock;
    auto elapsed = [](Clock::time_point from) {
        return std::chrono::duration<double, std::milli>(Clock::now() - from).count();
    };
    std::vector<Event> events;
    bool trace_truncated = false;
    const bool scan_trace = algorithm == 2 && trace_limit && grid.size() <= 1024 * 1024;
    std::function<void(const Event&)> trace;
    if (trace_limit) trace = [&](const Event& event) {
        if (events.size() < trace_limit) events.push_back(event);
        else trace_truncated = true;
    };
    std::optional<Hierarchy> index;
    std::optional<JpsPlus> jump_index;
    std::optional<CompressedPathDatabase> cpd;
    std::optional<ContractionHierarchy> contraction;
    std::optional<SubgoalGraph> subgoals;
    std::optional<AnnotatedHierarchy> annotated;
    std::optional<NavigationMesh> mesh;
    std::optional<ContinuousRoute> angular;
    const auto build_begin = Clock::now();
    double build_ms = 0;
    std::optional<Grid> clearance;
    if (space != RtsSpace::automatic) {
        clearance.emplace(side > 1 ? grid.with_footprint(side) : grid);
        index.emplace(*clearance, space == RtsSpace::mma ? Abstraction::mma : Abstraction::hpa, settings);
        if (space == RtsSpace::haa) annotated.emplace(grid, std::vector<int>{side}, settings);
    } else if (algorithm == 4 || algorithm == 5) {
        index.emplace(grid, algorithm == 4 ? Abstraction::hpa : Abstraction::mma, settings);
    } else if (algorithm == 7) jump_index.emplace(grid);
    else if (algorithm == 10) {
        cpd.emplace(grid, 1);
        cpd->prepare(goal);
    } else if (algorithm == 11) contraction.emplace(grid);
    else if (algorithm == 12) subgoals.emplace(grid);
    else if (algorithm == 13) annotated.emplace(grid, std::vector<int>{1, 2, 3, 4, 5, 6, 7}, settings);
    else if (algorithm == 14 || algorithm == 15) mesh.emplace(NavigationMesh::from_grid(grid, algorithm == 15));
    if (index || jump_index || cpd || contraction || subgoals || annotated || mesh) build_ms = elapsed(build_begin);
    const auto query_begin = Clock::now();
    const auto cap = static_cast<std::uint64_t>(budget);
    const SearchOptions options{static_cast<Algorithm>(algorithm >= 6 ? algorithm - 2 : algorithm), cap, trace, scan_trace};
    SearchResult result;
    if (clearance && !annotated && algorithm == 0) result = index->find(start, goal, cap, trace);
    else if (clearance) {
        const auto plan = annotated ? annotated->plan(start, goal, side, cap, trace) : index->plan(start, goal, cap, trace);
        result.status = plan.status;
        result.stats = plan.stats;
        if (plan.status == SearchStatus::found) {
            result.path.push_back(start);
            result.cost = 0;
            auto from = start;
            const int span = settings.sector_size;
            for (std::size_t stage = 0; stage < plan.waypoints.size();) {
                SearchResult part;
                if (!annotated && stage + 1 < plan.waypoints.size()) {
                    const detail::SectorWindow window(*clearance, *clearance, from, span);
                    if (detail::append_portal_shortcut(window, plan.waypoints, stage, cap, result,
                        [&](Point a, Point b) { return detail::grid_step(*clearance, nullptr, a, b); })) {
                        from = result.path.back();
                        continue;
                    }
                }
                const auto to = plan.waypoints[stage++];
                if (from.x / span == to.x / span && from.y / span == to.y / span) {
                    const Point origin{from.x / span * span, from.y / span * span};
                    Grid crop(std::min(span, grid.width() - origin.x), std::min(span, grid.height() - origin.y));
                    for (int y = 0; y < crop.height(); ++y) for (int x = 0; x < crop.width(); ++x) {
                        if (!clearance->open(grid.id({origin.x + x, origin.y + y}))) crop.set_blocked({x, y});
                    }
                    try {
                        part = detail::refine_sector(crop, {from.x - origin.x, from.y - origin.y},
                            {to.x - origin.x, to.y - origin.y}, static_cast<RtsAlgorithm>(algorithm < 6 ? algorithm : algorithm + 1),
                            {Algorithm::astar, 4096});
                        for (auto& point : part.path) { point.x += origin.x; point.y += origin.y; }
                    } catch (const std::length_error&) {
                        // Dense local indexes use the hierarchy's bounded refinement.
                    }
                }
                if (part.status != SearchStatus::found) part = index->refine(from, to);
                if (part.status != SearchStatus::found) { result = {}; break; }
                result.path.insert(result.path.end(), part.path.begin() + 1, part.path.end());
                result.cost += part.cost;
                result.stats.expanded += part.stats.expanded;
                from = to;
            }
            result.stats.refined = result.path.size();
            if (trace) for (const auto point : result.path) trace({EventType::refine, grid.id(point)});
        }
    } else if (index) result = index->find(start, goal, cap, trace);
    else if (jump_index) result = jump_index->find(start, goal, options);
    else if (cpd) result = cpd->find(start, goal, options);
    else if (contraction) result = contraction->find(start, goal, options);
    else if (subgoals) result = subgoals->find(start, goal, options);
    else if (annotated) result = annotated->find(start, goal, side, options);
    else if (mesh) {
        if (grid.open(grid.id(start)) && grid.open(grid.id(goal))) {
            const auto budget = cap ? cap : 100000;
            angular = mesh->find({start.x + .5, start.y + .5}, {goal.x + .5, goal.y + .5}, budget,
                [&](NavigationPoint point) {
                    if (!trace) return;
                    const auto cell = grid.id({static_cast<int>(point.x), static_cast<int>(point.y)});
                    if (cell != no_cell) trace({EventType::expand, cell});
                });
            result.status = angular->status;
            result.stats.expanded = angular->expanded;
        }
    }
    else result = search(grid, start, goal, options);
    const auto query_ms = elapsed(query_begin);
    const bool field_visible = !result.next.empty() && grid.size() <= 65536;
    // Path playback only needs endpoints of straight runs, while the result retains the real step count.
    std::vector<Point> drawn_path;
    auto same_direction = [](Point a, Point b, Point c) {
        return b.x - a.x == c.x - b.x && b.y - a.y == c.y - b.y && b.z - a.z == c.z - b.z;
    };
    constexpr std::size_t max_vertices = 100000;
    bool path_truncated = false;
    for (std::size_t i = 0; i < result.path.size(); ++i) {
        if (i && i + 1 < result.path.size() && same_direction(result.path[i - 1], result.path[i], result.path[i + 1])) continue;
        if (drawn_path.size() == max_vertices) { path_truncated = true; break; }
        drawn_path.push_back(result.path[i]);
    }
    output_ << "{\"events\":";
    json_array(events, [this](Event event) {
        constexpr const char* names[]{"discover", "expand", "scan", "jump", "abstract_discover", "abstract_expand", "refine"};
        output_ << "{\"type\":\"" << names[static_cast<int>(event.type)] << "\",\"id\":" << event.cell << '}';
    });
    output_ << ",\"result\":{\"found\":" << (result.status == SearchStatus::found ? "true" : "false") << ",\"cost\":";
    if (result.cost == infinite_cost) output_ << "null";
    else output_ << result.cost;
    output_ << ",\"budgetExhausted\":" << (result.status == SearchStatus::budget_exhausted ? "true" : "false")
            << ",\"steps\":" << (angular && !angular->path.empty() ? angular->path.size() - 1 :
                result.path.empty() ? 0 : result.path.size() - 1)
            << ",\"traceTruncated\":" << (trace_truncated ? "true" : "false")
            << ",\"pathTruncated\":" << (path_truncated ? "true" : "false")
            << ",\"scanTrace\":" << (scan_trace ? "true" : "false")
            << ",\"fieldOmitted\":" << (!field_visible && !result.next.empty() ? "true" : "false")
            << ",\"buildMs\":" << build_ms << ",\"queryMs\":" << query_ms
            << ",\"length\":";
    if (angular && angular->status == SearchStatus::found) output_ << angular->length;
    else output_ << "null";
    output_ << ",\"nodes\":" << (annotated ? annotated->node_count() : index ? index->node_count() : mesh ? mesh->polygon_count() : 0)
            << ",\"edges\":" << (annotated ? annotated->edge_count() : index ? index->edge_count() : 0)
            << ",\"stats\":{\"expanded\":" << result.stats.expanded << ",\"scanned\":" << result.stats.scanned
            << ",\"jumps\":" << result.stats.jumps << ",\"abstract\":" << result.stats.abstract_expanded
            << ",\"refined\":" << result.stats.refined << "},\"path\":";
    if (angular) json_array(angular->path, [this](NavigationPoint p) {
        output_ << "{\"x\":" << (p.x - .5) << ",\"y\":" << (p.y - .5) << ",\"z\":0}";
    });
    else json_array(drawn_path, [this](Point p) { json_point(p); });
    output_ << ",\"field\":";
    if (!field_visible) output_ << "null";
    else {
        output_ << "{\"next\":";
        json_array(result.next, [this](Cell cell) { output_ << cell; });
        output_ << '}';
    }
    output_ << '}';
    json_memory(output_);
    output_ << '}';
}

void Demo::multi_agent_demo(int width, int height) {
    Grid grid(width, height);
    const auto algorithm = static_cast<MultiAgentAlgorithm>(read(0, 2));
    const auto count = read(1, 16);
    std::vector<MultiAgentRequest> agents;
    for (int i = 0; i < count; ++i) agents.push_back({read_point(grid), read_point(grid), read(1, 7)});
    read_grid_bitmap(grid, true);
    const auto result = plan_agents(grid, agents, {algorithm});
    output_ << "{\"frames\":[";
    for (std::size_t frame = 0; frame < result.frames.size(); ++frame) {
        if (frame) output_ << ',';
        output_ << "{\"tick\":" << frame << ",\"units\":[";
        for (std::size_t i = 0; i < agents.size(); ++i) {
            if (i) output_ << ',';
            output_ << "{\"id\":" << i + 1 << ",\"layer\":\"ground\",\"side\":" << agents[i].footprint_side << ",\"position\":";
            json_point(result.frames[frame][i]);
            output_ << ",\"goal\":";
            json_point(agents[i].goal);
            output_ << ",\"path\":[]}";
        }
        output_ << "]}";
    }
    output_ << "],\"result\":{\"found\":" << (result.status == SearchStatus::found ? "true" : "false")
            << ",\"budgetExhausted\":" << (result.status == SearchStatus::budget_exhausted ? "true" : "false")
            << ",\"iterations\":" << result.iterations << ",\"assignments\":" << result.assignments << '}';
    json_memory(output_);
    output_ << '}';
}

void Demo::avoidance_demo(int width, int height) {
    const RtsMap map(width, height);
    const auto& grid = map.grid();
    RtsOptions options;
    options.movement = static_cast<RtsMovement>(read(0, static_cast<int>(RtsMovement::reservation)));
    options.shared_unit_occupancy = true;
    const auto count = read(1, 16);
    std::vector<Unit> units;
    std::vector<Point> goals;
    for (int i = 0; i < count; ++i) {
        const auto start = read_point(grid);
        goals.push_back(read_point(grid));
        units.push_back({i + 1, start, Layer::ground, 0, read(1, 7)});
    }
    input_ >> std::ws;
    if (input_.peek() != std::char_traits<char>::eof()) {
        options.algorithm = static_cast<RtsAlgorithm>(read(0, static_cast<int>(RtsAlgorithm::polyanya)));
        options.hierarchy = {read(4, 64), static_cast<HpaPortals>(read(0, 2)), read(2, 64), read(2, 64),
                             static_cast<MmaRepresentative>(read(0, 1)), static_cast<MmaCrossing>(read(0, 1))};
        options.max_expanded = read(0, 67108864);
        options.space = static_cast<RtsSpace>(read(0, 3));
    }
    const auto began = std::chrono::steady_clock::now();
    Squad squad(map, units, options);
    for (std::size_t i = 0; i < units.size(); ++i) {
        if (grid.id(units[i].position) != grid.id(goals[i])) squad.command(goals[i], {units[i].id});
    }
    const auto arrived = [&](const UnitState& state) {
        return state.goal && grid.id(state.unit.position) == grid.id(*state.goal);
    };
    const auto finished = [&] {
        return std::all_of(squad.units().begin(), squad.units().end(), [&](const UnitState& state) {
            return !state.target || arrived(state);
        });
    };
    constexpr unsigned frame_limit = 320;
    unsigned idle = 0, pushes = 0;
    output_ << "{\"frames\":[";
    json_frame(squad);
    while (squad.tick() < frame_limit && !finished() && idle < 16) {
        std::array<Cell, 16> before{};
        for (const auto& state : squad.units()) before[state.unit.id - 1] = grid.id(state.unit.position);
        squad.step();
        const auto moved = std::any_of(squad.units().begin(), squad.units().end(), [&](const UnitState& state) {
            return before[state.unit.id - 1] != grid.id(state.unit.position);
        });
        idle = moved || squad.has_pending_work() ? 0 : idle + 1;
        pushes += static_cast<unsigned>(std::count_if(squad.units().begin(), squad.units().end(),
            [](const UnitState& state) { return state.pushed_by.has_value(); }));
        output_ << ',';
        json_frame(squad);
    }
    const auto ordered = std::count_if(squad.units().begin(), squad.units().end(), [](const UnitState& state) {
        return state.target.has_value();
    });
    const auto elapsed = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - began).count();
    output_ << "],\"result\":{\"found\":" << (finished() ? "true" : "false")
            << ",\"stalled\":" << (idle >= 16 ? "true" : "false")
            << ",\"ordered\":" << ordered << ",\"pushes\":" << pushes << ",\"queryMs\":" << elapsed << '}';
    json_memory(output_);
    output_ << '}';
}


void Demo::edit_building(RtsMap& map, const Edit& edit) {
    if (!edit.active) {
        map.remove_footprint(edit.key);
        return;
    }
    const auto p = map.grid().point(edit.key);
    map.set_footprint(edit.key, {p, {p.x + 1, p.y}, {p.x, p.y + 1}, {p.x + 1, p.y + 1}});
}

void Demo::json_frame(const Squad& squad, const std::vector<std::int32_t>& relocated,
                      const std::vector<MotionSample>& motion) {
    auto& json = json_buffer_;
    json = "{\"tick\":";
    append_integer(json, squad.tick());
    json += ",\"units\":[";
    const char* separator = "";
    for (const auto& state : squad.units()) {
        const auto& unit = state.unit;
        json += separator;
        separator = ",";
        json += "{\"id\":";
        append_integer(json, unit.id);
        json += unit.layer == Layer::air ? ",\"layer\":\"air\"" : ",\"layer\":\"ground\"";
        json += ",\"radius\":";
        append_integer(json, unit.radius);
        json += ",\"side\":";
        append_integer(json, unit.footprint_side ? unit.footprint_side : unit.radius * 2 + 1);
        if (unit.move_speed != 1) {
            json += ",\"moveSpeed\":";
            append_integer(json, unit.move_speed);
        }
        json += ",\"position\":";
        append_point(json, unit.position);
        if (state.pushed_by) {
            json += ",\"pushedBy\":";
            append_integer(json, *state.pushed_by);
        }
        json += ",\"goal\":";
        if (state.goal) append_point(json, *state.goal);
        else json += "null";
        json += ",\"target\":";
        if (state.target) append_point(json, *state.target);
        else json += "null";
        if (state.target_redirected) json += ",\"targetRedirected\":true";
        json += ",\"path\":[";
        for (std::size_t i = 0; i < std::min<std::size_t>(8, state.path.size()); ++i) {
            if (i) json += ',';
            append_point(json, state.path[i]);
        }
        json += "]}";
    }
    json += ']';
    if (!relocated.empty()) {
        json += ",\"relocated\":[";
        for (std::size_t i = 0; i < relocated.size(); ++i) {
            if (i) json += ',';
            append_integer(json, relocated[i]);
        }
        json += ']';
    }
    if (!motion.empty()) {
        json += ",\"substeps\":[";
        for (std::size_t sample = 0; sample < motion.size(); ++sample) {
            if (sample) json += ',';
            const auto& [time, positions] = motion[sample];
            json += '[';
            append_integer(json, time);
            json += ",[";
            for (std::size_t i = 0; i < positions.size(); ++i) {
                if (i) json += ',';
                json += '[';
                append_integer(json, positions[i].x);
                json += ',';
                append_integer(json, positions[i].y);
                json += ']';
            }
            json += "]]";
        }
        json += ']';
    }
    json += '}';
    output_ << json;
}

Demo::RtsSetup Demo::read_rts_setup(int width, int height, bool interactive, bool large, bool extended, bool live) {
    if (interactive && ((width & (width - 1)) || (height & (height - 1)))) {
        throw std::invalid_argument("RTS dimensions must be powers of two");
    }
    RtsSetup setup;
    setup.map = std::make_unique<RtsMap>(width, height);
    auto& map = *setup.map;
    const auto& grid = map.grid();
    setup.goal = read_point(grid);
    if (large) {
        if (input_.get() != ' ') throw std::invalid_argument("Missing RTS tile data");
        std::array<char, 4096> bytes;
        for (Cell start = 0; start < grid.size(); start += static_cast<Cell>(bytes.size())) {
            const auto count = std::min(grid.size() - start, static_cast<Cell>(bytes.size()));
            if (!input_.read(bytes.data(), count)) throw std::invalid_argument("Incomplete RTS tile data");
            for (int i = 0; i < count; ++i) {
                const auto bits = static_cast<unsigned char>(bytes[i]);
                if (bits) map.set_tile(grid.point(start + i), {static_cast<std::uint8_t>(bits & 1),
                    bool(bits & 2), bool(bits & 4), bool(bits & 8)});
            }
        }
    } else for (Cell id = 0; id < grid.size(); ++id) {
        const int bits = read(0, 2047);
        map.set_tile(grid.point(id), {static_cast<std::uint8_t>(bits & 255), bool(bits & 256),
                                      bool(bits & 512), bool(bits & 1024)});
    }
    int count = read(0, grid.size());
    for (int i = 0; i < count; ++i) edit_building(map, {0, read(0, grid.size() - 1), true});
    count = read(1, live ? grid.size() : 16);
    for (int i = 0; i < count; ++i) {
        const auto position = read_point(grid);
        const auto layer = static_cast<Layer>(read(0, 1));
        const auto size = large ? read(1, 7) : read(0, 8);
        setup.units.push_back({i + 1, position, layer, large ? 0 : size, large ? size : 0});
    }
    auto& options = setup.options;
    options.incremental_hierarchy = extended;
    options.shared_unit_occupancy = extended;
    options.profile_timeline = extended;
    if (interactive) {
        options.algorithm = static_cast<RtsAlgorithm>(read(0, static_cast<int>(RtsAlgorithm::polyanya)));
        options.hierarchy = {read(4, 64), static_cast<HpaPortals>(read(0, 2)), read(2, 64), read(2, 64),
                             static_cast<MmaRepresentative>(read(0, 1)), static_cast<MmaCrossing>(read(0, 1))};
        if (large) {
            options.max_expanded = read(0, 67108864);
            setup.replay_limit = read(0, 100000);
        }
    }
    return setup;
}

bool Demo::change_rts_tile(RtsMap& map, const Squad& squad, Cell id, int bits) {
    for (const auto& state : squad.units()) {
        if (!(bits & (state.unit.layer == Layer::air ? 8 : 4))) continue;
        const auto side = state.unit.footprint_side ? state.unit.footprint_side : 2 * state.unit.radius + 1;
        const auto cells = map.footprint_cells_side(state.unit.position, side);
        if (std::find(cells.begin(), cells.end(), id) != cells.end()) return false;
    }
    map.set_tile(map.grid().point(id),
                 {static_cast<std::uint8_t>(bits & 1), bool(bits & 2), bool(bits & 4), bool(bits & 8)});
    return true;
}

void Demo::rts_demo(int width, int height, bool interactive, bool large, bool extended) {
    auto setup = read_rts_setup(width, height, interactive, large, extended);
    auto& [storage, goal, units, options, replay_limit] = setup;
    auto& map = *storage;
    const auto& grid = map.grid();
    int count = read(0, 4096);
    std::vector<Edit> edits;
    for (int i = 0; i < count; ++i) edits.push_back({read(0, large ? 50000 : 1500), read(0, grid.size() - 1), read(0, 1) != 0});
    std::stable_sort(edits.begin(), edits.end(), [](const Edit& a, const Edit& b) { return a.tick < b.tick; });
    struct Move { int tick; Point target; std::vector<std::int32_t> selected; };
    std::vector<Move> moves;
    if (interactive) {
        count = read(0, 512);
        for (int i = 0; i < count; ++i) {
            Move move{read(0, large ? 50000 : 1500), read_point(grid), {}};
            const auto mask = read(1, (1 << units.size()) - 1);
            for (std::size_t unit = 0; unit < units.size(); ++unit) if (mask & (1 << unit)) move.selected.push_back(units[unit].id);
            moves.push_back(std::move(move));
        }
        std::stable_sort(moves.begin(), moves.end(), [](const Move& a, const Move& b) { return a.tick < b.tick; });
    }
    struct Change { int index, tick, kind, id, value; };
    std::vector<Change> changes;
    if (extended) {
        count = read(0, 20000);
        for (int i = 0; i < count; ++i) {
            const auto tick = read(0, 50000), kind = read(0, 1);
            const auto id = kind ? read(1, static_cast<int>(units.size())) : read(0, grid.size() - 1);
            const auto value = kind ? read(1, 7) : read(0, 15);
            changes.push_back({i, tick, kind, id, value});
        }
        std::stable_sort(changes.begin(), changes.end(), [](const Change& a, const Change& b) { return a.tick < b.tick; });
    }
    Squad squad(map, std::move(units), options);
    if (!interactive) squad.command(goal);
    output_ << "{\"frames\":[";
    json_frame(squad);
    auto edit = edits.begin();
    auto move = moves.begin();
    auto change = changes.begin();
    std::vector<int> rejected;
    int idle = 0;
    const int last = std::max({edits.empty() ? 0 : edits.back().tick, moves.empty() ? 0 : moves.back().tick,
                              changes.empty() ? 0 : changes.back().tick});
    const int allowance = large ? std::max(250, 3 * std::max(width, height)) : 250;
    for (int tick = 0; tick < last + allowance && (!interactive || !moves.empty() || !edits.empty() || !changes.empty()); ++tick) {
        while (edit != edits.end() && edit->tick == tick) edit_building(map, *edit++);
        while (change != changes.end() && change->tick == tick) {
            const auto [index, at, kind, id, bits] = *change++;
            if (kind) {
                if (!squad.set_unit_footprint(id, bits)) rejected.push_back(index);
            } else if (!change_rts_tile(map, squad, id, bits)) rejected.push_back(index);
        }
        while (move != moves.end() && move->tick == tick) {
            squad.command(move->target, move->selected);
            idle = 0;
            ++move;
        }
        std::vector<Cell> before;
        for (const auto& state : squad.units()) before.push_back(grid.id(state.unit.position));
        squad.step();
        bool moved = false, reached = true;
        for (std::size_t i = 0; i < before.size(); ++i) {
            const auto& state = squad.units()[i];
            const auto cell = grid.id(state.unit.position);
            moved |= cell != before[i];
            reached &= !state.target || (state.goal && grid.id(*state.goal) == cell);
        }
        idle = moved || squad.has_pending_work() ? 0 : idle + 1;
        const bool done = (edit == edits.end() && move == moves.end() && change == changes.end() && (reached || idle >= 8)) ||
                          tick + 1 == last + allowance;
        if (tick < replay_limit || done) {
            output_ << ',';
            json_frame(squad);
        }
        if (done) break;
    }
    output_ << "],\"rejectedChanges\":";
    json_array(rejected, [this](int id) { output_ << id; });
    output_ << ",\"performance\":";
    json_performance(squad);
    json_memory(output_);
    output_ << '}';
}

void Demo::json_performance(const Squad& squad) {
    auto& json = json_buffer_;
    json = '[';
    const char* unit_separator = "";
    for (const auto& state : squad.units()) {
        json += unit_separator;
        unit_separator = ",";
        json += "{\"id\":";
        append_integer(json, state.unit.id);
        json += ",\"calls\":[";
        const char* separator = "";
        for (const auto& [name, total] : state.performance) {
            json += separator;
            separator = ",";
            json += "{\"api\":\"";
            json += name;
            json += "\",\"count\":";
            append_integer(json, total.calls);
            json += ",\"ms\":";
            append_milliseconds(json, total.elapsed_ns);
            json += '}';
        }
        json += "],\"apis\":[";
        separator = "";
        for (const auto& api : state.profile_apis) {
            json += separator;
            separator = ",";
            json += '"';
            json += api;
            json += '"';
        }
        json += "],\"samples\":[";
        separator = "";
        for (const auto& sample : state.profile_timeline) {
            json += separator;
            separator = ",";
            json += '[';
            append_integer(json, sample.tick);
            json += ',';
            append_milliseconds(json, sample.total.elapsed_ns);
            json += ',';
            append_integer(json, sample.total.calls);
            for (const auto& call : sample.calls) {
                json += ',';
                append_integer(json, call.api);
                json += ',';
                append_integer(json, call.total.calls);
                json += ',';
                append_integer(json, call.total.elapsed_ns);
            }
            json += ']';
        }
        json += "]}";
    }
    json += ']';
    output_ << json;
}

void Demo::run() {
    const auto mode = read(0, 10);
    const int limit = mode == 9 ? 128 : mode == 1 || mode == 4 || mode == 0 ? 64 : 4096;
    const auto width = read(1, limit), height = read(1, limit);
    if (mode == 9) avoidance_demo(width, height);
    else if (mode == 8) multi_agent_demo(width, height);
    else if (mode == 0) grid_demo(width, height);
    else if (mode == 1 || mode == 4 || mode == 6 || mode == 7) rts_demo(width, height, mode != 1, mode >= 6, mode == 7);
    else grid_2d_demo(width, height, mode >= 3, mode == 5 || mode == 10, mode == 10);
}

} // namespace

void pathlab_demo(std::istream& input, std::ostream& output) {
    Demo(input, output).run();
}

std::vector<std::int32_t> read_rts_unit_ids(std::istream& input, int units) {
    int count;
    if (!(input >> count) || count < 1 || count > units) throw std::invalid_argument("Invalid RTS unit count");
    std::vector<std::int32_t> ids;
    for (int i = 0; i < count; ++i) {
        std::int32_t id;
        if (!(input >> id) || id < 1 || id > units) throw std::invalid_argument("Invalid RTS unit ID");
        ids.push_back(id);
    }
    std::sort(ids.begin(), ids.end());
    ids.erase(std::unique(ids.begin(), ids.end()), ids.end());
    return ids;
}

struct RtsSession::State {
    explicit State(Demo::RtsSetup setup)
        : map(std::move(setup.map)), squad(*map, std::move(setup.units), setup.options) {}
    std::unique_ptr<RtsMap> map;
    Squad squad;
    unsigned idle = 0;

    std::uint64_t hash() const noexcept {
        return squad.state_hash() ^ (std::uint64_t(idle) * 0x9e3779b97f4a7c15ULL);
    }

    bool active() const {
        if (idle >= 16) return false;
        const auto& grid = map->grid();
        return std::any_of(squad.units().begin(), squad.units().end(), [&](const auto& state) {
            return state.target && (!state.goal || grid.id(state.unit.position) != grid.id(*state.goal));
        });
    }
};

RtsSession::RtsSession(std::istream& input, std::ostream& output) {
    Demo io(input, output);
    const auto width = io.read(1, 4096), height = io.read(1, 4096);
    auto setup = io.read_rts_setup(width, height, true, true, true, true);
    input >> std::ws;
    if (input.peek() != std::char_traits<char>::eof()) {
        setup.options.movement = static_cast<RtsMovement>(io.read(0, static_cast<int>(RtsMovement::reservation)));
    }
    input >> std::ws;
    if (input.peek() != std::char_traits<char>::eof()) {
        setup.options.avoidance = static_cast<RtsAvoidance>(io.read(0, 5));
    }
    input >> std::ws;
    if (input.peek() != std::char_traits<char>::eof()) {
        setup.options.space = static_cast<RtsSpace>(io.read(0, 3));
    }
    input >> std::ws;
    if (input.peek() != std::char_traits<char>::eof()) {
        for (auto& unit : setup.units) unit.move_speed = io.read(1, 4);
    }
    state_ = std::make_unique<State>(std::move(setup));
    output << "{\"frames\":[";
    io.json_frame(state_->squad);
    output << "],\"performance\":[],\"active\":false,\"rejected\":[],\"hash\":\"" << state_->hash() << '"';
    json_navigation(output, state_->squad);
    json_memory(output);
    output << '}';
}

RtsSession::~RtsSession() = default;

int RtsSession::width() const noexcept { return state_->map->grid().width(); }
int RtsSession::height() const noexcept { return state_->map->grid().height(); }
int RtsSession::unit_count() const noexcept { return static_cast<int>(state_->squad.units().size()); }

void RtsSession::advance(std::istream& input, std::ostream& output, bool lockstep) {
    Demo io(input, output);
    auto& [map, squad, idle] = *state_;
    const auto& grid = map->grid();
    const int steps = io.read(0, 4), count = io.read(0, 20000);
    std::string response_mode;
    if (!lockstep && !count && steps) input >> response_mode;
    const auto revision = map->revision();
    struct Action { int type, id, value; std::vector<std::int32_t> units; };
    std::vector<Action> actions;
    for (int i = 0; i < count; ++i) {
        const auto type = io.read(0, 8);
        if (type == 6 && lockstep) throw std::invalid_argument("Cannot duplicate units in a room");
        if (type == 0 || type == 6 || type == 7) {
            const auto target = grid.id(io.read_point(grid));
            const auto unit_count = static_cast<int>(squad.units().size());
            const auto anchor = type == 0 ? 0 : io.read(1, unit_count);
            actions.push_back({type, target, anchor, read_rts_unit_ids(input, unit_count)});
            continue;
        }
        const auto id =
            (type == 3 || type == 8) ? io.read(1, static_cast<int>(squad.units().size())) : io.read(0, grid.size() - 1);
        const auto value =
            type == 1 ? io.read(0, 1) : type == 4 ? io.read(0, static_cast<int>(RtsMovement::reservation)) :
            type == 5 ? io.read(0, 5) : type == 2 ? io.read(0, 15) : io.read(1, type == 8 ? 4 : 7);
        actions.push_back({type, id, value, {}});
    }
    std::vector<std::size_t> rejected;
    std::vector<std::int32_t> copies;
    std::vector<std::int32_t> relocated;
    for (std::size_t i = 0; i < actions.size(); ++i) {
        const auto& [type, id, value, units] = actions[i];
        if (type == 0) {
            squad.command(grid.point(id), units);
        } else if (type == 6 || type == 7) {
            const auto placed = squad.place_units(grid.point(id), value, units, type == 6);
            if (placed.empty()) rejected.push_back(i);
            auto& changed = type == 6 ? copies : relocated;
            changed.insert(changed.end(), placed.begin(), placed.end());
        } else if (type == 1) {
            const auto p = grid.point(id);
            if (value && (p.x + 1 >= grid.width() || p.y + 1 >= grid.height() ||
                          std::any_of(squad.units().begin(), squad.units().end(), [&](const auto& state) {
                if (state.unit.layer == Layer::air) return false;
                const auto cells = map->footprint_cells_side(state.unit.position, state.unit.footprint_side);
                return std::any_of(cells.begin(), cells.end(), [&](Cell cell) {
                    const auto q = grid.point(cell);
                    return q.x >= p.x && q.x <= p.x + 1 && q.y >= p.y && q.y <= p.y + 1;
                });
            }))) rejected.push_back(i);
            else Demo::edit_building(*map, {0, id, value != 0});
        } else if (type == 4) {
            squad.set_movement_rule(static_cast<RtsMovement>(value));
        } else if (type == 5) {
            squad.set_avoidance(static_cast<RtsAvoidance>(value));
        } else if (type == 8) {
            if (!squad.set_unit_move_speed(id, value)) rejected.push_back(i);
        } else if (type == 2 ? !Demo::change_rts_tile(*map, squad, id, value) : !squad.set_unit_footprint(id, value)) {
            rejected.push_back(i);
        }
    }
    if (map->revision() != revision) squad.prepare_navigation();
    if (actions.size() > rejected.size()) idle = 0;
    output << "{\"frames\":[";
    bool wrote_frame = response_mode != "compact" || !state_->active();
    if (wrote_frame) io.json_frame(squad, relocated);
    std::vector<Cell> before(squad.units().size());
    std::vector<Demo::MotionSample> motion;
    const auto capture_motion = [&](unsigned time) {
        auto& positions = motion.emplace_back(time, std::vector<Point>{}).second;
        positions.reserve(squad.units().size());
        for (const auto& state : squad.units()) positions.push_back(state.unit.position);
    };
    for (int i = 0; i < steps && (lockstep || state_->active()); ++i) {
        for (std::size_t unit = 0; unit < before.size(); ++unit) before[unit] = grid.id(squad.units()[unit].unit.position);
        squad.step(capture_motion);
        const auto moved = !std::equal(before.begin(), before.end(), squad.units().begin(), [&](Cell cell, const auto& state) {
            return cell == grid.id(state.unit.position);
        });
        idle = moved || squad.has_pending_work() ? 0 : std::min(16u, idle + 1);
        if (wrote_frame) output << ',';
        io.json_frame(squad, {}, motion);
        motion.clear();
        wrote_frame = true;
    }
    output << "],\"active\":" << (state_->active() ? "true" : "false") << ",\"rejected\":[";
    for (std::size_t i = 0; i < rejected.size(); ++i) output << (i ? "," : "") << rejected[i];
    output << "],\"copies\":[";
    for (std::size_t i = 0; i < copies.size(); ++i) output << (i ? "," : "") << copies[i];
    output << "],\"performance\":";
    io.json_performance(squad);
    if (map->revision() != revision || std::any_of(actions.begin(), actions.end(),
            [](const auto& action) { return action.type == 3; })) json_navigation(output, squad);
    json_memory(output);
    if (lockstep) output << ",\"hash\":\"" << state_->hash() << "\"";
    output << '}';
    squad.clear_profile_timeline();
}
