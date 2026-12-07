// Copyright (c) 2026 liulikui (original author of PathLab)
// SPDX-License-Identifier: BSD-3-Clause

/**
 * @file pathlab.hpp
 * @brief PathLab 的 C++17 接口：离散网格、预处理索引、多单位规划、导航网格及 RTS 模拟。
 *
 * 二维格点使用 Point{x, y, 0}。查询返回后先检查 status；预算耗尽与确认不可达
 * 是两种结果。构造参数不合法或超出预处理资源上限时，相关接口可抛出标准异常。
 */

#pragma once
#include "pathlab/memory.hpp"
#include "pathlab/version.h"

#include <array>
#include <cstdint>
#include <functional>
#include <list>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace pathlab {

/// 已链接库的版本字符串，具有静态生命周期。编译期版本见 PATHLAB_VERSION_STRING。
const char* version() noexcept;

/// 已链接库的 Git SHA，无法取得时为 "unknown"。返回字符串具有静态生命周期。
const char* commit_sha() noexcept;

namespace detail {
class JumpSearch;
class TerrainGraph;
}

// ── 图与离散坐标 ──

using Cell = std::int32_t;
using Cost = std::uint32_t;
inline constexpr Cell no_cell = -1;
inline constexpr Cost infinite_cost = UINT32_MAX;

struct Point {
    int x = 0, y = 0, z = 0;
};

struct Edge {
    Cell cell;
    Cost cost;
};

/// 一格最多有 26 个邻居；add 前须保证 count 小于 values.size()。可直接用于范围 for。
struct Edges {
    std::array<Edge, 26> values{};
    int count = 0;
    void add(Cell cell, Cost cost) { values[count++] = {cell, cost}; }
    const Edge* begin() const { return values.data(); }
    const Edge* end() const { return values.data() + count; }
};

/// 离散图接口。有效编号为 [0, size())；neighbors 返回从该格可走的有向边及其非负代价。
class Graph {
public:
    virtual ~Graph() = default;
    virtual Cell size() const noexcept = 0;
    virtual Cell id(Point point) const noexcept = 0;
    virtual Point point(Cell cell) const noexcept = 0;
    virtual bool open(Cell cell) const noexcept = 0;
    virtual Edges neighbors(Cell cell) const noexcept = 0;

    /// 按坐标差估算无障碍距离：轴向、双轴和三轴格步的代价分别为 10、14、17。
    Cost estimate(Cell from, Cell to) const noexcept;
};

/// 规则网格。各维为正，总格数至多 67,108,864。二维图最多 8 邻接，三维最多 26 邻接。
class Grid final : public Graph {
public:
    Grid(int width, int height, int depth = 1);
    int width() const noexcept { return width_; }
    int height() const noexcept { return height_; }
    int depth() const noexcept { return depth_; }
    Cell size() const noexcept override { return blocked_.empty() ? 0 : cell_count_; }

    /// x + width * (y + height * z)；越界返回 no_cell，逆转换 point 对无效编号返回 {-1,-1,-1}。
    Cell id(Point point) const noexcept override;
    Point point(Cell cell) const noexcept override;
    bool open(Cell cell) const noexcept override;
    void set_blocked(Point point, bool blocked = true);

    /// 返回二维通行图的副本，占地为边长 2 * radius + 1 的正方形，radius 取 0–8。
    Grid with_clearance(int radius) const;

    /// side 取 1–17 格；仅保留可容纳整个正方形的锚点。偶数边长向正方向多占一格。
    Grid with_footprint(int side) const;

    /// 各轴偏移取 -1、0、1。越界、受阻、切角或原地踏步均返回 no_cell。
    Cell neighbor(Cell cell, int dx, int dy, int dz = 0) const noexcept;
    Edges neighbors(Cell cell) const noexcept override;

private:
    friend class detail::JumpSearch;
    std::pair<Cell, std::uint32_t> jump_ray(Cell from, int dx, int dy, Cell goal) const noexcept;
    int width_, height_, depth_;
    Cell cell_count_ = 0;
    bool blocked(Cell cell) const noexcept { return (blocked_[cell >> 6] >> (cell & 63)) & 1u; }
    detail::Buffer<std::uint64_t, MemoryKind::grid> blocked_;
    detail::Buffer<std::uint64_t, MemoryKind::grid> rows_, columns_;
};

// ── 查询、事件与结果 ──

enum class Algorithm {
    astar,
    dijkstra,
    jps,
    flow,
    theta,
    jps_plus,
    lpa,
    dstar_lite,
    cpd,
    contraction,
    subgoal
};
enum class SearchStatus { unreachable, found, budget_exhausted };
enum class EventType { discover, expand, scan, jump, abstract_discover, abstract_expand, refine };

struct Event {
    EventType type;
    Cell cell;
    Cell parent = no_cell;
    Cost cost = infinite_cost;
};

/// max_expanded 为扩展节点数上限，0 表示不限。on_event 在调用线程同步执行。
struct SearchOptions {
    Algorithm algorithm = Algorithm::astar;
    std::uint64_t max_expanded = 0;
    std::function<void(const Event&)> on_event;
    bool trace_scans = true; ///< 是否报告 JPS 的逐格扫描事件。
};

struct SearchStats {
    std::uint64_t expanded = 0, scanned = 0, jumps = 0;
    std::uint64_t abstract_expanded = 0, refined = 0;
};

struct SearchResult {
    SearchStatus status = SearchStatus::unreachable;
    Cost cost = infinite_cost;
    std::vector<Point> path;
    SearchStats stats;
    /// 流场按格子编号索引：distances 给出到目标的代价，next 给出朝目标前进的下一格。

    /// 无对应值时分别为 infinite_cost 和 no_cell。
    detail::Buffer<Cost, MemoryKind::flow> distances;
    detail::Buffer<Cell, MemoryKind::flow> next;
};

/// 一次性查询。A*、Dijkstra 和流场可用于 Graph；其余算法要求规则二维 Grid。

/// 复用静态预处理或在地形编辑后继续搜索时，可直接使用下列索引类。
SearchResult search(const Graph& graph, Point start, Point goal, const SearchOptions& options = {});

// ── 静态索引与增量寻路 ──

/// JPS+ 持有二维通行图快照，预计算跳跃距离；每个维度最多 32767 格。
class JpsPlus {
public:
    explicit JpsPlus(const Grid& grid);
    SearchResult find(Point start, Point goal, const SearchOptions& options = {}) const;

private:
    friend class detail::JumpSearch;
    Grid grid_;
    std::array<detail::Buffer<std::int16_t, MemoryKind::hierarchy>, 9> rays_;
};

/// 复制二维网格，在 set_blocked 后调用 find 可复用搜索状态。两种算法的目标固定；

/// LPA* 的起点也固定，只有 D* Lite 允许通过 move_start 改变起点。
class IncrementalGridSearch {
public:
    IncrementalGridSearch(const Grid& grid, Point start, Point goal, Algorithm algorithm);
    ~IncrementalGridSearch();
    IncrementalGridSearch(IncrementalGridSearch&&) noexcept;
    IncrementalGridSearch& operator=(IncrementalGridSearch&&) noexcept;
    void set_blocked(Point point, bool blocked);
    void move_start(Point point);
    SearchResult find(const SearchOptions& options = {});

private:
    struct Implementation;
    std::unique_ptr<Implementation> impl_;
};

/// 压缩路径数据库按目标缓存第一步方向，用同一份二维网格快照回答多次查询。

/// cached_goals 须大于 0。find 按需构建缓存，prepare 可提前为指定目标完成这项工作。
class CompressedPathDatabase {
public:
    explicit CompressedPathDatabase(const Grid& grid, std::size_t cached_goals = 4);
    ~CompressedPathDatabase();
    CompressedPathDatabase(CompressedPathDatabase&&) noexcept;
    CompressedPathDatabase& operator=(CompressedPathDatabase&&) noexcept;
    void prepare(Point goal);
    SearchResult find(Point start, Point goal, const SearchOptions& options = {});

private:
    struct Implementation;
    std::unique_ptr<Implementation> impl_;
};

/// 收缩层次索引，对最多 262144 格的均匀二维网格进行精确查询。

/// max_shortcuts 限制构建时新增的捷径数，超过上限抛出 std::length_error。
class ContractionHierarchy {
public:
    explicit ContractionHierarchy(const Grid& grid, std::size_t max_shortcuts = 1000000);
    ~ContractionHierarchy();
    ContractionHierarchy(ContractionHierarchy&&) noexcept;
    ContractionHierarchy& operator=(ContractionHierarchy&&) noexcept;
    std::size_t shortcut_count() const noexcept;
    SearchResult find(Point start, Point goal, const SearchOptions& options = {}) const;

private:
    struct Implementation;
    std::unique_ptr<Implementation> impl_;
};

/// 由障碍拐角构建精确子目标图，支持最多 262144 格的二维网格。

/// build_budget 限制预处理访问量；预算不足时构造函数抛出 std::length_error。
class SubgoalGraph {
public:
    explicit SubgoalGraph(const Grid& grid, std::uint64_t build_budget = 30000000);
    ~SubgoalGraph();
    SubgoalGraph(SubgoalGraph&&) noexcept;
    SubgoalGraph& operator=(SubgoalGraph&&) noexcept;
    SearchResult find(Point start, Point goal, const SearchOptions& options = {}) const;

private:
    struct Implementation;
    std::unique_ptr<Implementation> impl_;
};

// ── 多单位协作规划 ──

enum class MultiAgentAlgorithm { pibt, lacam, reservation };
struct MultiAgentRequest {
    Point start, goal;
    int footprint_side = 1;
};
struct MultiAgentOptions {
    MultiAgentAlgorithm algorithm = MultiAgentAlgorithm::pibt;
    std::uint64_t max_iterations = 4096, max_assignments = 262144;
};
struct MultiAgentResult {
    SearchStatus status = SearchStatus::unreachable;
    std::vector<std::vector<Point>> frames; ///< frames[tick][agent]，从初始帧开始，单位顺序与输入一致。
    std::uint64_t iterations = 0, assignments = 0;
};

/// 在静态二维网格上为 1–16 个单位规划同步移动，每次最多一步。

/// footprint_side 取 1–7 格；max_iterations 和 max_assignments 都须为正数。
MultiAgentResult plan_agents(const Grid& grid, const std::vector<MultiAgentRequest>& requests,
                             const MultiAgentOptions& options = {});

// ── 连续坐标与导航网格 ──

struct NavigationPoint {
    double x, y;
};
struct ContinuousRoute {
    SearchStatus status = SearchStatus::unreachable;
    double length = 0;
    std::vector<NavigationPoint> path;
    std::uint64_t expanded = 0;
};

/// 在共边的凸多边形网格上做区间搜索。polygons 的每项按边界顺序列出顶点下标。

/// 路径可以接触边界；有体积的单位应先按占地计算净空，再构建网格。
class NavigationMesh {
public:
    NavigationMesh(const std::vector<NavigationPoint>& vertices,
                   const std::vector<std::vector<std::size_t>>& polygons);

    /// 将二维通行图转换为水平条带。merge_rows 为 true 时合并相邻行的相同通行段。
    static NavigationMesh from_grid(const Grid& clearance, bool merge_rows = true);
    ~NavigationMesh();
    NavigationMesh(NavigationMesh&&) noexcept;
    NavigationMesh& operator=(NavigationMesh&&) noexcept;
    std::size_t polygon_count() const noexcept;

    /// length 使用输入坐标的欧氏距离单位。budget 限制扩展量（0 不限）；on_expand 接收扩展位置。
    ContinuousRoute find(NavigationPoint start, NavigationPoint goal, std::uint64_t budget = 0,
                         const std::function<void(NavigationPoint)>& on_expand = {}) const;

private:
    struct Implementation;
    explicit NavigationMesh(std::unique_ptr<Implementation> impl);
    std::unique_ptr<Implementation> impl_;
};

// ── 分层寻路 ──

enum class Abstraction { hpa, mma };
enum class HpaPortals { adaptive, midpoint, interval };
enum class MmaRepresentative { sector_center, centroid };
enum class MmaCrossing { nearest, median };

/// 正方形分区边长取 4–64 的偶数。HPA* 的宽入口阈值和间隔采样步长取 2–64 格。
struct HierarchyOptions {
    int sector_size = 32;
    HpaPortals hpa_portals = HpaPortals::adaptive;
    int hpa_wide_entrance = 6;
    int hpa_portal_stride = 8;
    MmaRepresentative mma_representative = MmaRepresentative::sector_center;
    MmaCrossing mma_crossing = MmaCrossing::nearest;
};

/// 粗路径由阶段点组成，相邻点可能跨越多格；通过 refine 得到可执行的局部路径。
struct HierarchyPlan {
    SearchStatus status = SearchStatus::unreachable;
    std::vector<Point> waypoints;
    SearchStats stats;
};

/// HPA* 的节点是门户，MMA 的节点是连通区代表点。索引持有快照，编辑静态障碍后须重建。
class Hierarchy {
public:
    Hierarchy(const Grid& grid, Abstraction method, int sector_size = 32);
    Hierarchy(const Grid& grid, Abstraction method, const HierarchyOptions& options);

    /// movement 可为空；若提供，须使用与 grid 相同的编号，在网格基础上约束可通行的边。
    Hierarchy(const Grid& grid, Abstraction method, const HierarchyOptions& options,
              std::shared_ptr<const Graph> movement);
    ~Hierarchy();
    Hierarchy(Hierarchy&&) noexcept;
    Hierarchy& operator=(Hierarchy&&) noexcept;
    std::size_t node_count() const noexcept;
    std::size_t edge_count() const noexcept;

    /// 完整查询会细化粗路径。max_abstract_expansions 仅约束抽象扩展数，0 不限。
    SearchResult find(Point start, Point goal, std::uint64_t max_abstract_expansions = 0,
                      const std::function<void(const Event&)>& on_event = {}) const;

    /// 仅生成阶段点；可从 start 起按顺序调用 refine 逐段细化。
    HierarchyPlan plan(Point start, Point goal, std::uint64_t budget = 0,
                       const std::function<void(const Event&)>& on_event = {}) const;

    /// 规划时逐个过滤跨区移动；crossing_allowed(exit, entry) 返回 false 即跳过该方向。
    HierarchyPlan plan_avoiding(Point start, Point goal, std::uint64_t budget,
                                const std::function<bool(Point, Point)>& crossing_allowed) const;

    /// 细化同一分区中的两点，或连接一次合法的跨区格步。
    SearchResult refine(Point from, Point to) const;

private:
    friend class Squad;
    friend class AnnotatedHierarchy;
    void prepare_mma_landmarks();
    bool connected(Point from, Point to) const;
    std::optional<Point> project_reachable(Point from, Point target) const;
    struct Implementation;
    std::unique_ptr<Implementation> impl_;
};

/// HAA* 在共享门户图上标注各占地的边代价。footprints 注册边长（1–7 格）；find 和 plan 只能查询已注册的尺寸。
class AnnotatedHierarchy {
public:
    AnnotatedHierarchy(const Grid& grid, const std::vector<int>& footprints,
                       const HierarchyOptions& options = {});
    ~AnnotatedHierarchy();
    AnnotatedHierarchy(AnnotatedHierarchy&&) noexcept;
    AnnotatedHierarchy& operator=(AnnotatedHierarchy&&) noexcept;
    std::size_t node_count() const noexcept;
    std::size_t edge_count() const noexcept;
    SearchResult find(Point start, Point goal, int footprint, const SearchOptions& options = {}) const;
    HierarchyPlan plan(Point start, Point goal, int footprint, std::uint64_t budget = 0,
                       const std::function<void(const Event&)>& on_event = {}) const;

private:
    struct Implementation;
    std::unique_ptr<Implementation> impl_;
};

// ── RTS 地形与单位 ──

enum class Layer { ground, air };

/// ground 和 air 表示对应层受阻。地面跨越一级高度差时，至少一端需要坡道。
struct Tile {
    std::uint8_t height = 0;
    bool ramp = false, ground = false, air = false;
};
enum class RtsAlgorithm {
    astar,
    dijkstra,
    jps,
    flow,
    hpa,
    mma,
    sc2, // sc2 为兼容旧调用的预设。
    theta,
    jps_plus,
    lpa,
    dstar_lite,
    cpd,
    contraction,
    subgoal,
    haa,
    anya,
    polyanya
};
enum class RtsMovement { avoid, sc2_push, pibt, lacam, reservation };
enum class RtsAvoidance { adaptive, wait, reserve, local, abstract, cooperative };
enum class RtsSpace { automatic, hpa, mma, haa };
/// algorithm 选择寻路算法，space 选择空间组织；movement 决定单位相遇时如何移动，

/// avoidance 决定分层路线受阻时采用的局部避让或修复策略。
struct RtsOptions {
    RtsAlgorithm algorithm = RtsAlgorithm::astar;
    HierarchyOptions hierarchy{};
    std::uint64_t max_expanded = 0;
    bool incremental_hierarchy = false; ///< 分批规划并逐段细化分层路线。
    bool shared_unit_occupancy = false; ///< 地面与飞行单位共用动态占格。
    bool profile_timeline = false;      ///< 按 tick 记录各单位的调用次数与耗时。
    RtsMovement movement = RtsMovement::avoid;
    RtsAvoidance avoidance = RtsAvoidance::adaptive;
    RtsSpace space = RtsSpace::automatic;
};

/// 二维地形与建筑占地。grid() 提供底图坐标和编号；判断某层、某占地能否通行请用 graph()。
class RtsMap {
public:
    RtsMap(int width, int height);
    const Grid& grid() const noexcept { return grid_; }
    std::uint64_t revision() const noexcept { return revision_; }
    std::uint64_t state_hash() const noexcept;
    Tile tile(Point point) const;
    void set_tile(Point point, Tile tile);

    /// 用绝对格子坐标定义建筑占地；重复使用 key 会替换旧占地，两层的阻挡可独立设置。
    void set_footprint(std::int32_t key, const std::vector<Point>& cells, bool ground = true,
                       bool air = false);
    void remove_footprint(std::int32_t key);

    /// 枚举占地中的格子编号。中心越界抛出异常；中心有效时，超出边界的格子记为 no_cell。
    std::vector<Cell> footprint_cells(Point point, int radius) const;
    std::vector<Cell> footprint_cells_side(Point point, int side) const;
    /// 创建指定层的通行快照，occupied 为额外阻挡的格子编号。radius 取 0–8；

    /// footprint_side 为 0 时按半径计算，否则使用给定边长（1–17）。
    std::unique_ptr<Graph> graph(Layer layer = Layer::ground, int radius = 0,
                                 const std::vector<Cell>& occupied = {}, int footprint_side = 0) const;

    /// 在当前地形快照上查询一条路线，返回格点路径和统计，不推进模拟。
    SearchResult route(Point start, Point goal, Layer layer = Layer::ground, int radius = 0,
                       const RtsOptions& options = {}) const;

private:
    struct Footprint {
        std::vector<Cell> cells;
        bool ground, air;
    };
    Grid grid_;
    std::shared_ptr<detail::Buffer<Tile, MemoryKind::terrain>> tiles_;
    std::size_t elevated_cells_ = 0;
    std::map<std::int32_t, Footprint> footprints_;
    std::uint64_t revision_ = 0;
    std::uint64_t tile_hash_ = 0;
};

struct Unit {
    std::int32_t id;
    Point position;
    Layer layer = Layer::ground;
    int radius = 0;
    int footprint_side = 0; ///< 0 使用 2 * radius + 1；显式值为正方形占地边长。
    int move_interval = 1;  ///< 相邻两次主动移动间隔的 tick 数（1–4）。
    int move_speed = 1;     ///< 每个可移动 tick 内主动移动的格步数（1–4）。
};

/// target 是收到的集结指令，goal 是分配给该单位的落点。path 是当前已细化且尚未走完的格步。
struct UnitState {
    Unit unit;
    std::optional<Point> goal;
    std::vector<Point> path;
    std::optional<Point> target;
    std::vector<Point> waypoints;
    std::size_t next_waypoint = 0;
    struct Profile {
        std::uint64_t calls = 0, elapsed_ns = 0;
    };
    std::map<std::string, Profile> performance;

    /// api 是 profile_apis 的下标；elapsed_ns 按纳秒累计。
    struct ProfileCall {
        std::size_t api;
        Profile total;
    };
    struct ProfileSample {
        std::uint64_t tick;
        Profile total;
        std::vector<ProfileCall> calls;
    };
    std::vector<std::string> profile_apis;
    std::vector<ProfileSample> profile_timeline;
    std::optional<std::int32_t> pushed_by; ///< 本次推挤的发起单位 ID。
    bool segment_blocked = false;
    bool direct_segments = false;
    bool target_redirected = false; ///< 原目标不可达，已转向可达区域。
    std::uint64_t next_move_tick = 0;
};

// ── RTS 编组与逐帧状态 ──

class Squad {
public:
    /// 给定移动层和边长的辅助标记，按行优先编号排序。nodes 为门户（HPA*、HAA*）
    /// 或区域代表点（MMA），crossings 为 MMA 跨区口端点；没有对应索引时两者均为空。
    struct NavigationMarkers {
        std::vector<Cell> nodes, crossings;
    };
    NavigationMarkers navigation_markers(Layer layer, int side) const;

    /// 借用 map；地图的生命周期须覆盖整个编组，只能在调用之间编辑。单位 ID 须唯一，初始占地须合法。
    Squad(const RtsMap& map, std::vector<Unit> units, const RtsOptions& options = {});

    /// 向全队或 selected_ids 中的单位下达集结指令。选择列表存放单位 ID。
    void command(Point target);
    void command(Point target, const std::vector<std::int32_t>& selected_ids);
    /// 将锚点单位放在 target，其余选中单位等距平移。duplicate 为 true 时按队形复制。

    /// 成功返回移动或新建的单位 ID；返回空列表表示此次摆放未生效。
    std::vector<std::int32_t> place_units(Point target, std::int32_t anchor,
                                          const std::vector<std::int32_t>& selected_ids,
                                          bool duplicate = false);

    /// 推进一个模拟 tick。
    void step();

    /// 多步移动时在中间阶段回调，可通过 units() 读取位置；时间单位为 1/12 tick。
    void step(const std::function<void(unsigned)>& on_substep);

    /// 在当前位置调整到 1–7 格的边长。无此单位、尺寸无效或占地放不下时返回 false。
    bool set_unit_footprint(std::int32_t id, int side);

    /// 两个移动参数均取 1–4。单位 ID 未知或参数越界时返回 false。
    bool set_unit_move_interval(std::int32_t id, int ticks);
    bool set_unit_move_speed(std::int32_t id, int steps);
    void set_movement_rule(RtsMovement movement);
    void set_avoidance(RtsAvoidance avoidance);
    std::uint64_t tick() const noexcept { return tick_; }

    /// 用于帧同步校验的确定性状态哈希，计算时排除性能采样和可重建的索引。
    std::uint64_t state_hash() const noexcept;

    /// 借用当前单位列表；跨模拟步骤保存状态时请复制，复制单位等操作可能使元素引用失效。
    const std::vector<UnitState>& units() const noexcept { return units_; }

    /// 清空逐帧采样，保留累计 performance 统计。
    void clear_profile_timeline() noexcept;
    bool has_pending_repairs() const noexcept;

    /// 是否还有待规划任务或近期的路径修复；判断全队是否到达时还须检查各单位的位置和目标。
    bool has_pending_work() const noexcept;

    /// 一批地形或建筑编辑结束后，刷新各移动层与占地尺寸对应的静态索引。
    void prepare_navigation();

private:
    const RtsMap& map_;
    std::vector<UnitState> units_;
    RtsOptions options_;
    std::size_t occupancy_group(Layer layer) const noexcept;
    const detail::TerrainGraph& static_graph(const Unit& unit) const;
    detail::TerrainGraph movement_graph(const UnitState& state) const;
    bool occupied_cell(Layer layer, Cell cell) const noexcept;
    void mark_occupancy(const Unit& unit, bool occupied);
    bool try_push(std::size_t index, const std::vector<Point>& previous);
    bool coordinated_step(unsigned phase, bool& prefetched);
    bool sequential_step(unsigned phase, bool& prefetched);
    void schedule_plan(const std::vector<std::int32_t>& selected_ids);
    void reset_route(UnitState& state);
    bool staged_planning() const noexcept;
    void plan(const std::vector<std::int32_t>& selected_ids);
    bool hierarchical() const noexcept;
    void refine(UnitState& state, const Graph& clearance);
    void repair_segment(UnitState& state, const Graph& live, const Graph& terrain);
    void repair_grid_path(UnitState& state, const Graph& live);
    std::uint32_t next_repair_stamp();
    bool cooperative_step(UnitState& state, const Graph& live, const Graph& terrain);
    bool reserve_passage(UnitState& state, const Graph& terrain);
    SearchResult segment_route(UnitState& state, Point from, Point goal, const Graph& clearance, bool prefetch = false);
    SearchResult next_segment(UnitState& state, Point from, const Graph& clearance, bool prefetch = false);
    SearchResult experimental_segment(const Unit& unit, Point from, Point goal);
    void prefetch_segment(UnitState& state, const Graph& terrain);
    void recover_formation();
    std::map<std::pair<Layer, int>, std::unique_ptr<Hierarchy>> indexes_;
    std::map<Layer, std::unique_ptr<AnnotatedHierarchy>> annotated_indexes_;
    struct SectorTools {
        Grid grid;
        std::optional<JpsPlus> jumps;
        std::optional<CompressedPathDatabase> database;
        std::optional<ContractionHierarchy> contraction;
        std::optional<SubgoalGraph> subgoals;
        std::optional<NavigationMesh> mesh;
    };
    using SectorKey = std::tuple<Layer, int, int, int>;
    std::list<std::pair<SectorKey, SectorTools>> sector_tools_;
    struct IncrementalStage {
        SectorKey key;
        Cell from, goal;
        std::uint64_t revision;
        Grid grid;
        IncrementalGridSearch search;
    };
    std::map<std::int32_t, IncrementalStage> incremental_stages_;
    std::map<std::pair<Layer, int>, std::shared_ptr<const detail::TerrainGraph>> static_graphs_;
    std::array<detail::Buffer<std::uint64_t, MemoryKind::occupancy>, 2> occupied_;
    std::vector<std::int32_t> pending_plans_;
    struct Repair {
        std::uint64_t blocked_since = 0, next_attempt = 0, nearby_occupancy = 0;
        std::size_t next_candidate = 0;
    };
    std::map<std::int32_t, Repair> repairs_;
    struct Reservation { std::int32_t owner; std::uint64_t expires; Point entrance, exit; };
    using Passage = std::tuple<std::size_t, int, int>;
    struct PassageWait { std::uint64_t since, last_seen; };
    std::map<Passage, Reservation> reservations_;
    std::map<Passage, std::map<std::int32_t, PassageWait>> passage_waiters_;
    std::uint64_t repair_work_ = 0;
    std::uint64_t shortcut_expansions_ = 0;
    unsigned shortcut_checks_ = 0, shortcut_searches_ = 0;
    detail::Buffer<std::uint32_t, MemoryKind::workspace> repair_collision_cache_;
    std::uint32_t repair_collision_stamp_ = 0;
    static constexpr int cooperative_horizon_ = 4;
    struct MotionPrediction { Unit unit; std::array<Point, cooperative_horizon_ + 1> positions; };
    detail::Buffer<MotionPrediction, MemoryKind::workspace> predicted_motion_;
    bool abstract_repair_used_ = false;
    std::uint64_t index_revision_ = 0;
    std::uint64_t tick_ = 0, command_revision_ = 0;
    unsigned idle_steps_ = 0;
};

} // namespace pathlab
