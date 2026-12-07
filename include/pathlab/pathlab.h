// Copyright (c) 2026 liulikui (original author of PathLab)
// SPDX-License-Identifier: BSD-3-Clause

/**
 * @file pathlab.h
 * @brief PathLab 的 C 接口。二维坐标的 z 为 0，数组、帧和路径下标均从 0 开始。
 *
 * 创建或查询成功后，调用者持有返回的句柄，须用相应的 destroy 函数释放一次；
 * destroy 接受 NULL。查询返回 NULL 表示调用失败；返回结果时仍需检查 status，
 * 区分找到路径、不可达及预算耗尽。各 *_at 函数将值复制到调用者的输出参数，
 * 成功返回 1，空指针或下标越界返回 0。返回 int 的修改和步进接口成功时返回 1，失败时返回 0。
 */

#ifndef PATHLAB_PATHLAB_H
#define PATHLAB_PATHLAB_H

#include "pathlab/version.h"

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct pl_grid pl_grid;
typedef struct pl_result pl_result;
typedef struct pl_hierarchy pl_hierarchy;
typedef struct pl_rts_map pl_rts_map;
typedef struct pl_squad pl_squad;
typedef struct pl_static_index pl_static_index;
typedef struct pl_incremental pl_incremental;
typedef struct pl_annotated pl_annotated;
typedef struct pl_multi_result pl_multi_result;
typedef struct pl_navigation_mesh pl_navigation_mesh;
typedef struct pl_continuous_result pl_continuous_result;

/* ── 版本与诊断 ── */

/** 已链接库的版本字符串，例如 "1.0.29"。编译期版本见 PATHLAB_VERSION_STRING。 */
const char* pl_version(void);

/** 构建所用的 Git 提交 SHA，无法取得时为 "unknown"。两种版本字符串均无需释放。 */
const char* pl_commit_sha(void);

/** 当前线程最近的异常消息。请在调用失败后立即读取，后续调用可能改写缓冲区。
 *  下标查询等直接返回哨兵值的接口不设置此消息。 */
const char* pl_last_error(void);

/* ── 内存分配与统计 ── */

typedef struct {
    void* (*allocate)(size_t bytes, size_t alignment, void* user);
    void (*deallocate)(void* ptr, size_t bytes, size_t alignment, void* user);
    void* user;
} pl_allocator;

typedef enum {
    PL_MEMORY_GRID,
    PL_MEMORY_TERRAIN,
    PL_MEMORY_OCCUPANCY,
    PL_MEMORY_HIERARCHY,
    PL_MEMORY_WORKSPACE,
    PL_MEMORY_FLOW,
    PL_MEMORY_COUNT
} pl_memory_kind;

typedef struct {
    uint64_t bytes;        /**< 当前仍在使用的字节数。 */
    uint64_t peak_bytes;   /**< 此类别的历史峰值字节数。 */
    uint64_t blocks;       /**< 当前仍在使用的块数。 */
    uint64_t allocations;  /**< 累计分配次数。 */
} pl_memory_usage;

/** 为当前线程之后的分配设置回调，NULL 恢复默认。已有块仍用原回调与 user 释放，
 *  因此其上下文必须活到最后一个块释放。allocate 须满足 alignment，失败返回 NULL；
 *  回调不得抛出异常。 */
int pl_set_allocator(const pl_allocator* allocator);

/** 读取整个进程中该类别的缓冲区统计，字节数不含分配器开销。 */
int pl_get_memory_usage(pl_memory_kind kind, pl_memory_usage* output);

/* ── 网格与单次查询 ── */

typedef struct {
    int32_t x, y, z;
} pl_point;

typedef enum {
    PL_ASTAR,
    PL_DIJKSTRA,
    PL_JPS,
    PL_FLOW,
    PL_THETA,
    PL_JPS_PLUS,
    PL_LPA,
    PL_DSTAR_LITE,
    PL_CPD,
    PL_CONTRACTION,
    PL_SUBGOAL
} pl_algorithm;

typedef enum { PL_UNREACHABLE, PL_FOUND, PL_BUDGET_EXHAUSTED } pl_search_status;

typedef enum {
    PL_DISCOVER,
    PL_EXPAND,
    PL_SCAN,
    PL_JUMP,
    PL_ABSTRACT_DISCOVER,
    PL_ABSTRACT_EXPAND,
    PL_REFINE
} pl_event_type;

typedef struct {
    pl_event_type type;
    int32_t cell, parent;
    uint32_t cost;
} pl_event;

typedef struct {
    uint64_t expanded, scanned, jumps, abstract_expanded, refined;
} pl_stats;

/** 在查询线程同步调用。cell 和 parent 是格子编号，parent 为 -1 表示没有父节点。 */
typedef void (*pl_event_fn)(pl_event event, void* user);

typedef struct {
    pl_algorithm algorithm;
    uint64_t max_expanded; /**< 扩展节点数上限，0 表示不限。 */
    pl_event_fn event;     /**< 可为 NULL，user 将原样传给回调。 */
    void* user;
} pl_options;

/** 创建初始全部可通行的网格。各维须为正，总格数上限为 67,108,864；二维传 depth=1。 */
pl_grid* pl_grid_create(int32_t width, int32_t height, int32_t depth);

/** 返回独立的二维通行图。radius 范围 0–8，占地边长为 2 * radius + 1。 */
pl_grid* pl_grid_with_clearance(const pl_grid* grid, int32_t radius);

/** side 为正方形占地边长（1–17 格）。仅当整个占地可通行时锚点才可通行；
 *  偶数边长向坐标增大的方向多占一格。 */
pl_grid* pl_grid_with_footprint(const pl_grid* grid, int32_t side);
void pl_grid_destroy(pl_grid* grid);

/** 行优先编号 x + width * (y + height * z)；越界或 grid 为 NULL 返回 -1。 */
int32_t pl_grid_id(const pl_grid* grid, pl_point point);

/** blocked 非零设为障碍，0 恢复通行。返回 1 表示成功。 */
int pl_grid_set_blocked(pl_grid* grid, pl_point point, int blocked);

/** options 为 NULL 时使用无预算上限的 A*。三维网格支持 A*、Dijkstra 和流场。 */
pl_result* pl_grid_search(const pl_grid* grid, pl_point start, pl_point goal, const pl_options* options);

/* ── 格点查询结果 ── */

void pl_result_destroy(pl_result* result);
pl_search_status pl_result_status(const pl_result* result);

/** 格步的整数代价：轴向为 10，双轴对角为 14，三轴对角为 17。请先检查查询状态。 */
uint32_t pl_result_cost(const pl_result* result);
pl_stats pl_result_stats(const pl_result* result);

/** 路径点数（包含找到的起点和终点）。路径点数与路径代价是不同的量。 */
size_t pl_result_path_size(const pl_result* result);
int pl_result_path_at(const pl_result* result, size_t index, pl_point* point);

/** 完整流场以 cell 编号索引到目标的代价及下一格。无可用值分别返回 UINT32_MAX 和 -1。 */
uint32_t pl_result_distance(const pl_result* result, int32_t cell);
int32_t pl_result_next(const pl_result* result, int32_t cell);

/* ── 分层索引（HPA* / MMA）── */

typedef enum { PL_HPA, PL_MMA } pl_abstraction;

typedef enum { PL_PORTALS_ADAPTIVE, PL_PORTALS_MIDPOINT, PL_PORTALS_INTERVAL } pl_hpa_portals;

typedef enum { PL_REGION_SECTOR_CENTER, PL_REGION_CENTROID } pl_mma_representative;

typedef enum { PL_CROSSING_NEAREST, PL_CROSSING_MEDIAN } pl_mma_crossing;

typedef struct {
    int32_t sector_size;
    pl_hpa_portals hpa_portals;
    int32_t hpa_wide_entrance, hpa_portal_stride;
    pl_mma_representative mma_representative;
    pl_mma_crossing mma_crossing;
} pl_hierarchy_options;

/** 索引拥有二维网格快照；修改原图后须重建。sector_size 是 4–64 之间的偶数。 */
pl_hierarchy* pl_hierarchy_create(const pl_grid* grid, pl_abstraction method, int32_t sector_size);

/** 返回可直接修改的默认参数：32 格分区、自适应门户、宽入口阈值 6、采样间隔 8。 */
pl_hierarchy_options pl_hierarchy_default_options(void);

/** options 为 NULL 时使用默认配置。阈值及门户采样间隔的范围均为 2–64 格。 */
pl_hierarchy* pl_hierarchy_create_with_options(const pl_grid* grid, pl_abstraction method,
                                               const pl_hierarchy_options* options);
void pl_hierarchy_destroy(pl_hierarchy* hierarchy);
size_t pl_hierarchy_node_count(const pl_hierarchy* hierarchy);

/** 有向边数，双向连接的两个方向分别计数。 */
size_t pl_hierarchy_edge_count(const pl_hierarchy* hierarchy);

/** 先规划跨区路线，再细化为格点路径。预算约束抽象节点扩展数，0 表示不限。 */
pl_result* pl_hierarchy_search(const pl_hierarchy* hierarchy, pl_point start, pl_point goal,
                               uint64_t max_abstract_expansions, pl_event_fn event, void* user);

/* ── 静态预处理索引 ── */

/** 支持 PL_JPS_PLUS、PL_CPD、PL_CONTRACTION 和 PL_SUBGOAL。索引复用同一二维网格快照。 */
pl_static_index* pl_static_index_create(const pl_grid* grid, pl_algorithm algorithm);

/** 为 CPD 预热指定目标的缓存；其他静态索引无需预热，直接返回成功。 */
int pl_static_index_prepare(pl_static_index* index, pl_point goal);
pl_result* pl_static_index_search(pl_static_index* index, pl_point start, pl_point goal,
                                  const pl_options* options);
void pl_static_index_destroy(pl_static_index* index);

/* ── 增量寻路 ── */

/** 复制二维网格并保留搜索状态。算法可选 PL_LPA 或 PL_DSTAR_LITE；两者的目标固定。 */
pl_incremental* pl_incremental_create(const pl_grid* grid, pl_point start, pl_point goal,
                                      pl_algorithm algorithm);
int pl_incremental_set_blocked(pl_incremental* search, pl_point point, int blocked);

/** 更新 D* Lite 的起点。对 LPA* 调用或坐标越界时返回 0。 */
int pl_incremental_move_start(pl_incremental* search, pl_point point);

/** 在此对象上修改障碍后再次查询，复用前一次搜索的工作。 */
pl_result* pl_incremental_search(pl_incremental* search, const pl_options* options);
void pl_incremental_destroy(pl_incremental* search);

/* ── 多尺寸门户索引（HAA*）── */

/** footprints 提供 1–7 个正方形占地边长，每个值为 1–7 格；查询的 side 须已注册。 */
pl_annotated* pl_annotated_create(const pl_grid* grid, const int32_t* footprints, size_t count,
                                  const pl_hierarchy_options* options);
pl_result* pl_annotated_search(const pl_annotated* index, pl_point start, pl_point goal, int32_t side,
                               const pl_options* options);
void pl_annotated_destroy(pl_annotated* index);

/* ── 多单位协作规划 ── */

typedef enum { PL_MULTI_PIBT, PL_MULTI_LACAM, PL_MULTI_RESERVATION } pl_multi_algorithm;

typedef struct {
    pl_point start, goal;
    int32_t footprint_side;
} pl_multi_agent;

typedef struct {
    pl_multi_algorithm algorithm;
    uint64_t max_iterations, max_assignments;
} pl_multi_options;

/** 在静态二维网格上同时规划 1–16 个单位，每个占地边长为 1–7 格。
 *  options 为 NULL 时使用 PIBT，最多 4096 轮、262144 次分配；显式预算必须为正。 */
pl_multi_result* pl_plan_agents(const pl_grid* grid, const pl_multi_agent* agents, size_t count,
                                const pl_multi_options* options);
pl_search_status pl_multi_status(const pl_multi_result* result);
size_t pl_multi_frame_count(const pl_multi_result* result);

/** frame=0 是初始帧，agent 是输入 agents 数组中的下标。 */
int pl_multi_position_at(const pl_multi_result* result, size_t frame, size_t agent, pl_point* output);
void pl_multi_result_destroy(pl_multi_result* result);

/* ── 连续坐标与导航网格 ── */

typedef struct {
    double x, y;
} pl_navigation_point;

/** 从二维通行图构建网格，非零 merge_rows 合并相邻行的相同通行段。大单位应先按占地生成通行图。 */
pl_navigation_mesh* pl_navigation_mesh_from_grid(const pl_grid* clearance, int merge_rows);

/** 从共边的凸多边形构建导航网格，输入数组只需在调用期间有效。
 *  多边形 i 的顶点编号是 indices[offsets[i]..offsets[i+1])，按边界顺序排列。
 *  offsets 共 polygon_count + 1 项，从 0 单调增加至 index_count。 */
pl_navigation_mesh* pl_navigation_mesh_create(const pl_navigation_point* vertices, size_t vertex_count,
                                              const size_t* indices, size_t index_count,
                                              const size_t* offsets, size_t polygon_count);

/** 在连续平面上寻找折线路径；budget 为扩展上限，0 表示不限。 */
pl_continuous_result* pl_navigation_search(const pl_navigation_mesh* mesh, pl_navigation_point start,
                                           pl_navigation_point goal, uint64_t budget);
void pl_navigation_mesh_destroy(pl_navigation_mesh* mesh);
pl_search_status pl_continuous_status(const pl_continuous_result* result);

/** 找到的折线的欧氏长度，单位与输入坐标一致。先检查 pl_continuous_status。 */
double pl_continuous_length(const pl_continuous_result* result);
size_t pl_continuous_path_size(const pl_continuous_result* result);
int pl_continuous_path_at(const pl_continuous_result* result, size_t index, pl_navigation_point* output);
void pl_continuous_result_destroy(pl_continuous_result* result);

/* ── RTS 地形、占地与路线 ── */

typedef enum { PL_GROUND, PL_AIR } pl_layer;

/** ramp 非零表示坡道；ground_blocked 和 air_blocked 非零时阻挡对应层。 */
typedef struct {
    uint8_t height, ramp, ground_blocked, air_blocked;
} pl_tile;

/** id 在编组内唯一。footprint_side 为 0 时使用半径，否则使用显式边长。 */
typedef struct {
    int32_t id;
    pl_point position;
    pl_layer layer;
    int32_t radius;
    int32_t footprint_side;
} pl_unit;

/** goal 仅在 has_goal 非零时有效。path_size 是当前已规划且尚未走完的路径点数。 */
typedef struct {
    pl_unit unit;
    int has_goal;
    pl_point goal;
    size_t path_size;
} pl_unit_state;

typedef enum {
    PL_RTS_ASTAR,
    PL_RTS_DIJKSTRA,
    PL_RTS_JPS,
    PL_RTS_FLOW,
    PL_RTS_HPA,
    PL_RTS_MMA,
    PL_RTS_SC2,
    PL_RTS_THETA,
    PL_RTS_JPS_PLUS,
    PL_RTS_LPA,
    PL_RTS_DSTAR_LITE,
    PL_RTS_CPD,
    PL_RTS_CONTRACTION,
    PL_RTS_SUBGOAL,
    PL_RTS_HAA,
    PL_RTS_ANYA,
    PL_RTS_POLYANYA
} pl_rts_algorithm;

typedef enum {
    PL_RTS_AVOID,
    PL_RTS_SC2_PUSH,
    PL_RTS_PIBT,
    PL_RTS_LACAM,
    PL_RTS_TIME_RESERVATION
} pl_rts_movement;

typedef enum {
    PL_RTS_ADAPTIVE,
    PL_RTS_WAIT,
    PL_RTS_RESERVE,
    PL_RTS_LOCAL_REPAIR,
    PL_RTS_ABSTRACT_REPLAN,
    PL_RTS_COOPERATIVE
} pl_rts_avoidance;

typedef struct {
    pl_rts_algorithm algorithm;
    pl_hierarchy_options hierarchy;
    uint64_t max_expanded;
    int incremental_hierarchy;
} pl_rts_options;

pl_rts_map* pl_rts_create(int32_t width, int32_t height);
void pl_rts_destroy(pl_rts_map* map);
int pl_rts_set_tile(pl_rts_map* map, pl_point point, pl_tile value);

/** 用绝对格子坐标定义建筑占地，同一 key 替换旧占地。ground 和 air 分别控制两层的阻挡。 */
int pl_rts_set_footprint(pl_rts_map* map, int32_t key, const pl_point* cells, size_t count, int ground,
                         int air);
int pl_rts_remove_footprint(pl_rts_map* map, int32_t key);

/** 直接查询指定层的地形图，radius 为 0–8 格；可选 A*、Dijkstra 或流场。 */
pl_result* pl_rts_search(const pl_rts_map* map, pl_layer layer, int32_t radius, pl_point start,
                         pl_point goal, const pl_options* options);

/** 默认使用 A*、无节点扩展上限，关闭增量分层。建议以返回值为基础修改配置。 */
pl_rts_options pl_rts_default_options(void);

/** 使用 RTS 算法预设规划路线。options 为 NULL 时使用 pl_rts_default_options()。 */
pl_result* pl_rts_route(const pl_rts_map* map, pl_layer layer, int32_t radius, pl_point start,
                        pl_point goal, const pl_rts_options* options);
/* ── RTS 编组、指令与逐帧状态 ── */

/** 复制单位列表，并持有底层地图的共享所有权。使用默认 RTS 选项。 */
pl_squad* pl_squad_create(pl_rts_map* map, const pl_unit* units, size_t count);

/** 单位起始占地须可通行且不冲突；options 为 NULL 时使用默认值。 */
pl_squad* pl_squad_create_with_options(pl_rts_map* map, const pl_unit* units, size_t count,
                                       const pl_rts_options* options);
void pl_squad_destroy(pl_squad* squad);

/** 向全队下达集结指令，单位可获分配不同的落点；返回 1 表示指令调用成功。 */
int pl_squad_command(pl_squad* squad, pl_point point);

/** unit_ids 是单位 ID 数组，与读取状态时使用的从零开始的下标不同。 */
int pl_squad_command_selected(pl_squad* squad, pl_point point, const int32_t* unit_ids, size_t count);

/** 在当前位置调整占地（1–7 格）；空间不足或 ID 不存在时返回 0。 */
int pl_squad_set_unit_footprint(pl_squad* squad, int32_t unit_id, int32_t side);

/** 设置相邻两次主动移动的间隔（1–4 个模拟 tick）。 */
int pl_squad_set_unit_move_interval(pl_squad* squad, int32_t unit_id, int32_t ticks);

/** 按单位下标读取；无效编组或下标返回 0。 */
int pl_squad_unit_move_interval(const pl_squad* squad, size_t index);

/** 每个可移动 tick 内主动移动的格步数（1–4）。 */
int pl_squad_set_unit_move_speed(pl_squad* squad, int32_t unit_id, int32_t steps);

/** 按单位下标读取；无效编组或下标返回 0。 */
int pl_squad_unit_move_speed(const pl_squad* squad, size_t index);

/** 推进一步模拟。返回值表示调用是否成功；即使本 tick 所有单位静止，也可返回 1。 */
int pl_squad_step(pl_squad* squad);
int pl_squad_set_movement_rule(pl_squad* squad, pl_rts_movement movement);

/** 设置分层路径遇阻时的修复策略；单位移动规则由 pl_squad_set_movement_rule 设置。 */
int pl_squad_set_avoidance(pl_squad* squad, pl_rts_avoidance avoidance);
uint64_t pl_squad_tick(const pl_squad* squad);
size_t pl_squad_size(const pl_squad* squad);
int pl_squad_unit_at(const pl_squad* squad, size_t index, pl_unit_state* state);

/** unit 为编组内下标，index 为该单位剩余路径中的下标。 */
int pl_squad_path_at(const pl_squad* squad, size_t unit, size_t index, pl_point* point);

#ifdef __cplusplus
}
#endif
#endif
