# PathLab 寻路实验室

PathLab 是一个独立的 C++17 寻路库，提供 C ABI 和 CMake 安装目标。Windows 图形版可用来编辑地图、回放搜索、模拟 RTS 编组，并运行接入示例和性能基准。界面在浏览器中打开，寻路由本机 C++ 引擎执行。

第一作者：**liulikui**。采用 [BSD 3-Clause 许可证](LICENSE)，分发源码或二进制时须保留包含第一作者身份的版权声明。

[快速开始](#快速开始) · [运行截图](#运行截图) · [地图与算法](#地图与算法) · [RTS 与联机](#rts-与联机) · [接入与测试](#接入与测试) · [性能基准](#性能基准) · [论文与参考资料](#论文与参考资料) · [许可与署名](#许可与署名)

## 快速开始

需要 CMake 3.16 或更新版本，以及支持 C++17 的工具链。在项目根目录执行以下命令。

```powershell
cmake -S . -B build
cmake --build build --config Release
ctest --test-dir build -C Release --output-on-failure
cmake --install build --config Release --prefix build/install
```

Windows 下双击 `build/install/bin/pathlab_lab.exe`。默认浏览器会打开实验室。使用完毕可在「接入与测试」中点击「退出 PathLab」。用单配置生成器时，将 `-DCMAKE_BUILD_TYPE=Release` 加到第一条命令。

| 页面 | 可以做什么 |
| --- | --- |
| **2D 网格** | 编辑障碍、比较单单位寻路，也可给多个单位分别设置起终点并回放避让 |
| **RTS 模拟** | 摆放单位、框选编组并右键移动，查看逐单位性能时间轴，进行局域网帧同步 |
| **接入与测试** | 阅读 C/C++ 示例，运行回归测试和 4096 × 4096 基准 |

开发时可先构建 `pathlab_demo`，再运行 `node server.js` 并打开 [本地开发预览](http://127.0.0.1:4173/)。

## 运行截图

Windows Release 版的 1920 × 1080 全屏界面。

### 2D 网格寻路

128 × 128 峡谷通道展示 MMA 分区、起终点和细化后的完整路径。

![2D 网格全屏截图，左侧为 MMA 分层参数，中间为峡谷路径，右侧为小地图](docs/screenshots/grid-2d.png)

### RTS 编组移动

框选八个不同碰撞尺寸的单位并下达移动指令。右侧显示单位占格，地图下方显示逐单位寻路耗时。

![RTS 全屏截图，显示编组移动、单位占格和逐单位性能时间轴](docs/screenshots/rts-simulation.png)

### 接入示例与测试

运行 C++ 接入示例后，可同时查看 A*、HPA* 与 RTS 模拟的输出和示例源码。

![接入与测试全屏截图，显示 C++ 示例运行结果与源码](docs/screenshots/integration-tests.png)

## 地图与算法

### 组合寻路和避让

「2D 网格」和「RTS 模拟」均可独立选择[寻路算法](#1-寻路算法)、[寻路空间组织](#2-寻路空间组织)和[单位避让规则](#3-单位避让规则)。以 **CH + MMA + PIBT** 为例，MMA 先规划跨区路径，CH 细化分区内的路段，PIBT 在移动时协调让行。

2D 的「运行寻路」使用前两项，「演示避让」使用当前三项。RTS 中框选单位并右键移动即可运行组合。

### 地图与视图

二维与 RTS 演示的宽、高可独立设置。每边为 **128–4096** 范围内的 2 的幂。随机地形按种子生成，并保留一条连通走廊。主画布绘制当前视口，小地图用于查看全图和定位。滚轮缩放。二维模式支持 Shift + 拖动平移，RTS 模式可用中键拖动或点击「平移」。

### 1. 寻路算法

单单位实验支持地形编辑、起终点、碰撞尺寸和逐帧回放。预处理类算法会分别显示预计算和查询时间。

| 算法 | 实现与使用方式 |
| --- | --- |
| **A\*、Dijkstra** | A* 适合单次查询、近距离或频繁改图。用 Dijkstra 对照搜索范围或距离传播。 |
| **JPS、流场** | JPS 跳过均匀网格上的对称路径，适合有较长通行区域的地图。多个起点共享目标时，可复用流场的距离与方向。 |
| **JPS+** | 预计算八方向跳跃距离并在查询时截取到目标。每格的距离表约占 16 字节，4096 × 4096 时仅表就约 256 MiB。多次查询时复用 `JpsPlus` 或 C 静态索引句柄。 |
| **CPD** | 为目标反向生成最短路径方向，再按格子 ID 压缩相邻相同方向。调用 `prepare(goal)` 可提前构建方向表，查询按段查表。C++ 默认缓存最近四个目标。 |
| **CH、Subgoal Graph** | CH 用有限的见证搜索建立捷径边，查询双向沿收缩顺序向上搜索。Subgoal Graph 从障碍角点建立保持八方向距离的可达边。2D 全图索引最多支持 262,144 格。分层查询按分区建立局部索引，密集分区达到预算时使用常规阶段细化。 |
| **LPA\*、D\* Lite** | `IncrementalGridSearch` 或 C 的 `pl_incremental_*` 保留队列和代价。用 `set_blocked` 修改局部地形，D* Lite 还支持 `move_start`。二维网页实验每次运行从一份新快照开始，连续改图复用需保留库句柄。 |
| **Theta\*** | 用保守视线检查连接可见的单元格中心，返回折线路径。直线段代价按每格 10 单位计算，欧氏长度向上取整。 |
| **Anya／Polyanya 风格区间搜索** | 前者使用横向自由栅格条带，后者默认合并重复条带，也可通过库传入凸多边形导航网格。搜索状态包含门户上的可见区间和当前拐点。两种模式共享区间求解器，界面显示几何长度。该模块允许接触边界，使用浮点几何，可用于可视化和独立几何查询。 |

原生库提供 `JpsPlus`、`CompressedPathDatabase`、`ContractionHierarchy`、`SubgoalGraph`、`IncrementalGridSearch` 和 `NavigationMesh`。C ABI 的入口及句柄生命周期见 [pathlab.h](include/pathlab/pathlab.h)。RTS 的接入方式见下节。

在分层模式中，所选算法细化当前分区内的阶段点。RTS 按移动层、占地边长和分区缓存局部索引，最多保留 8 个最近使用的分区配置。LPA* 和 D* Lite 可以复用同一单位、同一分区与阶段终点的搜索状态。LPA* 同时要求阶段起点相同，D* Lite 可以更新起点。Theta* 和两种区间算法的连续路径会转换为整数格步，再检查占地、斜角和坡道。局部预算耗尽或结果不适用时，使用分区内的常规细化。

### 2. 寻路空间组织

| 组织方式 | 粗路径与适用场景 |
| --- | --- |
| **算法默认** | 2D 使用算法自带的网格或索引。RTS 的 A*、Dijkstra、JPS 和流场直接走网格，其余算法采用 HPA* 粗路径。 |
| **HPA\*** | 用跨区入口建图，适合在静态地图上做多次长距离查询。路径受入口选取影响。 |
| **MMA** | 用分区内连通区的代表点建图，适合关注大图索引大小和粗路径开销的场景。路径受跨区口选取影响。 |
| **HAA\*** | 在门户边上标注各占地尺寸的通行代价，适合多种尺寸共享拓扑。RTS 在平坦地形使用尺寸标注图，遇到坡道等边限制时采用带通行边检查的 HPA*。 |

| 分层设置 | 界面可调参数 |
| --- | --- |
| 共用 | 正方形分区边长为 **32–64 的偶数**，可设置抽象扩展预算并开关分区边界显示。回放事件上限用于二维搜索回放，RTS 时间轴保留最近 600 个模拟帧 |
| HPA*、HAA* 与 RTS 的 HPA* 粗路径 | 入口选取可以用中点、按宽度选中点或两端，或按间隔取点。宽入口阈值与采样间隔为 2–64 格 |
| MMA | 代表点可向分区中心或连通区质心靠近。跨区口可选距两个代表点较近的候选口或候选口中位点 |

抽象扩展预算设为零表示不限。回放事件上限设为零时直接显示结果。事件截断后仍能查看完整查询的路径代价、图规模和耗时。底层库接受 4–64 的偶数分区边长，便于小图和单元测试。

C++ 可用 `Hierarchy` 创建 HPA* 或 MMA 索引，用 `AnnotatedHierarchy` 创建带占地尺寸标注的门户图。方法出处和取舍见[论文与参考资料](#论文与参考资料)。

### 3. 单位避让规则

避让规则决定单位同一帧怎样前进、等待或让行。

| 单位避让规则 | 行为 |
| --- | --- |
| 常规避让 | 按既有路径规则处理占格、冲突和局部修复。 |
| SC2 风格推挤 | 大单位优先推动较小的同层单位。1 × 1 与 2 × 2 也可推动同尺寸空闲单位。 |
| PIBT 协作 | 前方单位挡路时，递归协调让行并在候选位置冲突时回退。 |
| LaCAM 协作 | 对当前冲突做预算受限的联合状态搜索，每次协调最多迭代 24 次，再执行选出的下一帧。 |
| 时空预约 | 按单位顺序规划未来至多八步，检查预约的位置和移动期间的扫掠。 |

后三种规则优先执行合法且互不冲突的计划步。出现冲突时才启动协调，按同一模拟帧同时更新占格。LaCAM 和时空预约若在短窗口内无完整解，仍可采用已验证的下一步或等待。一条让行链耗尽预算时，其他已验证的安全移动仍可执行。这些规则使用自己的碰撞协调，切换到它们时界面会收起「分层路径修复」。

#### 2D 空地图演示

在「单位避让规则」选择常规避让、SC2 风格推挤、PIBT、LaCAM 或时空预约，再点击「演示避让」。演示使用 RTS 模拟器，在独立的 128 × 128 空地图上回放。可以暂停、单步和拖动时间轴，结果区显示到达单位数和全程被推挤次数。点击「返回地形」回到原来的地图。比较避让规则时可保持寻路算法和空间组织设置一致。

展开「多单位起终点」可编辑最多 16 行，每行填写 `起点X 起点Y 终点X 终点Y 碰撞边长`。碰撞边长可设为 1–7 格，起终点相同的单位原地待命。默认场景中两个大单位相向而行，小单位穿过行进路线。

#### RTS 分层路径修复

使用常规避让或 SC2 风格推挤时，可进一步选择分层路径修复方式。

| 分层路径修复 | 适合观察的行为 |
| --- | --- |
| 自动组合 | 根据堵塞情况选择预约、短时协作、局部修复或抽象层重规划 |
| 等待腾位 | 保留路线，等前方占位清除 |
| 窄口预约 | 按等待顺序分配跨区窄口的通行权 |
| 短时协作避让 | 预测未来四步的冲突，实际移动时仍检查占格和扫掠碰撞 |
| 局部 A* | 在 3 × 3 分区窗口内接回原路线的阶段点 |
| 抽象层重规划 | 避开附近被占用的跨区口，生成新的粗路线后逐段细化 |

原生库还提供 `plan_agents`，用于提交多个单位的起终点和占地，单独执行多单位规划。

## RTS 与联机

### 操作和碰撞

| 操作 | 方法 |
| --- | --- |
| 选择与移动 | 左键点选，从空地拖框多选，Shift + 框选追加。拖动已选单位可将整组直接摆放到落点，保留相对站位并取消原移动指令。主地图和小地图右键用于寻路。 |
| 快捷编组 | 选中单位后按 Shift + 1–9 保存或覆盖编组，直接按 1–9 召回。也可用「保存编组」和编号按钮操作。编组由各客户端独立管理。 |
| 移动速度 | 在「单位操作 → 移动与编组」选择 1×、2×、3× 或 4×，应用到本次选中的单位。1× 每帧最多走一步，其他倍率按倍数增加步数。联机时可修改自己控制的单位。 |
| 复制 | 单机按住 Alt 拖动已选单位，将副本直接摆放到落点。副本继承移动层、占地尺寸和移动速度，原单位继续执行原有指令。 |
| 摆放与移除 | 在「单位操作」选择地面或飞行，再切换「添加单位」或「移除单位」。可摆放数量取决于地图和碰撞体积。Esc 返回选择模式。 |
| 碰撞体积 | 单位可设为 1 × 1 至 7 × 7。选中单位可查看实时占格，也可开关占格和移动方向线 |
| 修改地形 | 地面阻挡和建筑限制地面单位，禁飞限制飞行单位，实体墙同时限制两类单位。修改在帧边界生效，与单位占地冲突的涂改会被拒绝 |

拖放只检查落点。整组中任一单位超出地图或其占地与地形、其他单位冲突时，整次操作取消。

每个模拟帧以整数格处理位置与碰撞，画面在相邻帧间插值。黄框表示碰撞体的显示位置，高亮只计算有面积交集的格子。偶数边长的整数锚点向正 X、正 Y 方向多占一格。桌面 RTS 的地面和飞行单位共享动态占格，各自按所属移动层检查静态地形。

单位速率保存在原生模拟状态中。高速单位在同一模拟帧内分多步移动，每一步都检查地形、占格和扫掠碰撞。回放沿这些步骤插值。C++ 用 `Unit::move_speed` 或 `Squad::set_unit_move_speed` 设置。C ABI 对应 `pl_squad_set_unit_move_speed` 和 `pl_squad_unit_move_speed`。联机两端都需要支持协议 16。

单机行进中可以再次右键改向。上一条原生请求未返回时，新指令会排队。连续给同一批单位改向时，队列保留最新目的地。界面分别显示等待原生模拟帧和持续无位移导致模拟停止。单机会话在连续 16 帧无位移且没有待处理规划或有效修复时停止推进。仍可右键下达新指令。

### RTS 分层规划与性能时间轴

1. **加载地图**。预建静态通行数据和当前算法的粗层索引。大图上的 MMA 还预计算抽象图地标距离。局部细化索引按需构建，首次构建计入该阶段的耗时。
2. **确定集结位**。点击处不可达时，分层算法从单位所在的连通区域选取邻近的分区代表点，再沿直线从点击处回查第一个可达格。编组在附近分配互不重叠、尽量留有间隔的集结位。启用分段规划且地图至少有 262,144 格时，分层编组指令每帧最多为两个单位规划粗路径。
3. **逐段前进**。接近当前段末尾时可预取下一段。单位受阻时按所选[单位避让规则](#3-单位避让规则)处理。

主地图下方的时间轴为收到寻路移动指令的单位显示轨道，保留最近 600 个模拟帧的事件与回放。轨道列表可上下滚动，Ctrl + 滚轮缩放，Shift + 滚轮平移。点击关键帧查看接口、调用次数和耗时。行首统计按整个会话累计。在历史帧下达新指令时，会从该帧启动新会话。

### 双客户端帧同步

1. 两端运行同一版本的 Windows 图形版。当前联机协议为 **v13**，房间初始场景包含寻路空间组织设置，移动和拖放指令携带选中单位的编号列表。房主在「多人帧同步」中点击「开服」，将局域网 IPv4、端口和 8 位房间码交给另一端。默认端口为 **TCP 47880**，同机双开可用 `127.0.0.1:47880`。
2. 另一端填写连接信息并加入。两人入房后，房主点击「开始同步」，或右键下达移动指令。从房主当前的地图和单位布局起步。
3. 单位按编号轮流分配，金色编号为本机可控单位。两端都能看到全部单位。寻路算法和空间组织随初始场景下发。移动、地形、建筑和己方占地调整通过同步指令提交，房主可在局内切换避让规则和分层路径修复方式。

房主按固定玩家顺序合并同一帧的输入，各端用本机引擎推进，再在下一次提交时比较状态哈希。目标速率为每秒 10 个逻辑帧，慢客户端会拖慢全局。哈希不一致时暂停并显示诊断信息。暂停画面回放时网络同步继续，点击「回到实时」可追到最新状态。

## 接入与测试

安装会导出头文件和 `PathLab::pathlab`。Windows 默认生成静态 `pathlab.lib`。第三方 CMake 工程可用 `-DCMAKE_PREFIX_PATH=<安装目录>` 指向安装位置。C 调用方也应启用 CXX，以链接 C++ 运行库。

版本号格式为 `1.0.<提交数>`，末段取构建时的 `git rev-list --count HEAD`。两个公共头文件都提供 `PATHLAB_VERSION_STRING`、`PATHLAB_VERSION_MAJOR`、`PATHLAB_VERSION_MINOR`、`PATHLAB_VERSION_COMMIT` 和 `PATHLAB_COMMIT_SHA`。查询已链接库时，C 使用 `pl_version()` 和 `pl_commit_sha()`，C++ 使用 `pathlab::version()` 和 `pathlab::commit_sha()`。界面顶部的短 SHA 链接到对应的 GitHub 提交。

从浅克隆或不含 Git 历史的源码包构建时，可在 CMake 配置阶段传入 `-DPATHLAB_COMMIT_COUNT=<完整提交数>` 和 `-DPATHLAB_COMMIT_SHA=<提交 SHA>`。无法取得提交数时使用 `1.0.0`，缺少 SHA 时接口返回 `unknown`。

```cmake
find_package(PathLab CONFIG REQUIRED)
target_link_libraries(your_target PRIVATE PathLab::pathlab)
```

仅构建库时，可关闭 `PATHLAB_BUILD_DEMO`、`PATHLAB_BUILD_LAB` 和 `BUILD_TESTING`。也可用 `add_subdirectory` 引入源码。C 示例演示网格查询与句柄释放。C++ 示例演示搜索事件、索引复用和逐帧编组移动。[C 示例](examples/integrate.c) · [C++ 示例](examples/integrate.cpp)

```cpp
#include <pathlab/pathlab.hpp>

int main() {
    pathlab::Grid grid(128, 128);
    grid.set_blocked({50, 50});
    pathlab::Hierarchy index(grid, pathlab::Abstraction::hpa, 32);
    const auto route = index.find({8, 8}, {110, 100});
    return route.status == pathlab::SearchStatus::found ? 0 : 1;
}
```

- **网格**。`Grid` 最多支持 67,108,864 格。二维 8 邻接，三维 26 邻接。轴向、平面对角线和体对角线代价分别为 10、14、17。
- **索引和预算**。`Hierarchy` 持有地图快照，可复用并并行发起只读查询。静态障碍变化后需刷新索引。普通搜索和抽象查询分别按确定性的节点扩展数计预算，耗尽会返回独立状态。
- **编组选项**。C++ 创建 `Squad` 时用 `RtsOptions::algorithm`、`RtsOptions::space` 和 `RtsOptions::movement` 分别指定三项。`RtsSpace::automatic` 沿用所选算法的默认空间组织。C ABI 通过 `pl_rts_default_options()` 和 `pl_squad_create_with_options` 继续使用同一组预设算法枚举，其中包含 HPA*、MMA、HAA*，避让规则由 `pl_squad_set_movement_rule` 设置。
- **帧级接口**。C++ 用 `Squad::command(target, ids)` 和 `Squad::step()` 下达指令与推进。C ABI 对应 `pl_squad_command_selected` 和 `pl_squad_step`。运行中使用 `set_movement_rule` 切换移动规则，使用 `set_avoidance` 切换分层路径修复，两者各有对应的 C 接口。
- **生命周期**。C++ 的 `RtsMap` 需比使用它的 `Squad` 活得更久。C ABI 的编组句柄保留内部地图对象。
- **复现和帧同步**。使用同一构建的引擎、地图、单位 ID 与输入顺序，每帧调用一次 `step`。固定工作量预算和稳定排序决定模拟进度，计时用于性能统计。Anya／Polyanya 风格细化包含浮点几何，跨平台一致性需单独验证。已验证的双客户端场景见下方回归记录。

下面用 C++ 组合 CH、MMA 和 PIBT，并逐帧推进。

```cpp
#include <pathlab/pathlab.hpp>

int main() {
    using namespace pathlab;
    RtsMap map(128, 128);
    RtsOptions options;
    options.algorithm = RtsAlgorithm::contraction;
    options.space = RtsSpace::mma;
    options.movement = RtsMovement::pibt;
    options.incremental_hierarchy = true;
    options.shared_unit_occupancy = true;
    Squad squad(map, {{1, {8, 8}, Layer::ground, 0, 3},
                      {2, {8, 14}, Layer::ground, 0, 3}}, options);
    squad.command({100, 96}, {1, 2});
    for (int tick = 0; tick < 200; ++tick) squad.step();
}
```

| 启动参数 | 功能 |
| --- | --- |
| `--help` | 显示常用启动参数 |
| `--serve <port>` | 在指定端口启动本机界面服务，手动打开浏览器。局域网帧同步端口在 RTS 界面中另设 |
| `--c-example`、`--cpp-example` | 运行指定的接入示例 |
| `--tests` | C/C++ 回归测试和基本大图测试 |
| `--c-tests`、`--cpp-tests` | 单独运行对应语言的回归测试 |
| `--full` | 运行完整 4096 × 4096 基准与回归 |
| `--bench-hpa`、`--bench-mma` | 单独测量相应分层索引的内存、构建时间和粗路径查询 |

也可将 [examples](examples/CMakeLists.txt) 单独接入安装包进行验证：

```powershell
cmake -S examples -B build/external-lab "-DCMAKE_PREFIX_PATH=$PWD/build/install"
cmake --build build/external-lab --config Release
```

## 性能基准

### 内存监控与分配器

「寻路内存」显示原生进程中已跟踪缓冲区的采样占用、各类别峰值、存活块数和累计分配次数。二维模式显示查询时的快照，RTS 随模拟响应更新。峰值按进程累计。统计覆盖网格与位图、地形和通行缓存、动态占格、分层索引、搜索工作区和流场。单位路径、时间轴历史、应用界面和分配器自身开销在这些指标之外。

C++ 调用 `pathlab::set_allocator`，C 调用 `pl_set_allocator`。在执行构图或查询的线程上设置回调后，后续受跟踪的缓冲区会经由该分配器取得内存。每块内存保留分配时的释放回调，可以在更换分配器或跨线程后正确释放。调用方需保证回调上下文存活至最后一个关联内存块被释放，且释放回调可在实际释放线程上安全执行。分配回调接收字节数和对齐要求，失败时返回空指针。设置默认空参数可恢复系统分配器。

`pathlab::memory_usage` 与 `pl_get_memory_usage` 可查询同一组进程级统计。网格障碍掩码按位存储，小搜索图使用连续记录数组，减少逐页分配和索引间接访问。

### 分层图连续存储

HPA* 的入口图和 MMA 的连通区图共用一套邻接存储。原先每个抽象节点持有一个独立的边数组，构建时要反复扩容，查询跨节点时也要访问不同的内存块。现在使用压缩稀疏行（CSR），按节点编号记录偏移量，每个节点的出边占据全局数组中连续的一段。遍历连通分量、计算 MMA 地标距离和执行抽象搜索都复用这段数据。

每条边的热数据只包含目标节点和整数代价，共 8 字节。MMA 的跨区出入口格子单独连续存放，生成阶段路径或检查跨区口时读取。HPA* 可由入口节点得到对应格子。构建阶段先记录无向连接，再按原加入顺序生成两个方向的边，保留原有的等价路径选择顺序。临时连接数组在构建结束前释放。

#### 4096 × 4096 分层索引 A/B

Windows x64、MSVC Release、Intel Core i5-12500H。使用同一张单长墙绕行图、32 × 32 分区、默认入口设置及四组固定起终点。每种算法在独立进程内建索引五次，建索引时间取中位数。每次预热后重复四组查询 16 轮，先计算单次平均，再取五组平均值的中位数。查询调用 `Hierarchy::plan`，只计粗路径，关闭回放采集。内存来自 `MemoryKind::hierarchy`，包含抽象索引持有的内存，查询工作区和地图位图分别计入各自类别。

| 指标 | HPA* 改造前 → 改造后 | MMA 改造前 → 改造后 |
| --- | ---: | ---: |
| 建完后索引占用 | 11.34 → 5.91 MiB（−47.9%） | 3.74 → 3.38 MiB（−9.7%） |
| 建完后索引存活块数 | 114,689 → 49,159（−57.1%） | 65,541 → 49,160（−25.0%） |
| 单次建索引的累计分配次数 | 424,718 → 98,481 | 114,140 → 49,326 |
| 构建期索引内存峰值 | 11.37 → 9.48 MiB | 3.77 → 3.97 MiB |
| 建索引耗时 | 274.80 → 259.82 ms | 151.39 → 143.85 ms |
| 单次粗路径查询耗时 | 7.05 → 6.84 ms | 1.25 → 1.20 ms |

HPA* 和 MMA 分别减少了 65,530 和 16,381 个常驻分配块。剩余分配还包括分区入口、连通标签和代表点等。MMA 在打包过程中同时持有临时连接和最终邻接数据，构建峰值增加约 0.20 MiB。两版的节点数、有向边数、四组查询的总抽象扩展数，以及阶段点与完整格点路径的校验摘要均一致。耗时是这组负载的观测值，未采集硬件缓存未命中计数。

另外在 2048 × 2048 的随机地图（种子 `2330439047`）上，用 16 个 3 × 3 地面单位分别测试了 HPA* 和 MMA。两版接收相同的三次远距离移动指令，逐帧比较 1,024 帧的单位状态，并每四帧比较一次原生状态哈希，结果一致。

```powershell
Start-Process .\build\install\bin\pathlab_lab.exe -ArgumentList '--bench-hpa' -Wait -RedirectStandardOutput "$PWD/pathlab-hpa.txt"
Start-Process .\build\install\bin\pathlab_lab.exe -ArgumentList '--bench-mma' -Wait -RedirectStandardOutput "$PWD/pathlab-mma.txt"
```

### 大图和 RTS 的其他关键优化

| 优化 | 节省的工作 | 生效范围与代价 |
| --- | --- | --- |
| 静态碰撞提前构建 | 加载时为已用的移动层和占地尺寸生成单位中心通行位图。需要坡度判定的地面地图还预存每格八方向通行掩码 | 同配置的单位共享。改图后刷新受地图版本约束的缓存，新占地尺寸首次出现时构建对应缓存 |
| 动态占格叠加 | 单位移动只更新占格位图。检查通行时先查静态位图，再按单位占地逐行读取动态位掩码 | 单位相互阻挡时可直接使用已有静态图。局部修复用带轮次标记的连续缓冲区复用本轮占格判断 |
| 路径逐段细化 | 大图编组每帧为最多两个待规划单位生成粗路径，只细化当前阶段，可预取下一段。阶段点直线可达时直接生成合法格步 | 局部避堵限定在 3 × 3 个分区内，每次局部 A* 最多扩展 128 个节点。需要长距离绕行时回到抽象层重规划 |
| HPA* / MMA 跨门户捷径 | 细化阶段在以当前分区为中心的九宫格里向前看最多四个路径点。门户的出口和入口各占一个点。局部终点能直达时优先走直线。更远的点若有明显缩短空间，再用局部 A* 验证 | 只接受至少比原门户链的距离下界省一格代价的 A* 路径。RTS 每帧所有单位合计最多 1,024 次视线步检查、2 次捷径 A* 和 128 次节点扩展。预算耗尽继续原来的阶段细化。 |
| 按搜索规模选记录布局 | 最多 16,384 个节点的小图和局部窗口使用连续记录。大二维图按 32 × 32 格分页，访问到页面时才分配 | 小图减少页表访问，大图避免为从未到达的区域初始化记录。全图流场仍需要为每格提供距离和方向 |
| 大图网格路径避堵 | 单位相互阻挡时，先短等，再用有界局部 A* 接回原路径。持续受阻时尝试更远的接回点 | 512 × 512 格及以上规模的非分层 RTS 网格。每次尝试最多扩展 192 个节点，持续受阻时最多 384 个，所有单位共享每帧 512 个节点的修复预算 |
| RTS 局部通行查询 | 普通网格和分层路径修复共用连续的占格缓存。检查相邻格时直接用行步长定位，对空闲的占格行跳过坐标转换 | 缓冲区在编组创建时分配，每次搜索用新轮次标记。2048 × 2048 默认分区下，大图普通网格最多额外常驻 144 KiB |
| RTS 实时帧回包 | 用连续缓冲区编码单位快照和性能记录。单机播放只请求尚未收到的帧 | 保留每单位性能记录、移动方向和回放。命令与联机同步继续返回指令所在帧 |

#### 跨门户捷径对比

128 × 128 测试图使用 32 × 32 分区、3 × 3 碰撞体积，固定从 `(24, 4)` 到 `(42, 4)`。HPA* 使用中点门户，MMA 使用默认跨区点。原路径为了经过采样门户先绕向 `y = 16`。两种算法在空地上均从 25 步降到 18 步，捷径 A* 扩展为 0。在 `(29, 4)` 放一个障碍后，两种算法同样走 18 步，路径代价从 318 降到 196，捷径 A* 扩展了 28 个节点。

2048 × 2048 随机图（种子 `2330439047`）的 RTS 测试使用 16 个 3 × 3 单位、32 × 32 分区、常规避让，向远端发出同一条编组移动指令。两版的 16 个单位均到达，逐帧检查占格无重叠。捷径 P95 统计发生捷径尝试帧中的逐单位捷径接口耗时之和。

| 空间组织 | 16 个单位总步数 | 全队到达帧 | 新版捷径耗时 P95 |
| --- | ---: | ---: | ---: |
| HPA* | 25,531 → 25,255 | 1,689 → 1,660 | 0.008 ms |
| MMA | 26,758 → 26,504 | 1,734 → 1,786 | 0.008 ms |

编组到达时间同时受动态让行影响。这组 MMA 路线更短，但最后一个单位晚了 52 个模拟帧到位。

#### 两队对穿的帧耗时对比

两队对穿的 A/B 测试使用同一张 2048 × 2048 随机图（种子 `2330439047`）、42 个 3 × 3 地面单位、A* 和常规避让。Windows x64 Release，新旧版本各交替运行五次，下面取各轮指标的中位数，统计从发出移动指令后的 227 个实时回包。原生接口时间是时间轴中该帧所有单位接口的耗时总和。HTTP 时间还包括原生帧处理、序列化、接收和解码。

| 指标 | 优化前 | 优化后 |
| --- | ---: | ---: |
| 单帧已记录原生接口耗时 P95 | 1.89 ms | 0.90 ms |
| 单帧 HTTP 请求与解码耗时 P50 | 12.25 ms | 6.70 ms |
| 单帧 HTTP 请求与解码耗时 P95 | 17.62 ms | 9.92 ms |
| 单帧回包大小中位数 | 35.69 KiB | 25.20 KiB |

两版的逐帧单位状态摘要一致。42 个单位全部完成对穿并到达编队位置，未发现单位占格重叠或进入阻挡地形。

### 组合与 RTS 回归记录

| 场景 | 验证结果 |
| --- | --- |
| 2D 128 × 128 绕墙图，3 × 3 占地 | 13 种查询算法分别搭配 HPA*、MMA 和 HAA*。39 种组合均绕开长墙并到达目标，回放均包含抽象扩展和阶段细化事件。 |
| Windows 图形版 | 在 2D 验证 CH、Subgoal Graph、Polyanya 风格分别搭配 MMA，并以 CH、MMA 和 PIBT 运行空地图演示。在 RTS 验证 Subgoal Graph、HAA* 下的框选和移动指令。 |
| 128 × 128 绕墙图，3 × 3 地面单位 | 10 个新增 RTS 寻路选项均生成阶段路径，并到达指定目标。C ABI 另外覆盖了 Theta* 查询和 PIBT 移动入口。 |
| 两个 3 × 3 单位迎面通过 | PIBT、LaCAM 和时空预约均到达各自目标，每步扫掠检查未出现重叠。启用性能时间轴前后的模拟哈希一致。 |
| 2048 × 2048 随机图，种子 `2330439047`，16 个 3 × 3 单位 | 使用 JPS+ 细化和 PIBT，行进中远距离改向，8 种下令时机各观察后续 240 帧，模拟均继续推进。桌面版也验证了延迟上一条请求返回时，小地图的最新指令仍然生效。 |
| 两个独立 LAN 客户端 | 以 CH、MMA、PIBT 开局，房主先后切换 LaCAM 和时空预约。52 帧的状态与哈希逐帧一致。 |

绕墙、迎面通过和 C ABI 回归可用 `ctest --test-dir build -C Release --output-on-failure` 运行。[C++ 回归](test/native.cpp) · [C 回归](test/native.c)

### 完整路径算法对照

#### 地图与计时口径

| 项目 | 设置 |
| --- | --- |
| 地图 | 4096 × 4096，使用 2D 界面相同的 `randomTerrain` 生成器，随机种子 `2330439047` |
| 起点与终点 | `(520, 1768)` → `(3576, 2840)`，单位占地 1 × 1 |
| 分层设置 | 32 × 32 分区，默认入口和代表点策略 |
| 测试环境 | 2026-12-06，Windows x64，MSVC Release，Intel Core i5-12500H，15.7 GiB 内存 |

成功的组合各顺序运行 3 次，表中取中位数。遇到超时、输入上限或未找到路径时记录状态并结束该组。每次启动新的原生进程，读取同一份障碍位图并重新建索引。计时覆盖原生预处理、搜索和完整路径构建，关闭回放采集。进程启动、地图生成与读入、JSON 序列化和界面渲染均在计时区间外。

「预处理」是原生查询入口单独计时的索引构建。「查询」包含路径重建，以及查询过程中按需建立的索引和工作区。分层组合的查询时间包含粗路径搜索、分区内预处理和完整细化。合计按每次运行的两阶段之和取中位数。

```powershell
cmake --build build --config Release --target pathlab_demo
node tools/bench-grid.mjs build/Release/pathlab_demo.exe 3
```

脚本以 JSON Lines 输出每轮原始样本、状态和地图位图的 SHA-256。单次查询进程的超时上限为 120 秒。可在重复次数后加 `'CH@MMA'` 这样的筛选项，只复测指定组合。[基准脚本](tools/bench-grid.mjs)

#### 13 种寻路算法单独运行

| 寻路算法 | 预处理（ms） | 查询（ms） | 合计（ms） | 路径代价、长度或状态 |
| --- | ---: | ---: | ---: | --- |
| A\* | — | 842.60 | 842.60 | 35,112 |
| Dijkstra | — | 7,969.86 | 7,969.86 | 35,112 |
| JPS | — | 8.92 | 8.92 | 35,112 |
| 流场 | — | 8,501.22 | 8,501.22 | 35,112 |
| Theta\* | — | — | — | 超过 120 s |
| JPS+ | 11,550.00 | 8.21 | 11,558.21 | 35,112 |
| LPA\* | — | 6,757.89 | 6,757.89 | 35,112 |
| D\* Lite | — | 3,417.86 | 3,417.86 | 35,112 |
| CPD | 6,627.84 | 0.68 | 6,628.52 | 35,112 |
| CH | — | — | — | 超出 262,144 格的全图索引上限 |
| Subgoal Graph | — | — | — | 超出 262,144 格的全图索引上限 |
| Anya 风格 | 371.17 | 257.71 | 628.88 | 达到搜索预算 |
| Anya 风格（提高预算） | 599.48 | 11,077.30 | 11,737.58 | 3,387.24 格 |
| Polyanya 风格 | 317.00 | 16.56 | 333.55 | 3,387.24 格 |

普通网格算法和分层细化结果使用 10／14 的整数格步代价。Theta* 的直线段按欧氏长度折算整数代价，Anya／Polyanya 风格直接显示几何长度，三种口径分别解读。Anya 风格的默认扩展预算为 100,000，补测将预算提高到 2,000,000。计时栏的「—」表示该阶段未单独计时，或该组未完成。

在这张图上，JPS 用 8.92 ms 得到了与 A* 相同的整数代价。CPD 从已有目标表取路的中位数为 0.68 ms，首次生成该目标的方向表用了 6,627.84 ms。JPS+ 的预处理为 11,550 ms，复用跳点表后查询为 8.21 ms。

#### 寻路算法与空间组织组合

| 寻路算法 | 空间组织 | 预处理（ms） | 查询（ms） | 合计（ms） | 路径代价或状态 |
| --- | --- | ---: | ---: | ---: | --- |
| A\* | HPA\* | 2,764.88 | 5.11 | 2,769.22 | 35,370 |
| A\* | MMA | 641.89 | 5.57 | 647.90 | 37,526 |
| A\* | HAA\* | 9,447.04 | 9.90 | 9,456.94 | 35,370 |
| JPS | HPA\* | 3,472.65 | 13.70 | 3,486.29 | 35,370 |
| JPS | MMA | 575.28 | 34.27 | 609.55 | 37,526 |
| Theta\* | HPA\* | 5,810.56 | 76.94 | 5,887.50 | 35,370 |
| Theta\* | MMA | 775.43 | 62.01 | 837.32 | 37,526 |
| JPS+ | HPA\* | 5,321.99 | 54.16 | 5,376.15 | 35,370 |
| JPS+ | MMA | 628.63 | 63.74 | 690.64 | 37,526 |
| CH | HPA\* | 3,980.14 | 1,926.18 | 5,906.32 | 35,370 |
| CH | MMA | 879.51 | 3,665.96 | 4,545.47 | 37,526 |
| Subgoal Graph | HPA\* | 5,865.99 | 209.90 | 6,065.01 | 35,370 |
| Subgoal Graph | MMA | 930.05 | 192.20 | 1,129.23 | 37,526 |
| Polyanya 风格 | HPA\* | 5,385.23 | 14.09 | 5,399.32 | 35,370 |
| Polyanya 风格 | MMA | 974.31 | 20.08 | 1,000.42 | 37,526 |

两张表使用同一位图和起终点。组合的局部索引只覆盖当前分区，因此 CH 和 Subgoal Graph 可以在这张大图上完成查询。分层路径受跨区点选择影响。局部查询达到预算或未得到合法格步时，阶段细化使用分层索引的常规流程。

以 A* 细化为例，HPA* 和 MMA 的完整查询分别为 5.11 ms 和 5.57 ms，路径代价分别比全图 A* 高 0.73% 和 6.88%。HAA* 本轮只为 1 × 1 占地建立标注，表中的预处理包含门户标注与用于阶段细化的 HPA* 索引。

## 论文与参考资料

### 寻路算法参考

| 方法和文献 | PathLab 采用的部分与对照价值 |
| --- | --- |
| **A\*** · Hart、Nilsson、Raphael，1968。[A Formal Basis for the Heuristic Determination of Minimum Cost Paths](https://ai.stanford.edu/~nilsson/OnlinePubs-Nils/PublishedPapers/astar.pdf) | 用已走代价和启发式排序，以少于无启发式搜索的工作量寻找路径。它也是局部修复与代价对比的基准。 |
| **Dijkstra** · Dijkstra，1959。[A note on two problems in connexion with graphs](https://link.springer.com/article/10.1007/BF01386390) | 提供无启发式的距离基准。流场将距离传播的起点放在公共目标，从而让多个起点复用同一份距离与方向。 |
| **JPS** · Harabor、Grastien，2011。[Online Graph Pruning for Pathfinding on Grid Maps](https://ojs.aaai.org/index.php/AAAI/article/download/7994/7853) | 利用均匀网格中等价路线的对称性跳过中间格，减少堆操作。适合需要精确路径代价的二维大图。 |
| **JPS+** · Harabor、Grastien，2014。[Improving Jump Point Search](https://www.harabor.net/data/papers/harabor-grastien-icaps14.pdf) | 把重复的跳点扫描移到静态预处理阶段，用于对照时间和额外内存。 |
| **CPD** · Botea，2012。[Fast, Optimal Pathfinding with Compressed Path Databases](https://research.ibm.com/publications/fast-optimal-pathfinding-with-compressed-path-databases) | 压缩第一步方向，用于观测反复查询同一批目标时的低延迟查表。 |
| **Subgoal Graph** · Uras、Koenig、Hernández，2013。[Subgoal Graphs for Optimal Pathfinding in Eight-Neighbor Grids](https://doi.org/10.1609/icaps.v23i1.13568) | 用障碍角点和保持八方向最短距离的边压缩网格查询，适合在二维地图与 RTS 分区中对照。 |
| **CH** · Geisberger、Sanders、Schultes、Delling，2008。[Contraction Hierarchies: Faster and Simpler Hierarchical Routing in Road Networks](https://publikationen.bibliothek.kit.edu/en/1000015090) | 收缩节点时用见证搜索判断是否需要捷径，查询后展开捷径得到实际格步。另有两种方法在网格上预计算与查询的比较。[Subgoal Graph 与 CH 对比](https://www.ijcai.org/proceedings/2018/209) |
| **Theta\*** · Daniel、Nash、Koenig、Felner，2010。[Theta*: Any-Angle Path Planning on Grids](https://arxiv.org/abs/1401.3843) | 二维实验在扩展邻居时检查父节点视线。RTS 的阶段直达与捷径也复用占地检查。 |
| **Anya、Polyanya** · Harabor 等，2016。Cui 等，2017。[Optimal Any-Angle Pathfinding in Practice](https://doi.org/10.1613/jair.5007) · [Compromise-free Pathfinding on a Navigation Mesh](https://www.ijcai.org/proceedings/2017/70) | 从论文采用以可见区间和拐点为状态的思路，用同一求解器对照条带栅格与凸多边形导航网格。 |
| **网格射线遍历** · Amanatides、Woo，1987。[A Fast Voxel Traversal Algorithm for Ray Tracing](https://www.eecs.yorku.ca/~amana/research/grid.pdf#page=1) | 参考按边界穿越顺序检查经过网格的方法。实现用整数比较，并额外验证实际采样步的单位占地和斜角通行。 |
| **网格路径拉绳** · Han、Uras、Koenig，2020。[Toward a String-Pulling Approach to Path Smoothing on Grid Graphs](https://idm-lab.org/bib/abstracts/Koen20n.html) | 为削减空地中的多余转向提供对照。PathLab 采用带预算的局部视线捷径，适应原有的整数步进和碰撞校验。 |
| **LPA\*、D\* Lite** · Koenig、Likhachev、Furcy，2004。Koenig、Likhachev，2002。[Lifelong Planning A*](https://www.sciencedirect.com/science/article/pii/S000437020300225X) · [D* Lite](https://publications.ri.cmu.edu/d-lite) | 复用搜索队列和代价以修补局部地形变化。D* Lite 也可以在同一 RTS 阶段终点下移动起点。 |

### 寻路空间组织参考

| 方法和文献 | PathLab 采用的部分与对照价值 |
| --- | --- |
| **HPA\*** · Botea、Müller、Schaeffer，2004。[Near Optimal Hierarchical Path-Finding（作者存档）](https://drive.google.com/file/d/1xsFg9THpG_T65OsRHsp6R5PFi9phIPdT/view?usp=drive_link) · [作者论文列表](https://sites.google.com/ualberta.ca/jonathanschaeffer/publications/artificial-intelligence) | 缓存分区入口之间的局部代价，反复查询时可在小得多的抽象图上规划。RTS 再逐段调用局部细化。 |
| **MMA** · Sturtevant，2007。[Memory-Efficient Abstractions for Pathfinding](https://sites.ualberta.ca/~nathanst/papers/mmabstraction.pdf) | 用每个分区内的连通区域代表点压缩抽象图。节点更少适合大地图反复查询，选定的跨区口会影响绕行长度。 |
| **ALT** · Goldberg、Harrelson，2005。[Computing the Shortest Path: A* Search Meets Graph Theory](https://www.microsoft.com/en-us/research/wp-content/uploads/2005/01/soda05.pdf) | 大型 RTS 地图的 MMA 索引预计算地标距离，用三角不等式引导搜索绕墙。地标计算放在地图加载期，可供多次指令复用。 |
| **HAA\*** · Harabor、Botea，2008。[Hierarchical Path Planning for Multi-Size Agents in Heterogeneous Environments](https://www.harabor.net/data/papers/harabor-botea-cig08.pdf) | 二维实验与平坦地形 RTS 均可用带尺寸标注的共享门户图，让同层的不同占地尺寸共用拓扑。 |
| **MRA\*** · Du、Islam、Likhachev，2020。[Multi-Resolution A*](https://cdn.aaai.org/ojs/18532/18532-77-22048-1-2-20210717.pdf) | 通过并行考虑多种分辨率来应对窄路与开阔区。可用于对照固定分区的 HPA* 和 MMA 在不同地图上的路径质量与开销。 |

### 单位避让规则参考

| 方法和文献 | PathLab 采用的部分与对照价值 |
| --- | --- |
| **WHCA\*** · Silver，2005。[Cooperative Pathfinding](https://ojs.aaai.org/index.php/AIIDE/article/view/18726) | 参考时空预约和短窗口思想。分层路径修复提供窄口预约和四步预测，独立的 RTS 时空预约规则最多向前规划八步。 |
| **PIBT** · Okumura、Machida、Défago、Tamura，2019。[Priority Inheritance with Backtracking for Iterative Multi-agent Path Finding](https://ijcai.org/proceedings/2019/76) | 让阻挡前进的单位暂时继承优先级，并在候选移动冲突时回退。RTS 只在需要协作时计算候选，并检查方形占地的移动扫掠。 |
| **LaCAM** · Okumura，2023。[LaCAM: Search-Based Algorithm for Quick Multi-Agent Pathfinding](https://ojs.aaai.org/index.php/AAAI/article/view/26377) | 惰性展开下一帧的联合位置约束。RTS 给搜索固定的工作量预算，再取经过验证的下一步应用到当前帧。 |
| **LA-MAPF** · Li 等，2019。[Multi-Agent Path Finding for Large Agents](https://cdn.aaai.org/ojs/4756/4756-13-7795-1-10-20190707.pdf) | 说明多格单位需要处理形状重叠。PathLab 检查完整方形占地和移动中的扫掠相交，可对照论文的多约束搜索器。 |
| **RHCR** · Li 等，2021。[Lifelong Multi-Agent Path Finding in Large-Scale Warehouses](https://arxiv.org/abs/2005.07371) | 为持续接收移动指令时的滚动窗口调度提供对照。可用于比较不同查看窗口对运算开销和通行率的影响。 |
| **ORCA** · van den Berg、Guy、Lin、Manocha，2011。[Reciprocal n-body Collision Avoidance](https://gamma.cs.unc.edu/ORCA/publications/ORCA.pdf#page=1) | 用连续速度选择来避让，适合对照更平滑的连续运动方案。PathLab 当前用整数占格、预约与扫掠检测维持确定性。 |

### 游戏操作与导航资料

- 《星际争霸》操作手册说明左键选取、右键下令。PathLab 沿用该 RTS 操作习惯。[官方手册操作页的镜像](https://devnonsense.com/pdf/StarCraft-manual.pdf#page=12)
- James Anhalt 等人的 GDC 2011 分享提供了游戏导航与单位交互的背景。PathLab 以此为设计参考，推挤优先级与占格按本项目的整数碰撞模型实现。[GDC 分享](https://www.gdcvault.com/play/1014515/AI-Navigation-It-s-Not)

## 许可与署名

本项目采用 [BSD 3-Clause 许可证](LICENSE)，允许自由使用、修改、商业使用和分发，包括分发修改后的版本。第一作者为 **liulikui**，这一身份已写入许可证的版权声明：

```text
Copyright (c) 2026 liulikui (original author of PathLab)
```

- 分发源码时，必须保留上述完整版权声明、许可条件和免责声明，其中包括第一作者署名。
- 分发二进制时，必须在随附文档或其他材料中完整附上上述版权声明、许可条件和免责声明。直接随包附上 `LICENSE` 即可。
- 未经事先书面许可，不得使用版权人或贡献者的名字为衍生产品背书或宣传。

`cmake --install` 会将许可证一并安装到 `<安装目录>/share/licenses/PathLab/LICENSE`（默认目录布局）。上述说明便于阅读，具体许可条件以 [LICENSE](LICENSE) 英文原文为准。
