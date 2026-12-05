# PathLab 寻路实验室

PathLab 是一个独立的 C++17 寻路库，提供 C ABI 和 CMake 安装目标。Windows 图形版可用来编辑地图、回放搜索、模拟 RTS 编组，并运行接入示例和性能基准。界面在浏览器中打开，寻路由本机 C++ 引擎执行。

[快速开始](#快速开始) · [地图与算法](#地图与算法) · [RTS 与联机](#rts-与联机) · [接入与测试](#接入与测试) · [性能基准](#性能基准) · [论文与参考资料](#论文与参考资料)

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
| **2D 网格** | 编辑障碍、指定起终点、比较算法、暂停或单步查看搜索过程 |
| **RTS 模拟** | 摆放单位、框选编组、移动、编辑地形、查看每个单位的性能时间轴 |
| **接入与测试** | 阅读 C/C++ 示例，运行回归测试和 4096 × 4096 基准 |

开发时可先构建 `pathlab_demo`，再运行 `node server.js` 并打开 [本地开发预览](http://127.0.0.1:4173/)。

## 地图与算法

二维与 RTS 演示的宽、高可独立设置。每边为 **128–4096** 范围内的 2 的幂。随机地形按种子生成，并保留一条连通走廊。主画布绘制当前视口，小地图用于查看全图和定位。滚轮缩放。二维模式支持 Shift + 拖动平移，RTS 模式可用中键拖动或点击「平移」。

| 算法 | 优先考虑的场景 |
| --- | --- |
| **A\*** | 单次查询、近距离或频繁改图，需要确定性最短路基准 |
| **Dijkstra** | 对照有无启发式的搜索行为，或检查距离传播 |
| **JPS** | 二维均匀网格，需要最短路且地图有较长的可通行区域 |
| **流场** | 多个起点共享同一目标，可以复用同一份距离与方向场 |
| **HPA\*** | 静态地图上的多次长距离查询，更重视路径质量和稳定的局部细化 |
| **MMA** | 静态大图上更重视抽象图大小与查询开销，能接受受选定跨区口影响的绕路 |

分层算法先在抽象图上规划，再细化成网格路径。HPA* 的节点是跨区入口，MMA 的节点是分区内部连通区域的代表点。两种方案都可能因入口选取而绕行。方法出处和取舍见[论文与参考资料](#论文与参考资料)。

| 分层设置 | 界面可调参数 |
| --- | --- |
| 共用 | 正方形分区边长为 **32–64 的偶数**。可设置抽象扩展预算、回放事件上限和分区边界显示 |
| HPA* | 入口选取可以用中点、按宽度选中点或两端，或按间隔取点。宽入口阈值与采样间隔为 2–64 格 |
| MMA | 代表点可向分区中心或连通区质心靠近。跨区口可选距两个代表点较近的候选口或候选口中位点 |

抽象扩展预算设为零表示不限。回放事件上限设为零时直接显示结果。事件截断后仍能查看完整查询的路径代价、图规模和耗时。底层库接受 4–64 的偶数分区边长，便于小图和单元测试。

## RTS 与联机

### 操作和碰撞

| 操作 | 方法 |
| --- | --- |
| 选择与移动 | 左键点选或框选，Shift + 框选追加。主地图和小地图均可右键下达移动指令 |
| 摆放与移除 | 在「单位编组」选择地面或飞行，再切换「添加单位」或「移除单位」。最多 16 个单位，Esc 返回选择模式 |
| 碰撞体积 | 单位可设为 1 × 1 至 7 × 7。选中单位可查看实时占格，也可开关占格和移动方向线 |
| 修改地形 | 地面阻挡和建筑限制地面单位，禁飞限制飞行单位，实体墙同时限制两类单位。修改在帧边界生效，与单位占地冲突的涂改会被拒绝 |

每个模拟帧以整数格处理位置与碰撞，画面在相邻帧间插值。黄框表示碰撞体的显示位置，高亮只计算有面积交集的格子。偶数边长的整数锚点向正 X、正 Y 方向多占一格。

「移动规则」独立于路径算法，可选常规避让或 SC2 风格推挤。推挤参考公开的游戏导航分享，采用 PathLab 的方形占地与整数规则。大单位优先推动更小的同层单位。1 × 1 与 2 × 2 也可推动同尺寸空闲单位。点击「推挤示例」可单独体验。

### 分层移动和堵塞处理

1. **加载地图**。按移动层与占地预建分层索引。大图上的 MMA 还预计算抽象图地标距离，用于引导绕障查询。
2. **确定集结位**。点击处不可达时，从单位所在的连通区域选取邻近的分区代表点，再沿直线从点击处回查第一个可达格。编组在附近分配互不重叠、留有间隔的集结位。大图的 HPA* 和 MMA 每帧为两个单位规划。
3. **逐段前进**。阶段点直线可达时，沿直线采样格子并跳过局部搜索。需要绕行时，在当前分区及相邻八个分区内进行局部修复，再用视线捷径缩减折线。直达和捷径都检查完整占地、斜角和坡道。接近当前段末尾时可以预取下一段。

| 分层避堵策略 | 适合观察的行为 |
| --- | --- |
| 自动组合 | 根据堵塞情况选择预约、短时协作、局部修复或抽象层重规划 |
| 等待腾位 | 保留路线，等前方占位清除 |
| 窄口预约 | 按等待顺序分配跨区窄口的通行权 |
| 短时协作避让 | 预测未来四步的冲突，实际移动时仍检查占格和扫掠碰撞 |
| 局部 A* | 在 3 × 3 分区窗口内接回原路线的阶段点 |
| 抽象层重规划 | 避开附近被占用的跨区口，生成新的粗路线后逐段细化 |

主地图下方的时间轴每个单位一行，保留最近 600 个模拟帧的事件与回放。滚轮缩放，Shift + 滚轮平移。点击关键帧查看接口、调用次数和耗时。行首统计按整个会话累计。在历史帧下达新指令时，会从该帧启动新会话。

### 双客户端帧同步

1. 两端运行同版本的 Windows 图形版。房主在「多人帧同步」中点击「开服」，将局域网 IPv4、端口和 8 位房间码交给另一端。默认端口为 **TCP 47880**，同机双开可用 `127.0.0.1:47880`。
2. 另一端填写连接信息并加入。两人入房后，房主点击「开始同步」，或右键下达移动指令。从房主当前的地图和单位布局起步。
3. 单位按编号轮流分配，金色编号为本机可控单位。两端都能看到全部单位。移动、地形、建筑和己方占地调整通过同步指令提交，移动规则与避堵策略由房主切换。

房主按固定玩家顺序合并同一帧的输入，各端用本机引擎推进，再在下一次提交时比较状态哈希。目标速率为每秒 10 个逻辑帧，慢客户端会拖慢全局。哈希不一致时暂停并显示诊断信息。暂停画面回放时网络同步继续，点击「回到实时」可追到最新状态。

## 接入与测试

安装会导出头文件和 `PathLab::pathlab`。Windows 默认生成静态 `pathlab.lib`。第三方 CMake 工程可用 `-DCMAKE_PREFIX_PATH=<安装目录>` 指向安装位置。C 调用方也应启用 CXX，以链接 C++ 运行库。

```cmake
find_package(PathLab CONFIG REQUIRED)
target_link_libraries(your_target PRIVATE PathLab::pathlab)
```

仅构建库时，可关闭 `PATHLAB_BUILD_DEMO`、`PATHLAB_BUILD_LAB` 和 `BUILD_TESTING`。也可用 `add_subdirectory` 引入源码。项目附带完整的 [C 示例](examples/integrate.c) 和 [C++ 示例](examples/integrate.cpp)，包含句柄释放、搜索事件、复用索引和逐帧编组移动。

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
- **编组和占地**。C++ 可用 `Grid::with_footprint`、`Squad::command(target, ids)`、`Squad::step`。C ABI 对应 `pl_grid_with_footprint`、`pl_squad_command_selected`、`pl_squad_step`。策略可通过 `Squad::set_avoidance` 或 `pl_squad_set_avoidance` 设置。
- **生命周期**。C++ 的 `RtsMap` 需比使用它的 `Squad` 活得更久。C ABI 的编组句柄保留内部地图对象。
- **复现和帧同步**。使用相同引擎版本、地图、单位 ID 与输入顺序，每帧调用一次 `step`。引擎采用整数代价与稳定的队列平局顺序。计时不参与模拟决策。

| 启动参数 | 功能 |
| --- | --- |
| `--c-example`、`--cpp-example` | 运行指定的接入示例 |
| `--tests` | C/C++ 回归测试和基本大图测试 |
| `--full` | 运行完整 4096 × 4096 基准与回归 |

也可将 [examples](examples/CMakeLists.txt) 单独接入安装包进行验证：

```powershell
cmake -S examples -B build/external-lab "-DCMAKE_PREFIX_PATH=$PWD/build/install"
cmake --build build/external-lab --config Release
```

## 性能基准

```powershell
Start-Process .\build\install\bin\pathlab_lab.exe -ArgumentList '--full' -Wait -RedirectStandardOutput "$PWD/pathlab-benchmark.txt"
```

下表来自一次 Windows x64、MSVC Release、Intel Core i5-12500H 的实跑。4096 × 4096 绕墙图使用四组固定查询，索引构建单独计时，关闭回放事件采集。

| 算法 | 建索引 | 单次查询平均 | 相对 A* 最大路径代价增幅 |
| --- | ---: | ---: | ---: |
| A* | — | 13,562.90 ms | 基准 |
| JPS | — | 18.02 ms | 0% |
| HPA* | 1,036.62 ms | 23.97 ms | 1.11% |
| MMA | 472.32 ms | 7.85 ms | 22.42% |

该图的 HPA* 索引有 65,532 个节点和 326,276 条有向边，MMA 有 16,384 个节点和 64,844 条有向边。另一张多道墙测试图的全图流场耗时约 24.49 秒。结果受地形、分区、追踪选项和机器负载影响。

在 4096 × 4096 网格上，一份双数组流场约占 128 MiB。JPS 的行列障碍位图约额外占 4 MiB。普通 A* 的搜索状态按 32 × 32 分块按需分配。浏览器预览的可视化限制和原生基准分开计算。

## 论文与参考资料

### 基础算法与实现依据

| 方法和文献 | PathLab 采用的部分与原因 |
| --- | --- |
| **A\*** · Hart、Nilsson、Raphael，1968。[A Formal Basis for the Heuristic Determination of Minimum Cost Paths](https://ai.stanford.edu/~nilsson/OnlinePubs-Nils/PublishedPapers/astar.pdf) | 用已走代价和启发式排序，以少于无启发式搜索的工作量寻找路径。它也是局部修复与代价对比的基准。 |
| **Dijkstra** · Dijkstra，1959。[A note on two problems in connexion with graphs](https://link.springer.com/article/10.1007/BF01386390) | 提供无启发式的距离基准。流场将距离传播的起点放在公共目标，从而让多个起点复用同一份距离与方向。 |
| **JPS** · Harabor、Grastien，2011。[Online Graph Pruning for Pathfinding on Grid Maps](https://ojs.aaai.org/index.php/AAAI/article/download/7994/7853) | 利用均匀网格中等价路线的对称性跳过中间格，减少堆操作。适合需要精确路径代价的二维大图。 |
| **HPA\*** · Botea、Müller、Schaeffer，2004。[Near Optimal Hierarchical Path-Finding（作者存档）](https://drive.google.com/file/d/1xsFg9THpG_T65OsRHsp6R5PFi9phIPdT/view?usp=drive_link) · [作者论文列表](https://sites.google.com/ualberta.ca/jonathanschaeffer/publications/artificial-intelligence) | 缓存分区入口之间的局部代价，反复查询时可在小得多的抽象图上规划。RTS 再逐段调用局部细化。 |
| **MMA** · Sturtevant，2007。[Memory-Efficient Abstractions for Pathfinding](https://sites.ualberta.ca/~nathanst/papers/mmabstraction.pdf) | 用每个分区内的连通区域代表点压缩抽象图。节点更少适合大地图反复查询，选定的跨区口会影响绕行长度。 |
| **ALT** · Goldberg、Harrelson，2005。[Computing the Shortest Path: A* Search Meets Graph Theory](https://www.microsoft.com/en-us/research/wp-content/uploads/2005/01/soda05.pdf) | 大型 RTS 地图的 MMA 索引预计算地标距离，用三角不等式引导搜索绕墙。地标计算放在地图加载期，可供多次指令复用。 |
| **Theta\*** · Daniel、Nash、Koenig、Felner，2010。[Theta*: Any-Angle Path Planning on Grids](https://arxiv.org/abs/1401.3843) | 采用文中讨论的视线后处理思路。能直达的阶段跳过搜索，已细化的路线尝试通过视线捷径减少折线。 |
| **网格射线遍历** · Amanatides、Woo，1987。[A Fast Voxel Traversal Algorithm for Ray Tracing](https://www.eecs.yorku.ca/~amana/research/grid.pdf#page=1) | 参考按边界穿越顺序检查经过网格的方法。实现用整数比较，并额外验证实际采样步的单位占地和斜角通行。 |
| **网格路径拉绳** · Han、Uras、Koenig，2020。[Toward a String-Pulling Approach to Path Smoothing on Grid Graphs](https://idm-lab.org/bib/abstracts/Koen20n.html) | 为削减空地中的多余转向提供对照。PathLab 采用带预算的局部视线捷径，适应原有的整数步进和碰撞校验。 |

### 多单位避堵与分层设计对照

| 方法和文献 | 对 PathLab 的启发或对照价值 |
| --- | --- |
| **WHCA\*** · Silver，2005。[Cooperative Pathfinding](https://ojs.aaai.org/index.php/AIIDE/article/view/18726) | 参考时空预约和短窗口思想。PathLab 把等待和预约集中在跨区窄口，并提供固定四步的局部预测。 |
| **PIBT** · Okumura、Machida、Défago、Tamura，2019。[Priority Inheritance with Backtracking for Iterative Multi-agent Path Finding](https://ijcai.org/proceedings/2019/76) | 为逐步让行和拥堵优先级提供对照。PathLab 的窄口按等待顺序预约，短时避让使用有限预测。 |
| **LA-MAPF** · Li 等，2019。[Multi-Agent Path Finding for Large Agents](https://cdn.aaai.org/ojs/4756/4756-13-7795-1-10-20190707.pdf) | 说明多格单位需要处理形状重叠。PathLab 检查完整方形占地和移动中的扫掠相交，可对照论文的多约束搜索器。 |
| **RHCR** · Li 等，2021。[Lifelong Multi-Agent Path Finding in Large-Scale Warehouses](https://arxiv.org/abs/2005.07371) | 为持续接收移动指令时的滚动窗口调度提供对照。可用于比较不同查看窗口对运算开销和通行率的影响。 |
| **HAA\*** · Harabor、Botea，2008。[Hierarchical Path Planning for Multi-Size Agents in Heterogeneous Environments](https://www.harabor.net/data/papers/harabor-botea-cig08.pdf) | 同一张抽象图可用通行标注服务不同尺寸和能力的单位。可作为 PathLab 按移动层和占地分别建索引时的内存对照。 |
| **MRA\*** · Du、Islam、Likhachev，2020。[Multi-Resolution A*](https://cdn.aaai.org/ojs/18532/18532-77-22048-1-2-20210717.pdf) | 通过并行考虑多种分辨率来应对窄路与开阔区。可用于对照固定分区的 HPA* 和 MMA 在不同地图上的路径质量与开销。 |
| **D\* Lite** · Koenig、Likhachev，2002。[D* Lite](https://publications.ri.cmu.edu/d-lite) | 复用先前搜索状态，适合比较频繁局部改图的开销。PathLab 当前会刷新对应索引，并单独处理动态单位占位。 |
| **ORCA** · van den Berg、Guy、Lin、Manocha，2011。[Reciprocal n-body Collision Avoidance](https://gamma.cs.unc.edu/ORCA/publications/ORCA.pdf#page=1) | 用连续速度选择来避让，适合对照更平滑的连续运动方案。PathLab 当前用整数占格、预约与扫掠检测维持确定性。 |

### 游戏操作与导航资料

- 《星际争霸》操作手册说明左键选取、右键下令。PathLab 沿用该 RTS 操作习惯。[官方手册操作页的镜像](https://devnonsense.com/pdf/StarCraft-manual.pdf#page=12)
- James Anhalt 等人的 GDC 2011 分享提供了游戏导航与单位交互的背景。PathLab 以此为设计参考，推挤优先级与占格按本项目的整数碰撞模型实现。[GDC 分享](https://www.gdcvault.com/play/1014515/AI-Navigation-It-s-Not)
