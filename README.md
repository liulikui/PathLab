# PathLab 寻路实验室

PathLab 是独立的 C++17 寻路库，提供 C ABI 和 CMake 安装目标。Windows 图形版把界面资源打包到一个 EXE，由默认浏览器显示，寻路与测试在同一个原生程序里运行。

## 构建与运行

在项目根目录执行。Windows 的 Visual Studio 生成器产物在 `build/Release/`。单配置生成器可传入 `-DCMAKE_BUILD_TYPE=Release`，产物直接在 `build/`。

```powershell
cmake -S . -B build
cmake --build build --config Release
ctest --test-dir build -C Release --output-on-failure
cmake --install build --config Release --prefix build/install
```

双击 `build/install/bin/pathlab_lab.exe`。应用会在默认浏览器打开本地图形页面，使用完毕可在「接入与测试」点「退出 PathLab」。开发时也可运行 `node server.js`，再打开 [浏览器开发预览](http://127.0.0.1:4173/)。

主界面提供「2D 网格」「RTS 模拟」和「接入与测试」。可编辑地形、指定起终点、暂停、单步或拖动搜索回放。HPA* 和 MMA 回放显示分区、抽象节点扩展和路径细化。RTS 模式可演示编组移动和动态重规划。原生库仍提供三维网格接口。

RTS 模式默认使用「选择单位」画笔。左键单选或拖框，Shift + 拖框追加单位，右键给所选单位下达集体移动指令。操作参考《星际争霸 1》。地面和飞行单位共享占格与集结位，移动时会检查轨迹是否相交。二维网格与 RTS 都可选择最大 4096 × 4096 的地图、生成带种子的随机地形，并用小地图定位。两种模式均可选 A*、Dijkstra、JPS、流场、HPA* 和 MMA。分层分区使用边长 4–64 的偶数正方形。[Blizzard 操作手册](https://ftp.blizzard.com/pub/misc/StarCraft.PDF#page=12)

选中单位后，主地图会高亮其当前碰撞占格，右侧显示每个选中单位的占地尺寸和总格数。「应用到」可选择某个单位调整占地，「显示单位占格」可同时查看未选中单位，「显示移动方向线」控制路径线。正在移动时修改地图，会在当前模拟帧应用并触发重规划。会把单位卡进障碍的改动会被拒绝。RTS 的 HPA*、MMA 先找抽象路线，后续每帧最多细化一段。界面使用原生模拟生成的结果进行插值回放。

主地图下方的性能时间轴每个单位一行，显示寻路接口调用次数、总耗时和逐帧耗时。点击单位查看接口明细，拖动时间轴定位回放。耗时仅用于诊断。

二维与 RTS 的界面都支持从 1 × 1 到 7 × 7 的方形占地。偶数边长在坐标的正 X、正 Y 方向各多占一格，以便网格定位保持整数。二维 C++ 调用端可用 `Grid::with_footprint(side)`，C 调用端可用 `pl_grid_with_footprint`。RTS 可设置单位的 `footprint_side`，调用 `Squad::command(target, ids)` 或 `pl_squad_command_selected` 只移动选中单位。JPS、HPA* 和 MMA 按带体积的可行格搜索，候选路径违反坡道或高地边规则时在 RTS 运动图上用 A* 重算。C++ 调用端可设置 `RtsOptions::shared_unit_occupancy` 启用跨层单位碰撞。

### 二维地图与分层参数

在「地图」里分别选择宽和高，每边支持 1–4096 范围内的 2 的幂。应用后保留与新尺寸重叠的障碍，超出范围的起终点会移入边界。用「生成地形」创建成片障碍和一条确保连通的曲折通道。同一尺寸和种子可以复现地形，「换种子」可重新随机。

大图在主画布上只绘制当前视口。小地图显示全图障碍、起终点及视口范围，点击可定位。用滚轮缩放，按住 Shift 拖动或使用「平移」移动视图。
二维视口会复用地形和搜索标记的分块缓存。平移和缩放的重绘与浏览器帧同步。原生服务使用每格一位的二进制障碍位图，4096 × 4096 的地图位图约为 2 MiB。

| 参数 | 可选值 |
| --- | --- |
| 两种算法 | 分区边长 4–64、抽象扩展预算、回放事件上限、显示分区边界 |
| HPA* | 中点采样、按宽度决定取一个中点或两个端点、按间隔取点。宽入口阈值和采样间隔可设为 2–64 格 |
| MMA | 代表点靠近分区中心或连通区质心。跨区口取最靠近两个代表点的通行口或候选通行口的中位点 |

扩展预算设为 0 时不限。回放事件上限设为 0 时直接显示搜索结果。达到记录上限时，界面仍会显示实际路径代价、抽象节点数、有向边数、建图和查询耗时。C++ 调用端可传入 `HierarchyOptions`，C 调用端可修改 `pl_hierarchy_default_options()` 返回的参数再调用 `pl_hierarchy_create_with_options()`。

## 接入 C 或 C++

`cmake --install build --config Release --prefix build/install` 会安装库和头文件。Windows 默认构建静态 `pathlab.lib`。第三方 CMake 项目可以配置 `-DCMAKE_PREFIX_PATH=<安装目录>`，然后链接导出的目标。C 调用方也应为 CMake 启用 CXX 语言，以便链接 C++ 运行库。

```cmake
find_package(PathLab CONFIG REQUIRED)
target_link_libraries(your_target PRIVATE PathLab::pathlab)
```

也可以用 `add_subdirectory` 接入源码构建。仅需库时可配置 `-DPATHLAB_BUILD_DEMO=OFF -DPATHLAB_BUILD_LAB=OFF -DBUILD_TESTING=OFF`。原生库只依赖 C++ 标准库。Windows 图形版可以直接运行，Node.js 用于可选的开发预览。

### 对接与测试入口

在图形界面的「接入与测试」页可切换 C 接入示例、C++ 接入示例、回归测试和完整大图基准。报告会显示在页面里，接入示例附有可展开的源码。自动化也可以对同一个 EXE 传入参数并捕获输出。

```powershell
Start-Process .\build\install\bin\pathlab_lab.exe -ArgumentList '--full' -Wait -RedirectStandardOutput "$PWD/pathlab-benchmark.txt"
```

`--tests` 执行 C 和 C++ 回归测试及基础大图测试。 `--full` 额外运行 4096 × 4096 全图流场与分层寻路基准。C 示例演示创建网格、调用 JPS 和释放句柄。C++ 示例演示读取 A* 搜索事件、复用 HPA* 索引，以及逐帧驱动 RTS 编组。

默认构建会编译这个入口，运行安装命令即可把它放到 `build/install/bin/`。`examples/` 也支持作为外部 CMake 工程，通过 `find_package(PathLab CONFIG REQUIRED)` 链接安装后的库。在 Windows 的项目根目录执行以下命令可验证这条接入方式。

```powershell
cmake --install build --config Release --prefix build/install
cmake -S examples -B build/external-lab "-DCMAKE_PREFIX_PATH=$PWD/build/install"
cmake --build build/external-lab --config Release
```

```cpp
#include <pathlab/pathlab.hpp>

pathlab::Grid grid(4096, 4096);
grid.set_blocked({100, 100});

const pathlab::Point start{20, 20}, goal{3500, 3500};
auto exact = pathlab::search(grid, start, goal, {pathlab::Algorithm::jps});

pathlab::Hierarchy index(grid, pathlab::Abstraction::hpa, 32);
auto route = index.find(start, goal);
```

```c
#include <pathlab/pathlab.h>

pl_grid* grid = pl_grid_create(4096, 4096, 1);
pl_hierarchy* index = pl_hierarchy_create(grid, PL_MMA, 32);
pl_result* route = pl_hierarchy_search(index, (pl_point){20,20,0},
                                       (pl_point){3500,3500,0}, 0, NULL, NULL);
if (route && pl_result_status(route) == PL_FOUND) {
    for (size_t i = 0; i < pl_result_path_size(route); ++i) {
        pl_point step;
        pl_result_path_at(route, i, &step);
        /* 使用 step.x、step.y、step.z */
    }
}
pl_result_destroy(route);
pl_hierarchy_destroy(index);
pl_grid_destroy(grid);
```

- `Grid` 支持最多 67,108,864 格。二维 8 邻接，三维 26 邻接。整数代价为 10、14、17，斜向移动检查相关中间格。
- `search` 提供 A*、Dijkstra、JPS 和流场。JPS 用于二维均匀网格。流场的 `distances` 和 `next` 可从任意可达格沿同一目标追踪路径。普通搜索的 `max_expanded` 与分层查询的 `max_abstract_expansions` 是确定性的节点预算，命中预算返回独立状态。JPS 的射线扫描和分层路径细化有各自的工作量。
- `Hierarchy` 持有建索引时的二维地图快照。修改静态障碍后，重新构建索引再用于新图。分区边长可选 4 至 64。索引构建后可复用，也可在多个线程只读查询。回调可选，默认关闭。
- `RtsMap` 可以设置地形和动态占地。`Squad::command` 设集结点，`Squad::step` 推进一帧，每单位最多移动一格。C++ 下地图需比编组活得更久。C ABI 的编组句柄会保有地图句柄指向的内部对象。
- 帧同步时，各端使用相同库版本、地图和单位 ID，并按固定顺序在每帧应用命令，再调用一次 `step`。优先队列有固定的平局排序，核心搜索与模拟不读取时间和随机数。

## 4096 × 4096 的选型

| 方案 | 适用场景 | 实现代价 |
| --- | --- | --- |
| **A*** | 频繁改图、短距离、需要最优代价 | 二维搜索状态按 32 × 32 分块按需分配。长距离绕障可能扩展大量格子 |
| **JPS** | 均匀网格，要求最优代价 | 大图维护行列障碍位图，关闭跟踪时每次检查一段 64 格的直线。位图在 4096² 上额外使用 4 MiB，改单格时同步更新 |
| **HPA*** | 静态地图、多次长距离寻路、重视路径质量 | 缓存分区入口之间的精确代价。抽样入口可能增加全局路径长度。[HPA* 原论文](https://webdocs.cs.ualberta.ca/~mmueller/ps/2004/hpastar.pdf) |
| **MMA** | 静态地图、多次长距离寻路、重视抽象图大小 | 每个分区的连通区域取一个代表点。用区域图规划，再通过选定的跨区口细化。这个细化策略可能产生较长绕行。[Sturtevant 原论文](https://sites.ualberta.ca/~nathanst/papers/mmabstraction.pdf) |
| **流场** | 多单位共享同一目标 | 4096² 的距离和方向数组合计 128 MiB，另有网格和搜索队列。适合缓存共享目标的结果或限制计算区域 |

本实现的 HPA* 和 MMA 各使用一个抽象层。若主场景是多尺寸地面单位，可进一步比较带通行标注的 HAA*。如果问题重点是同时搜索不同分辨率，MRA* 是另一类方案。[HAA* 原论文](https://www.harabor.net/data/papers/harabor-botea-cig08.pdf) · [MRA* 原论文](https://cdn.aaai.org/ojs/18532/18532-77-22048-1-2-20210717.pdf)

### 可复现基准

Windows x64、MSVC Release、Intel Core i5-12500H，跟踪关闭。绕墙场景是高墙使直达路线绕行，下面为同图四条查询的平均耗时，预处理单独计时。

| 算法 | 建索引 | 单次平均 | 这组查询最大代价增幅 |
| --- | ---: | ---: | ---: |
| A* | — | 1350 ms | 基准 |
| JPS | — | 1.85 ms | 0% |
| HPA* | 125 ms | 5.60 ms | 1.11% |
| MMA | 110 ms | 1.27 ms | 22.42% |

这组地图上的抽象图规模为 HPA* 65,532 个节点、326,276 条有向边，MMA 16,384 个节点、64,844 条有向边。另一个带多道墙的场景里，全图流场约 2.94 秒。以上均为合成场景实测，地图形状、分区大小、起终点和轨迹采集会改变结果。

```powershell
Start-Process .\build\install\bin\pathlab_lab.exe -ArgumentList '--full' -Wait -RedirectStandardOutput "$PWD/pathlab-benchmark.txt"
```

浏览器支持配置和运行 4096 × 4096 二维地图。大图使用分块概览与限量记录，JPS 大图回放保留跳点和扩展事件，大图流场显示提取后的路径。上面的基准程序用于单独测量原生算法。
