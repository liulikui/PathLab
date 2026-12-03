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

默认 RTS 地图使用地面与飞行混编，预设实体墙同时阻挡两类单位。「地面阻挡」和建筑只限制地面单位，「禁飞」只限制飞行单位。编辑地图可以用「实体墙」一笔设置两类阻挡。悬停地图格子可在小地图下方查看通行限制。

### SC2 风格推挤

RTS 的「移动规则」可独立选择「常规避让」或「SC2 风格推挤」，并与六种寻路算法组合。单位接触时按移动规则尝试推挤，空间不足时仍按当前地形与占位重新寻路。实现参考《星际争霸 2》公开介绍中的多单位导航思路，采用 PathLab 的整数方形占格和固定帧步进。[GDC 2011 导航分享](https://www.gdcvault.com/play/1014515/AI-Navigation-It-s-Not)

碰撞面积决定推挤优先级。大单位可以推动面积更小的同层单位，1 × 1 和 2 × 2 也可推动同尺寸的空闲单位。单位优先侧让，每次推挤最多移动一个邻格。地形、其他单位和双方整步的运动轨迹都会参与碰撞检查。点击「推挤示例」会开启推挤并保留当前寻路算法，再右键地图上的红色目标。被推单位会闪出橙色圈，性能时间轴也会记录推挤和让位。C++ 可设置 `RtsOptions::movement` 或调用 `Squad::set_movement_rule`，C ABI 可调用 `pl_squad_set_movement_rule`。

编队连续停滞时，引擎按当前单位位置和碰撞体积重新检查集结位。原位置无法通行时，会在集结区域内找可到达的替代位置。恢复搜索使用固定的节点预算，并在性能时间轴中计入对应单位的耗时。

选中单位后，主地图用黄框绘制随单位移动的碰撞体，并高亮碰撞体当前覆盖的格子。只计有面积交集的格子。右侧同时显示碰撞体尺寸和实时格数。例如 2 × 2 单位在整格对齐时覆盖 4 格，沿一个方向跨格时覆盖 6 格，斜向跨格时覆盖 9 格。高亮的是连续位置在网格上的投影，单位之间仍按碰撞体本身检查相交。

在「单位编组」点击「添加单位」，设置地面或飞行、1 × 1 至 7 × 7，再左键点击地图。直接在预设编组上添加会保留已有单位及其当前帧的位置，并转为手动布置。也可在下拉框选择「手动布置」进入自己的布置。预览颜色显示该位置是否可用。最多摆放 16 个，越界以及与同层阻挡或其他单位重叠的位置无法摆放。「移除单位」可删除单位后重新摆放。布置变动以当前整数模拟帧的地图和单位位置为起点，重新开始回放。点击同一区域的「选择单位」或按 Esc 退出摆放。左键选中单个单位后，「碰撞体积」会自动应用到该单位。

「应用到」可选择某个单位调整占地，「显示单位占格」可同时查看未选中单位，「显示移动方向线」控制路径线。正在移动时修改地图，会在原生会话的帧边界应用并触发重规划。会把单位卡进障碍的改动会被拒绝。RTS 的原生会话保留当前地图、位置和路径状态，界面逐帧请求推进。HPA* 和 MMA 接到移动指令先规划抽象路线，每帧最多细化一段。在当前分段快走完且当帧预算空闲时，可以提前细化下一段。界面在收到相邻状态后插值显示。

主地图下方的性能时间轴每个单位一行，随着原生寻路调用更新。时间轴保留最近 600 个模拟帧中的关键帧及其回放状态，单位行累计次数与耗时仍按整个会话统计。滚轮以指针位置为中心缩放，Shift + 滚轮平移，「显示全部」恢复当前保留范围。点击轨道上的关键帧查看该帧的操作、接口、调用次数与耗时，并定位回放。在历史帧下达新指令时，以该帧的地图和单位位置启动新会话。耗时仅用于诊断。

### 局域网帧同步

两名玩家各运行同版本的 Windows 桌面版，在「RTS 模拟」右侧打开「多人帧同步」。房主点击「开服」，把显示的局域网 IPv4、端口和 8 位房间码发给另一位玩家。默认端口为 TCP 47880。同机双开可用 `127.0.0.1:47880`。跨机器连接时，房主机器需允许该端口的局域网入站连接。

另一客户端填写 IP 和房间码，点击「加入」。两人入房后由房主点击「开始同步」。初始地图和编组以房主为准，单位按编号轮流分给玩家，金色编号代表本机可控单位。左键选择属于自己的单位，右键移动，双方都能看到所有单位的运动。联机期间可同步提交移动、地形、建筑及己方单位尺寸调整。移动规则由房主切换。房间开始后成员和初始算法固定，离开或失步会停止房间。

房主等待所有客户端提交同一帧的输入，按玩家顺序合并。各端收到指令后用本机 C++ 引擎推进一帧，下一次提交时交换同帧的状态哈希。界面显示最近通过校验的帧号和哈希，遇到不一致会停在诊断状态。局域网逻辑帧以 10 帧/秒为目标，会等慢客户端。暂停地图回放时网络同步继续，「回到实时」切到最新画面。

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
