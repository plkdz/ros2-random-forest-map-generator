# map_generator

作者：plkdz

`map_generator` 是 UAV 仿真链路中的随机点云地图生成包。当前包只安装一个 C++ 节点 `random_forest`，用于生成由随机柱状障碍物和环形障碍物组成的 PCL 点云地图，并以 ROS 2 `sensor_msgs::msg::PointCloud2` 话题发布。

## 来源与许可证

本包基于 ZJU-FAST-Lab/ego-planner-swarm 中的 `src/uav_simulator/map_generator` 整理和 ROS 2 迁移而来：

```text
https://github.com/ZJU-FAST-Lab/ego-planner-swarm
```

原项目按 GPLv3 发布。本包作为其派生版本继续按 `GPL-3.0-only` 发布。

当前 ROS 2 迁移、文档整理和后续维护作者：plkdz。

## 当前用途

当前仓库中，`map_generator` 主要用于提供随机森林测试地图：

- `map_generator/launch/random_forest_rviz.launch.py` 启动 `random_forest` 和 RViz，用于单独查看随机点云地图。
- `planner_bringup/launch/random_forest_bspline_rebound_constraint_test.launch.py` 启动 `map_generator/random_forest`，并将 `/map_generator/global_cloud` 接入 `bspline_opt/rebound_collision_constraints_test_node` 的 `grid_map/cloud`，用于回弹约束测试。
- `planner_bringup/launch/random_forest_bspline_rebound_optimization_test.launch.py` 启动圆环 random forest 地图，并将 `/map_generator/global_cloud` 接入 `bspline_opt/rebound_optimization_test_node` 的 `grid_map/cloud`，用于完整回弹优化流程测试。
- `planner/plan_manage/launch/` 下的旧 XML launch 仍保留 random forest 入口，用于旧仿真链路和 swarm 场景配置。

因此如果还需要随机森林环境或 B 样条回弹约束测试，不要直接删除该包。

## 目录结构

```text
map_generator/
├── config/
│   └── random_forest.rviz
├── launch/
│   └── random_forest_rviz.launch.py
├── src/
│   └── random_forest_sensing.cpp
├── CMakeLists.txt
├── package.xml
└── README.md
```

## 节点

### `random_forest`

源码位于 `src/random_forest_sensing.cpp`。

节点启动后会读取地图和障碍物参数，生成一次随机点云地图，然后按 `publish/rate` 循环发布点云。当前 `pubSensedPoints()` 只发布全局地图，不会根据里程计裁剪局部感知点云。

## 话题

### 发布

| 话题 | 类型 | 说明 |
| --- | --- | --- |
| `/map_generator/global_cloud` | `sensor_msgs/msg/PointCloud2` | 当前实际使用的全局随机点云地图，`frame_id` 为 `world`。 |
| `/map_generator/local_cloud` | `sensor_msgs/msg/PointCloud2` | 保留的局部感知点云发布口；当前代码只创建 publisher，没有发布路径。 |
| `/pcl_render_node/local_map` | `sensor_msgs/msg/PointCloud2` | 点击添加障碍物后的点云发布口；当前 `/goal` 点击订阅被注释，没有触发路径。 |

### 订阅

| 话题 | 类型 | 说明 |
| --- | --- | --- |
| `odometry` | `nav_msgs/msg/Odometry` | 保留的里程计输入；当前回调只缓存状态，不影响 `/map_generator/global_cloud`。 |

## ROS 2 参数

下面参数均由 `random_forest` 节点声明并读取。参数名中带 `/` 是 ROS 2 参数命名的一部分，不代表 YAML 层级一定存在。

### 地图范围与分辨率参数

| 参数 | 类型 | 默认值 | 说明 |
| --- | --- | --- | --- |
| `map/x_length` | `double` | `50.0` | 地图 x 方向尺寸，障碍物 x 坐标随机范围为 `[-map/x_length / 2, map/x_length / 2]`。 |
| `map/y_length` | `double` | `50.0` | 地图 y 方向尺寸，障碍物 y 坐标随机范围为 `[-map/y_length / 2, map/y_length / 2]`。 |
| `map/cylinder_obstacle_count` | `int` | `30` | 随机柱状障碍物数量。读取后会被限制为不超过 `map/x_length * 10`。 |
| `map/resolution` | `double` | `0.1` | 点云采样分辨率，也用于障碍物中心对齐到网格。数值越小，点云越密，生成和发布开销越高。 |
| `map/ring_obstacle_count` | `int` | `30` | 随机环形障碍物数量。 |

### 障碍物中心间距参数

| 参数 | 类型 | 默认值 | 说明 |
| --- | --- | --- | --- |
| `obstacle/min_cylinder_center_distance` | `double` | `1.0` | 柱状障碍物之间的最小水平中心距。 |
| `obstacle/min_ring_center_distance` | `double` | `1.0` | 环形障碍物之间的最小水平中心距。 |
| `obstacle/min_cross_type_center_distance` | `double` | `1.0` | 柱状障碍物和环形障碍物之间的最小水平中心距。 |
| `obstacle/max_position_sample_attempt_count` | `int` | `1000` | 单个障碍物中心连续重采样失败的最大次数。达到上限后停止继续生成该类障碍物，并打印 warning，避免地图尺寸和最小中心距组合不可满足时无限重采样。 |

柱状障碍物和环形障碍物都会写入同一个中心记录表，后续障碍物采样时会和已接受的所有中心比较。这些参数只比较障碍物中心点的 `x/y` 平面距离，不会按圆柱半径、圆环主半径或中心 `z` 坐标计算几何外轮廓间隙。

### 柱状障碍物参数

| 参数 | 类型 | 默认值 | 说明 |
| --- | --- | --- | --- |
| `obstacle_shape/cylinder_width_min` | `double` | `0.3` | 柱状障碍物随机宽度下界。实际圆柱半径约为随机宽度乘随机缩放因子后的一半。 |
| `obstacle_shape/cylinder_width_max` | `double` | `0.8` | 柱状障碍物随机宽度上界。 |
| `obstacle_shape/cylinder_height_min` | `double` | `3.0` | 柱状障碍物随机高度下界。 |
| `obstacle_shape/cylinder_height_max` | `double` | `7.0` | 柱状障碍物随机高度上界。 |

柱状障碍物生成时还会使用一个内部随机缩放因子 `0.5` 到 `1.5`，用于扰动柱体横向尺寸。这个缩放因子目前没有暴露为 ROS 2 参数。

### 环形障碍物参数

| 参数 | 类型 | 默认值 | 说明 |
| --- | --- | --- | --- |
| `obstacle_shape/ring_major_radius_min` | `double` | `7.0` | 环形障碍物主半径随机下界。 |
| `obstacle_shape/ring_major_radius_max` | `double` | `7.0` | 环形障碍物主半径随机上界。 |
| `obstacle_shape/ring_center_z_min` | `double` | `7.0` | 环形障碍物中心 z 坐标随机下界。 |
| `obstacle_shape/ring_center_z_max` | `double` | `7.0` | 环形障碍物中心 z 坐标随机上界。 |
| `obstacle_shape/ring_yaw_angle_limit` | `double` | `7.0` | 环形障碍物绕 z 轴旋转角随机范围，实际采样范围为 `[-ring_yaw_angle_limit, ring_yaw_angle_limit]`，单位为弧度。 |
| `random_seed` | `int` | `-1` | 随机种子。取值大于等于 `0` 时使用固定种子，便于复现实验；取负数时使用 `std::random_device`，每次启动地图不同。 |

注意：当前代码中环形障碍物第二个半径使用 `uniform_real_distribution<double>(ring_major_radius_min, 1.2)`。如果 `obstacle_shape/ring_major_radius_min` 大于 `1.2`，这组范围的上下界会反向，行为依赖标准库实现，不建议这样配置。

### 感知发布参数

| 参数 | 类型 | 默认值 | 说明 |
| --- | --- | --- | --- |
| `publish/rate` | `double` | `10.0` | 主循环发布频率，单位 Hz。当前会影响 `/map_generator/global_cloud` 的发布频率。 |

## 运行

单独启动随机地图和 RViz：

```bash
source install/setup.bash
ros2 launch map_generator random_forest_rviz.launch.py
```

启动 B 样条回弹约束随机森林测试：

```bash
source install/setup.bash
ros2 launch planner_bringup random_forest_bspline_rebound_constraint_test.launch.py
```

启动 B 样条回弹优化随机森林测试：

```bash
source install/setup.bash
ros2 launch planner_bringup random_forest_bspline_rebound_optimization_test.launch.py
```

直接运行节点并指定固定随机种子：

```bash
source install/setup.bash
ros2 run map_generator random_forest --ros-args -p random_seed:=45
```

## 构建

仓库编译请参考根目录 `.vscode/tasks.json`，等价命令为：

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --parallel-workers 6 --event-handlers console_direct+ --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
```

只构建该包可以使用：

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select map_generator
```

## 维护建议

- 如果需要模拟真实局部感知，应在 `pubSensedPoints()` 中补回基于里程计和 KD-tree 的局部点云裁剪发布逻辑，并确认 `/map_generator/local_cloud` 的消费者和里程计话题 remap。
- 如果需要稳定复现实验，建议在 launch 文件中固定 `random_seed`，并同步记录地图尺寸、分辨率和障碍物数量参数。
