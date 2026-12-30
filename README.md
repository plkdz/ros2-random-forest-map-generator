# map_generator

作者：plkdz

`random_forest` 生成随机圆柱和圆环。还可以按需添加固定高度的地板和天花板。
节点在 `/map_generator/global_cloud` 发布整张地图，坐标系为 `world`。

## 来源与许可证

本包由 [ZJU-FAST-Lab/ego-planner-swarm][upstream] 中的
`src/uav_simulator/map_generator` 整理并迁移到 ROS 2。

[upstream]: https://github.com/ZJU-FAST-Lab/ego-planner-swarm

原项目按 GPLv3 发布。本包作为其派生版本继续按 `GPL-3.0-only` 发布。

当前 ROS 2 迁移、文档整理和后续维护作者：plkdz。

## 查看地图

用 `random_forest_rviz.launch.py` 启动生成器和 RViz。只需要点云时，
单独启动 `random_forest` 即可。启动命令见[运行](#运行)，
两个水平面的设置见[虚拟地板和天花板](#虚拟地板和天花板)。

## 目录结构

```text
map_generator/
├── config/
│   └── random_forest.rviz
├── launch/
│   └── random_forest_rviz.launch.py
├── src/
│   └── random_forest_sensing.cpp
├── test/
│   └── check_virtual_planes.py
├── CMakeLists.txt
├── package.xml
└── README.md
```

## 节点

### `random_forest`

源码位于 `src/random_forest_sensing.cpp`。

节点启动时生成一次全局地图，转换为 `sensor_msgs/msg/PointCloud2` 后按
`publish/rate` 重复发布。飞机移动时，地图的位置和范围保持不变。

## 话题

### 发布

以下话题的消息类型均为 `sensor_msgs/msg/PointCloud2`。

| 话题 | 说明 |
| --- | --- |
| `/map_generator/global_cloud` | 全局点云，`frame_id` 为 `world` |
| `/map_generator/local_cloud` | 预留的局部点云发布口，未发布数据 |
| `/pcl_render_node/local_map` | 点击添加障碍物的发布口，默认未启用点击订阅 |

### 订阅

`odometry` 接收 `nav_msgs/msg/Odometry`。节点只缓存里程计数据，
不会根据飞机位置裁剪全局点云。

## ROS 2 参数

下面参数均由 `random_forest` 节点声明并读取。参数名中带 `/` 是 ROS 2 参数命名的一部分，不代表 YAML 层级一定存在。

### 地图范围与分辨率参数

| 参数 | 类型 | 默认值 | 说明 |
| --- | --- | --- | --- |
| `map/x_length` | `double` | `50.0` | 地图沿 X 轴的全长 (m) |
| `map/y_length` | `double` | `50.0` | 地图沿 Y 轴的全长 (m) |
| `map/cylinder_obstacle_count` | `int` | `30` | 随机圆柱数，上限为 `map/x_length * 10` |
| `map/resolution` | `double` | `0.1` | 点云采样分辨率 (m) |
| `map/ring_obstacle_count` | `int` | `30` | 随机圆环数 |

地图以世界原点为中心。障碍物中心的 X、Y 坐标在各轴半长范围内随机采样，再对齐到网格。
减小 `map/resolution` 会增加点数和每帧数据量。

### 虚拟地板和天花板

两个平面可以单独开启，默认都关闭。修改参数后需重启节点。两面同时开启时，
地板必须低于天花板，否则节点报错退出。

| 参数 | 类型 | 作用 |
| --- | --- | --- |
| `map/use_virtual_floor` | `bool` | 向全局点云添加地板 |
| `map/virtual_floor_height` | `double` | 地板在 `world` 系的 Z 坐标 (m) |
| `map/use_virtual_ceiling` | `bool` | 向全局点云添加天花板 |
| `map/virtual_ceiling_height` | `double` | 天花板在 `world` 系的 Z 坐标 (m) |

平面覆盖 `map/x_length` 和 `map/y_length` 指定的范围。每个方向等分后取格心，
点间距不超过 `map/resolution`，Z 坐标直接取设定高度。固定随机种子后，
开关平面不会改变圆柱和圆环的位置。

两个平面只提供障碍点。对点云做膨胀时，平面之间的可用净空会缩小。
仿真器的物理碰撞边界由仿真器自己设置。

### 障碍物中心间距参数

| 参数 | 类型 | 默认值 | 说明 |
| --- | --- | --- | --- |
| `obstacle/min_cylinder_center_distance` | `double` | `1.0` | 圆柱之间的最小中心距 (m) |
| `obstacle/min_ring_center_distance` | `double` | `1.0` | 圆环之间的最小中心距 (m) |
| `obstacle/min_cross_type_center_distance` | `double` | `1.0` | 异类最小中心距 (m) |
| `obstacle/max_position_sample_attempt_count` | `int` | `1000` | 连续采样失败次数上限 |

对每个候选中心，节点计算它与所有已接受中心的水平距离。该距离不计入半径和高度差。
达到连续采样失败次数上限后，节点发出告警，停止生成该类障碍物。

### 柱状障碍物参数

| 参数 | 类型 | 默认值 | 说明 |
| --- | --- | --- | --- |
| `obstacle_shape/cylinder_width_min` | `double` | `0.3` | 柱状障碍物随机宽度下界。 |
| `obstacle_shape/cylinder_width_max` | `double` | `0.8` | 柱状障碍物随机宽度上界。 |
| `obstacle_shape/cylinder_height_min` | `double` | `3.0` | 柱状障碍物随机高度下界。 |
| `obstacle_shape/cylinder_height_max` | `double` | `7.0` | 柱状障碍物随机高度上界。 |

圆柱半径为随机宽度乘缩放因子后的一半。缩放因子在 `0.5` 到 `1.5` 之间随机取值。

### 环形障碍物参数

| 参数 | 类型 | 默认值 | 说明 |
| --- | --- | --- | --- |
| `obstacle_shape/ring_major_radius_min` | `double` | `7.0` | 环形障碍物主半径随机下界。 |
| `obstacle_shape/ring_major_radius_max` | `double` | `7.0` | 环形障碍物主半径随机上界。 |
| `obstacle_shape/ring_center_z_min` | `double` | `7.0` | 环形障碍物中心 z 坐标随机下界。 |
| `obstacle_shape/ring_center_z_max` | `double` | `7.0` | 环形障碍物中心 z 坐标随机上界。 |
| `obstacle_shape/ring_yaw_angle_limit` | `double` | `7.0` | 绕 Z 轴转角上限 (rad) |
| `random_seed` | `int` | `-1` | 非负时使用固定种子，负数时使用 `std::random_device` |

绕 Z 轴的旋转角在正负 `obstacle_shape/ring_yaw_angle_limit` 之间随机采样。
圆环的第二个半径以 `obstacle_shape/ring_major_radius_min` 为下界，
以 `1.2` 为上界。下界超过上界时随机分布无效。

### 感知发布参数

| 参数 | 类型 | 默认值 | 说明 |
| --- | --- | --- | --- |
| `publish/rate` | `double` | `10.0` | 全局点云发布频率 (Hz) |

## 运行

用包内的启动文件查看随机地图和 RViz。

```bash
source install/setup.bash
ros2 launch map_generator random_forest_rviz.launch.py
```

单独运行节点时，可用固定种子和两个平面生成可复现的地图。

```bash
source install/setup.bash
ros2 run map_generator random_forest --ros-args \
  -p random_seed:=45 -p obstacle_shape/ring_major_radius_min:=1.0 \
  -p map/use_virtual_floor:=true -p map/virtual_floor_height:=0.0 \
  -p map/use_virtual_ceiling:=true -p map/virtual_ceiling_height:=3.0
```

## 构建

在工作区根目录单独编译本包。

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select map_generator
```

## 虚拟平面复测

在工作区根目录运行。脚本使用独立话题，检查四种开关组合、非默认高度、
等高报错和原有圆环的位置。

```bash
source install/setup.bash
python3 src/uav_simulator/map_generator/test/check_virtual_planes.py
```
