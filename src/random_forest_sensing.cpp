#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl_conversions/pcl_conversions.h>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <math.h>
#include <iostream>
#include <Eigen/Eigen>
#include <random>
#include <vector>

#include "rclcpp/rclcpp.hpp"

using namespace std;

// pcl::search::KdTree<pcl::PointXYZ> local_map_kd_tree;
pcl::KdTreeFLANN<pcl::PointXYZ> local_map_kd_tree;
vector<int> radius_search_point_indices;
vector<float> radius_search_squared_distances;

random_device random_device_source;
default_random_engine random_engine;
uniform_real_distribution<double> random_x_position_distribution;
uniform_real_distribution<double> random_y_position_distribution;
uniform_real_distribution<double> random_cylinder_width_distribution;
uniform_real_distribution<double> random_cylinder_height_distribution;
uniform_real_distribution<double> random_cylinder_width_scale_distribution;

// 定义订阅者和发布者
rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr local_map_publisher;
rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr global_map_publisher;
rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr clicked_map_publisher;
rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_subscription;

vector<double> odometry_state;

int cylinder_obstacle_count;
double map_x_length, map_y_length;
double map_min_x, map_max_x, map_min_y, map_max_y, cylinder_width_min, cylinder_width_max, cylinder_height_min, cylinder_height_max;
double point_cloud_resolution, publish_rate_hz;
double minimum_cylinder_center_distance;
double minimum_ring_center_distance;
double minimum_cross_type_center_distance;
int maximum_position_sample_attempt_count;

bool map_is_ready = false;
bool has_odometry = false;

int ring_obstacle_count;
double ring_major_radius_min, ring_major_radius_max, ring_center_z_min, ring_center_z_max;
double ring_yaw_angle_limit;
uniform_real_distribution<double> random_ring_major_radius_distribution;
uniform_real_distribution<double> random_ring_minor_radius_distribution;
uniform_real_distribution<double> random_ring_yaw_distribution;
uniform_real_distribution<double> random_ring_center_z_distribution;

sensor_msgs::msg::PointCloud2 global_map_message;
pcl::PointCloud<pcl::PointXYZ> point_cloud_map;

sensor_msgs::msg::PointCloud2 local_map_message;
pcl::PointCloud<pcl::PointXYZ> clicked_obstacle_cloud;

enum class ObstacleKind {
  Cylinder,
  Ring,
};

struct ObstacleCenterRecord {
  Eigen::Vector2d position;
  ObstacleKind kind;
};

double getMinimumCenterDistance(ObstacleKind candidate_kind, ObstacleKind existing_kind) {
  if (candidate_kind != existing_kind) {
    return minimum_cross_type_center_distance;
  }

  if (candidate_kind == ObstacleKind::Cylinder) {
    return minimum_cylinder_center_distance;
  }

  return minimum_ring_center_distance;
}

bool violatesMinimumCenterDistance(const Eigen::Vector2d &candidate_position,
                                   ObstacleKind candidate_kind,
                                   const vector<ObstacleCenterRecord> &accepted_obstacle_centers) {
  for (const auto &accepted_obstacle_center : accepted_obstacle_centers) {
    const double required_distance =
        getMinimumCenterDistance(candidate_kind, accepted_obstacle_center.kind);
    if ((candidate_position - accepted_obstacle_center.position).norm() < required_distance) {
      return true;
    }
  }

  return false;
}

// 随机地图生成
void RandomMapGenerate() {
    pcl::PointXYZ random_point;

  random_x_position_distribution = uniform_real_distribution<double>(map_min_x, map_max_x);
  random_y_position_distribution = uniform_real_distribution<double>(map_min_y, map_max_y);
  random_cylinder_width_distribution = uniform_real_distribution<double>(cylinder_width_min, cylinder_width_max);
  random_cylinder_height_distribution = uniform_real_distribution<double>(cylinder_height_min, cylinder_height_max);

  random_ring_major_radius_distribution = uniform_real_distribution<double>(ring_major_radius_min, ring_major_radius_max);
  random_ring_minor_radius_distribution = uniform_real_distribution<double>(ring_major_radius_min, 1.2);
  random_ring_yaw_distribution = uniform_real_distribution<double>(-ring_yaw_angle_limit, ring_yaw_angle_limit);
  random_ring_center_z_distribution = uniform_real_distribution<double>(ring_center_z_min, ring_center_z_max);

  // generate polar obs
  for (int i = 0; i < cylinder_obstacle_count; i++) {
    double x, y, cylinder_width_sample, cylinder_height_sample;
    x = random_x_position_distribution(random_engine);
    y = random_y_position_distribution(random_engine);
    cylinder_width_sample = random_cylinder_width_distribution(random_engine);

    x = floor(x / point_cloud_resolution) * point_cloud_resolution + point_cloud_resolution / 2.0;
    y = floor(y / point_cloud_resolution) * point_cloud_resolution + point_cloud_resolution / 2.0;

    int width_grid_count = ceil(cylinder_width_sample / point_cloud_resolution);

    for (int r = -width_grid_count / 2.0; r < width_grid_count / 2.0; r++)
      for (int s = -width_grid_count / 2.0; s < width_grid_count / 2.0; s++) {
        cylinder_height_sample = random_cylinder_height_distribution(random_engine);
        int height_grid_count = ceil(cylinder_height_sample / point_cloud_resolution);
        for (int t = -20; t < height_grid_count; t++) {
          random_point.x = x + (r + 0.5) * point_cloud_resolution + 1e-2;
          random_point.y = y + (s + 0.5) * point_cloud_resolution + 1e-2;
          random_point.z = (t + 0.5) * point_cloud_resolution + 1e-2;
          point_cloud_map.points.push_back(random_point);
        }
      }
  }

  // generate circle obs
  for (int i = 0; i < ring_obstacle_count; ++i) {
    double x, y, z;
    x = random_x_position_distribution(random_engine);
    y = random_y_position_distribution(random_engine);
    z = random_ring_center_z_distribution(random_engine);

    x = floor(x / point_cloud_resolution) * point_cloud_resolution + point_cloud_resolution / 2.0;
    y = floor(y / point_cloud_resolution) * point_cloud_resolution + point_cloud_resolution / 2.0;
    z = floor(z / point_cloud_resolution) * point_cloud_resolution + point_cloud_resolution / 2.0;

    double ring_yaw_angle = random_ring_yaw_distribution(random_engine);
    Eigen::Matrix3d rotate;
    rotate << cos(ring_yaw_angle), -sin(ring_yaw_angle), 0.0, sin(ring_yaw_angle), cos(ring_yaw_angle), 0.0, 0, 0,
        1;

    double ring_major_radius = random_ring_major_radius_distribution(random_engine);
    double ring_minor_radius = random_ring_minor_radius_distribution(random_engine);

    // draw a circle centered at (x,y,z)
    Eigen::Vector3d ring_local_point;
    for (double angle = 0.0; angle < 6.282; angle += point_cloud_resolution / 2) {
      ring_local_point(0) = 0.0;
      ring_local_point(1) = ring_major_radius * cos(angle);
      ring_local_point(2) = ring_minor_radius * sin(angle);

      // inflate
      Eigen::Vector3d ring_world_point;
      for (int inflation_x_index = -0; inflation_x_index <= 0; ++inflation_x_index)
        for (int inflation_y_index = -0; inflation_y_index <= 0; ++inflation_y_index)
          for (int inflation_z_index = -0; inflation_z_index <= 0; ++inflation_z_index) {
            ring_world_point = ring_local_point + Eigen::Vector3d(inflation_x_index * point_cloud_resolution, inflation_y_index * point_cloud_resolution,
                                           inflation_z_index * point_cloud_resolution);
            ring_world_point = rotate * ring_world_point + Eigen::Vector3d(x, y, z);
            random_point.x = ring_world_point(0);
            random_point.y = ring_world_point(1);
            random_point.z = ring_world_point(2);
            point_cloud_map.push_back(random_point);
          }
    }
  }

  point_cloud_map.width = point_cloud_map.points.size();
  point_cloud_map.height = 1;
  point_cloud_map.is_dense = true;

  RCLCPP_WARN(rclcpp::get_logger("RandomMapGenerate"), "Finished generate random map");

  local_map_kd_tree.setInputCloud(point_cloud_map.makeShared());

  map_is_ready = true;

}

// 生成随机障碍，柱形和圆形
// 相较于上面那个函数增加了距离限制和缩放因子
void RandomMapGenerateCylinder() {
    pcl::PointXYZ random_point;

  vector<ObstacleCenterRecord> accepted_obstacle_centers;

  random_x_position_distribution = uniform_real_distribution<double>(map_min_x, map_max_x);
  random_y_position_distribution = uniform_real_distribution<double>(map_min_y, map_max_y);
  random_cylinder_width_distribution = uniform_real_distribution<double>(cylinder_width_min, cylinder_width_max);
  random_cylinder_height_distribution = uniform_real_distribution<double>(cylinder_height_min, cylinder_height_max);
  random_cylinder_width_scale_distribution = uniform_real_distribution<double>(0.5, 1.5);

  random_ring_major_radius_distribution = uniform_real_distribution<double>(ring_major_radius_min, ring_major_radius_max);
  random_ring_minor_radius_distribution = uniform_real_distribution<double>(ring_major_radius_min, 1.2);
  random_ring_yaw_distribution = uniform_real_distribution<double>(-ring_yaw_angle_limit, ring_yaw_angle_limit);
  random_ring_center_z_distribution = uniform_real_distribution<double>(ring_center_z_min, ring_center_z_max);

  // generate polar obs
  // 生成柱形
  int cylinder_position_sample_attempt_count = 0;
  for (int i = 0; i < cylinder_obstacle_count && rclcpp::ok(); i++) {
    double x, y, cylinder_width_sample, cylinder_height_sample, width_scale;
    x = random_x_position_distribution(random_engine);
    y = random_y_position_distribution(random_engine);
    cylinder_width_sample = random_cylinder_width_distribution(random_engine);
    width_scale = random_cylinder_width_scale_distribution(random_engine);

    const Eigen::Vector2d cylinder_center_position(x, y);
    if (violatesMinimumCenterDistance(cylinder_center_position, ObstacleKind::Cylinder,
                                      accepted_obstacle_centers)) {
      cylinder_position_sample_attempt_count++;
      if (cylinder_position_sample_attempt_count >= maximum_position_sample_attempt_count) {
        RCLCPP_WARN(rclcpp::get_logger("RandomMapGenerateCylinder"),
                    "Stop generating cylinder obstacles after %d failed position samples. "
                    "The requested minimum center distance may be too large for the map size.",
                    cylinder_position_sample_attempt_count);
        break;
      }
      i--;
      continue;
    }

    cylinder_position_sample_attempt_count = 0;
    accepted_obstacle_centers.push_back({cylinder_center_position, ObstacleKind::Cylinder});

    x = floor(x / point_cloud_resolution) * point_cloud_resolution + point_cloud_resolution / 2.0;
    y = floor(y / point_cloud_resolution) * point_cloud_resolution + point_cloud_resolution / 2.0;

    int width_grid_count = ceil((cylinder_width_sample*width_scale) / point_cloud_resolution);
    double cylinder_radius = (cylinder_width_sample*width_scale) / 2;

    for (int r = -width_grid_count / 2.0; r < width_grid_count / 2.0; r++)
      for (int s = -width_grid_count / 2.0; s < width_grid_count / 2.0; s++) {
        cylinder_height_sample = random_cylinder_height_distribution(random_engine);
        int height_grid_count = ceil(cylinder_height_sample / point_cloud_resolution);
        for (int t = -20; t < height_grid_count; t++) {
          double candidate_point_x = x + (r + 0.5) * point_cloud_resolution + 1e-2;
          double candidate_point_y = y + (s + 0.5) * point_cloud_resolution + 1e-2;
          double candidate_point_z = (t + 0.5) * point_cloud_resolution + 1e-2;
          if ( (Eigen::Vector2d(candidate_point_x,candidate_point_y) - Eigen::Vector2d(x,y)).norm() <= cylinder_radius )
          {
            random_point.x = candidate_point_x;
            random_point.y = candidate_point_y;
            random_point.z = candidate_point_z;
            point_cloud_map.points.push_back(random_point);
          }
        }
      }
  }

  // generate circle obs
  // 生成圆形
  int ring_position_sample_attempt_count = 0;
  for (int i = 0; i < ring_obstacle_count; ++i) {
    double x, y, z;
    x = random_x_position_distribution(random_engine);
    y = random_y_position_distribution(random_engine);
    z = random_ring_center_z_distribution(random_engine);

    const Eigen::Vector2d ring_center_position(x, y);
    if (violatesMinimumCenterDistance(ring_center_position, ObstacleKind::Ring,
                                      accepted_obstacle_centers)) {
      ring_position_sample_attempt_count++;
      if (ring_position_sample_attempt_count >= maximum_position_sample_attempt_count) {
        RCLCPP_WARN(rclcpp::get_logger("RandomMapGenerateCylinder"),
                    "Stop generating ring obstacles after %d failed position samples. "
                    "The requested minimum center distance may be too large for the map size.",
                    ring_position_sample_attempt_count);
        break;
      }
      i--;
      continue;
    }

    ring_position_sample_attempt_count = 0;
    accepted_obstacle_centers.push_back({ring_center_position, ObstacleKind::Ring});

    x = floor(x / point_cloud_resolution) * point_cloud_resolution + point_cloud_resolution / 2.0;
    y = floor(y / point_cloud_resolution) * point_cloud_resolution + point_cloud_resolution / 2.0;
    z = floor(z / point_cloud_resolution) * point_cloud_resolution + point_cloud_resolution / 2.0;

    double ring_yaw_angle = random_ring_yaw_distribution(random_engine);
    Eigen::Matrix3d rotate;
    rotate << cos(ring_yaw_angle), -sin(ring_yaw_angle), 0.0, sin(ring_yaw_angle), cos(ring_yaw_angle), 0.0, 0, 0,
        1;

    double ring_major_radius = random_ring_major_radius_distribution(random_engine);
    double ring_minor_radius = random_ring_minor_radius_distribution(random_engine);

    // draw a circle centered at (x,y,z)
    Eigen::Vector3d ring_local_point;
    for (double angle = 0.0; angle < 6.282; angle += point_cloud_resolution / 2) {
      ring_local_point(0) = 0.0;
      ring_local_point(1) = ring_major_radius * cos(angle);
      ring_local_point(2) = ring_minor_radius * sin(angle);

      // inflate
      Eigen::Vector3d ring_world_point;
      for (int inflation_x_index = -0; inflation_x_index <= 0; ++inflation_x_index)
        for (int inflation_y_index = -0; inflation_y_index <= 0; ++inflation_y_index)
          for (int inflation_z_index = -0; inflation_z_index <= 0; ++inflation_z_index) {
            ring_world_point = ring_local_point + Eigen::Vector3d(inflation_x_index * point_cloud_resolution, inflation_y_index * point_cloud_resolution,
                                           inflation_z_index * point_cloud_resolution);
            ring_world_point = rotate * ring_world_point + Eigen::Vector3d(x, y, z);
            random_point.x = ring_world_point(0);
            random_point.y = ring_world_point(1);
            random_point.z = ring_world_point(2);
            point_cloud_map.push_back(random_point);
          }
    }
  }

  point_cloud_map.width = point_cloud_map.points.size();
  point_cloud_map.height = 1;
  point_cloud_map.is_dense = true;

  RCLCPP_WARN(rclcpp::get_logger("RandomMapGenerateCylinder"), "Finished generate random map ");

  // 将cloudmap转换为一个基于kd tree的点云地图
  local_map_kd_tree.setInputCloud(point_cloud_map.makeShared());

  map_is_ready = true;
}

// 里程计信息订阅回调
void rcvOdometryCallback(const nav_msgs::msg::Odometry &odom) {
    if (odom.child_frame_id == "X" || odom.child_frame_id == "O") return;
    has_odometry = true;

    odometry_state = {
        odom.pose.pose.position.x,
        odom.pose.pose.position.y,
        odom.pose.pose.position.z,
        odom.twist.twist.linear.x,
        odom.twist.twist.linear.y,
        odom.twist.twist.linear.z,
        0.0,
        0.0,
        0.0
    };
}

int i = 0;
// 发布点云信息
void pubSensedPoints() {
    // 将点云转换为 ROS2 消息格式并发布
    pcl::toROSMsg(point_cloud_map, global_map_message);
    global_map_message.header.frame_id = "world";
    global_map_publisher->publish(global_map_message);

    return;
}

// 根据点击的位置，在地图中添加一个随机大小的柱状障碍物，并将其发布为一个局部地图
void clickCallback(const geometry_msgs::msg::PoseStamped &msg) {
    // 提取点的位置并生成障碍物
    double x = msg.pose.position.x;
    double y = msg.pose.position.y;
    double cylinder_width_sample = random_cylinder_width_distribution(random_engine);
    double cylinder_height_sample;
    pcl::PointXYZ random_point;

    // 将点击的位置对齐到网格
    x = std::floor(x / point_cloud_resolution) * point_cloud_resolution + point_cloud_resolution / 2.0;
    y = std::floor(y / point_cloud_resolution) * point_cloud_resolution + point_cloud_resolution / 2.0;

    // 计算障碍物的宽度
    int width_grid_count = std::ceil(cylinder_width_sample / point_cloud_resolution);

    // 生成障碍物
    for (int r = -width_grid_count / 2.0; r < width_grid_count / 2.0; r++) {
        for (int s = -width_grid_count / 2.0; s < width_grid_count / 2.0; s++) {
            cylinder_height_sample = random_cylinder_height_distribution(random_engine);
            int height_grid_count = std::ceil(cylinder_height_sample / point_cloud_resolution);
            for (int t = -1; t < height_grid_count; t++) {
                random_point.x = x + (r + 0.5) * point_cloud_resolution + 1e-2;
                random_point.y = y + (s + 0.5) * point_cloud_resolution + 1e-2;
                random_point.z = (t + 0.5) * point_cloud_resolution + 1e-2;
                clicked_obstacle_cloud.points.push_back(random_point);
                point_cloud_map.points.push_back(random_point);
            }
        }
    }

    // 更新点云属性并发布局部地图
    clicked_obstacle_cloud.width = clicked_obstacle_cloud.points.size();
    clicked_obstacle_cloud.height = 1;
    clicked_obstacle_cloud.is_dense = true;

    pcl::toROSMsg(clicked_obstacle_cloud, local_map_message);
    local_map_message.header.frame_id = "world";
    clicked_map_publisher->publish(local_map_message);

    point_cloud_map.width = point_cloud_map.points.size();

    return;
}



int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("random_map_sensing");

    // 创建发布者
    local_map_publisher = node->create_publisher<sensor_msgs::msg::PointCloud2>("/map_generator/local_cloud", 1);
    global_map_publisher = node->create_publisher<sensor_msgs::msg::PointCloud2>("/map_generator/global_cloud", 1);
    clicked_map_publisher = node->create_publisher<sensor_msgs::msg::PointCloud2>("/pcl_render_node/local_map", 1);

    // 创建订阅者
    odometry_subscription = node->create_subscription<nav_msgs::msg::Odometry>("odometry", 50, rcvOdometryCallback);
    // auto click_sub = node->create_subscription<geometry_msgs::msg::PoseStamped>("/goal", 10, clickCallback);

    // 声明和获取参数
    node->declare_parameter("map/x_length", 50.0);
    node->declare_parameter("map/y_length", 50.0);
    node->declare_parameter("map/cylinder_obstacle_count", 30);
    node->declare_parameter("map/resolution", 0.1);
    node->declare_parameter("map/ring_obstacle_count", 30);

    node->declare_parameter("obstacle_shape/cylinder_width_min", 0.3);
    node->declare_parameter("obstacle_shape/cylinder_width_max", 0.8);
    node->declare_parameter("obstacle_shape/cylinder_height_min", 3.0);
    node->declare_parameter("obstacle_shape/cylinder_height_max", 7.0);

    node->declare_parameter("obstacle_shape/ring_major_radius_min", 7.0);
    node->declare_parameter("obstacle_shape/ring_major_radius_max", 7.0);
    node->declare_parameter("obstacle_shape/ring_center_z_min", 7.0);
    node->declare_parameter("obstacle_shape/ring_center_z_max", 7.0);
    node->declare_parameter("obstacle_shape/ring_yaw_angle_limit", 7.0);
    node->declare_parameter("random_seed", -1);

    node->declare_parameter("publish/rate", 10.0);
    node->declare_parameter("obstacle/min_cylinder_center_distance", 1.0);
    node->declare_parameter("obstacle/min_ring_center_distance", 1.0);
    node->declare_parameter("obstacle/min_cross_type_center_distance", 1.0);
    node->declare_parameter("obstacle/max_position_sample_attempt_count", 1000);

    node->get_parameter("map/x_length", map_x_length);
    node->get_parameter("map/y_length", map_y_length);
    node->get_parameter("map/cylinder_obstacle_count", cylinder_obstacle_count);
    node->get_parameter("map/resolution", point_cloud_resolution);
    node->get_parameter("map/ring_obstacle_count", ring_obstacle_count);

    node->get_parameter("obstacle_shape/cylinder_width_min", cylinder_width_min);
    node->get_parameter("obstacle_shape/cylinder_width_max", cylinder_width_max);
    node->get_parameter("obstacle_shape/cylinder_height_min", cylinder_height_min);
    node->get_parameter("obstacle_shape/cylinder_height_max", cylinder_height_max);

    node->get_parameter("obstacle_shape/ring_major_radius_min", ring_major_radius_min);
    node->get_parameter("obstacle_shape/ring_major_radius_max", ring_major_radius_max);
    node->get_parameter("obstacle_shape/ring_center_z_min", ring_center_z_min);
    node->get_parameter("obstacle_shape/ring_center_z_max", ring_center_z_max);
    node->get_parameter("obstacle_shape/ring_yaw_angle_limit", ring_yaw_angle_limit);
    int configured_random_seed;
    node->get_parameter("random_seed", configured_random_seed);

    node->get_parameter("publish/rate", publish_rate_hz);
    node->get_parameter("obstacle/min_cylinder_center_distance", minimum_cylinder_center_distance);
    node->get_parameter("obstacle/min_ring_center_distance", minimum_ring_center_distance);
    node->get_parameter("obstacle/min_cross_type_center_distance", minimum_cross_type_center_distance);
    node->get_parameter("obstacle/max_position_sample_attempt_count", maximum_position_sample_attempt_count);

    if (maximum_position_sample_attempt_count < 1) {
      maximum_position_sample_attempt_count = 1;
    }

    // 地图边界和障碍物的设置
    map_min_x = -map_x_length / 2.0;
    map_max_x = +map_x_length / 2.0;
    map_min_y = -map_y_length / 2.0;
    map_max_y = +map_y_length / 2.0;
    cylinder_obstacle_count = std::min(cylinder_obstacle_count, static_cast<int>(map_x_length * 10));

    rclcpp::sleep_for(std::chrono::milliseconds(500));

    // 初始化随机数生成器；配置负数时保持每次启动随机地图。
    const unsigned int seed =
        configured_random_seed >= 0 ? static_cast<unsigned int>(configured_random_seed) : random_device_source();
    std::cout << "seed=" << seed << std::endl;
    random_engine.seed(seed);

    // 生成随机地图
    // RandomMapGenerate();
    RandomMapGenerateCylinder();

    // 设置循环频率并开始主循环
    rclcpp::Rate loop_rate(publish_rate_hz);
    while (rclcpp::ok()) {
        // 发布感知到的点云数据
        pubSensedPoints();
        rclcpp::spin_some(node);
        loop_rate.sleep();
    }

    // 全局通信句柄要在节点销毁前释放，避免进程退出时再访问已析构的 DDS 资源。
    odometry_subscription.reset();
    clicked_map_publisher.reset();
    global_map_publisher.reset();
    local_map_publisher.reset();
    rclcpp::shutdown();
    return 0;
}
