"""加载工作区后运行本文件，复测随机森林的地板、天花板和原有圆环点云."""

import os
from pathlib import Path
import signal
import subprocess
import time

from ament_index_python.packages import get_package_prefix
import numpy as np
from numpy.typing import NDArray
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import read_points_numpy


def forest_command(namespace: str, *overrides: str) -> list[str]:
    """把生成器的绝对话题也重映射到本用例的命名空间，避免影响独立运行的仿真."""
    executable = Path(get_package_prefix('map_generator')) / 'lib/map_generator/random_forest'
    command = [
        str(executable), '--ros-args', '-r', f'__ns:={namespace}', '-r', '__node:=forest',
        '-r', f'/map_generator/global_cloud:={namespace}/global_cloud',
        '-r', f'/map_generator/local_cloud:={namespace}/local_cloud',
        '-r', f'/pcl_render_node/local_map:={namespace}/local_map',
        '-p', 'random_seed:=77',
        '-p', 'map/cylinder_obstacle_count:=0', '-p', 'map/ring_obstacle_count:=1',
        '-p', 'map/x_length:=2.25', '-p', 'map/y_length:=1.25', '-p', 'map/resolution:=0.5',
        '-p', 'obstacle_shape/ring_major_radius_min:=1.0',
        '-p', 'obstacle_shape/ring_major_radius_max:=1.0',
        '-p', 'obstacle_shape/ring_center_z_min:=1.5',
        '-p', 'obstacle_shape/ring_center_z_max:=1.5',
    ]
    for parameter in overrides:
        command.extend(['-p', parameter])
    return command


def receive_cloud(node: Node, case: str, *overrides: str) -> NDArray[np.float32]:
    """每组参数启动一个独立命名的生成器，收到首帧世界系点云后关闭该进程."""
    namespace = f'/{node.get_name()}/{case}'
    topic = f'{namespace}/global_cloud'
    messages: list[PointCloud2] = []
    subscription = node.create_subscription(PointCloud2, topic, messages.append, 1)
    with subprocess.Popen(forest_command(namespace, *overrides)) as process:
        try:
            deadline = time.monotonic() + 8.0
            while not messages:
                if process.poll() is not None or time.monotonic() >= deadline:
                    raise RuntimeError(f'未收到 {topic}，生成器退出码 {process.returncode}')
                rclpy.spin_once(node, timeout_sec=0.1)
        finally:
            node.destroy_subscription(subscription)
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=3.0)
                except subprocess.TimeoutExpired:
                    process.kill()
    assert messages[0].header.frame_id == 'world', case
    return read_points_numpy(messages[0], field_names=['x', 'y', 'z'])


def main() -> None:
    """以默认关闭时的圆环为基准，逐面核对点数、格心位置和世界系高度."""
    rclpy.init(args=[])
    node = Node(f'check_virtual_planes_{os.getpid()}')
    try:
        ring = receive_cloud(node, 'default')
        assert len(ring) and not np.isin(ring[:, 2], [0.0, 3.0]).any(), '默认点云应仅包含圆环'
        # 两轴长度都不是 0.5 m 的整数倍。分别等分成 5 格、3 格，比较全部格心。
        centers = np.array([
            (x * 2.25 / 5, y * 1.25 / 3) for x in range(-2, 3) for y in range(-1, 2)
        ])
        cases: list[tuple[str, list[str], list[float]]] = [
            ('floor', ['map/use_virtual_floor:=true', 'map/virtual_floor_height:=-0.73'], [-0.73]),
            ('ceiling', [
                'map/use_virtual_ceiling:=true', 'map/virtual_ceiling_height:=2.61',
            ], [2.61]),
            ('both', ['map/use_virtual_floor:=true', 'map/use_virtual_ceiling:=true'], [0.0, 3.0]),
        ]
        for case, parameters, heights in cases:
            points = receive_cloud(node, case, *parameters)
            assert len(points) == len(ring) + len(centers) * len(heights), (case, len(points))
            np.testing.assert_array_equal(points[:len(ring)], ring, err_msg=case)
            for index, height in enumerate(heights):
                start = len(ring) + index * len(centers)
                plane = points[start:start + len(centers)]
                xy = plane[np.lexsort((plane[:, 1], plane[:, 0])), :2]
                np.testing.assert_allclose(xy, centers, atol=1e-6, err_msg=case)
                np.testing.assert_allclose(plane[:, 2], height, atol=1e-6, err_msg=case)
        # 等高时应报出具体配置错误并正常退出，不能因释放 ROS 通信句柄而崩溃。
        invalid = forest_command(
            f'/{node.get_name()}/equal_heights',
            'map/use_virtual_floor:=true', 'map/use_virtual_ceiling:=true',
            'map/virtual_floor_height:=1.0', 'map/virtual_ceiling_height:=1.0',
        )
        result = subprocess.run(invalid, capture_output=True, text=True, timeout=8.0)
        assert result.returncode == 1, result
        assert 'map/virtual_floor_height' in result.stderr + result.stdout, result
        print('四种开关组合、非默认高度和等高报错复测通过。')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
