#!/usr/bin/env python3
"""배송 시나리오: 출발지 -> 배송지 -> 대기 -> 출발지 복귀.

사용법:
  ros2 run delivery_robot_simulation delivery_mission.py --runs 10 \
    --ros-args -p use_sim_time:=true
결과는 ~/ros2_ws/delivery_results_v2.csv 에 누적 기록된다.
"""
import argparse
import csv
import math
import os
import sys
import threading
import time
from datetime import datetime

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.executors import SingleThreadedExecutor
from rclpy.time import Time
from rclpy.utilities import remove_ros_args
from tf2_ros import Buffer, TransformListener

# (x, y, yaw[rad]) - 지도(map) 좌표 기준
HOME = (0.0, 0.0, 0.0)
DELIVERY = (-1.5, 1.5, math.pi / 2)

WAIT_AT_DELIVERY = 5.0   # 배송지 대기 시간(초)
LEG_TIMEOUT = 120.0      # 한 구간 제한 시간(초, 실제 시간)
RESULT_FILE = os.path.expanduser("~/ros2_ws/delivery_results_v2.csv")
HEADER = ["시각", "회차", "구간", "결과", "실제시간(초)", "시뮬시간(초)",
          "위치오차(m)", "방향오차(rad)"]


def make_pose(nav, x, y, yaw):
    pose = PoseStamped()
    pose.header.frame_id = "map"
    pose.header.stamp = nav.get_clock().now().to_msg()
    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.orientation.z = math.sin(yaw / 2.0)
    pose.pose.orientation.w = math.cos(yaw / 2.0)
    return pose


def wrap(angle):
    """각도를 -pi ~ pi 범위로 맞춘다."""
    return math.atan2(math.sin(angle), math.cos(angle))


def current_pose(tf_buffer):
    """map 기준 로봇 (x, y, yaw). 못 구하면 None."""
    try:
        t = tf_buffer.lookup_transform("map", "base_footprint", Time())
    except Exception:
        return None
    q = t.transform.rotation
    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                     1.0 - 2.0 * (q.y * q.y + q.z * q.z))
    return t.transform.translation.x, t.transform.translation.y, yaw


def fmt(value, digits):
    return f"{value:.{digits}f}" if value is not None else ""


def drive(nav, tf_node, tf_buffer, name, target):
    """한 구간 주행. dict(결과, 실제시간, 시뮬시간, 위치오차, 방향오차) 반환."""
    x, y, yaw = target
    print(f"[{name}] 목적지 ({x:.2f}, {y:.2f}) 로 출발")
    wall0 = time.monotonic()
    sim0 = tf_node.get_clock().now().nanoseconds

    if not nav.goToPose(make_pose(nav, x, y, yaw)):
        print(f"[{name}] Nav2가 목적지를 거부함")
        return {"result": "실패(거부)", "wall": 0.0, "sim": 0.0,
                "dist": None, "yaw": None}

    timed_out = False
    while not nav.isTaskComplete():
        if time.monotonic() - wall0 > LEG_TIMEOUT:
            timed_out = True
            break

    wall = time.monotonic() - wall0
    sim = (tf_node.get_clock().now().nanoseconds - sim0) / 1e9

    # 취소하기 전에, 멈춰 있던 위치와 방향을 먼저 기록한다.
    pose = current_pose(tf_buffer)
    dist = math.hypot(pose[0] - x, pose[1] - y) if pose else None
    yaw_err = abs(wrap(yaw - pose[2])) if pose else None

    if timed_out:
        print(f"[{name}] 제한 시간 초과, 취소")
        nav.cancelTask()
        result = "실패(시간초과)"
    elif nav.getResult() == TaskResult.SUCCEEDED:
        result = "성공"
    else:
        result = "실패(중단)"

    print(f"[{name}] {result} / 실제 {wall:.1f}초, 시뮬 {sim:.1f}초 / "
          f"위치오차 {fmt(dist, 3) or '?'} m, 방향오차 {fmt(yaw_err, 3) or '?'} rad")
    return {"result": result, "wall": wall, "sim": sim,
            "dist": dist, "yaw": yaw_err}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--runs", type=int, default=1, help="배송 반복 횟수")
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])

    rclpy.init(args=sys.argv)
    nav = BasicNavigator()
    # TF 수신용 노드는 직접 만든 실행기로 돌리고, 끝날 때 직접 멈춘다.
    # (spin_thread=True 를 쓰면 종료 순서가 꼬여 'Exception ignored' 가 출력됨)
    tf_node = rclpy.create_node("delivery_mission_tf")
    tf_buffer = Buffer()
    tf_listener = TransformListener(tf_buffer, tf_node)
    tf_executor = SingleThreadedExecutor()
    tf_executor.add_node(tf_node)
    tf_thread = threading.Thread(target=tf_executor.spin, daemon=True)
    tf_thread.start()

    legs = []
    rows = []
    for run in range(1, args.runs + 1):
        print(f"\n===== 배송 {run}/{args.runs} =====")
        for name, target in (("배송지", DELIVERY), ("복귀", HOME)):
            r = drive(nav, tf_node, tf_buffer, name, target)
            legs.append(r)
            rows.append([
                datetime.now().strftime("%Y-%m-%d %H:%M:%S"), run, name,
                r["result"], fmt(r["wall"], 1), fmt(r["sim"], 1),
                fmt(r["dist"], 3), fmt(r["yaw"], 3),
            ])
            if r["result"] != "성공":
                break
            if name == "배송지":
                print(f"[배송지] {WAIT_AT_DELIVERY:.0f}초 대기 (물건 전달)")
                time.sleep(WAIT_AT_DELIVERY)

    new_file = not os.path.exists(RESULT_FILE)
    with open(RESULT_FILE, "a", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        if new_file:
            w.writerow(HEADER)
        w.writerows(rows)

    done = [r for r in legs if r["result"] == "성공"]
    print(f"\n===== 요약: {len(done)}/{len(legs)} 구간 성공 =====")
    if done:
        n = len(done)
        print(f"평균 시간: 실제 {sum(r['wall'] for r in done) / n:.1f}초, "
              f"시뮬 {sum(r['sim'] for r in done) / n:.1f}초")
        dists = [r["dist"] for r in done if r["dist"] is not None]
        yaws = [r["yaw"] for r in done if r["yaw"] is not None]
        if dists:
            print(f"위치오차: 평균 {sum(dists) / len(dists):.3f} m, "
                  f"최대 {max(dists):.3f} m")
        if yaws:
            print(f"방향오차: 평균 {sum(yaws) / len(yaws):.3f} rad, "
                  f"최대 {max(yaws):.3f} rad")
    for r in legs:
        if r["result"] != "성공":
            print(f"실패 구간: {r['result']} / 위치오차 {fmt(r['dist'], 3)} m, "
                  f"방향오차 {fmt(r['yaw'], 3)} rad")
    print(f"기록 파일: {RESULT_FILE}")

    tf_executor.shutdown()
    tf_thread.join(timeout=2.0)
    del tf_listener  # 노드가 살아 있을 때 구독을 정리하도록 여기서 해제
    tf_node.destroy_node()
    nav.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
