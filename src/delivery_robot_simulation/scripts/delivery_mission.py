#!/usr/bin/env python3
"""배송 시나리오 실행과 결과 기록.

시나리오:
  single   : 출발지 -> 배송지 -> 대기 -> 복귀
  multi    : 출발지 -> A -> B -> C -> 복귀 (각 배송지에서 대기)
  obstacle : single 과 같지만, 배송지로 가는 도중 경로 위에 상자를 떨어뜨림

사용법:
  ros2 run delivery_robot_simulation delivery_mission.py --scenario multi --runs 5 \\
    --ros-args -p use_sim_time:=true
결과는 ~/ros2_ws/delivery_results_v3.csv 에 누적 기록된다.
"""
import argparse
import csv
import math
import os
import shutil
import subprocess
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
STOP_A = (-1.5, 1.5, math.pi / 2)
STOP_B = (1.5, 1.5, 0.0)
STOP_C = (1.5, -1.5, -math.pi / 2)   # B -> C 사이에 고정 상자가 있어 돌아가야 함

SCENARIOS = {
    "single": [("배송지", DELIVERY, True), ("복귀", HOME, False)],
    "multi": [("A", STOP_A, True), ("B", STOP_B, True),
              ("C", STOP_C, True), ("복귀", HOME, False)],
    "obstacle": [("배송지", DELIVERY, True), ("복귀", HOME, False)],
}

WAIT_AT_STOP = 5.0       # 배송지 대기 시간(초)
LEG_TIMEOUT = 120.0      # 한 구간 제한 시간(초, 실제 시간)
RESULT_FILE = os.path.expanduser("~/ros2_ws/delivery_results_v4.csv")
HEADER = ["시각", "시나리오", "회차", "구간", "결과", "실제시간(초)",
          "시뮬시간(초)", "위치오차(m)", "방향오차(rad)",
          "실제도착오차(m)", "위치추정오차(m)", "비고"]

# 갑작스런 장애물: 출발지-배송지 직선 경로 한가운데, LiDAR(약 0.52 m)보다 높게
OBSTACLE_NAME = "sudden_box"
OBSTACLE_XY = (-0.75, 0.75)
OBSTACLE_AFTER = 3.0     # 구간 출발 후 몇 초(시뮬레이션 시간) 뒤에 떨어뜨릴지
OBSTACLE_SDF = (
    "<sdf version='1.6'><model name='{n}'><static>true</static>"
    "<link name='link'>"
    "<collision name='c'><geometry><box><size>0.4 0.4 1.0</size></box></geometry></collision>"
    "<visual name='v'><geometry><box><size>0.4 0.4 1.0</size></box></geometry>"
    "<material><ambient>0.9 0.1 0.1 1</ambient><diffuse>0.9 0.1 0.1 1</diffuse></material>"
    "</visual></link></model></sdf>"
).format(n=OBSTACLE_NAME)
GZ_WORLD = "empty"       # delivery_world.sdf 의 <world name>


def gz_cmd():
    found = shutil.which("gz")
    return found or "/opt/ros/jazzy/opt/gz_tools_vendor/bin/gz"


def spawn_obstacle():
    """경로 위에 상자를 만든다. 끝날 때까지 기다리지 않는다."""
    x, y = OBSTACLE_XY
    return subprocess.Popen(
        ["ros2", "run", "ros_gz_sim", "create",
         "-world", GZ_WORLD, "-name", OBSTACLE_NAME, "-string", OBSTACLE_SDF,
         "-x", str(x), "-y", str(y), "-z", "0.5"],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def remove_obstacle():
    """상자를 지운다. 없으면 아무 일도 하지 않는다."""
    subprocess.run(
        [gz_cmd(), "service", "-s", f"/world/{GZ_WORLD}/remove",
         "--reqtype", "gz.msgs.Entity", "--reptype", "gz.msgs.Boolean",
         "--timeout", "3000", "--req", f'name: "{OBSTACLE_NAME}" type: MODEL'],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def ground_truth():
    """Gazebo가 아는 로봇의 실제 (x, y). 못 읽으면 None."""
    try:
        out = subprocess.run(
            [gz_cmd(), "topic", "-e", "-n", "1", "-t", f"/world/{GZ_WORLD}/pose/info"],
            capture_output=True, text=True, timeout=5).stdout
    except Exception:
        return None
    i = out.find('name: "delivery_robot"')
    if i < 0:
        return None
    block = out[i:]
    j = block.find("orientation")
    block = block[:j] if j > 0 else block
    vals = {"x": 0.0, "y": 0.0}  # 0 인 값은 출력에서 빠지므로 기본값 0
    for line in block.splitlines():
        line = line.strip()
        for k in ("x", "y"):
            if line.startswith(k + ":"):
                vals[k] = float(line.split(":", 1)[1])
    return vals["x"], vals["y"]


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


def sim_now(tf_node):
    return tf_node.get_clock().now().nanoseconds / 1e9


def drive(nav, tf_node, tf_buffer, name, target, with_obstacle=False):
    """한 구간 주행. 결과 dict 반환."""
    x, y, yaw = target
    print(f"[{name}] 목적지 ({x:.2f}, {y:.2f}) 로 출발")
    wall0 = time.monotonic()
    sim0 = sim_now(tf_node)
    note = ""
    spawn_proc = None

    if not nav.goToPose(make_pose(nav, x, y, yaw)):
        print(f"[{name}] Nav2가 목적지를 거부함")
        return {"result": "실패(거부)", "wall": 0.0, "sim": 0.0,
                "dist": None, "yaw": None, "note": note}

    timed_out = False
    while not nav.isTaskComplete():
        if (with_obstacle and spawn_proc is None
                and sim_now(tf_node) - sim0 >= OBSTACLE_AFTER):
            print(f"[{name}] 경로 위에 장애물 생성 ({OBSTACLE_XY[0]}, {OBSTACLE_XY[1]})")
            spawn_proc = spawn_obstacle()
        if time.monotonic() - wall0 > LEG_TIMEOUT:
            timed_out = True
            break

    wall = time.monotonic() - wall0
    sim = sim_now(tf_node) - sim0

    if spawn_proc is not None:
        try:
            code = spawn_proc.wait(timeout=10)
        except subprocess.TimeoutExpired:
            code = None
        note = "장애물 생성됨" if code == 0 else "장애물 생성 실패"
    elif with_obstacle:
        note = "장애물 생성 전 도착"

    # 취소하기 전에, 멈춰 있던 위치와 방향을 먼저 기록한다.
    pose = current_pose(tf_buffer)
    dist = math.hypot(pose[0] - x, pose[1] - y) if pose else None
    yaw_err = abs(wrap(yaw - pose[2])) if pose else None
    gt = ground_truth()
    true_dist = math.hypot(gt[0] - x, gt[1] - y) if gt else None
    loc_err = math.hypot(gt[0] - pose[0], gt[1] - pose[1]) if (gt and pose) else None

    if timed_out:
        print(f"[{name}] 제한 시간 초과, 취소")
        nav.cancelTask()
        result = "실패(시간초과)"
    elif nav.getResult() == TaskResult.SUCCEEDED:
        result = "성공"
    else:
        result = "실패(중단)"

    print(f"[{name}] {result} / 실제 {wall:.1f}초, 시뮬 {sim:.1f}초 / "
          f"위치오차 {fmt(dist, 3) or '?'} m, 방향오차 {fmt(yaw_err, 3) or '?'} rad"
          + (f" / {note}" if note else ""))
    print(f"[{name}] 실제 도착오차 {fmt(true_dist, 3) or '?'} m, "
          f"위치추정 오차 {fmt(loc_err, 3) or '?'} m")
    return {"result": result, "wall": wall, "sim": sim,
            "dist": dist, "yaw": yaw_err, "note": note,
            "true": true_dist, "loc": loc_err}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--runs", type=int, default=1, help="반복 횟수")
    parser.add_argument("--scenario", choices=sorted(SCENARIOS), default="single")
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

    # 시뮬레이션 시계를 받기 전에 측정을 시작하면 시간이 0부터 계산되므로 기다린다.
    print("시뮬레이션 시계 기다리는 중...")
    while sim_now(tf_node) == 0.0:
        time.sleep(0.1)

    legs = []
    rows = []
    stop = False
    try:
        for run in range(1, args.runs + 1):
            if stop:
                break
            print(f"\n===== {args.scenario} {run}/{args.runs} =====")
            for i, (name, target, wait) in enumerate(SCENARIOS[args.scenario]):
                obstacle_leg = args.scenario == "obstacle" and i == 0
                r = drive(nav, tf_node, tf_buffer, name, target, obstacle_leg)
                if obstacle_leg:
                    remove_obstacle()
                legs.append(r)
                rows.append([
                    datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
                    args.scenario, run, name, r["result"],
                    fmt(r["wall"], 1), fmt(r["sim"], 1),
                    fmt(r["dist"], 3), fmt(r["yaw"], 3),
                    fmt(r.get("true"), 3), fmt(r.get("loc"), 3), r["note"],
                ])
                if r["result"] != "성공":
                    # 실패한 자리에서 다음 회차를 시작하지 않도록 출발지로 돌려보낸다.
                    print("[복구] 출발지로 복귀 시도 (기록하지 않음)")
                    back = drive(nav, tf_node, tf_buffer, "복구", HOME)
                    if back["result"] != "성공":
                        print("[복구] 실패, 남은 회차를 멈춥니다")
                        stop = True
                    break
                if wait:
                    print(f"[{name}] {WAIT_AT_STOP:.0f}초 대기 (물건 전달)")
                    time.sleep(WAIT_AT_STOP)
    finally:
        if args.scenario == "obstacle":
            remove_obstacle()

        new_file = not os.path.exists(RESULT_FILE)
        with open(RESULT_FILE, "a", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            if new_file:
                w.writerow(HEADER)
            w.writerows(rows)

    done = [r for r in legs if r["result"] == "성공"]
    print(f"\n===== 요약({args.scenario}): {len(done)}/{len(legs)} 구간 성공 =====")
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
    locs = [r.get("loc") for r in legs if r.get("loc") is not None]
    if locs:
        print(f"위치추정 오차(AMCL vs 실제): 평균 {sum(locs) / len(locs):.3f} m, "
              f"최대 {max(locs):.3f} m")
    notes = [r["note"] for r in legs if r["note"]]
    if notes:
        print("장애물: " + ", ".join(f"{s} {notes.count(s)}회" for s in sorted(set(notes))))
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
