#!/usr/bin/env python3
"""JETANK navigation entry point.

  python run.py sim                                  run scenarios/demo.json
  python run.py sim --random-goals 10 --seed 1       acceptance test in simulation
  python run.py sim --serve                          live simulation for viewers
  python run.py scan-live                            watch a 4-sonar scan, then click goals
  python run.py hwcheck [--motors]                   hardware bring-up (Jetson)
  python run.py real --map M --goal X Y --confirm-motion   drive the real robot
  python run.py real --map M --serve --host 0.0.0.0 --confirm-motion   viewer control
"""
import argparse
import json
import math
import os
import random
import sys

from jetank.config import load_config
from jetank.geometry import distance
from jetank.gridmap import GridMap
from jetank.navigator import ARRIVED, Navigator
from jetank.planner import astar
from jetank.render import render_run
from jetank.runner import run_goal

ROOT = os.path.dirname(os.path.abspath(__file__))
VIEWER_PATH = os.path.join(ROOT, "viewer", "index.html")
SCAN_VIEWER_PATH = os.path.join(ROOT, "viewer", "scan.html")
PASS_ERROR_M = 0.20
PASS_RATE = 0.8


def print_event(t, message):
    print("  [{:7.2f}s] {}".format(t, message))


def pick_random_goals(cfg, grid, start, count, seed, obstacles=()):
    """Choose goals the robot could physically reach, unmapped obstacles included."""
    rng = random.Random(seed)
    inflation = cfg.nav.robot_radius_m + cfg.nav.safety_margin_m
    mask = grid.inflate(inflation)
    for obstacle in obstacles:
        grid.stamp_disk(mask, obstacle["x"], obstacle["y"], obstacle["r"] + inflation)
    origin = grid.world_to_cell(start[0], start[1])
    goals = []
    while len(goals) < count:
        cell = (rng.randrange(grid.width), rng.randrange(grid.height))
        if mask[grid.index(cell[0], cell[1])]:
            continue
        if astar(mask, grid.width, grid.height, origin, cell) is not None:
            goals.append(grid.cell_to_world(cell[0], cell[1]))
    return goals


def serve(robot, navigator, grid, cfg, args, source, extra_status=None):
    """Run under viewer control until Ctrl+C."""
    from jetank.bridge import Bridge, map_message
    from jetank.runner import run_service

    bridge = Bridge(args.host, args.port, map_message(grid),
                    getattr(args, "viewer", None) or VIEWER_PATH)
    bridge.start()
    print("viewer: http://{0}:{1}/   websocket: ws://{0}:{1}/   (Ctrl+C to stop)".format(
        args.host, args.port))
    if args.host not in ("127.0.0.1", "localhost"):
        print("warning: anyone on this network can command the robot; there is no login")
    try:
        run_service(robot, navigator, bridge, source, 1.0 / cfg.nav.control_hz,
                    cfg.nav.goal_timeout_s, extra_status=extra_status)
    except KeyboardInterrupt:
        pass
    finally:
        bridge.stop()
    return 0


def run_sim(args, cfg):
    from jetank.sim import SimWorld, create_sim_robot

    with open(args.scenario, encoding="utf-8") as handle:
        scenario = json.load(handle)
    map_path = os.path.join(os.path.dirname(args.scenario), scenario["map"])
    grid = GridMap.load(map_path)  # What the simulated world really contains.
    nav_grid = GridMap.load(args.nav_map) if args.nav_map else grid  # What the robot believes.
    sx, sy, syaw = scenario["start"]
    start = (sx, sy, math.radians(syaw))
    if args.serve:
        world = SimWorld(grid, cfg, start, seed=args.seed,
                         obstacles=scenario.get("obstacles", ()),
                         lost_zones=scenario.get("lost_zones", ()))
        robot = create_sim_robot(world, speed=args.speed)
        navigator = Navigator(cfg, nav_grid, robot, on_event=print_event)

        def truth():
            pose = world.pose
            return {"truth": {"pose": {"x": pose.x, "y": pose.y, "yaw": pose.yaw},
                              "obstacles": [{"x": o["x"], "y": o["y"], "r": o["r"]}
                                            for o in world.active_obstacles()],
                              "collisions": world.collisions}}

        return serve(robot, navigator, nav_grid, cfg, args, "sim", truth)
    goals = scenario["goals"]
    if args.random_goals:
        goals = pick_random_goals(cfg, nav_grid, start, args.random_goals, args.seed,
                                  scenario.get("obstacles", ()))
    world = SimWorld(grid, cfg, start, seed=args.seed,
                     obstacles=scenario.get("obstacles", ()),
                     lost_zones=scenario.get("lost_zones", ()))
    robot = create_sim_robot(world)
    events = None if args.quiet else print_event
    navigator = Navigator(cfg, nav_grid, robot, on_event=events)

    truth, estimate, plans, detected = [], [], [], []

    def record(nav):
        truth.append((world.pose.x, world.pose.y))
        if nav.estimator.pose is not None:
            estimate.append((nav.estimator.pose.x, nav.estimator.pose.y))
        if nav.path and (not plans or plans[-1] != nav.path):
            plans.append(list(nav.path))
        for obstacle in nav.obstacles:
            point = (obstacle[0], obstacle[1])
            if point not in detected:
                detected.append(point)

    period = 1.0 / cfg.nav.control_hz
    passed = 0
    for number, goal in enumerate(goals, 1):
        print("goal {}/{}: ({:.2f}, {:.2f})".format(number, len(goals), goal[0], goal[1]))
        before = world.collisions
        result = run_goal(robot, navigator, goal, period, cfg.nav.goal_timeout_s, record)
        error = distance(world.pose.x, world.pose.y, goal[0], goal[1])
        hits = world.collisions - before
        ok = result["state"] == ARRIVED and error <= PASS_ERROR_M and hits == 0
        passed += 1 if ok else 0
        print("  -> {} state={} reason={} error={:.3f} m time={:.1f} s replans={} collisions={}".format(
            "PASS" if ok else "FAIL", result["state"], result["reason"], error,
            result["elapsed_s"], result["replans"], hits))

    if args.out:
        folder = os.path.dirname(os.path.abspath(args.out))
        if not os.path.isdir(folder):
            os.makedirs(folder)
        render_run(args.out, grid, truth, estimate, plans, detected, world.obstacles, goals)
        print("wrote", args.out)
    rate = float(passed) / len(goals)
    print("summary: {}/{} passed, {} collisions, {:.0f} s simulated".format(
        passed, len(goals), world.collisions, world.t))
    return 0 if rate >= PASS_RATE and world.collisions == 0 else 1


def run_sim_scan(args, cfg):
    """Scan the scenario's room in simulation, leaving unmapped obstacles out."""
    from jetank.scan import autopilot_scan, scan_stations
    from jetank.scanlog import ScanLog, with_logging
    from jetank.sim import SimWorld, create_sim_robot

    with open(args.scenario, encoding="utf-8") as handle:
        scenario = json.load(handle)
    grid = GridMap.load(os.path.join(os.path.dirname(args.scenario), scenario["map"]))
    sx, sy, syaw = scenario["start"]
    start = (sx, sy, math.radians(syaw))
    if not os.path.isdir(args.out):
        os.makedirs(args.out)
    log = ScanLog(os.path.join(args.out, "scan.jsonl"))
    world = SimWorld(grid, cfg, start, seed=args.seed)
    robot = with_logging(create_sim_robot(world), log)
    # The transit uses the true map only to get around. The result comes from the log.
    navigator = Navigator(cfg, grid, robot)
    stations = scan_stations(cfg, grid, start)
    try:
        reached = autopilot_scan(robot, navigator, cfg, stations)
    finally:
        log.close()
    print("reached {}/{} stations, {:.0f} s simulated, {} collisions".format(
        reached, len(stations), world.t, world.collisions))
    print("wrote", os.path.join(args.out, "scan.jsonl"))
    return 0


def run_scan_live(args, cfg):
    """Watch a 4-sonar scan build the grid, then click goals to plan and drive."""
    from jetank.livescan import start_session

    with open(args.scenario, encoding="utf-8") as handle:
        scenario = json.load(handle)
    grid = GridMap.load(os.path.join(os.path.dirname(args.scenario), scenario["map"]))
    return start_session(cfg, grid, scenario, args,
                         getattr(args, "viewer", None) or SCAN_VIEWER_PATH)


def run_build_map(args, cfg):
    from jetank.mapbuild import (PoseTrack, build_map, compare_maps, mounts_from_config,
                                 readings_from_log, track_from_log)
    from jetank.scanlog import read_log

    entries = read_log(args.log)
    if args.trajectory:
        from jetank.slam_align import SlamToMap, load_tum_trajectory

        transform = SlamToMap.load(args.transform)
        track = PoseTrack([(t, transform.apply(p, f))
                           for t, p, f in load_tum_trajectory(args.trajectory)])
    else:
        track = track_from_log(entries)
    built, counts = build_map(readings_from_log(entries, mounts_from_config(cfg)), track,
                              cfg.mapping, cfg.nav.sensor_offset_m)
    built.save(args.out)
    print("readings:", counts)
    print("wrote", args.out)
    if counts["used"] == 0:
        print("error: no reading could be matched to a pose; the map is empty")
        return 1
    if args.compare:
        print("compared with the reference:", json.dumps(
            compare_maps(built, GridMap.load(args.compare)), indent=2))
    return 0


def run_align(args, cfg):
    from jetank.scanlog import read_log
    from jetank.slam_align import fit_transform, load_tum_trajectory, nearest_sample

    samples = load_tum_trajectory(args.trajectory)
    with open(args.points, encoding="utf-8") as handle:
        points = json.load(handle)
    slam_points, map_points = [], []
    for entry in read_log(args.log):
        if entry.get("k") != "m" or entry["name"] not in points:
            continue
        sample = nearest_sample(samples, entry["t"])
        if sample is None:
            print("skipped mark {}: SLAM was not tracking then".format(entry["name"]))
            continue
        slam_points.append(sample[1])
        spot = points[entry["name"]]
        map_points.append([spot["x"], spot["y"]])
    transform, rms = fit_transform([s[1] for s in samples], slam_points, map_points,
                                   cfg.hardware.camera_forward_offset_m)
    transform.save(args.out)
    print("aligned with {} points, rms error {:.3f} m".format(len(slam_points), rms))
    print("wrote", args.out)
    return 0


def run_relay_command(args, cfg):
    from jetank.slam_align import SlamToMap
    from jetank.slam_relay import run_relay

    hardware = cfg.hardware
    host = args.target_host or hardware.pose_udp_host
    print("relaying SLAM poses from port {} to {}:{} (Ctrl+C to stop)".format(
        hardware.slam_raw_udp_port, host, hardware.pose_udp_port))
    try:
        run_relay(SlamToMap.load(args.transform), hardware.slam_raw_udp_port,
                  host, hardware.pose_udp_port)
    except KeyboardInterrupt:
        pass
    return 0


def run_eval(args, cfg):
    from jetank.locate_eval import CRITERIA, evaluate
    from jetank.scanlog import read_log

    with open(args.points, encoding="utf-8") as handle:
        points = json.load(handle)
    result = evaluate(read_log(args.log), points)
    print(json.dumps(result, indent=2))
    print("criteria:", CRITERIA)
    print("GO: localization meets the criteria" if result["passed"]
          else "NO-GO: see the failed checks; docs/runbook.md lists the next step for each")
    return 0 if result["passed"] else 1


def run_record(args, cfg):
    """Drive by hand on the Jetson, recording sonar, commands and video."""
    from jetank.real import create_real_robot
    from jetank.real.camera import CameraRecorder
    from jetank.scanlog import ScanLog, with_logging
    from jetank.teleop import TerminalKeys, teleop

    if not args.confirm_motion:
        print("refusing to move: add --confirm-motion once the area around the robot is clear")
        return 2
    if not os.path.isdir(args.out):
        os.makedirs(args.out)
    robot = create_real_robot(cfg)
    # While SLAM is localizing it owns the camera, so evaluation runs use --no-camera.
    camera = None if args.no_camera else CameraRecorder(cfg.hardware, args.out)
    log = ScanLog(os.path.join(args.out, "scan.jsonl"))
    try:
        if camera is not None:
            camera.start()
        print("w a s d: drive, space: stop, m: mark a measured spot, q: finish")
        with TerminalKeys() as keys:
            teleop(with_logging(robot, log), log, keys, cfg.hardware.teleop_duty,
                   cfg.nav.stop_distance_m)
    finally:
        if camera is not None:
            camera.stop()
        log.close()
        robot.close()
    if camera is None:
        print("recorded the log to", args.out)
        return 0
    print("recorded {} frames to {}".format(camera.frames, args.out))
    if camera.error:
        print("warning:", camera.error)
        return 1
    return 0


def run_calibrate(args, cfg):
    from jetank.calibrate import run_calibration
    from jetank.real import create_real_robot

    if not args.confirm_motion:
        print("refusing to move: add --confirm-motion once there is 1 m of clear floor")
        return 2
    robot = create_real_robot(cfg)
    try:
        result = run_calibration(robot, input)
    finally:
        robot.close()
    print('put these in "calibration" in config/robot.json:')
    print(json.dumps(result, indent=2))
    return 0


def run_hwcheck(args, cfg):
    from jetank.real.hwcheck import run_checks

    return 1 if run_checks(cfg, args.motors) else 0


def run_real(args, cfg):
    from jetank.real import create_real_robot

    if not args.confirm_motion:
        print("refusing to move: add --confirm-motion once the area around the robot is clear")
        return 2
    if not args.serve and args.goal is None:
        print("give --goal X Y, or --serve to take goals from a viewer")
        return 2
    grid = GridMap.load(args.map)
    robot = create_real_robot(cfg)
    try:
        navigator = Navigator(cfg, grid, robot, on_event=print_event)
        if args.serve:
            return serve(robot, navigator, grid, cfg, args, "real")
        result = run_goal(robot, navigator, args.goal, 1.0 / cfg.nav.control_hz,
                          cfg.nav.goal_timeout_s)
    finally:
        robot.close()
    print("state={} reason={} time={:.1f} s".format(
        result["state"], result["reason"], result["elapsed_s"]))
    return 0 if result["state"] == ARRIVED else 1


def add_serve_options(parser):
    parser.add_argument("--serve", action="store_true",
                        help="take goals from viewers and publish status (see docs/protocol.md)")
    parser.add_argument("--host", default="127.0.0.1",
                        help="address to listen on; use 0.0.0.0 to accept other machines")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--viewer", default=None,
                        help="HTML page served at / (e.g. viewer/dashboard.html)")


def build_parser():
    parser = argparse.ArgumentParser(description="JETANK navigation")
    parser.add_argument("--config", default=os.path.join(ROOT, "config", "robot.json"))
    commands = parser.add_subparsers(dest="command")

    sim = commands.add_parser("sim", help="run in the simulator")
    sim.add_argument("--scenario", default=os.path.join(ROOT, "scenarios", "demo.json"))
    sim.add_argument("--seed", type=int, default=1)
    sim.add_argument("--random-goals", type=int, default=0)
    sim.add_argument("--out", default=os.path.join(ROOT, "out", "run.png"))
    sim.add_argument("--quiet", action="store_true")
    add_serve_options(sim)
    sim.add_argument("--speed", type=float, default=1.0,
                     help="with --serve: simulated seconds per real second")
    sim.add_argument("--nav-map",
                     help="navigate on this map (for example a built one) instead of the true map")

    check = commands.add_parser("hwcheck", help="test the hardware (on the Jetson)")
    check.add_argument("--motors", action="store_true",
                       help="also pulse the tracks; lift the robot first")

    real = commands.add_parser("real", help="drive the real robot (on the Jetson)")
    real.add_argument("--map", required=True)
    real.add_argument("--goal", type=float, nargs=2, metavar=("X", "Y"))
    real.add_argument("--confirm-motion", action="store_true")
    add_serve_options(real)

    sim_scan = commands.add_parser("sim-scan", help="scan the room in the simulator")
    sim_scan.add_argument("--scenario", default=os.path.join(ROOT, "scenarios", "demo.json"))
    sim_scan.add_argument("--seed", type=int, default=1)
    sim_scan.add_argument("--out", required=True, help="folder for scan.jsonl")

    live = commands.add_parser("scan-live",
                               help="watch a 4-sonar scan in the browser, then set goals")
    live.add_argument("--scenario", default=os.path.join(ROOT, "scenarios", "demo.json"))
    live.add_argument("--seed", type=int, default=1)
    live.add_argument("--speed", type=float, default=4.0,
                      help="simulated seconds per real second (changeable in the viewer)")
    live.add_argument("--out", default=os.path.join(ROOT, "maps", "live_built", "map.json"),
                      help="where to save the scanned map")
    live.add_argument("--host", default="127.0.0.1")
    live.add_argument("--port", type=int, default=8765)
    live.add_argument("--viewer", default=None,
                      help="HTML page served at / (default viewer/scan.html)")

    build = commands.add_parser("build-map", help="make a map from a scan log")
    build.add_argument("--log", required=True)
    build.add_argument("--out", required=True, help="path of the map.json to write")
    build.add_argument("--trajectory", help="SLAM trajectory; without it, poses in the log are used")
    build.add_argument("--transform", help="slam_to_map.json from the align command")
    build.add_argument("--compare", help="reference map.json to score against")

    align = commands.add_parser("align", help="fit SLAM coordinates to measured points")
    align.add_argument("--log", required=True)
    align.add_argument("--trajectory", required=True)
    align.add_argument("--points", required=True, help='JSON: {"M1": {"x": 0, "y": 0}, ...}')
    align.add_argument("--out", required=True)

    relay = commands.add_parser("relay", help="convert live SLAM poses for navigation")
    relay.add_argument("--transform", required=True)
    relay.add_argument("--target-host",
                       help="the Jetson's address, when SLAM runs on the PC instead")

    evaluate = commands.add_parser("eval-loc", help="go/no-go check of localization")
    evaluate.add_argument("--log", required=True)
    evaluate.add_argument("--points", required=True)

    record = commands.add_parser("record", help="drive by hand and record (on the Jetson)")
    record.add_argument("--out", required=True)
    record.add_argument("--confirm-motion", action="store_true")
    record.add_argument("--no-camera", action="store_true",
                        help="log only, for when SLAM is using the camera")

    calibrate = commands.add_parser("calibrate", help="measure motor values (on the Jetson)")
    calibrate.add_argument("--confirm-motion", action="store_true")
    return parser


def main():
    parser = build_parser()
    args = parser.parse_args()
    handlers = {"sim": run_sim, "hwcheck": run_hwcheck, "real": run_real,
                "sim-scan": run_sim_scan, "scan-live": run_scan_live, "build-map": run_build_map, "align": run_align,
                "relay": run_relay_command, "eval-loc": run_eval, "record": run_record,
                "calibrate": run_calibrate}
    if args.command not in handlers:
        parser.print_help()
        return 2
    return handlers[args.command](args, load_config(args.config))


if __name__ == "__main__":
    sys.exit(main())
