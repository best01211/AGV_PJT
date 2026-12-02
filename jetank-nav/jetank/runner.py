"""The control loop shared by the simulator and the real robot."""


def run_goal(robot, navigator, goal, period_s, timeout_s, on_tick=None):
    """Drive to one goal and return the final navigator status with elapsed time."""
    clock = robot.clock
    started = clock.now()
    navigator.set_goal(goal[0], goal[1])
    try:
        while not navigator.is_done():
            tick_start = clock.now()
            navigator.tick()
            if on_tick is not None:
                on_tick(navigator)
            if clock.now() - started > timeout_s:
                navigator.cancel()
                navigator.reason = "timeout"
                break
            clock.sleep(max(0.0, period_s - (clock.now() - tick_start)))
    finally:
        # Reached on Ctrl+C and on any exception, so the motors never keep running.
        robot.drive.stop()
    result = navigator.status()
    result["elapsed_s"] = clock.now() - started
    return result


def run_service(robot, navigator, bridge, source, period_s, goal_timeout_s,
                publish_period_s=0.2, extra_status=None, should_stop=None,
                on_command=None):
    """Run until stopped, taking goals from viewers and publishing status.

    Only this thread touches the navigator, so it needs no locks. Viewers can go
    away at any time; the robot keeps running the current goal regardless.
    """
    clock = robot.clock
    goal_started = None
    next_publish = clock.now()
    try:
        while should_stop is None or not should_stop():
            tick_start = clock.now()
            for command in bridge.poll_commands():
                if command["type"] == "goal":
                    navigator.set_goal(command["x"], command["y"])
                    goal_started = tick_start
                elif command["type"] == "cancel":
                    navigator.cancel()
                    goal_started = None
                elif on_command is not None:
                    on_command(command)
            navigator.tick()
            if navigator.is_done():
                goal_started = None
            elif goal_started is not None and tick_start - goal_started > goal_timeout_s:
                navigator.cancel()
                navigator.reason = "timeout"
                goal_started = None
            if tick_start >= next_publish:
                next_publish = tick_start + publish_period_s
                status = navigator.status()
                status["type"] = "status"
                status["source"] = source
                if extra_status is not None:
                    status.update(extra_status())
                bridge.publish_status(status)
            clock.sleep(max(0.0, period_s - (clock.now() - tick_start)))
    finally:
        robot.drive.stop()
