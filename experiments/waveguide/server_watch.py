"""Watching franka-server during a demo: notice when it stops (its state streams go quiet), and wait for it.

The robot's pose and joint states and the gripper's joint states come from franka-server: when they are older than
`timeout_s`, the server (or the network to it) is gone, and commands go nowhere. `ServerWatch.check()` raises
`ServerLost` then, with what is stale; `wait_back()` waits until every stream is fresh again (the server restarted).
`ask_continue()` asks the user what to do (continue once the server is back, or save and stop).

A stream that a robot or gripper object does not provide (fakes in tests) is not watched.
"""

import time


class ServerLost(RuntimeError):
    """franka-server's state streams went quiet (see the module docstring)."""


class ServerWatch:
    """The freshness of franka-server's state streams (`robot`: arm_client.Robot, `gripper`: Gripper)."""

    def __init__(self, robot, gripper, timeout_s: float = 1.0):
        self.robot, self.gripper, self.timeout_s = robot, gripper, timeout_s

    def ages(self) -> dict[str, float | None]:
        """Seconds since the last message of each watched stream (None: none received yet)."""
        ages: dict[str, float | None] = {}
        times = getattr(self.robot, "get_state_update_times", None)
        if times is not None:
            now = time.time()
            for name, last in times().items():
                if name in ("pose", "joint"):  # Always published; the twist and the wrench may not be
                    ages[f"robot {name}"] = None if last is None else now - last
        if self.gripper is not None and hasattr(self.gripper, "joint_state_age"):
            ages["gripper joint states"] = self.gripper.joint_state_age
        return ages

    def stale(self) -> dict[str, float | None]:
        return {name: age for name, age in self.ages().items() if age is None or age > self.timeout_s}

    def alive(self) -> bool:
        return not self.stale()

    def check(self) -> None:
        """ServerLost if a stream is stale."""
        stale = self.stale()
        if stale:
            what = ", ".join(f"{n} {'never received' if a is None else f'{a:.1f} s old'}" for n, a in stale.items())
            raise ServerLost(f"no data from franka-server ({what})")

    def wait_back(self, timeout_s: float | None = None, fresh_s: float = 1.0, poll_s: float = 0.2,
                  report_s: float = 5.0) -> bool:
        """Waits until every stream is fresh for `fresh_s` in a row; False after `timeout_s` (None: forever)."""
        t_end = None if timeout_s is None else time.monotonic() + timeout_s
        fresh_since, t_report = None, time.monotonic()
        while True:
            now = time.monotonic()
            if self.alive():
                fresh_since = fresh_since or now
                if now - fresh_since >= fresh_s:
                    return True
            else:
                fresh_since = None
                if now - t_report >= report_s:
                    print(f"  waiting for franka-server: {self.stale()}")
                    t_report = now
            if t_end is not None and now > t_end:
                return False
            time.sleep(poll_s)


def ask_continue(message: str, ask=input) -> bool:
    """Prints `message` and asks: continue (True; once the server is restarted) or save and stop (False)."""
    print("\n" + "!" * 80 + f"\n{message}\n" + "!" * 80)
    while True:
        try:
            answer = ask("Restart franka-server, then [c] continue (redo this grasp) or [s] save and stop: ")
        except EOFError:
            return False
        answer = answer.strip().lower()
        if answer in ("c", "continue"):
            return True
        if answer in ("s", "stop", "save"):
            return False
        print("Type c or s.")
