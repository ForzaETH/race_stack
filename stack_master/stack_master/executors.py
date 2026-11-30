import os

from rclpy.executors import Executor, SingleThreadedExecutor


def make_executor() -> Executor:
    """
    EventsExecutor where available (Jazzy and newer): much less Python work per callback than the default executor.
    Falls back to the default executor on Humble. FORZA_EXECUTOR=single forces the default (for A/B tests).
    """
    if os.environ.get("FORZA_EXECUTOR", "events") == "events":
        try:
            from rclpy.experimental import EventsExecutor
            return EventsExecutor()
        except ImportError:
            pass
    return SingleThreadedExecutor()
