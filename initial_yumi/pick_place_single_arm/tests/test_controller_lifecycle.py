"""Regression tests for defensive controller resource cleanup."""

import unittest
import sys
from pathlib import Path


SCRIPTS_DIR = Path(__file__).resolve().parents[1] / "scripts"
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

from controller_lifecycle import release_controller


class _Subscription:
    """Record whether lifecycle cleanup requested unsubscription."""

    def __init__(self) -> None:
        """Initialize an active test subscription."""
        self.unsubscribed = False

    def unsubscribe(self) -> None:
        """Record one successful unsubscribe operation."""
        self.unsubscribed = True


class _Controller:
    """Provide lifecycle attributes owned by a pick-and-place controller."""

    def __init__(self) -> None:
        """Initialize active update and timeline subscriptions."""
        self.done = False
        self.subscription = _Subscription()
        self.timeline_subscription = _Subscription()


class ControllerLifecycleTests(unittest.TestCase):
    """Verify shared cleanup works for current and absent controllers."""

    def test_release_controller_stops_and_detaches_resources(self) -> None:
        """Stop one controller and clear both subscription references."""
        controller = _Controller()
        update_subscription = controller.subscription
        timeline_subscription = controller.timeline_subscription

        self.assertTrue(release_controller(controller))
        self.assertTrue(controller.done)
        self.assertTrue(update_subscription.unsubscribed)
        self.assertTrue(timeline_subscription.unsubscribed)
        self.assertIsNone(controller.subscription)
        self.assertIsNone(controller.timeline_subscription)

    def test_release_controller_accepts_absent_controller(self) -> None:
        """Treat a missing controller as an already-clean lifecycle state."""
        self.assertFalse(release_controller(None))


if __name__ == "__main__":
    unittest.main()
