import unittest

from ideal_robotic_system.supervisor import SupervisorMode, SupervisorPolicy, TaskSupervisor


class SupervisorTests(unittest.TestCase):
    def test_success_lifecycle(self):
        supervisor = TaskSupervisor(SupervisorPolicy(maximum_execution_frames=100, maximum_attempts=2))
        supervisor.ready()
        supervisor.start()
        self.assertTrue(supervisor.check_runtime(50, 1))
        supervisor.succeed()
        self.assertEqual(supervisor.mode, SupervisorMode.SUCCEEDED)

    def test_timeout_fault(self):
        supervisor = TaskSupervisor(SupervisorPolicy(maximum_execution_frames=10, maximum_attempts=1))
        supervisor.ready()
        supervisor.start()
        self.assertFalse(supervisor.check_runtime(11, 1))
        self.assertEqual(supervisor.mode, SupervisorMode.FAULTED)
        self.assertEqual(supervisor.faults[0].code, "execution_timeout")


if __name__ == "__main__":
    unittest.main()
