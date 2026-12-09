import time
import unittest
from unittest.mock import MagicMock, PropertyMock, patch

import rclpy
from controller_manager_msgs.msg import ControllerManagerActivity, NamedLifecycleState
from lifecycle_msgs.msg import State, TransitionEvent
from lifecycle_msgs.srv import GetState
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import SingleThreadedExecutor
from rclpy.task import Future

from foreman.adapters import component_state_monitor
from foreman.adapters.component_state_monitor import ComponentStateMonitor
from foreman.types import ComponentType, ForemanErrorCategory, ForemanResponse, LifecycleState


def _named_state(name, state_id):
    return NamedLifecycleState(name=name, state=State(id=state_id))


def _matched_info(current_count):
    """Stand-in for QoSSubscriptionMatchedInfo -- the adapter only reads .current_count."""
    return MagicMock(current_count=current_count)


def _get_state_client(ready=True):
    """Stand-in for the get_state client. Each call returns a new pending rclpy Future."""
    client = MagicMock()
    client.service_is_ready.return_value = ready
    client.call_async.side_effect = lambda request: Future()
    return client


def _get_state_response(state):
    return GetState.Response(current_state=State(id=state.value))


def _pushed_state(engine, name):
    """Lifecycle state of a component in the last state pushed to the engine, or None."""
    if not engine.set_system_state.call_args:
        return None
    pushed = {c.name: c for c in engine.set_system_state.call_args[0][0]}
    return pushed[name].lifecycle_state if name in pushed else None


class TestComponentStateMonitor(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = rclpy.create_node("test_component_state_monitor")
        # the adapter reads these; the real node sets them, a bare node doesn't
        self.node.callback_group_services = MutuallyExclusiveCallbackGroup()
        self.node.callback_group_subscriber = ReentrantCallbackGroup()
        self.addCleanup(self.node.destroy_node)

        self.engine = MagicMock()
        self.engine.is_ready = False
        self.engine.set_system_state.return_value = ForemanResponse(True, "ok")

        self.monitor = ComponentStateMonitor(
            node=self.node,
            engine=self.engine,
            controller_manager_name="controller_manager",
            lifecycle_nodes=["lc1"],
        )

    def test_when_activity_received_expect_hardware_and_controllers_pushed_to_engine(self):
        msg = ControllerManagerActivity(
            hardware_components=[_named_state("hw1", LifecycleState.ACTIVE.value)],
            controllers=[_named_state("ctrl1", LifecycleState.INACTIVE.value)],
        )

        self.monitor._activity_callback(msg)

        pushed = {c.name: c for c in self.engine.set_system_state.call_args[0][0]}
        self.assertEqual(pushed["hw1"].component_type, ComponentType.HARDWARE)
        self.assertEqual(pushed["hw1"].lifecycle_state, LifecycleState.ACTIVE)
        self.assertEqual(pushed["ctrl1"].component_type, ComponentType.CONTROLLER)
        self.assertEqual(pushed["ctrl1"].lifecycle_state, LifecycleState.INACTIVE)

    def test_when_activity_has_unknown_state_id_expect_component_skipped(self):
        msg = ControllerManagerActivity(
            hardware_components=[_named_state("hw1", 99)],
            controllers=[_named_state("ctrl1", 99)],
        )

        self.monitor._activity_callback(msg)

        pushed = self.engine.set_system_state.call_args[0][0]
        self.assertEqual(pushed, [])

    def test_when_lifecycle_publisher_appears_expect_get_state_requested(self):
        client = MagicMock()
        self.monitor._lc_node_get_state_clients["lc1"] = client

        self.monitor._on_lifecycle_publisher_matched("lc1", _matched_info(1))

        self.assertTrue(self.monitor._lc_nodes_alive["lc1"])
        client.call_async.assert_called_once()

    def test_when_lifecycle_publisher_matched_again_while_alive_expect_no_duplicate_call(self):
        client = MagicMock()
        self.monitor._lc_node_get_state_clients["lc1"] = client
        self.monitor._on_lifecycle_publisher_matched("lc1", _matched_info(1))

        self.monitor._on_lifecycle_publisher_matched("lc1", _matched_info(1))

        client.call_async.assert_called_once()

    def test_when_lifecycle_publisher_disappears_expect_component_marked_finalized(self):
        self.monitor._lc_nodes_alive["lc1"] = True

        self.monitor._on_lifecycle_publisher_matched("lc1", _matched_info(0))

        self.assertFalse(self.monitor._lc_nodes_alive["lc1"])
        pushed = {c.name: c for c in self.engine.set_system_state.call_args[0][0]}
        self.assertEqual(pushed["lc1"].lifecycle_state, LifecycleState.FINALIZED)

    def test_when_publisher_disappears_but_was_never_alive_expect_no_change(self):
        self.monitor._on_lifecycle_publisher_matched("lc1", _matched_info(0))

        self.engine.set_system_state.assert_not_called()

    def test_when_get_state_response_succeeds_expect_component_state_pushed(self):
        client = _get_state_client()
        self.monitor._lc_node_get_state_clients["lc1"] = client
        self.monitor._on_lifecycle_publisher_matched("lc1", _matched_info(1))

        self.monitor._lc_get_state_futures["lc1"].set_result(
            _get_state_response(LifecycleState.ACTIVE)
        )

        self.assertEqual(_pushed_state(self.engine, "lc1"), LifecycleState.ACTIVE)

    def test_when_get_state_response_succeeds_expect_no_more_requests(self):
        client = _get_state_client()
        self.monitor._lc_node_get_state_clients["lc1"] = client
        self.monitor._on_lifecycle_publisher_matched("lc1", _matched_info(1))
        self.monitor._lc_get_state_futures["lc1"].set_result(
            _get_state_response(LifecycleState.ACTIVE)
        )

        self.monitor._retry_get_state_callback()

        client.call_async.assert_called_once()

    def test_when_get_state_response_raises_expect_no_state_pushed_and_request_sent_again(self):
        client = _get_state_client()
        self.monitor._lc_node_get_state_clients["lc1"] = client
        self.monitor._on_lifecycle_publisher_matched("lc1", _matched_info(1))

        self.monitor._lc_get_state_futures["lc1"].set_exception(
            RuntimeError("service call failed")
        )
        self.monitor._retry_get_state_callback()

        self.engine.set_system_state.assert_not_called()
        self.assertEqual(client.call_async.call_count, 2)

    def test_when_get_state_service_not_ready_expect_request_sent_when_ready(self):
        client = _get_state_client(ready=False)
        self.monitor._lc_node_get_state_clients["lc1"] = client
        self.monitor._on_lifecycle_publisher_matched("lc1", _matched_info(1))
        client.call_async.assert_not_called()

        client.service_is_ready.return_value = True
        self.monitor._retry_get_state_callback()

        client.call_async.assert_called_once()

    def test_when_get_state_response_lost_expect_request_sent_again_after_timeout(self):
        client = _get_state_client()
        self.monitor._lc_node_get_state_clients["lc1"] = client
        with patch.object(component_state_monitor.time, "monotonic", return_value=100.0):
            self.monitor._on_lifecycle_publisher_matched("lc1", _matched_info(1))
            self.monitor._retry_get_state_callback()
        client.call_async.assert_called_once()
        lost_future = self.monitor._lc_get_state_futures["lc1"]

        timeout = 100.0 + component_state_monitor.GET_STATE_TIMEOUT_S
        with patch.object(component_state_monitor.time, "monotonic", return_value=timeout):
            self.monitor._retry_get_state_callback()

        self.assertEqual(client.call_async.call_count, 2)
        client.remove_pending_request.assert_called_once_with(lost_future)

    def test_when_transition_event_before_get_state_response_expect_response_ignored(self):
        client = _get_state_client()
        self.monitor._lc_node_get_state_clients["lc1"] = client
        self.monitor._on_lifecycle_publisher_matched("lc1", _matched_info(1))
        late_future = self.monitor._lc_get_state_futures["lc1"]

        msg = TransitionEvent(goal_state=State(id=LifecycleState.ACTIVE.value))
        self.monitor._lifecycle_transition_event_callback("lc1", msg)
        late_future.set_result(_get_state_response(LifecycleState.UNCONFIGURED))
        self.monitor._retry_get_state_callback()

        self.assertEqual(_pushed_state(self.engine, "lc1"), LifecycleState.ACTIVE)
        client.call_async.assert_called_once()

    def test_when_lifecycle_publisher_disappears_expect_no_more_requests(self):
        client = _get_state_client(ready=False)
        self.monitor._lc_node_get_state_clients["lc1"] = client
        self.monitor._on_lifecycle_publisher_matched("lc1", _matched_info(1))
        self.monitor._on_lifecycle_publisher_matched("lc1", _matched_info(0))

        client.service_is_ready.return_value = True
        self.monitor._retry_get_state_callback()

        client.call_async.assert_not_called()

    def test_when_transition_event_received_expect_component_state_pushed(self):
        msg = TransitionEvent(goal_state=State(id=LifecycleState.INACTIVE.value))

        self.monitor._lifecycle_transition_event_callback("lc1", msg)

        pushed = {c.name: c for c in self.engine.set_system_state.call_args[0][0]}
        self.assertEqual(pushed["lc1"].lifecycle_state, LifecycleState.INACTIVE)

    def test_when_transition_event_has_unknown_goal_state_expect_ignored(self):
        msg = TransitionEvent(goal_state=State(id=99))

        self.monitor._lifecycle_transition_event_callback("lc1", msg)

        self.engine.set_system_state.assert_not_called()

    def test_when_engine_becomes_ready_expect_ready_logged(self):
        type(self.engine).is_ready = PropertyMock(side_effect=[False, True])
        logger = MagicMock()
        self.node.get_logger = MagicMock(return_value=logger)

        self.monitor._activity_callback(ControllerManagerActivity())

        self.assertTrue(any("READY" in call.args[0] for call in logger.info.call_args_list))

    def test_when_engine_reports_unexpected_state_error_expect_warning_logged(self):
        self.engine.set_system_state.return_value = ForemanResponse(
            False,
            "state mismatch",
            error=MagicMock(category=ForemanErrorCategory.UNEXPECTED_STATE),
        )
        logger = MagicMock()
        self.node.get_logger = MagicMock(return_value=logger)

        self.monitor._activity_callback(ControllerManagerActivity())

        logger.warning.assert_called_once()
        logger.error.assert_not_called()

    def test_when_engine_reports_other_error_expect_error_logged(self):
        self.engine.set_system_state.return_value = ForemanResponse(
            False, "rejected", error=MagicMock(category=ForemanErrorCategory.EXECUTION)
        )
        logger = MagicMock()
        self.node.get_logger = MagicMock(return_value=logger)

        self.monitor._activity_callback(ControllerManagerActivity())

        logger.error.assert_called_once()
        logger.warning.assert_not_called()

    def test_when_response_reports_missing_components_expect_warning_logged_every_time(self):
        self.engine.set_system_state.return_value = ForemanResponse(
            True, "ok", missing_components=["hw1"]
        )
        logger = MagicMock()
        self.node.get_logger = MagicMock(return_value=logger)

        self.monitor._activity_callback(ControllerManagerActivity())
        self.monitor._activity_callback(ControllerManagerActivity())

        missing_warnings = [
            call for call in logger.warning.call_args_list if "hw1" in call.args[0]
        ]
        self.assertEqual(len(missing_warnings), 2)


class TestComponentStateMonitorDiscovery(unittest.TestCase):
    """The transition_event publisher matches before the get_state service exists."""

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = rclpy.create_node("test_component_state_monitor")
        self.node.callback_group_services = MutuallyExclusiveCallbackGroup()
        self.node.callback_group_subscriber = ReentrantCallbackGroup()
        self.lc_node = rclpy.create_node("lc1")
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.executor.add_node(self.lc_node)
        self.addCleanup(self.node.destroy_node)
        self.addCleanup(self.lc_node.destroy_node)
        self.addCleanup(self.executor.shutdown)

        self.engine = MagicMock()
        self.engine.is_ready = False
        self.engine.set_system_state.return_value = ForemanResponse(True, "ok")

        self.monitor = ComponentStateMonitor(
            node=self.node,
            engine=self.engine,
            controller_manager_name="controller_manager",
            lifecycle_nodes=["lc1"],
        )

    def _spin_until(self, condition, timeout_s=10.0):
        deadline = time.monotonic() + timeout_s
        while not condition() and time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=0.1)
        return condition()

    def test_when_get_state_service_starts_after_publisher_expect_state_pushed(self):
        self.lc_node.create_publisher(TransitionEvent, "/lc1/transition_event", 10)
        self.assertTrue(self._spin_until(lambda: self.monitor._lc_nodes_alive["lc1"]))
        # no get_state service yet: the state stays unknown
        self._spin_until(lambda: False, timeout_s=1.0)
        self.assertIsNone(_pushed_state(self.engine, "lc1"))

        def handle_get_state(request, response):
            response.current_state.id = LifecycleState.INACTIVE.value
            return response

        self.lc_node.create_service(GetState, "/lc1/get_state", handle_get_state)

        self.assertTrue(
            self._spin_until(lambda: _pushed_state(self.engine, "lc1") == LifecycleState.INACTIVE)
        )


if __name__ == "__main__":
    unittest.main()
